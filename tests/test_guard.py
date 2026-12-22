"""safeshell.guard: live targets through the filter to a robot, with a small fake robot and a fake clock."""

import logging
import os
import sys
from types import SimpleNamespace

import numpy as np
import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
os.environ.setdefault("HF_HUB_OFFLINE", "1")

import reachy_mini_safeshell as safeshell  # noqa: E402
from reachy_mini_safeshell._core import api  # noqa: E402
from reachy_mini_safeshell._core.frames import pose_delta, pose_from_xyzrpy  # noqa: E402

ANT = [0.1, -0.2]


class Robot:
    """The part of ReachyMini the guard uses. ``pose=None``: the measurement fails."""

    def __init__(self, pose=None, yaw=0.0):
        self.pose, self.yaw, self.sent = pose, yaw, []

    def get_current_head_pose(self):
        if self.pose is None:
            raise ConnectionError("no measurement")
        return self.pose

    def get_current_joint_positions(self):
        return [self.yaw] + [0.0] * 6, [0.0, 0.0]

    def set_target(self, head=None, antennas=None, body_yaw=None):
        self.sent.append((head, antennas, body_yaw))


@pytest.fixture
def clock(monkeypatch):
    now = [100.0]
    monkeypatch.setattr(api, "time", SimpleNamespace(monotonic=lambda: now[0]))
    return now


def pitch(rad):
    return pose_from_xyzrpy(0.0, 0.0, 0.0, 0.0, rad, 0.0)


def test_ordinary_pose_unchanged_ramp_into_the_shell_changed(clock):
    r = Robot(np.eye(4))
    g = safeshell.guard(r, 60.0)
    assert g.active
    sent = g.set_target(np.eye(4), ANT, 0.0)
    assert np.allclose(sent[0], np.eye(4), atol=1e-9) and r.sent[-1] == (sent[0], ANT, sent[1])
    bad = pose_from_xyzrpy(0.0, 0.0, -0.045, 0.0, 0.0, 0.6)  # well inside the shell
    for k in range(1, 121):
        clock[0] += 1 / 60
        target = pose_from_xyzrpy(0.0, 0.0, -0.045 * k / 120, 0.0, 0.0, 0.6 * k / 120)
        sent = g.set_target(target, ANT, 0.0)
        assert r.sent[-1][1] is ANT and r.sent[-1][0] is sent[0]
    assert not np.allclose(sent[0], bad) and safeshell.Envelope("pollen-fine").clearance(sent[0]).signed_mm >= 3.0 - 1e-6


def test_seeds_from_the_measured_pose_first_and_after_a_gap(clock):
    r = Robot(pitch(0.3))
    g = safeshell.guard(r, 60.0)
    assert pose_delta(g.set_target(np.eye(4), ANT, 0.0)[0], pitch(0.3))[1] < np.radians(2)
    clock[0] += 1 / 60
    g.set_target(np.eye(4), ANT, 0.0)
    clock[0] += 0.6  # a goto_target elsewhere
    r.pose = pitch(-0.3)
    assert pose_delta(g.set_target(np.eye(4), ANT, 0.0)[0], pitch(-0.3))[1] < np.radians(2)


def test_no_safe_pose_sends_the_antennas_alone_and_logs_once(clock, caplog):
    g = safeshell.guard(r := Robot(None), 60.0)
    far = pose_from_xyzrpy(0.0, 0.0, 0.2, 0.0, 0.0, 0.0)  # out of reach, and nothing measured to seed from
    with caplog.at_level(logging.WARNING, logger="reachy_mini_safeshell"):
        for _ in range(60):
            assert g.set_target(far, ANT, 0.0) is None
            clock[0] += 1 / 60
    assert r.sent == [(None, ANT, None)] * 60
    assert len(caplog.records) == 1


def test_latch_recovers_from_the_measured_pose(clock, caplog):
    r = Robot(np.eye(4))
    g = safeshell.guard(r, 60.0)
    g.set_target(np.eye(4), ANT, 0.0)
    nan = np.full((4, 4), np.nan)
    for _ in range(3):
        clock[0] += 1 / 60
        assert np.allclose(g.set_target(nan, ANT, 0.0)[0], np.eye(4))  # held
    assert g._f.latched
    clock[0] += 0.6
    r.pose = pitch(0.3)
    with caplog.at_level(logging.WARNING, logger="reachy_mini_safeshell"):
        out = g.set_target(pitch(-0.4), ANT, 0.0)[0]
    assert not g._f.latched and pose_delta(out, pitch(0.3))[1] < np.radians(2)
    assert "unlatched" not in caplog.text


def test_failing_load_passes_targets_through(monkeypatch, caplog):
    def broken(**kw):
        raise ValueError("no meshes")

    monkeypatch.setattr(api, "SafePoseFilter", broken)
    with caplog.at_level(logging.WARNING, logger="reachy_mini_safeshell"):
        g = safeshell.guard(r := Robot(np.eye(4)), 60.0)
    assert not g.active and [x.levelname for x in caplog.records] == ["ERROR"]
    assert "NOT kept off the shell" in caplog.text
    bad = pose_from_xyzrpy(0.0, 0.0, -0.045, 0.0, 0.0, 0.6)
    assert g.set_target(bad, ANT, 0.2) == (bad, 0.2) and r.sent == [(bad, ANT, 0.2)]


def test_a_filter_error_does_not_reach_the_loop(clock, caplog):
    g = safeshell.guard(r := Robot(np.eye(4)), 60.0)

    def boom(*a, **kw):
        raise RuntimeError("boom")

    g._f.step = boom
    with caplog.at_level(logging.WARNING, logger="reachy_mini_safeshell"):
        for k in range(60):
            assert g.set_target(np.eye(4), ANT, 0.0) is None and r.sent[-1] == (None, ANT, None)
            assert len(caplog.records) == (k > 30), k  # warned once, when it has lasted over 0.5 s
            clock[0] += 1 / 60
    assert "boom" in caplog.text


@pytest.mark.parametrize("name", ["cheerful1", "helpful1", "dying1"])
def test_moves_through_the_guard_match_a_plain_filter(name, clock, caplog):
    try:
        tr = safeshell.load(name)
    except Exception:  # noqa: BLE001
        pytest.skip("emotions dataset not available")
    rate = 1.0 / float(np.median(np.diff(tr.t)))
    plain = safeshell.SafePoseFilter(rate_hz=rate)
    plain.reset(tr.head[0], float(tr.body_yaw[0]))
    r = Robot(tr.head[0], float(tr.body_yaw[0]))
    g = safeshell.guard(r, rate)
    with caplog.at_level(logging.WARNING, logger="reachy_mini_safeshell"):
        for k in range(len(tr)):
            clock[0] = 100.0 + float(tr.t[k])
            want = plain.step(tr.head[k], float(tr.body_yaw[k]), name)
            got = g.set_target(tr.head[k], tr.antennas[k], float(tr.body_yaw[k]), name)
            assert np.allclose(got[0], want[0]) and got[1] == pytest.approx(want[1]), k
            assert r.sent[-1][1] is tr.antennas[k]
    assert not caplog.records, caplog.text  # brief holds are not warned about


# ------------------------------------------------------------------------------------------- elapsed time (#33)
def _moves(*names):
    out = []
    for n in names:
        try:
            out.append(safeshell.load(n))
        except Exception:  # noqa: BLE001
            pytest.skip("emotions dataset not available")
    return out


def fixed_rate_digest(names=("cheerful1", "helpful1"), rates=(50.0, 60.0)) -> dict:
    """sha256 of what SafePoseFilter(rate_hz) sends for each frame of these moves, seeded at rest on the first."""
    import hashlib

    out = {}
    for tr in _moves(*names):
        for rate in rates:
            f = safeshell.SafePoseFilter(rate_hz=rate)
            f.reset(tr.head[0], float(tr.body_yaw[0]))
            h = hashlib.sha256()
            for k in range(len(tr)):
                p, by = f.step(tr.head[k], float(tr.body_yaw[k]), tr.name)
                h.update(np.ascontiguousarray(p, float).tobytes() + np.float64(by).tobytes())
                h.update(repr((f.last["cls"], f.last["flags"], float(f.last["slack_mm"]))).encode())
            out[f"{tr.name}@{rate:g}"] = h.hexdigest()
    return out


@pytest.mark.skipif(not (sys.platform == "darwin" and os.uname().machine == "arm64"),
                    reason="the digests were written on macOS arm64; other platforms round differently")
def test_explicit_rate_is_bit_identical_to_before_the_elapsed_mode():
    import json

    want = json.load(open(os.path.join(os.path.dirname(__file__), "data", "fixed_rate_digest.json")))
    assert fixed_rate_digest() == want["digests"]


@pytest.mark.parametrize("name", ["cheerful1", "dying1"])
def test_guard_without_a_rate_at_50_hz_matches_the_fixed_50_hz_filter(name, clock, caplog):
    (tr,) = _moves(name)
    plain = safeshell.SafePoseFilter(rate_hz=50.0)
    plain.reset(tr.head[0], float(tr.body_yaw[0]))
    r = Robot(tr.head[0], float(tr.body_yaw[0]))
    g = safeshell.guard(r)
    with caplog.at_level(logging.WARNING, logger="reachy_mini_safeshell"):
        for k in range(len(tr)):
            clock[0] = 100.0 + k * 0.02
            want = plain.step(tr.head[k], float(tr.body_yaw[k]), name)
            got = g.set_target(tr.head[k], None, float(tr.body_yaw[k]), name)
            assert pose_delta(got[0], want[0])[0] < 1e-9 and pose_delta(got[0], want[0])[1] < 1e-9, k
    assert not caplog.records, caplog.text


def test_guard_without_a_rate_burst_stall_and_clock(clock):
    (tr,) = _moves("dying1")
    r = Robot(tr.head[0], float(tr.body_yaw[0]))
    g = safeshell.guard(r)
    k = 0

    def call(dt):
        nonlocal k
        clock[0] += dt
        k += 1
        return g.set_target(tr.head[k], None, float(tr.body_yaw[k]), tr.name)

    last = g.set_target(tr.head[0], None, float(tr.body_yaw[0]), tr.name)
    for _ in range(20):
        last = call(1 / 60)
    for _ in range(4):  # a burst: calls 1 ms apart return the last output
        sent = call(0.001)
        assert np.array_equal(sent[0], last[0])
    sent = call(0.016)  # then the next call moves on, at most at the release speed or the request's over 20 ms
    sent = call(0.2)  # a stall: the restart of the request's speed limits the step to the release speed over 0.1 s
    before = r.sent[-2][0]
    lin, ang = pose_delta(before, sent[0])
    assert lin * 1e3 <= 25.0 * 0.1 + 1e-6 and np.degrees(ang) <= 30.0 * 0.1 + 1e-6
    r.pose = pitch(0.2)  # the clock goes back: the guard restarts from the measured pose, as a fresh filter
    clock[0] -= 1.0
    sent = call(0.0)
    fresh = safeshell.SafePoseFilter(rate_hz=None)
    fresh.reset(pitch(0.2), r.yaw)
    want = fresh.step(tr.head[k], float(tr.body_yaw[k]), tr.name)
    assert np.array_equal(sent[0], want[0]) and sent[1] == want[1]
    assert safeshell.SafePoseFilter(rate_hz=None)._f.has_output is False
    with pytest.raises(ValueError):
        safeshell.SafePoseFilter(filter="target", rate_hz=None)

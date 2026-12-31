"""SafeShell: live targets through the filter to a robot, with a small fake robot and a fake clock."""

import logging
import os
import sys
from types import SimpleNamespace

import numpy as np
import pytest

sys.path[:0] = [os.path.dirname(os.path.dirname(os.path.abspath(__file__))), os.path.dirname(os.path.abspath(__file__))]
os.environ.setdefault("HF_HUB_OFFLINE", "1")

import reachy_mini_safeshell as safeshell  # noqa: E402
from live import reported  # noqa: E402
from reachy_mini_safeshell._core import api  # noqa: E402
from reachy_mini_safeshell._core.frames import pose_delta, pose_from_xyzrpy  # noqa: E402

ANT = [0.1, -0.2]


class Robot:
    """The part of ReachyMini SafeShell uses. ``pose=None``: the measurement fails."""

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
    g = safeshell.SafeShell(r, 60.0)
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
    g = safeshell.SafeShell(r, 60.0)
    assert pose_delta(g.set_target(np.eye(4), ANT, 0.0)[0], pitch(0.3))[1] < np.radians(2)
    clock[0] += 1 / 60
    g.set_target(np.eye(4), ANT, 0.0)
    clock[0] += 0.6  # a goto_target elsewhere
    r.pose = pitch(-0.3)
    assert pose_delta(g.set_target(np.eye(4), ANT, 0.0)[0], pitch(-0.3))[1] < np.radians(2)


def test_no_safe_pose_sends_the_antennas_alone_and_logs_once(clock, caplog):
    g = safeshell.SafeShell(r := Robot(None), 60.0)
    far = pose_from_xyzrpy(0.0, 0.0, 0.2, 0.0, 0.0, 0.0)  # out of reach, and nothing measured to seed from
    with caplog.at_level(logging.WARNING, logger="reachy_mini_safeshell"):
        for _ in range(60):
            assert g.set_target(far, ANT, 0.0) is None and g.status == "request_unsafe"
            clock[0] += 1 / 60
    assert r.sent == [(None, ANT, None)] * 60
    assert len(caplog.records) == 1


def test_latch_recovers_from_the_measured_pose(clock, caplog):
    r = Robot(np.eye(4))
    g = safeshell.SafeShell(r, 60.0)
    g.set_target(np.eye(4), ANT, 0.0)
    nan = np.full((4, 4), np.nan)
    for _ in range(3):
        clock[0] += 1 / 60
        assert np.allclose(g.set_target(nan, ANT, 0.0)[0], np.eye(4)) and g.status == "error"  # held
    assert g._f.latched
    clock[0] += 1 / 60
    assert g.set_target(np.eye(4), ANT, 0.0) and g.status == "latched"
    clock[0] += 0.6
    r.pose = pitch(0.3)
    with caplog.at_level(logging.WARNING, logger="reachy_mini_safeshell"):
        out = g.set_target(pitch(-0.4), ANT, 0.0)[0]
    assert not g._f.latched and pose_delta(out, pitch(0.3))[1] < np.radians(2) and g.status == "ok"
    assert "unlatched" not in caplog.text


def test_failing_load_passes_targets_through(monkeypatch, caplog):
    def broken(**kw):
        raise ValueError("no meshes")

    monkeypatch.setattr(api, "SafePoseFilter", broken)
    with caplog.at_level(logging.WARNING, logger="reachy_mini_safeshell"):
        g = safeshell.SafeShell(r := Robot(np.eye(4)), 60.0)
    assert not g.active and g.status == "inactive" and [x.levelname for x in caplog.records] == ["ERROR"]
    assert "NOT kept off the shell" in caplog.text
    bad = pose_from_xyzrpy(0.0, 0.0, -0.045, 0.0, 0.0, 0.6)
    assert g.set_target(bad, ANT, 0.2) == (bad, 0.2) and r.sent == [(bad, ANT, 0.2)]


def test_a_filter_error_does_not_reach_the_loop(clock, caplog):
    g = safeshell.SafeShell(r := Robot(np.eye(4)), 60.0)

    def boom(*a, **kw):
        raise RuntimeError("boom")

    g._f.step = boom
    with caplog.at_level(logging.WARNING, logger="reachy_mini_safeshell"):
        for k in range(60):
            assert g.set_target(np.eye(4), ANT, 0.0) is None and r.sent[-1] == (None, ANT, None)
            assert len(caplog.records) == (k > 30), k  # warned once, when it has lasted over 0.5 s
            clock[0] += 1 / 60
    assert "boom" in caplog.text and g.status == "error"


@pytest.mark.parametrize("start, target, why", [
    (np.eye(4), pose_from_xyzrpy(-0.045, 0.0, 0.0, 0.0, 0.0, 0.0), "blocked"),  # clear, but past the rim, for the rods
    (np.eye(4), pose_from_xyzrpy(0.0, 0.0, 0.2, 0.0, 0.0, 0.0), "request_unsafe"),  # out of reach
    (np.eye(4), pose_from_xyzrpy(0.0, 0.0, 0.0, 0.0, np.radians(-40), 0.0), "no_slow_approach"),  # on the shell, at once
    # a rod against the rim (tests/cases/99-blocked.json, without the body yaw)
    (pose_from_xyzrpy(-0.03522, 0.03024, -0.00291, *np.radians([-4.82, 0.94, -15.96])), np.eye(4), "blocked"),
])
def test_the_status_says_why_the_head_is_held(start, target, why, clock, caplog):
    """#95: a head that stays short of its target over 0.5 s has a status that says why."""
    g, seen = safeshell.SafeShell(Robot(start)), []
    assert g.status == "ok"
    with caplog.at_level(logging.WARNING, logger="reachy_mini_safeshell"):
        for _ in range(400):
            clock[0] += 0.02
            g.set_target(target, ANT, 0.0)
            seen.append(g.status)
    assert seen[20] == "ok" and seen[-1] == g._f.last["hold"] == why and set(seen) == {"ok", why}
    assert (f"({why})" in caplog.text) == (g._f.last["cls"] == "held")  # the log is for the class held only


@pytest.mark.parametrize("name", ["cheerful1", "helpful1", "dying1"])
def test_moves_through_safeshell_match_a_plain_filter(name, clock, caplog):
    try:
        tr = safeshell.load(name)
    except Exception:  # noqa: BLE001
        pytest.skip("emotions dataset not available")
    rate = 1.0 / float(np.median(np.diff(tr.t)))
    plain = safeshell.SafePoseFilter(rate_hz=rate)
    plain.reset(tr.head[0], float(tr.body_yaw[0]))
    r = Robot(tr.head[0], float(tr.body_yaw[0]))
    g = safeshell.SafeShell(r, rate)
    with caplog.at_level(logging.WARNING, logger="reachy_mini_safeshell"):
        for k in range(len(tr)):
            clock[0] = 100.0 + float(tr.t[k])
            want = plain.step(tr.head[k], float(tr.body_yaw[k]), name)
            got = g.set_target(tr.head[k], tr.antennas[k], float(tr.body_yaw[k]))
            reported(g._f.last)
            assert np.allclose(got[0], want[0]) and got[1] == pytest.approx(want[1]), k
            assert r.sent[-1][1] is tr.antennas[k]
    assert not caplog.records, caplog.text  # brief holds are not warned about


@pytest.mark.parametrize("rate, given, warned", [
    (48.0, {}, None), (60.0, {}, "rate_hz=60"), (30.0, {}, "rate_hz=30"), (100.0, dict(rate_hz=100.0), None),
    (48.0, dict(rate_hz=60.0), "rate_hz=48"),
])
def test_one_warning_when_the_loop_runs_at_another_rate(rate, given, warned, clock, caplog):
    g = safeshell.SafeShell(Robot(np.eye(4)), **given)
    with caplog.at_level(logging.WARNING, logger="reachy_mini_safeshell"):
        for _ in range(int(12 * rate)):
            g.set_target(np.eye(4), ANT, 0.0)
            clock[0] += 1 / rate
    assert len(caplog.records) == (warned is not None) and (warned or "") in caplog.text


def test_pauses_are_not_counted_in_the_loop_rate(clock, caplog):
    g = safeshell.SafeShell(Robot(np.eye(4)))
    with caplog.at_level(logging.WARNING, logger="reachy_mini_safeshell"):
        for k in range(1500):
            g.set_target(np.eye(4), ANT, 0.0)
            clock[0] += 2.0 if k % 200 == 199 else 0.02  # a goto_target every 4 s
    assert not caplog.records, caplog.text


@pytest.mark.parametrize("name", ["waiting", "mini-deep-sleep", "toc-toc-toc"])
def test_resting_moves_through_safeshell_as_with_their_names(name, clock):
    """#44: the robot measured at the move's start, Pollen's resting moves rest on the shell live as main sent them with
    their names as tags. Measured elsewhere, the jump to the start is a fast approach: held at the margins to the end
    (#92)."""
    import json

    try:
        tr = safeshell.load(name)
    except Exception:  # noqa: BLE001
        pytest.skip("emotions dataset not available")
    with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "data", "slow_contact_baseline.json")) as fh:
        want = np.asarray(json.load(fh)["moves"][name]["live"]["xyz"])
    for start, rests in ((tr.head[0], True), (np.eye(4), False)):
        g = safeshell.SafeShell(Robot(start, float(tr.body_yaw[0])))
        sent, gaps = [], []
        for k in range(len(tr)):
            clock[0] = 100.0 + float(tr.t[k])
            sent.append(g.set_target(tr.head[k], None, float(tr.body_yaw[k]))[0])
            gaps.append(reported(g._f.last)["target_head_mm"])  # the head's clearance as sent (body frame)
        dev = np.linalg.norm(np.asarray(sent)[:, :3, 3] * 1e3 - want, axis=1)
        if rests:
            # a few frames differ: see test_resting_moves_are_adjusted_as_with_their_names
            assert np.percentile(dev, 95) < 0.1 and dev.max() < 1.5 and "allowed" in g._f.last["flags"], dev.max()
        else:
            assert min(gaps) >= 3.0 - 0.05 and "allowed" not in g._f.last["flags"], min(gaps)


@pytest.mark.parametrize("seconds", [0.6, 1.0, 1.7, 3.0])
def test_the_head_leaves_the_shell_after_waiting(seconds, clock):
    """#44: from waiting's last pose to neutral, live. The margins' gate used to hold the head on the shell for good."""
    from reachy_mini.utils.interpolation import linear_pose_interpolation

    try:
        tr = safeshell.load("waiting")
    except Exception:  # noqa: BLE001
        pytest.skip("emotions dataset not available")
    g = safeshell.SafeShell(Robot(tr.head[0], float(tr.body_yaw[0])))
    n = int(seconds * 50)
    ease = [min(1.0, k / n) for k in range(1, n + 26)]
    ease = [x ** 3 * (10 - 15 * x + 6 * x * x) for x in ease]
    heads = list(tr.head) + [linear_pose_interpolation(tr.head[-1], np.eye(4), s) for s in ease]
    yaws = list(tr.body_yaw) + [float(tr.body_yaw[-1]) * (1 - s) for s in ease]
    for k, (head, yaw) in enumerate(zip(heads, yaws)):
        clock[0] = 100.0 + k / 50
        out = g.set_target(head, None, yaw)[0]
        reported(g._f.last)
        assert k < len(tr) or np.linalg.norm(out[:3, 3] - head[:3, 3]) < 0.008, k
    assert np.linalg.norm(out[:3, 3]) < 1e-4


def test_headbanger_combo_stays_fluid_live(clock):
    """#50: a correction asked for a pose out of the head's reach, and the head froze for up to 9 ticks, then caught up."""
    try:
        tr = safeshell.load("headbanger_combo")
    except Exception:  # noqa: BLE001
        pytest.skip("dances library not available")
    g = safeshell.SafeShell(Robot(tr.head[0], float(tr.body_yaw[0])))
    held, off = 0, []
    for k in range(len(tr)):
        clock[0] = 100.0 + float(tr.t[k])
        out = g.set_target(tr.head[k], None, float(tr.body_yaw[k]))[0]
        held += reported(g._f.last)["cls"] == "held"
        off.append(np.linalg.norm(out[:3, 3] - tr.head[k][:3, 3]) * 1e3)
    # 75 and 36 mm before; 22 mm before the margins of #98; 27 mm before the ends of the rods counted (#117): in this dance they
    # pass the back rim at 200 mm/s, 3 mm from it
    assert held <= 3 and max(off) < 35, (held, max(off))


def test_no_body_yaw_keeps_the_body_where_it_is(clock):
    """#85: None raised in the filter, and the head was not sent."""
    g = safeshell.SafeShell(r := Robot(np.eye(4), yaw=0.2))
    assert g.set_target(np.eye(4), ANT, None)[1] == pytest.approx(0.2)  # measured at the start
    clock[0] += 0.02
    assert g.set_target(np.eye(4), ANT, 0.21)[1] == pytest.approx(0.21)
    clock[0] += 0.02
    assert g.set_target(np.eye(4), ANT)[1] == pytest.approx(0.21)  # sent last, not measured
    clock[0] += 0.6  # a goto_target turned the body
    r.yaw = -0.3
    assert g.set_target(np.eye(4), ANT)[1] == pytest.approx(-0.3)
    assert all(head is not None and yaw is not None for head, _, yaw in r.sent)


def test_guard_is_a_deprecated_name(clock):
    with pytest.warns(DeprecationWarning, match="SafeShell") as record:
        g = safeshell.guard(Robot(np.eye(4)), rate_hz=60.0)
    assert isinstance(g, safeshell.SafeShell) and g._rate == 60.0 and record[0].filename == __file__

"""Behaviour tests for the reference filter (B2a)."""

import os
import sys

import numpy as np
import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
RUNS = os.path.join(ROOT, "tests", "data", "played_2026-12-16")  # commanded targets of 13 runs on the robot

from reachy_mini_safeshell._core import Envelope  # noqa: E402
from reachy_mini_safeshell._core.filter import FilterConfig, SafetyFilter, move_allowlist  # noqa: E402
from reachy_mini_safeshell._core.frames import pose_delta  # noqa: E402
from reachy_mini_safeshell._core.kinematics import Kinematics  # noqa: E402
from reachy_mini_safeshell._core.moves import load_recorded_run  # noqa: E402
from reachy_mini_safeshell._core.offline import metrics, run  # noqa: E402


@pytest.fixture(scope="module")
def env():
    return Envelope()


@pytest.fixture(scope="module")
def kin():
    return Kinematics()


@pytest.mark.parametrize("name", ["lonely1", "dance3", "side_peekaboo", "dying1", "downcast1"])
def test_safe_start_invariants(env, kin, name):
    tr = load_recorded_run(name, RUNS)
    cfg = FilterConfig(margin_mm=5.0)
    f, res = run(tr, cfg, env, kin)
    assert res[0].slack_mm >= 0
    m = metrics(f, tr, res, seg_samples=6)
    assert m["min_slack_mm"] >= 0, m
    assert m["min_segment_clearance_mm"] >= cfg.margin_mm - 1e-6, m
    # explicit rate limits on the output (the offline driver runs at the recorded rate)
    assert m["max_step_mm"] <= m["rate_limit_mm"] + 1e-6
    assert m["max_step_deg"] <= m["rate_limit_deg"] + 1e-6
    if name == "downcast1":
        assert m["modified"] == 0  # a clean no-hit is passed through untouched


def test_unsafe_start_is_non_decreasing_without_snap(env, kin):
    tr = load_recorded_run("waiting", RUNS)  # starts inside the 5 mm margin of the coarse meshes
    f, res = run(tr, FilterConfig(margin_mm=5.0), env, kin)
    s = np.array([r.slack_mm for r in res])
    assert s[0] < 0
    k = int(np.argmax(s >= 0)) if (s >= 0).any() else len(s)
    assert np.all(np.diff(s[:k]) >= -1e-9)
    assert np.all(s[k:] >= 0)
    dt = float(np.median(np.diff(tr.t)))
    steps = [pose_delta(a.pose, b.pose)[0] * 1e3 for a, b in zip(res[:k], res[1:k + 1])]
    assert max(steps) <= f.cfg.release_mm_s * dt + 1e-6  # gradual exit at the release rate


def test_allowlist_hook(env, kin):
    tr = load_recorded_run("waiting", RUNS)
    _, res = run(tr, FilterConfig(margin_mm=5.0, allowlist=move_allowlist()), env, kin, tag="waiting")
    assert not any(r.modified for r in res)
    _, res = run(tr, FilterConfig(margin_mm=5.0), env, kin, tag="waiting")
    assert all(r.modified for r in res[1:])  # the coarse geometry flags Pollen's retract pose


def test_enforce_exception_holds_and_latches(env, kin):
    f = SafetyFilter(env, FilterConfig(margin_mm=5.0, latch_after=3), kin)
    T0 = np.eye(4)
    f.reset(T0, 0.0)
    T1 = np.eye(4)
    T1[2, 3] = 0.0004  # below the release floor: the first tick after a reset has no request speed yet
    assert np.allclose(f.step(T1, 0.0).pose, T1)
    orig = f.env.clearance_body
    f.env.clearance_body = lambda *a, **k: (_ for _ in ()).throw(RuntimeError("boom"))
    try:
        T2 = np.eye(4)
        T2[2, 3] = 0.0008
        for i in range(3):
            r = f.step(T2, 0.0)
            assert r.cls == "fallback" and r.error and np.allclose(r.pose, T1)
        assert f.latched and f.failures == 3
    finally:
        f.env.clearance_body = orig
    r = f.step(T2, 0.0)  # latched: keeps the last validated output until unlatch()
    assert np.allclose(r.pose, T1) and r.error == "latched"
    f.unlatch(T1, 0.0)
    assert np.allclose(f.step(T2, 0.0).pose, T2)


def test_deadline_overrun_keeps_last_output(env, kin):
    f = SafetyFilter(env, FilterConfig(margin_mm=5.0, deadline_s=1e-9, latch_after=100), kin)
    f.reset(np.eye(4), 0.0)
    T = np.eye(4)
    T[0, 3] = 0.0003
    r = f.step(T, 0.0)
    assert np.allclose(r.pose, np.eye(4)) and "deadline" in r.error and f.failures == 1


def test_log_mode_passes_through(env, kin):
    tr = load_recorded_run("lonely1", RUNS)
    f, res = run(tr, FilterConfig(margin_mm=5.0, mode="log"), env, kin)
    for r, T in zip(res, tr.head):
        assert np.allclose(r.pose, T) and not r.modified
    assert any(e["modified"] for e in f.log)  # the enforce decision is logged


def _steps(poses, yaws):
    from scipy.spatial.transform import Rotation

    return np.array([(np.linalg.norm(b[:3, 3] - a[:3, 3]) * 1e3,
                      np.degrees(Rotation.from_matrix(a[:3, :3].T @ b[:3, :3]).magnitude()),
                      np.degrees(abs(y - x))) for a, b, x, y in zip(poses[:-1], poses[1:], yaws[:-1], yaws[1:])])


@pytest.mark.parametrize("name", ["lonely1", "dying1", "dance2", "side_peekaboo", "headbanger_combo"])
@pytest.mark.parametrize("margin", [5.0, 8.0])
def test_output_never_faster_than_request_or_release_floor(env, kin, name, margin):
    """On every tick: output step <= max(request step, release floor) for translation, rotation and body yaw."""
    if name == "headbanger_combo":
        from reachy_mini_safeshell._core.moves import load_dance

        tr = load_dance(name)
    else:
        tr = load_recorded_run(name, RUNS)
    cfg = FilterConfig(margin_mm=margin)
    f, res = run(tr, cfg, env, kin)
    dt = 1.0 / f.cfg.rate_hz
    floor = np.array([cfg.release_mm_s * dt, cfg.release_deg_s * dt, cfg.release_deg_s * dt])
    out = _steps([r.pose for r in res], [r.body_yaw for r in res])
    req = _steps(list(tr.head), list(tr.body_yaw))
    excess = out - np.maximum(req, floor)
    assert excess.max() <= 1e-6, (np.unravel_index(excess.argmax(), excess.shape), excess.max())
    assert any(r.modified for r in res)  # the bound is exercised on corrected ticks

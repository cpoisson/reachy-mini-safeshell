"""Native filter (A3b): parity with the Python reference filter, slack invariant, speed bound, budget and
deadline paths. Needs the emotions dataset in the HF cache (HF_HUB_OFFLINE=1)."""
import math
import os
import sys

import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", ".."))
pytest.importorskip("reachy_mini_safeshell_native")
from reachy_mini_safeshell._core._native import NativeEnvelope, build_filter, run_native  # noqa: E402
from reachy_mini_safeshell._core import Envelope  # noqa: E402
from reachy_mini_safeshell._core.filter import FilterConfig  # noqa: E402
from reachy_mini_safeshell._core.frames import interpolate, pose_delta, world_to_body  # noqa: E402
from reachy_mini_safeshell._core.kinematics import Kinematics  # noqa: E402
from reachy_mini_safeshell._core.moves import load_move  # noqa: E402
from reachy_mini_safeshell._core.offline import run  # noqa: E402

S0 = ["fear1", "lonely1", "dying1", "dance2", "dance3", "side_peekaboo", "helpful1", "headbanger_combo"]
# library sample: emotions and dances that start outside the margin, incl. boundary-heavy ones
LIBRARY = ["emo:amazed1", "emo:curious1", "emo:downcast1", "emo:welcoming2", "emo:proud3", "emo:relief1",
           "emo:furious1", "emo:scared1", "emo:sad2", "dance:jackson_square", "dance:grid_snap",
           "dance:neck_recoil", "dance:dizzy_spin", "dance:chicken_peck"]
# moves that start inside the margin (rest poses read as penetrating): see test_start_inside_margin_port_is_exact
INSIDE = ["emo:mini-deep-sleep", "emo:toc-toc-toc", "emo:waiting", "emo:wake-mini-up"]
TOL_MM, TOL_DEG = 0.1, 0.1
# class labels may differ on one boundary tick across platforms (Linux x86_64 CI: dance2 rim60, outputs within
# 0.01 mm); the outputs themselves must stay within TOL_MM / TOL_DEG
MAX_CLASS_MISMATCH = 1


@pytest.fixture(scope="module")
def kin():
    return Kinematics()


@pytest.fixture(scope="module")
def envs():
    return {g: Envelope(g) for g in ("pollen-coarse", "rim60")}


def compare(py, nat):
    """(class mismatches, max translation [mm], max rotation [deg], max body yaw [deg]) over the ticks."""
    bad, dl, da, db = 0, 0.0, 0.0, 0.0
    for a, b in zip(py, nat):
        if a is None:
            assert b is None
            continue
        l, g = pose_delta(a.pose, b["pose"])
        dl, da = max(dl, l * 1e3), max(da, math.degrees(g))
        db = max(db, math.degrees(abs(a.body_yaw - b["body_yaw"])))
        bad += a.cls != b["cls"]
    return bad, dl, da, db


@pytest.mark.parametrize("geo,margin", [("pollen-coarse", 8.0), ("rim60", 3.0)])
@pytest.mark.parametrize("name", S0)
def test_parity_s0(envs, kin, geo, margin, name):
    tr = load_move(name)
    cfg = FilterConfig(margin_mm=margin)
    _, py = run(tr, cfg, envs[geo], kin, tag=name)
    _, nat = run_native(tr, cfg, geo, tag=name, max_queries=None)
    bad, dl, da, db = compare(py, nat)
    assert bad <= MAX_CLASS_MISMATCH and dl <= TOL_MM and da <= TOL_DEG and db <= TOL_DEG, (bad, dl, da, db)


@pytest.mark.parametrize("name", LIBRARY)
def test_parity_library_sample(envs, kin, name):
    tr = load_move(name)
    cfg = FilterConfig(margin_mm=5.0)
    _, py = run(tr, cfg, envs["pollen-coarse"], kin, tag=name)
    _, nat = run_native(tr, cfg, "pollen-coarse", tag=name, max_queries=None)
    bad, dl, da, db = compare(py, nat)
    assert bad <= MAX_CLASS_MISMATCH and dl <= TOL_MM and da <= TOL_DEG and db <= TOL_DEG, (bad, dl, da, db)


@pytest.mark.parametrize("name", INSIDE)
def test_start_inside_margin_port_is_exact(kin, name):
    """On moves that start inside the margin the output hugs the boundary (the slack may not decrease), so
    0.01-0.03 mm differences between coal's and parry's distances change hold/move decisions. With the same
    distance queries (the Python filter on the native geometry) the port matches tick for tick."""
    tr = load_move(name)
    cfg = FilterConfig(margin_mm=5.0)
    env = NativeEnvelope(build_filter("pollen-coarse"), "pollen-coarse")
    _, py = run(tr, cfg, env, kin, tag=name)
    _, nat = run_native(tr, cfg, "pollen-coarse", tag=name, max_queries=None)
    bad, dl, da, db = compare(py, nat)
    assert bad == 0 and dl <= 1e-3 and da <= 1e-3 and db <= 1e-3, (bad, dl, da, db)


def _segment_min(f, nat, samples=4):
    m = math.inf
    for a, b in zip(nat[:-1], nat[1:]):
        Ta = world_to_body(a["pose"], a["body_yaw_resolved"])
        Tb = world_to_body(b["pose"], b["body_yaw_resolved"])
        for u in np.linspace(0, 1, samples + 2)[1:-1]:
            T = interpolate(Ta, Tb, float(u))
            m = min(m, f.clearance(T, 0.0))  # T is already in the body frame
    return m


@pytest.mark.parametrize("budget", [None, 64])
@pytest.mark.parametrize("geo,margin,name", [("pollen-coarse", 5.0, "side_peekaboo"), ("pollen-coarse", 5.0, "dying1"),
                                             ("rim60", 3.0, "lonely1"), ("rim60", 3.0, "dance:jackson_square")])
def test_slack_invariant_safe_start(geo, margin, name, budget):
    tr = load_move(name)
    f, nat = run_native(tr, FilterConfig(margin_mm=margin), geo, tag=name, max_queries=budget)
    s = np.array([r["slack_mm"] for r in nat])
    assert s[0] >= 0 and s.min() >= 0
    assert _segment_min(f, nat) >= margin - 1e-6
    assert all(r["cls"] != "fallback" or np.allclose(r["pose"], p["pose"]) for p, r in zip(nat[:-1], nat[1:]))


def test_slack_non_decreasing_from_inside():
    tr = load_move("waiting")
    f, nat = run_native(tr, FilterConfig(margin_mm=5.0), "pollen-coarse", tag="waiting", max_queries=None)
    s = np.array([r["slack_mm"] for r in nat])
    assert s[0] < 0
    k = int(np.argmax(s >= 0)) if (s >= 0).any() else len(s)
    assert np.all(np.diff(s[:k]) >= -1e-9) and np.all(s[k:] >= 0)


@pytest.mark.parametrize("geo,margin,name", [("pollen-coarse", 8.0, "side_peekaboo"), ("pollen-coarse", 5.0, "emo:waiting"),
                                             ("rim60", 3.0, "dying1"), ("pollen-coarse", 5.0, "dance:grid_snap")])
def test_speed_bound(geo, margin, name):
    """Per tick, output step <= max(request step, release floor), and <= the absolute caps."""
    tr = load_move(name)
    cfg = FilterConfig(margin_mm=margin)
    f, nat = run_native(tr, cfg, geo, tag=name, max_queries=128)
    dt = float(np.median(np.diff(tr.t)))
    floor_mm, floor_deg = cfg.release_mm_s * dt, cfg.release_deg_s * dt
    for k in range(1, len(tr)):
        ol, oa = pose_delta(nat[k - 1]["pose"], nat[k]["pose"])
        rl, ra = pose_delta(tr.head[k - 1], tr.head[k])
        assert ol * 1e3 <= max(rl * 1e3, floor_mm) + 1e-3 and ol * 1e3 <= cfg.max_speed_mm_s * dt + 1e-6, k
        assert math.degrees(oa) <= max(math.degrees(ra), floor_deg) + 1e-2, k
        ob = math.degrees(abs(nat[k]["body_yaw"] - nat[k - 1]["body_yaw"]))
        rb = math.degrees(abs(tr.body_yaw[k] - tr.body_yaw[k - 1]))
        assert ob <= max(rb, floor_deg) + 1e-6, k


def test_deadline_holds_last_output_and_latches():
    tr = load_move("side_peekaboo")
    f = build_filter("pollen-coarse", FilterConfig(margin_mm=5.0, latch_after=3), max_queries=None)
    f.reset(tr.head[0], float(tr.body_yaw[0]))
    for k in range(1, 40):
        f.step(tr.head[k], float(tr.body_yaw[k]), float(tr.t[k]))
    held = f.state[0].copy()
    f.set_budget(deadline_s=0.0)  # every tick overruns
    for i in range(3):
        pose, by, cls, slack, flags = f.step(tr.head[40 + i], float(tr.body_yaw[40 + i]), 0.0)
        assert cls == "fallback" and "deadline" in flags and np.array_equal(pose, held) and slack >= 0
    assert f.latched and f.failures == 3
    f.set_budget(deadline_s=None)
    pose, _, cls, _, flags = f.step(tr.head[43], float(tr.body_yaw[43]), 0.0)
    assert "latched" in flags and np.array_equal(pose, held)  # stays latched until unlatch
    f.unlatch(held, float(f.state[1]))
    assert not f.latched
    flags = f.step(tr.head[44], float(tr.body_yaw[44]), 0.0)[4]
    assert "latched" not in flags and "deadline" not in flags


def test_deadline_mid_tick_never_returns_unchecked_pose():
    """A deadline that interrupts the costly ticks: each output is either a checked candidate or exactly the
    last accepted output, and the slack invariant holds."""
    tr = load_move("side_peekaboo")
    f = build_filter("pollen-coarse", FilterConfig(margin_mm=8.0, latch_after=10**6), rate_hz=50.0,
                     deadline_s=40e-6, max_queries=None)
    f.reset(tr.head[0], float(tr.body_yaw[0]))
    prev = f.state[0].copy()
    n_dead = 0
    for k in range(1, len(tr)):
        pose, _, cls, slack, flags = f.step(tr.head[k], float(tr.body_yaw[k]), float(tr.t[k]))
        if "deadline" in flags:
            n_dead += 1
            assert np.array_equal(pose, prev) and cls == "fallback"
        assert slack >= 0 and f.clearance(pose, f.last["body_yaw_resolved"]) >= 8.0 - 1e-9
        prev = pose.copy()
    assert n_dead > 0


def test_log_mode_passes_request_and_fails_open():
    tr = load_move("side_peekaboo")
    f = build_filter("pollen-coarse", FilterConfig(margin_mm=8.0, mode="log"), max_queries=None)
    f.reset(tr.head[0], float(tr.body_yaw[0]))
    for k in range(1, 300):
        pose, by, cls, _, flags = f.step(tr.head[k], float(tr.body_yaw[k]), 0.0)
        assert np.allclose(pose, tr.head[k], atol=1e-6) and by == float(tr.body_yaw[k]) and "log" in flags
    f.set_budget(deadline_s=0.0)
    pose, by, cls, slack, flags = f.step(tr.head[300], float(tr.body_yaw[300]), 0.0)
    assert np.allclose(pose, tr.head[300], atol=1e-6) and "deadline" in flags and cls == "fallback"


def test_allowlist_tags_and_hook():
    tr = load_move("waiting")
    _, nat = run_native(tr, FilterConfig(margin_mm=5.0), "pollen-coarse", tag="waiting", allow_tags=["waiting"])
    assert not any("modified" in r["flags"] for r in nat) and all("allowed" in r["flags"] for r in nat)
    _, nat = run_native(tr, FilterConfig(margin_mm=5.0), "pollen-coarse", tag="waiting")
    assert all("modified" in r["flags"] for r in nat[1:])  # the coarse geometry flags Pollen's retract pose
    f = build_filter("pollen-coarse", FilterConfig(margin_mm=5.0))
    seen = []
    f.allowlist = lambda pose, by, tag, clearance, slack: seen.append(slack) or slack > -10
    _, nat = run_native(tr, FilterConfig(margin_mm=5.0), filt=f)
    assert seen and not any("modified" in r["flags"] for r in nat)


def test_budget_bounds_work():
    tr = load_move("emo:mini-deep-sleep")
    _, nat = run_native(tr, FilterConfig(margin_mm=5.0), "rim60", max_queries=32)
    # checked before each clearance query: + the request's own query and one last query (60 pieces each)
    assert max(r["queries"] for r in nat) <= 32 + 2 * 60
    assert any("budget" in r["flags"] for r in nat)
    s = np.array([r["slack_mm"] for r in nat])
    k = int(np.argmax(s >= 0)) if (s >= 0).any() else len(s)
    assert np.all(np.diff(s[:k]) >= -1e-9) and np.all(s[k:] >= 0)


def test_bad_config():
    with pytest.raises(KeyError):
        build_filter("pollen-coarse", no_such_key=1)
    with pytest.raises(ValueError):
        build_filter("pollen-coarse", mode="off")

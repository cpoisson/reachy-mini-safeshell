"""Golden tests for the core library (A1): geometry pin, frames, clearance against coal, the 13 runs, sleep pose."""

import json
import os
import sys

import numpy as np
import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
RUNS = os.path.join(ROOT, "tests", "data", "played_2026-12-16")  # commanded targets of 13 runs on the robot

from reachy_mini_safeshell._core import Envelope, body_to_world, pose_from_xyzrpy, world_to_body, xyzrpy_from_pose  # noqa: E402
from reachy_mini_safeshell._core.moves import LABELS, load_recorded_run, target_body_yaw  # noqa: E402

# min clearance [mm] over measured poses (README table) and over commanded targets (body yaw from
# target_head_joints[0]), mesh model, from results/real_eval_m5.json
GOLDEN = {"amazed1": (15.772, 15.485), "curious1": (12.705, 11.702), "dance2": (-1.722, -4.771),
          "dance3": (-1.137, -3.338), "downcast1": (7.502, 7.911), "dying1": (-6.800, -37.934),
          "fear1": (3.521, 7.907), "lonely1": (0.722, -3.628), "proud3": (7.965, 10.549), "relief1": (7.425, 8.717),
          "side_peekaboo": (-0.245, -2.184), "waiting": (-4.782, -4.700), "welcoming2": (9.904, 10.015)}
PIN_SHA = "4e9b7747245c4b5115cdbb2fb8cc069d62131a3dafbc2ed97aeec06dd3fddaf2"


@pytest.fixture(scope="module")
def env():
    return Envelope("pollen-coarse")


def _q(p):
    return [p[k] for k in ("x", "y", "z", "roll", "pitch", "yaw")]


def test_pin(env):
    assert env.pin["profile"] == "pollen-coarse"
    assert env.pin["sha256"] == PIN_SHA
    assert env.pin["reachy_mini"] in ("1.15.1", "1.16.0")  # identical geometry, see docs/geometry_diff.md
    with pytest.raises(ValueError):
        Envelope("pollen-coarse", expect_pin={"sha256": "0" * 64})


def test_frame_constants_match_urdf():
    pytest.importorskip("placo")
    from common import frame_constants
    from reachy_mini_safeshell._core.geometry import T_BD0, T_HEAD_XL

    c = frame_constants()
    assert np.allclose(c["T_bd0"], T_BD0, atol=1e-12)
    assert np.allclose(c["T_head_xl"], T_HEAD_XL, atol=1e-12)


def test_frames_roundtrip():
    rng = np.random.default_rng(1)
    for _ in range(50):
        q = rng.uniform([-0.03, -0.03, -0.05, -0.7, -0.7, -1.4], [0.03, 0.03, 0.03, 0.7, 0.7, 1.4])
        T = pose_from_xyzrpy(*q)
        assert np.allclose(xyzrpy_from_pose(T), q, atol=1e-9)
        by = rng.uniform(-2, 2)
        assert np.allclose(body_to_world(world_to_body(T, by), by), T, atol=1e-12)
    from reachy_mini.utils import create_head_pose

    assert np.allclose(create_head_pose(0.01, -0.02, 0.005, 0.3, -0.2, 0.5, degrees=False, mm=False),
                       pose_from_xyzrpy(0.01, -0.02, 0.005, 0.3, -0.2, 0.5), atol=1e-9)


def test_against_coal_reference(env):
    """Random poses and dataset frames vs the study's reference (common.Clearance('mesh'), no broad phase)."""
    pytest.importorskip("placo")
    from common import BOUNDS, Clearance

    ref = Clearance("mesh")
    rng = np.random.default_rng(0)
    poses = [pose_from_xyzrpy(*q) for q in rng.uniform(BOUNDS[:, 0], BOUNDS[:, 1], size=(300, 6))]
    try:  # sample of library frames (needs the pinned emotions dataset in the local cache)
        from reachy_mini_safeshell._core.moves import load_dance, load_emotion

        for n in ("dying1", "fear1", "helpful1", "waiting", "dance3"):
            tr = load_emotion(n)
            poses += [world_to_body(T, b) for T, b in zip(tr.head[::15], tr.body_yaw[::15])]
        tr = load_dance("headbanger_combo")
        poses += [world_to_body(T, b) for T, b in zip(tr.head[::15], tr.body_yaw[::15])]
    except Exception:  # noqa: BLE001
        pass
    err = max(abs(env.clearance_body(T).signed_mm - ref(T) * 1e3) for T in poses)
    assert err < 1e-3, err


def test_witness_and_normal(env):
    for q in ([0, 0, -0.03, 0.5, 0, 0], [0.01, 0.0, 0.0, 0.0, 0.3, 0.2], [0, 0, 0, 0, 0, 0]):
        T = pose_from_xyzrpy(*q)
        c = env.clearance_body(T)
        assert np.isclose(np.linalg.norm(c.normal), 1.0)
        assert np.isclose(np.linalg.norm(c.witness_head - c.witness_shell) * 1e3, abs(c.signed_mm), atol=1e-3)
        T2 = T.copy()
        T2[:3, 3] += 1e-4 * c.normal  # 0.1 mm along the normal
        assert np.isclose(env.clearance_body(T2).signed_mm - c.signed_mm, 0.1, atol=0.01)


def test_body_yaw_invariance(env):
    T = pose_from_xyzrpy(0.005, -0.01, -0.01, 0.3, 0.1, 0.4)
    for by in (-1.0, 0.3, 2.0):
        assert np.isclose(env.clearance(body_to_world(T, by), by).signed_mm, env.clearance_body(T).signed_mm)


def test_sleep_pose(env):
    from reachy_mini.reachy_mini import SLEEP_HEAD_POSE

    from reachy_mini_safeshell._core._coal import BACKEND

    # coal's EPA value; the pure-NumPy EPA stops at a coarser tolerance on this deep penetration (-5.866)
    assert np.isclose(env.clearance(SLEEP_HEAD_POSE, 0.0).signed_mm, -5.847, atol=0.01 if BACKEND == "coal" else 0.03)


def test_target_body_yaw_is_first_ik_output():
    """target_head_joints[0] reproduces the logged Stewart joints better than the measured body yaw."""
    from reachy_mini_safeshell._core.kinematics import Kinematics

    k = Kinematics(automatic_body_yaw=False)
    fr = json.load(open(os.path.join(RUNS, "curious1.json")))
    e0, em = [], []
    for d in fr:
        T = pose_from_xyzrpy(*_q(d["target_head_pose"]))
        j = np.array(d["target_head_joints"])
        e0.append(np.abs(k.ik(T, target_body_yaw(d))[1:] - j[1:]).max())
        em.append(np.abs(k.ik(T, d["body_yaw"])[1:] - j[1:]).max())
    assert np.median(e0) < np.median(em)
    assert np.rad2deg(np.median(e0)) < 0.5


@pytest.mark.parametrize("name", sorted(GOLDEN))
def test_runs_worst_clearance(env, name):
    fr = json.load(open(os.path.join(RUNS, name + ".json")))
    meas = min(env.clearance(pose_from_xyzrpy(*_q(d["head_pose"])), d["body_yaw"]).signed_mm for d in fr)
    tr = load_recorded_run(name, RUNS)
    assert not tr.missing.any()
    targ = min(env.clearance(T, b).signed_mm for T, b in zip(tr.head, tr.body_yaw))
    assert meas == pytest.approx(GOLDEN[name][0], abs=0.01)
    assert targ == pytest.approx(GOLDEN[name][1], abs=0.01)
    hit = LABELS[name] != "no hit"
    if name != "waiting":  # the known false-unsafe of the coarse meshes at 5 mm
        assert (meas < 5.0) == hit


def test_rim60_profile():
    """Refined geometry of A1b: matches geometry/README.md (worst measured frame per run, rest poses)."""
    from reachy_mini_safeshell._core.geometry import geometry_dir

    if geometry_dir() is None or not os.path.isdir(os.path.join(geometry_dir(), "shell_rim_60")):
        pytest.skip("the study's reference pieces are not available (REACHY_SAFESHELL_REFERENCE_GEOMETRY)")
    from reachy_mini.reachy_mini import SLEEP_HEAD_POSE

    env = Envelope("rim60")
    assert env.pin["profile"] == "rim60" and len(env.profile.shell) == 60
    assert len(env.profile.head[0].vertices) == 2233  # exact hull of the visual head parts
    assert env.clearance(SLEEP_HEAD_POSE, 0.0).signed_mm == pytest.approx(-0.8, abs=0.05)
    readme = {"dying1": -8.4, "dance2": -4.3, "dance3": -3.9, "side_peekaboo": -2.2, "lonely1": -1.5, "fear1": 2.7,
              "curious1": 11.2, "amazed1": 13.0, "downcast1": 5.3, "welcoming2": 6.6, "relief1": 6.9, "proud3": 8.6,
              "waiting": -1.7}
    for name, v in readme.items():
        fr = json.load(open(os.path.join(RUNS, name + ".json")))
        meas = min(env.clearance(pose_from_xyzrpy(*_q(d["head_pose"])), d["body_yaw"]).signed_mm for d in fr)
        assert meas == pytest.approx(v, abs=0.06), name

"""Stewart rods (docs/stewart_rods.md): geometry from Pollen's URDF, capsule distances, optional Envelope component."""

import json
import os
import sys
from importlib.resources import files

import numpy as np
import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

from reachy_mini_safeshell._core import Envelope, pose_from_xyzrpy, world_to_body  # noqa: E402
from reachy_mini_safeshell._core.envelope import _rod_shape  # noqa: E402
from reachy_mini_safeshell._core.kinematics import Kinematics  # noqa: E402
from reachy_mini_safeshell._core.rods import HORN_LENGTH, ROD_LENGTH, StewartRods, seg_seg  # noqa: E402


@pytest.fixture(scope="module")
def rods():
    return StewartRods()


@pytest.fixture(scope="module")
def envs():
    return Envelope("rim60"), Envelope("rim60", rods=True)


def _random_reachable(n, seed=0):
    K = Kinematics(automatic_body_yaw=False)
    rng = np.random.default_rng(seed)
    out = []
    while len(out) < n:
        q = rng.uniform([-0.02, -0.02, -0.03, -0.4, -0.4, -0.8], [0.02, 0.02, 0.02, 0.4, 0.4, 0.8])
        T = pose_from_xyzrpy(*q)
        j = K.ik(T, 0.0)
        if np.all(np.isfinite(j)):
            out.append((T, j[1:]))
    return out


def test_geometry_matches_kinematics_data(rods):
    import reachy_mini

    d = json.load(open(str(files(reachy_mini).joinpath("assets/kinematics_data.json"))))
    assert d["rod_length"] == pytest.approx(ROD_LENGTH)
    assert d["motor_arm_length"] == pytest.approx(HORN_LENGTH)
    assert np.allclose(rods.head_ball_sdk, [m["branch_position"] for m in d["motors"]], atol=1e-9)


def test_rod_length_closes_with_the_daemon_ik(rods):
    for T, j in _random_reachable(30):
        assert rods.closure_error_mm(T, j) < 0.01  # every rod is 85 mm between horn ball and head ball


def test_seg_seg_against_sampling():
    rng = np.random.default_rng(3)
    u = np.linspace(0, 1, 201)
    for _ in range(40):
        p1, q1, p2, q2 = rng.normal(size=(4, 3))
        if rng.random() < 0.2:
            q2 = p2.copy()  # degenerate segment (a point)
        d, c1, c2 = seg_seg(p1, q1, p2, q2)
        A = p1 + u[:, None] * (q1 - p1)
        B = p2 + u[:, None] * (q2 - p2)
        brute = np.min(np.linalg.norm(A[:, None] - B[None], axis=2))
        assert d <= brute + 1e-9 and d == pytest.approx(brute, abs=0.02)
        assert np.linalg.norm(c1 - c2) == pytest.approx(d, abs=1e-9)


def test_rods_off_is_the_head_shell_model(envs):
    e0, e1 = envs
    for T, _ in _random_reachable(25, seed=1):
        c0 = e0.clearance_body(T)
        c1 = e1.clearance_body(T)
        assert c0.pair == "head-shell"
        assert c1.signed_mm <= c0.signed_mm + 1e-9
        if c1.pair == "head-shell":
            assert c1.signed_mm == pytest.approx(c0.signed_mm, abs=1e-9)
        assert e1.distance_mm(T) == pytest.approx(c1.signed_mm, abs=1e-9)


def test_rod_check_matches_brute_force(envs):
    """The vectorised broad phase must not skip the closest rod pair."""
    from reachy_mini_safeshell._core._coal import coal

    _, e = envs
    req, res = coal.DistanceRequest(), coal.DistanceResult()
    for T, _ in _random_reachable(8, seed=2):
        caps = e.rod_capsules(T)
        brute = np.inf
        for c in caps:
            g, tf = _rod_shape(coal, c)
            for _, gs, ts, _, _ in e._shell:
                res.clear()
                brute = min(brute, coal.distance(g, tf, gs, ts, req, res) * 1e3)
        for i, a in enumerate(caps):
            for b in caps[i + 1:]:
                if a.branch != b.branch and not (a.name.startswith("socket") and b.name.startswith("socket")):
                    brute = min(brute, (seg_seg(a.a, a.b, b.a, b.b)[0] - a.r - b.r) * 1e3)
        c = e._rod_check(T, np.inf)
        assert c.signed_mm == pytest.approx(brute, abs=1e-6)
        assert c.pair in ("rod-shell", "rod-rod")
        assert np.linalg.norm(c.normal) == pytest.approx(1.0)


def test_unreachable_pose_has_no_rod_check(envs):
    e0, e1 = envs
    T = pose_from_xyzrpy(0.0, 0.0, 0.06, 0.0, 0.0, 0.0)  # 6 cm up: out of reach
    assert e1.rod_capsules(T) is None
    assert e1.clearance_body(T).pair == "head-shell"
    assert e1.distance_mm(T) == pytest.approx(e0.distance_mm(T))


def test_world_and_body_frames_agree(envs):
    _, e = envs
    T = pose_from_xyzrpy(-0.02, 0.01, -0.005, 0.1, 0.2, 0.3)
    for by in (-0.8, 0.0, 1.1):
        Tw = world_to_body(T, -by)  # body_to_world
        assert e.clearance(Tw, by).signed_mm == pytest.approx(e.clearance_body(T).signed_mm, abs=1e-9)

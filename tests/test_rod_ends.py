"""#117: the head ends of the rods (the studs screwed to the head, and the sockets around them) must stay off the shell.

The gap is measured apart from the filter: the vertices of Pollen's meshes, placed by the head pose, against the inner wall of
the shell opening."""

import json
import os
import sys
import xml.etree.ElementTree as ET
from functools import lru_cache
from pathlib import Path

import numpy as np
import pytest

sys.path[:0] = [os.path.dirname(os.path.dirname(os.path.abspath(__file__))), os.path.dirname(os.path.abspath(__file__))]
os.environ.setdefault("HF_HUB_OFFLINE", "1")

import reachy_mini_safeshell as safeshell  # noqa: E402
from live import reported  # noqa: E402
from reachy_mini_safeshell._core._cache import reachy_mini_dir  # noqa: E402
from reachy_mini_safeshell._core._ext import native  # noqa: E402
from reachy_mini_safeshell._core.frames import pose_from_xyzrpy, world_to_body  # noqa: E402
from reachy_mini_safeshell._core.geometry import get_profile  # noqa: E402
from reachy_mini_safeshell._core.moves import Trajectory  # noqa: E402

CASE = json.loads((Path(__file__).parent / "cases" / "117-rod-ends.json").read_text())
URDF = Path(reachy_mini_dir()) / "descriptions" / "reachy_mini" / "urdf"


def pose(x):
    return pose_from_xyzrpy(*np.asarray(x[:3], float) / 1e3, *np.radians(x[3:]))


def vertices(name):
    data = (URDF / "assets" / name).read_bytes()
    n = int.from_bytes(data[80:84], "little")
    facets = np.frombuffer(data, np.dtype([("f", "<f4", 12), ("_", "<u2")]), n, 84)["f"]
    return np.unique(facets[:, 3:].reshape(-1, 3).astype(float), axis=0)


@lru_cache(maxsize=1)
def parts():
    """The two rods at the back: stud vertices and ball centre in the head frame, axis of the stud; the socket's vertices about
    its ball centre, the direction of the rod first and the axis of the disc last."""
    _, _, _, t_bd0, t_head_xl, z = native.profile_spec("pollen-fine", str(reachy_mini_dir()))
    t_bd0, t_head_xl = np.array(t_bd0), np.array(t_head_xl)
    root = ET.parse(URDF / "robot.urdf").getroot()

    def origin(e):
        o = e.find("origin")
        return pose_from_xyzrpy(*(float(v) for v in f"{o.get('xyz')} {o.get('rpy')}".split()))

    link = next(e for e in root.findall("link") if e.get("name") == "xl_330")
    studs = [t_head_xl @ origin(v) for v in link.findall("visual") if "stewart_link_ball__2.stl" in v.find(".//mesh").get("filename")]
    ball = np.array([(t_head_xl @ origin(next(j for j in root.findall("joint") if j.get("name") == f"closing_{i}_2_frame")))[:3, 3]
                     for i in (3, 4)])
    v, out = vertices("stewart_link_ball__2.stl"), []
    for c in ball:
        t = min(studs, key=lambda t: np.linalg.norm((v @ t[:3, :3].T + t[:3, 3]).mean(0) - c))
        out.append((v @ t[:3, :3].T + t[:3, 3], c, t[:3, 2]))
    rod = vertices("stewart_link_rod.stl") - [0.0425, 0, 0]  # the head-end ball centre, 85 mm from the other one
    socket = rod[rod[:, 0] > -0.0055]
    return out, socket, np.linalg.inv(t_bd0), z, np.array(native.lip_table(str(reachy_mini_dir())))


def back_gap(t_body):
    """How far [mm] the two head ends at the back are inside the opening: from their vertices to the inner wall at the same height
    and azimuth, up to 1 mm below the top of the rim. Negative: in the wall."""
    ends, socket, to_shell, z, band = parts()
    x = np.array(t_body, float)
    x[2, 3] += z
    x = to_shell @ x
    gap = np.inf
    for stud, ball, axis in ends:
        # the rod stands nearly upright at the back; its lean changes the socket's lowest points only
        n = x[:3, :3] @ axis
        d = np.array([0, 0, 1.0]) - n * n[2]
        d /= np.linalg.norm(d)
        disc = socket @ np.c_[d, np.cross(n, d), n].T + x[:3, :3] @ ball + x[:3, 3]
        for p in (stud @ x[:3, :3].T + x[:3, 3], disc):
            row = band[np.round(np.degrees(np.arctan2(p[:, 1], p[:, 0]))).astype(int) % 360]
            depth = (row[:, 1, 2] + 1e-3 - p[:, 2]) * 1e3  # below the top of the rim
            k = np.clip(np.round(depth), 1, row.shape[1] - 1).astype(int)
            wall = np.hypot(*row[np.arange(len(p)), k, :2].T)
            inside = (depth >= 1) & (depth <= row.shape[1] - 1)
            if inside.any():
                gap = min(gap, ((wall - np.hypot(*p[:, :2].T))[inside] * 1e3).min())
    return gap


def test_the_measure_sees_the_recorded_contact():
    assert back_gap(pose(CASE["asked"])) < -1.0  # the pose that 0.1.0a6 sent
    assert -1.5 < back_gap(pose(CASE["measured"])) < 0.0  # the robot at rest there: the studs touch the rim
    assert back_gap(np.eye(4)) == np.inf


def down(z0, speed, x=None):
    """Height goes down from z0 to -45 mm at ``speed`` [mm/s], the rest as in the recorded posture."""
    x = np.array(CASE["asked"] if x is None else x)
    for z in np.arange(z0, -45.0, -speed / 50):
        yield pose(np.r_[x[:2], z, x[3:]])


@pytest.mark.parametrize("speed", [150, 40, 10])
@pytest.mark.parametrize("z0", [5.0, CASE["asked"][2]])
def test_height_goes_down_live(z0, speed):
    """From above, and from the recorded posture, fast and slowly (10 mm/s: the head may rest on the shell, a rod's end may not)."""
    f, x = safeshell.SafePoseFilter(), np.array(CASE["asked"])
    f.reset(np.eye(4), 0.0)
    x[2] = z0
    way = [pose(x * min(1.0, k / 100)) for k in range(1, 121)] + list(down(z0, speed))
    sent = []
    for t in way + way[-1:] * 50:
        f.step(t, 0.0)
        sent.append(reported(f.last)["body_pose"])
    assert min(map(back_gap, sent)) > 1.0
    predicted = [t for t in f._f.predict_move(np.asarray(sent, float))["rod_poses"] if t is not None]
    assert len(predicted) == len(sent) and min(map(back_gap, predicted)) > 1.0
    assert f.last["body_pose"][2][3] < -0.030  # the head still goes down


def test_from_the_measured_pose():
    """SafeShell starts while the ends touch the rim: they come off it, and do not go deeper."""
    f, start = safeshell.SafePoseFilter(), pose(CASE["measured"])
    f.reset(start, 0.0)
    gaps, before = [back_gap(start)], start
    for t in [pose(CASE["asked"])] * 100 + list(down(CASE["asked"][2], 150)):
        p, _ = f.step(t, 0.0)
        assert np.linalg.norm(p[:3, 3] - before[:3, 3]) < 0.005
        gaps.append(back_gap(p))
        before = p
    assert min(gaps) > gaps[0] - 0.1 and min(gaps[100:]) > 1.0


def test_adjust_keeps_them_off_too():
    way = [np.eye(4)] * 5 + [pose(np.array(CASE["asked"]) * [1, 1, 0, 1, 1, 1] * k / 50) for k in range(51)] + list(down(0.0, 150))
    way += way[-1:] * 25
    move = Trajectory("height-down", "test", np.arange(len(way)) / 50, np.array(way), np.zeros(len(way)))
    out = safeshell.adjust(move, cache=False)
    assert min(map(back_gap, move.head)) < -1.0
    assert min(map(back_gap, out.head)) > 1.0


def test_a_library_move():
    """``exhausted1`` leans on the back rim: 0.1.0a6 let the studs 1.8 mm into it, live and with ``adjust``."""
    try:
        move = safeshell.load("exhausted1")
    except Exception:  # noqa: BLE001
        pytest.skip("emotions dataset not available")
    out = safeshell.adjust(move, cache=False)
    assert min(back_gap(world_to_body(t, y)) for t, y in zip(move.head, move.body_yaw)) < -1.0
    assert min(back_gap(world_to_body(t, y)) for t, y in zip(out.head, out.body_yaw)) > 1.0


def test_a_fast_move_passes_the_rim_farther_away():
    """In ``headbanger_combo`` the ends pass the back rim at 200 mm/s, 3 mm from it: too close for that speed. The result is not
    compared with a stored copy, as it is at the margins on many frames, where the last digit of a platform changes a step."""
    try:
        move = safeshell.load("headbanger_combo")
    except Exception:  # noqa: BLE001
        pytest.skip("dances library not available")
    f = native.PredictiveFilter(get_profile("pollen-fine").native(), str(reachy_mini_dir()))
    out = safeshell.adjust(move, cache=False)
    for tr, low in ((move, 3.0), (out, 4.5)):
        predicted = f.predict_move(np.array([world_to_body(t, y) for t, y in zip(tr.head, tr.body_yaw)]))["rod_poses"]
        gap = min(min(f.rod_ends(np.ascontiguousarray(t))) for t in predicted)
        assert (gap < low) == (tr is move), gap
    assert np.linalg.norm(out.head[:, :3, 3] - move.head[:, :3, 3], axis=1).mean() < 0.0065  # 5.5 mm before


def test_a_pose_that_the_rule_accepts_is_clear_on_the_meshes():
    """At rest, the centre lines and the surface of the ends need 2.3 mm. The filter takes simple shapes and the inner side of the
    rim only: on the meshes of the studs at the back, 1 mm or more is left (1.15 mm at least in a search of 88,286 poses)."""
    f = native.PredictiveFilter(get_profile("pollen-fine").native(), str(reachy_mini_dir()))
    ends, _, to_shell, z, band = parts()
    back = band[230:311].reshape(-1, 3)  # 40 degrees on each side of the back, in the frame of the shell
    back, gaps = back[np.isfinite(back).all(1)], []
    for x in np.random.default_rng(117).uniform([-26, -6, -34, -4, -20, -4], [-10, 6, 5, 4, 30, 4], (300, 6)):
        t, ends_mm = np.array(pose(x)), f.rod_ends(pose(x))
        if ends_mm is None or not 2.3 <= min(ends_mm[2:4]) < 5 or min(f.rod_centres(pose(x), None)) < 2.3:
            continue
        t[2, 3] += z
        t = to_shell @ t
        for stud, _, _ in ends:
            v = stud @ t[:3, :3].T + t[:3, 3]
            v = v[np.argsort(((v - back.mean(0)) ** 2).sum(1))[:600]]  # the side of the wall
            gaps.append(np.sqrt(((v[:, None] - back[None]) ** 2).sum(2).min()) * 1e3)
    assert len(gaps) > 40 and 1.0 < min(gaps) < 3.0, (len(gaps), min(gaps))

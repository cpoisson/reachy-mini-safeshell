"""#49: live, the head could stay held for good, near the rods or inside the shell, although the target was clear."""

import json
import os
import sys

import numpy as np
import pytest

sys.path[:0] = [os.path.dirname(os.path.dirname(os.path.abspath(__file__))), os.path.dirname(os.path.abspath(__file__))]
os.environ.setdefault("HF_HUB_OFFLINE", "1")

import reachy_mini_safeshell as safeshell  # noqa: E402
from live import reported  # noqa: E402
from reachy_mini_safeshell._core.frames import pose_from_xyzrpy  # noqa: E402

STEP = np.array([4.0] * 3 + [6.0] * 3)  # mm and degrees per tick at most


def pose(x):
    return pose_from_xyzrpy(*np.asarray(x[:3]) / 1e3, *np.radians(x[3:]))


def go(f, x, goal, seconds):
    """Move the request from x to goal; the poses sent, their classes and the last request."""
    sent, classes = [], []
    for _ in range(int(seconds * 50)):
        x = x + np.clip((np.asarray(goal, float) - x) * 0.35, -STEP, STEP)
        sent.append(f.step(pose(x), 0.0)[0])
        classes.append(reported(f.last)["cls"])
    return np.array(sent), classes, x


def thin_rod_margins(path, monkeypatch):
    """Without the rods' static margin (#98), the head stops nearer the rim, where only the way out frees it."""
    from reachy_mini_safeshell._core._ext import native

    cfg = json.loads(native.shipped_config())
    cfg["rod_static_mm"] = [0.0] * 6
    path.write_text(json.dumps(cfg))
    monkeypatch.setenv("SAFESHELL_PREDICTIVE_CONFIG", str(path))


def started():
    f = safeshell.SafePoseFilter()
    f.reset(np.eye(4), 0.0)
    return f


@pytest.mark.parametrize("thin", [False, True])
@pytest.mark.parametrize("goal, seconds", [
    ((39.7, 25.9, 0.0, 0.0, -30.2, 2.0), 1.71), ((-39.8, 0.0, 0.0, 0.0, 0.0, -30.3), 2.01),
    ((-28.2, -32.4, 0.0, 0.0, 0.0, 0.0), 1.92), ((-25.4, 0.0, 0.0, 0.0, 0.0, 0.0), 1.36),
])
def test_the_head_comes_back_from_the_rods(tmp_path, monkeypatch, goal, seconds, thin):
    if thin:
        thin_rod_margins(tmp_path / "thin.json", monkeypatch)
    f = started()
    _, _, x = go(f, np.zeros(6), goal, seconds)
    sent, classes, _ = go(f, x, np.zeros(6), 6.0)
    assert np.allclose(sent[-1], np.eye(4), atol=1e-3)
    assert "leaving" in classes or not thin
    # no jump: at most 1.2 times the speed of the request, 4 mm a tick on each axis
    assert np.linalg.norm(np.diff(sent[:, :3, 3], axis=0), axis=1).max() < 1.2 * 4e-3 * np.sqrt(3) + 1e-6


@pytest.mark.parametrize("goal", [(-45.0, 0, 0, 0, 0, 0), (-25.0, 0, 0, 0, 0, 0), (-45.0, -40.0, 0, 0, 0, 0)])
def test_a_request_past_the_rim_is_still_held(goal):
    """The way out is for a clear request: it must not help the head through the rim, nor shake it there."""
    f = started()
    sent, classes, _ = go(f, np.zeros(6), goal, 8.0)
    assert "leaving" not in classes
    assert np.linalg.norm(sent[-1][:3, 3] - pose(goal)[:3, 3]) > 1.5e-3
    assert np.ptp(sent[-100:, :3, 3], axis=0).max() < 2e-3


@pytest.mark.parametrize("start, target, there", [
    # near the start of 99-rods.json, from which 3 % of the ways stay held, before and after #117: a last digit decides
    ((-28, -32.5, 5, 9, 16, -19), (-16.7, 0, 10, -2.5, 0, 0), True),
    ((-4.36, -15.87, -0.78, 36.35, 17.19, -22.64), (5, 0, 5, 0, 0, 10), True),
    ((-28.36, -32.42, 5.04, 9.2, 16.32, -19.78), (-45, 0, 0, 0, 0, 0), False),  # clear, but behind the rim, for the rods
])
def test_the_way_out_does_not_come_and_go(start, target, there):
    """#99: from a hold, the head goes toward neutral, then to the target if it can. It never starts again."""
    f = safeshell.SafePoseFilter()
    f.reset(pose(start), 0.0)
    sent, classes = [], []
    for _ in range(1000):
        sent.append(f.step(pose(target), 0.0)[0])
        classes.append(reported(f.last)["cls"])
    assert ("leaving" in classes) == there
    assert "leaving" not in classes[500:] and np.ptp(np.array(sent)[500:, :3, 3], axis=0).max() < 1e-6
    assert (np.linalg.norm(sent[-1][:3, 3] - pose(target)[:3, 3]) < 1e-6) == there


@pytest.mark.parametrize("name, cut", [("irritated2", 1.0), ("write-tag", 0.75), ("reprimand2", 0.75)])
def test_the_head_comes_back_from_inside_a_margin(name, cut):
    try:
        tr = safeshell.load(name)
    except Exception:  # noqa: BLE001
        pytest.skip("emotions dataset not available")
    end = int(len(tr) * cut)
    start = max(0, end - 150)
    f = safeshell.SafePoseFilter()
    f.reset(tr.head[start], float(tr.body_yaw[start]))
    for k in range(start, end):
        f.step(tr.head[k], float(tr.body_yaw[k]))
    for _ in range(200):
        sent, _ = f.step(np.eye(4), 0.0)
        reported(f.last)
    assert np.allclose(sent, np.eye(4), atol=1e-3)

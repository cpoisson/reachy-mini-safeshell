"""#105: the pose sent could jump by up to 19 mm in one tick, from one side of a still target to the other."""

import json
import os
import sys

import numpy as np
import pytest

sys.path[:0] = [os.path.dirname(os.path.dirname(os.path.abspath(__file__))), os.path.dirname(os.path.abspath(__file__))]

import reachy_mini_safeshell as safeshell  # noqa: E402
from live import reported  # noqa: E402
from reachy_mini_safeshell._core.frames import body_to_world, pose_delta, pose_from_xyzrpy  # noqa: E402

with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "data", "target_jump.json")) as fh:
    RECORDED = json.load(fh)["targets"]
RELEASE = 0.5, 0.6  # mm and degrees per tick: 25 mm/s and 30 deg/s


def pose(x):
    return pose_from_xyzrpy(*np.asarray(x[:3], float) / 1e3, *np.radians(x[3:]))


def delta(a, b):
    mm, rad = pose_delta(a, b)
    return np.array([mm * 1e3, np.degrees(rad)])


def jump(a, b, ramp=40, wait=10):
    """The target goes slowly to a, stops, then jumps to b and stays there."""
    a = np.asarray(a, float)
    return [a * min(1.0, (k + 1) / ramp) for k in range(ramp + wait)] + [np.asarray(b, float)] * 40


@pytest.mark.parametrize("yaw", [0.0, -0.87])
@pytest.mark.parametrize("targets, still", [
    (RECORDED, 103),
    (jump((0, 0, 0, 10, -19, 0), (-5.3, 6.3, 13.9, 4.9, -10.4, 8.8)), 52),
    (jump((0, 0, 0, 13, -6, 0), (-5.4, 6.0, 12.5, 5.9, -7.8, 2.7)), 52),
], ids=["recorded", "a", "b"])
def test_no_detour_around_a_still_target(targets, still, yaw):
    """From tick ``still`` on, the head goes toward the target; a step away from it, or to its side, is slow."""
    f = safeshell.SafePoseFilter()
    f.reset(body_to_world(np.eye(4), yaw), yaw)
    before = body_to_world(np.eye(4), yaw)
    last = [pose(targets[0])] * 3
    for k, x in enumerate(targets):
        t = body_to_world(pose(x), yaw)
        sent, _ = f.step(t, yaw)
        reported(f.last)
        last = last[1:] + [t]
        if k >= still:
            speed = [delta(a, b) for a, b in zip(last, last[1:])]
            assert np.max(speed, axis=0).max() < 1  # the target is nearly still
            detour = delta(before, sent) + delta(sent, t) - delta(before, t)
            assert (detour <= 2 * 1.3 * np.array(RELEASE)).all(), (k, detour, delta(before, sent))
        before = sent


@pytest.mark.parametrize("inside", [(-22, 2, -45, 1, 30, 0), (0, 0, -25, 30, 22.5, 0), (0, 0, -30, 25, 0, 0), (0, 0, -15, 0, -40, 0)])
@pytest.mark.parametrize("wait", [30, 300])
def test_the_head_stays_when_the_target_becomes_the_pose_held(inside, wait):
    """The target is in the shell, then the app asks for the pose sent: the old correction moved the head by 11 to 13 mm."""
    f = safeshell.SafePoseFilter()
    f.reset(np.eye(4))
    for x in jump(inside, inside, 30, wait):
        held, _ = f.step(pose(x))
    before = held = held.copy()
    for _ in range(50):
        sent, _ = f.step(held)
        assert (delta(before, sent) < 2.0).all() and delta(held, sent)[0] < 5.0
        before = sent
    assert np.allclose(sent, held, atol=1e-4)

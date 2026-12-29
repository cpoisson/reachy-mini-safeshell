"""#41: the daemon keeps the body within 160 degrees and within 65 degrees of the head. SafeShell checks, and returns, the body
yaw that the robot takes, with automatic body yaw on or off."""

import os
import sys

import numpy as np
import pytest

sys.path[:0] = [os.path.dirname(os.path.dirname(os.path.abspath(__file__))), os.path.dirname(os.path.abspath(__file__))]

from reachy_mini.kinematics.analytical_kinematics import AnalyticalKinematics  # noqa: E402

import reachy_mini_safeshell as safeshell  # noqa: E402
from live import reported  # noqa: E402
from reachy_mini_safeshell._core.frames import pose_delta, pose_from_xyzrpy, world_to_body  # noqa: E402

DAEMON = [AnalyticalKinematics(automatic_body_yaw=on) for on in (True, False)]


def pose(x):
    return pose_from_xyzrpy(*np.asarray(x[:3], float) / 1e3, *np.radians(x[3:6]))


def run(targets):
    """Send the targets (head [mm, degrees], body yaw [degrees], in the world) and compare each pose checked with the one that the
    daemon makes of what is sent. The largest differences [degrees], the largest steps of the body and the head, the last yaws."""
    f = safeshell.SafePoseFilter()
    f.reset(np.eye(4), 0.0)
    off, steps, before = [], [], (np.eye(4), 0.0)
    for x in targets:
        sent, yaw = f.step(pose(x), np.radians(x[6]))
        checked = reported(f.last)["body_pose"]
        for k in DAEMON:
            taken = k.ik(np.asarray(sent), yaw)[0]
            off.append(np.degrees(pose_delta(world_to_body(sent, taken), checked)[1]))
        steps.append((abs(np.degrees(yaw - before[1])), np.degrees(pose_delta(before[0], sent)[1])))
        before = np.array(sent), yaw
    head = np.degrees(np.arctan2(before[0][1, 0], before[0][0, 0]))
    return max(off), np.max(steps, axis=0), (head, np.degrees(before[1]))


def ramp(goal, n):
    return [np.asarray(goal, float) * min(1.0, (k + 1) / n) for k in range(n + 50)]


@pytest.mark.parametrize("goal, body", [
    ((0, 0, 0, 0, 0, 100, 0), 35),  # 65 degrees from the head
    ((0, 0, 0, 0, 0, 150, 175), 160),
    ((0, 0, 0, 0, 0, -150, -175), -160),
    ((0, 0, 0, 0, 25, 80, 0), None),  # the correction of the head changes the yaw that the daemon reads
    ((0, 0, 0, 25, 25, -65, 0), None),
    ((0, 0, 0, 0, 0, 200, 175), 160),  # past 180 degrees, the daemon would turn the body by 250 degrees the other way
    ((0, 0, 0, 0, 0, 185, 134), 134),
    ((0, 0, 0, 0, 10, -230, -160), -160),
])
def test_the_pose_checked_is_the_one_the_robot_takes(goal, body):
    off, steps, (_, yaw) = run(ramp(goal, 250))
    assert off < 0.01
    assert (steps < 3).all(), steps
    assert body is None or yaw == pytest.approx(body, abs=0.1)


def test_a_head_behind_the_robot_stops_at_180_degrees_and_comes_back():
    goal = np.array([0, 0, 0, 0, 0, 200, 150.0])
    path = ramp(goal, 250)
    _, _, (head, body) = run(path)
    assert head == pytest.approx(179.5, abs=0.1) and body == pytest.approx(150)
    off, steps, (head, body) = run(path + [goal * (1 - k / 250) for k in range(251)])
    assert off < 0.01 and (steps < 3).all() and abs(head) < 0.1 and abs(body) < 0.1


@pytest.mark.parametrize("head, body", [(76, 0), (-76, 0), (200, 143), (10, -60), (-160, 150)])
def test_a_start_past_the_limits(head, body):
    """A head measured too far from the body, or behind: the body comes within the limits, and nothing turns the long way round."""
    f = safeshell.SafePoseFilter()
    at = pose([0, 0, -5, 0, 0, head])
    f.reset(at, np.radians(body))
    before, yaws = at, [np.radians(body)]
    for _ in range(100):
        sent, yaw = f.step(at, np.radians(body))
        yaws.append(DAEMON[0].ik(np.asarray(sent), yaw)[0])
        assert np.degrees(pose_delta(before, sent)[1]) < 21
        before = np.array(sent)
    assert np.degrees(np.abs(np.diff(yaws))).max() < 21


def test_targets_that_jump():
    r, worst = np.random.default_rng(41), []
    for _ in range(12):
        a = r.uniform([0] * 7, [8, 8, 15, 25, 30, 170, 150])
        x = a * np.sin(r.uniform(0.2, 3, 7) * np.arange(250)[:, None] / 50) * np.minimum(1, np.arange(250) / 100)[:, None]
        x[150:] += r.uniform(-1, 1, 7) * [5, 5, 8, 15, 15, 60, 60]
        worst.append(run(x)[0])
    assert max(worst) < 3  # for a tick after a jump; up to 132 degrees before


def test_a_target_out_of_reach_does_not_turn_the_body():
    """The reach limit gives a target tilted by 121 degrees for one tick: the body turned by 32 degrees, and the head with it."""
    goal = (-44.7352, 40.6409, -15.4718, 3.8589, 36.229, -37.6992, 0)
    _, steps, (_, yaw) = run(ramp(goal, 200))
    assert steps[0] < 0.01 and steps[1] < 1 and yaw == pytest.approx(0, abs=0.01)


def test_no_body_yaw_keeps_the_yaw_asked():
    """As with the SDK: the body turns with a head that looks far to the side, and comes back with it."""

    class Robot:
        def get_current_head_pose(self):
            return np.eye(4)

        def get_current_joint_positions(self):
            return [0.0], [0.0, 0.0]

        def set_target(self, **_):
            pass

    g = safeshell.SafeShell(Robot())
    for yaw, body in ((100, 35), (0, 0)):
        for k in range(150):
            sent = g.set_target(pose([0, 0, 0, 0, 0, (k + 1) / 1.5 if yaw else 100 - (k + 1) / 1.5]))
        assert np.degrees(sent[1]) == pytest.approx(body, abs=0.1)

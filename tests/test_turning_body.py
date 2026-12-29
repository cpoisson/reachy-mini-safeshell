"""#88: with the body turned, the joint-limit clamp could end on another assembly of the platform, and the head jumped."""

import os
import sys

import numpy as np

sys.path[:0] = [os.path.dirname(os.path.dirname(os.path.abspath(__file__))), os.path.dirname(os.path.abspath(__file__))]

import reachy_mini_safeshell as safeshell  # noqa: E402
from live import reported  # noqa: E402
from reachy_mini_safeshell._core.frames import body_to_world, pose_delta, pose_from_xyzrpy, world_to_body  # noqa: E402


def test_the_head_does_not_jump_while_the_body_turns():
    for goal in ((0.0, 39.1, 0.0, 32.7, 0.0, 48.1), (-44.1, -8.8, 0.0, -19.7, 0.0, 0.0),
                 (26.0, 15.5, 0.0, -25.2, -27.7, -53.0)):  # mm and degrees from the body, beyond the joint limits
        for speed in (45.0, -45.0):
            f = safeshell.SafePoseFilter()
            f.reset(np.eye(4), 0.0)
            before, clamped = np.eye(4), 0
            for k in range(1, 151):
                x = np.asarray(goal) * min(1.0, k / 40)
                yaw = np.radians(np.clip(speed * k / 50, -100, 100))
                sent, sent_yaw = f.step(body_to_world(pose_from_xyzrpy(*x[:3] / 1e3, *np.radians(x[3:])), yaw), yaw)
                clamped += "limit_clamped" in reported(f.last)["flags"]
                mm, rad = pose_delta(before, sent)[0] * 1e3, pose_delta(before, sent)[1]
                assert mm < 12 and np.degrees(rad) < 15, (goal, speed, k, mm, np.degrees(rad))
                # what was checked is what was sent, but for the body yaw that the IK resolves (#41): 1.1 deg here
                off = pose_delta(world_to_body(sent, sent_yaw), f.last["body_pose"])[1]
                assert np.degrees(off) < 1.5, (goal, speed, k, np.degrees(off))
                before = sent
            assert clamped > 20, (goal, speed)  # the case under test

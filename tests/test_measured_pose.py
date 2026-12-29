"""#101: the robot can report a head pose that is another assembly of the platform than the real one, with the same motor
angles. SafeShell does not start from it."""

import logging
import os
import sys
from types import SimpleNamespace

import numpy as np
import pytest

sys.path[:0] = [os.path.dirname(os.path.dirname(os.path.abspath(__file__))), os.path.dirname(os.path.abspath(__file__))]

from reachy_mini.kinematics.analytical_kinematics import AnalyticalKinematics  # noqa: E402

import reachy_mini_safeshell as safeshell  # noqa: E402
from reachy_mini_safeshell._core import api  # noqa: E402
from reachy_mini_safeshell._core.frames import body_to_world, pose_delta, pose_from_xyzrpy  # noqa: E402

ANT = [0.1, -0.2]
# seen on the robot: the pose reported, and the motors
REPORTED = pose_from_xyzrpy(0.0, 0.0, -0.0581, 0.003, 0.031, -3.124)
MOTORS = np.radians([33.9, -34.8, 34.0, -34.9, 33.4, -34.8])


def mm_deg(x, y, z, roll, pitch, yaw):
    return pose_from_xyzrpy(x * 1e-3, y * 1e-3, z * 1e-3, *np.radians([roll, pitch, yaw]))


def motors(pose, body_yaw=0.0):
    return AnalyticalKinematics(automatic_body_yaw=False).ik(pose, body_yaw)[1:]


def near(a, b, mm=3.0, deg=3.0):
    d = pose_delta(a, b)
    return d[0] * 1e3 < mm and np.degrees(d[1]) < deg


class Robot:
    """``joints``: what get_current_joint_positions gives for the head; None: it raises."""

    def __init__(self, pose, joints):
        self.pose, self.joints, self.sent, self.reads = pose, joints, [], 0

    def get_current_head_pose(self):
        self.reads += 1
        return self.pose

    def get_current_joint_positions(self):
        if self.joints is None:
            raise AttributeError("no joints")
        return list(self.joints), [0.0, 0.0]

    def set_target(self, head=None, antennas=None, body_yaw=None):
        self.sent.append((head, antennas, body_yaw))


@pytest.fixture
def clock(monkeypatch):
    now = [100.0]
    monkeypatch.setattr(api, "time", SimpleNamespace(monotonic=lambda: now[0]))
    return now


def run(g, clock, target, n=1, body_yaw=None):
    for _ in range(n):
        clock[0] += 0.02
        out = g.set_target(target, ANT, body_yaw)
    return out


def test_the_wrong_pose_seen_on_the_robot(clock, caplog):
    g = safeshell.SafeShell(r := Robot(REPORTED, [0.0, *MOTORS]))
    with caplog.at_level(logging.WARNING, logger="reachy_mini_safeshell"):
        run(g, clock, np.eye(4), 60)
        clock[0] += 1.0  # a restart: the robot still reports it
        run(g, clock, np.eye(4), 60)
    assert len(r.sent) == 120 and g.status == "ok"
    assert all(near(head, np.eye(4)) for head, _, _ in r.sent)  # z -53 mm, yaw -64 deg before
    assert len(caplog.records) == 1 and "yaw -179 deg" in caplog.text


def test_the_wrong_pose_after_a_latch(clock):
    g = safeshell.SafeShell(r := Robot(np.eye(4), [0.0, *MOTORS]))
    run(g, clock, np.eye(4))
    run(g, clock, np.full((4, 4), np.nan), 3)
    assert g._f.latched
    r.pose = REPORTED
    clock[0] += 0.6
    assert near(run(g, clock, np.eye(4))[0], np.eye(4)) and not g._f.latched


def test_a_wrong_assembly_with_a_smaller_yaw(clock):
    real = mm_deg(-3, -18, -14, -3, 24, 51)
    q = motors(real)
    k = AnalyticalKinematics(automatic_body_yaw=False)
    k.kin.reset_forward_kinematics(mm_deg(0, 0, 1e3 * k.head_z_offset, 0, 0, 0).tolist())
    wrong = k.fk(np.r_[0.0, q], no_iterations=30)
    assert np.allclose(motors(wrong), q, atol=1e-3) and not near(wrong, real, 10, 30)
    assert abs(np.degrees(np.arctan2(wrong[1, 0], wrong[0, 0]))) < 60  # a yaw the head can have
    assert near(run(safeshell.SafeShell(Robot(wrong, [0.0, *q])), clock, real)[0], real)
    assert run(safeshell.SafeShell(Robot(wrong, [0.0])), clock, real) is None  # seen without the motors too


@pytest.mark.parametrize("body_yaw", [0.0, 2.5, -2.5])
@pytest.mark.parametrize("z", [-20, 0])
@pytest.mark.parametrize("yaw", [65, -65])
def test_the_motors_give_a_large_turn_from_a_cold_start(yaw, z, body_yaw, clock):
    """One solve from neutral takes a wrong assembly here."""
    real = body_to_world(mm_deg(0, 0, z, 0, 0, yaw), body_yaw)
    g = safeshell.SafeShell(Robot(body_to_world(REPORTED, body_yaw), [body_yaw, *motors(real, body_yaw)]))
    assert near(run(g, clock, real)[0], real) and g.status == "ok"


def test_the_low_assembly_with_a_normal_yaw(clock):
    """The rods fit the motors here too, 154 mm down, upright, at yaw +1 deg."""
    k = AnalyticalKinematics(automatic_body_yaw=False)
    k.kin.reset_forward_kinematics(mm_deg(0, 0, 1e3 * k.head_z_offset - 154, 0, 0, 1).tolist())
    low = k.fk(np.r_[0.0, MOTORS], no_iterations=30)
    assert low[2, 3] < -0.15 and low[2, 2] > 0.99 and abs(low[1, 0]) < 0.05
    assert near(run(safeshell.SafeShell(Robot(low, [0.0, *MOTORS])), clock, np.eye(4))[0], np.eye(4))
    g = safeshell.SafeShell(Robot(low, [0.0]))
    assert run(g, clock, np.eye(4)) is None and g.status == "unknown_pose"


def test_a_reported_pose_that_does_not_match_the_motors(clock):
    """The daemon's solver can also stop between two solutions."""
    wrong = mm_deg(0, 0, -20, 0, 0, 40)
    assert near(run(safeshell.SafeShell(Robot(wrong, [0.0, *MOTORS])), clock, np.eye(4))[0], np.eye(4))
    assert near(run(safeshell.SafeShell(Robot(wrong, [0.0])), clock, np.eye(4))[0], wrong, 6, 8)


@pytest.mark.parametrize("joints", [None, [], [0.0], [0.0] * 7, [0.0] + [np.nan] * 6])
def test_a_wrong_pose_without_motors_sends_no_head(joints, clock, caplog):
    g = safeshell.SafeShell(r := Robot(REPORTED, joints))
    with caplog.at_level(logging.WARNING, logger="reachy_mini_safeshell"):
        for _ in range(100):
            assert run(g, clock, np.eye(4)) is None and g.status == "unknown_pose"
    assert r.sent == [(None, ANT, None)] * 100 and len(caplog.records) == 1
    assert r.reads <= 5  # every 0.5 s
    r.pose = np.eye(4)  # right again
    run(g, clock, np.eye(4), 30)
    assert g.status == "ok" and np.allclose(r.sent[-1][0], np.eye(4))


@pytest.mark.parametrize("joints", [None, [0.0], [0.0] * 7, [0.0, *MOTORS]])
def test_a_normal_pose_is_used_with_or_without_motors(joints, clock, caplog):
    g = safeshell.SafeShell(Robot(np.eye(4), joints))
    with caplog.at_level(logging.WARNING, logger="reachy_mini_safeshell"):
        assert np.allclose(run(g, clock, np.eye(4))[0], np.eye(4), atol=1e-6) and g.status == "ok"
    assert all("wrong head pose" not in x.getMessage() for x in caplog.records)


@pytest.mark.parametrize("body_yaw", [0.0, 1.5, -2.0])
@pytest.mark.parametrize("yaw", [65, -65, 75, -75])
@pytest.mark.parametrize("with_motors", [True, False])
def test_a_real_head_at_a_large_turn_is_accepted(yaw, body_yaw, with_motors, clock, caplog):
    """65 degrees from the body at most when sent, up to 11 more when measured."""
    real = body_to_world(mm_deg(0, 0, -10, 0, 0, yaw), body_yaw)
    f = safeshell.SafePoseFilter()
    q = motors(real, body_yaw)
    assert np.array_equal(f._f.measured_pose(real, body_yaw, q if with_motors else None), real)
    f.reset(real, body_yaw)
    if abs(yaw) == 65:
        g = safeshell.SafeShell(Robot(real, [body_yaw, *(q if with_motors else [])]))
        with caplog.at_level(logging.WARNING, logger="reachy_mini_safeshell"):
            assert near(run(g, clock, real)[0], real) and g._yaw == pytest.approx(body_yaw)
        assert not caplog.records


@pytest.mark.parametrize("kind", ["predictive", "target"])
def test_reset_and_unlatch_refuse_a_pose_the_head_cannot_have(kind):
    f = safeshell.SafePoseFilter(filter=kind)
    f.reset(np.eye(4))
    for call in (f.reset, f.unlatch):
        with pytest.raises(ValueError, match="cannot have"):
            call(REPORTED, 0.0)
    assert f._f.has_output


TWO = [(38.49, 1.42, -10.41, -24.38, -40.38, 35.14), (-43.84, 39.06, -18.69, 32.21, 38.21, 16.33),
       (-36.97, -44.22, -23.07, -28.35, 36.36, 1.79)]  # slow requests past the point where two assemblies meet (#104)


@pytest.mark.parametrize("goal", TWO)
def test_a_start_from_the_motors_takes_the_pose_sent(goal, clock):
    """Two poses fit the same motors near that point: 3 to 8 mm and 7 to 17 degrees apart on the poses sent before."""
    f = safeshell.SafePoseFilter()
    f.reset(np.eye(4))
    for k in range(250):
        p, _ = f.step(mm_deg(*np.asarray(goal) * min(1.0, (k + 1) / 200)))
        if k % 10 == 9:
            start = f._f.measured_pose(np.ascontiguousarray(p), 0.0, motors(p))
            assert start is not None and near(start, p, 0.1, 0.1), k
    g = safeshell.SafeShell(Robot(p, [0.0, *motors(p)]))
    assert near(run(g, clock, p)[0], p, 1.0, 1.0)


def test_the_head_comes_back_from_past_the_point_where_two_assemblies_meet():
    """Only an adjusted copy, sent without a check, can bring the head there."""
    f = safeshell.SafePoseFilter()
    past = mm_deg(-23.68, -30.35, -10.62, -33.2, 35.6, -2.64)
    assert f._f.measured_pose(past, 0.0) is None
    f.step(past, adjusted=True)
    back = False
    for _ in range(150):
        p, _ = f.step(np.eye(4))
        ok = f._f.measured_pose(np.ascontiguousarray(p), 0.0) is not None
        assert ok or not back
        back = ok
    assert back and np.allclose(p, np.eye(4), atol=1e-3)

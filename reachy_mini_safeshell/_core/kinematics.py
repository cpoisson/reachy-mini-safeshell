"""Inverse/forward kinematics as the daemon runs them, used to resolve the body yaw and check joints.

The daemon (reachy_mini 1.15.1 and 1.16.0) calls ``AnalyticalKinematics(automatic_body_yaw=True).ik``,
which wraps the Rust ``inverse_kinematics_safe``: it may change the body yaw to keep the relative
head/body yaw within 65 degrees and the body yaw within 160 degrees. Its output is
``[body_yaw, stewart_1..6]``. We call the same function so the filter sees the body yaw the robot will
use. If ``reachy_mini`` is not importable, the Rust kinematics are used directly with the same limits;
if neither is available, ``Kinematics`` raises (there is no silent approximation).
"""

from __future__ import annotations

import json
import math

import numpy as np

# URDF joint limits: yaw_body, then stewart_1..6 (rad); identical in 1.15.1 and 1.16.0.
JOINT_LIMITS = np.array([
    [-2.79253, 2.79253],
    [-0.837758, 1.39626],
    [-1.39626, 1.22173],
    [-0.837758, 1.39626],
    [-1.39626, 0.837758],
    [-1.22173, 1.39626],
    [-1.39626, 0.837758],
])
MAX_RELATIVE_YAW = math.radians(65)
MAX_BODY_YAW = math.radians(160)


class Kinematics:
    def __init__(self, automatic_body_yaw: bool = True):
        self.automatic_body_yaw = automatic_body_yaw
        try:
            from reachy_mini.kinematics import AnalyticalKinematics

            self._ak = AnalyticalKinematics(automatic_body_yaw=automatic_body_yaw)
            self.kin = self._ak.kin
            self.head_z_offset = self._ak.head_z_offset
            self.source = "reachy_mini.kinematics.AnalyticalKinematics"
        except ImportError:  # pragma: no cover - exercised only without reachy_mini
            from importlib.resources import files

            from reachy_mini_rust_kinematics import ReachyMiniRustKinematics

            import reachy_mini

            data = json.load(open(str(files(reachy_mini).joinpath("assets/kinematics_data.json"))))
            self._ak = None
            self.kin = ReachyMiniRustKinematics(data["motor_arm_length"], data["rod_length"])
            for m in data["motors"]:
                self.kin.add_branch(m["branch_position"], np.linalg.inv(m["T_motor_world"]), 1 if m["solution"] else -1)
            self.head_z_offset = data["head_z_offset"]
            self.source = "reachy_mini_rust_kinematics (same calls as AnalyticalKinematics)"

    def ik(self, pose: np.ndarray, body_yaw: float) -> np.ndarray:
        """7 joints [body_yaw, stewart_1..6], NaN when unreachable. Same call as the daemon."""
        P = np.array(pose, dtype=float, copy=True)
        P[2, 3] += self.head_z_offset
        try:
            if self.automatic_body_yaw:
                j = self.kin.inverse_kinematics_safe(P.tolist(), body_yaw=float(body_yaw),
                                                     max_relative_yaw=MAX_RELATIVE_YAW, max_body_yaw=MAX_BODY_YAW)
            else:
                j = [float(body_yaw)] + list(self.kin.inverse_kinematics(P.tolist(), float(body_yaw)))
            return np.asarray(j, dtype=float)
        except Exception:
            return np.full(7, np.nan)

    def fk_check(self, joints: np.ndarray, pose: np.ndarray, iters: int = 3) -> float:
        """Round trip: FK(joints) starting from ``pose``; returns the position error [m] (inf if not finite)."""
        P = np.array(pose, dtype=float, copy=True)
        P[2, 3] += self.head_z_offset
        try:
            self.kin.reset_forward_kinematics(P.tolist())
            for _ in range(iters):
                F = np.asarray(self.kin.forward_kinematics(list(map(float, joints[1:])), float(joints[0])))
        except Exception:
            return math.inf
        if not np.all(np.isfinite(F)):
            return math.inf
        return float(np.linalg.norm(F[:3, 3] - P[:3, 3]))

    def fk(self, joints: np.ndarray, seed_pose: np.ndarray, iters: int = 10) -> np.ndarray:
        """World head pose for 7 joints (Newton iterations seeded at ``seed_pose``); NaN if it fails."""
        P = np.array(seed_pose, dtype=float, copy=True)
        P[2, 3] += self.head_z_offset
        try:
            self.kin.reset_forward_kinematics(P.tolist())
            for _ in range(iters):
                F = np.asarray(self.kin.forward_kinematics(list(map(float, joints[1:])), float(joints[0])), dtype=float)
        except Exception:
            return np.full((4, 4), np.nan)
        F = F.copy()
        F[2, 3] -= self.head_z_offset
        return F

    @staticmethod
    def clamp(joints: np.ndarray) -> np.ndarray:
        """What the motors do with an out-of-range command: saturate each joint at its limit."""
        return np.clip(joints, JOINT_LIMITS[:, 0], JOINT_LIMITS[:, 1])

    @staticmethod
    def within_limits(joints: np.ndarray, tol: float = 0.0) -> bool:
        return bool(np.all(np.isfinite(joints)) and np.all(joints >= JOINT_LIMITS[:, 0] - tol)
                    and np.all(joints <= JOINT_LIMITS[:, 1] + tol))

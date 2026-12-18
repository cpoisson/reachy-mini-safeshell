"""Pose conventions and frame conversions.

Frames
------
* **world**: the SDK world frame (x forward, y left, z up). A head pose is the 4x4 matrix passed to
  ``set_target(head=...)``, with the head z offset removed (same as ``reachy_mini.utils.create_head_pose``).
* **body**: the same frame rotated with the body, ``T_body = Rz(-body_yaw) @ T_world``. The shell
  turns with the body, so head/shell clearance depends only on the head pose in this frame.
* **shell**: the ``body_down_3dprint`` link, where the shell collision pieces live (see geometry.py).

Angles are in radians and lengths in metres unless a name ends in ``_mm`` or ``_deg``.
Euler angles are extrinsic xyz (roll, pitch, yaw), as in ``create_head_pose``.
"""

from __future__ import annotations

import math

import numpy as np


def rot_z(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def world_to_body(T_world: np.ndarray, body_yaw: float) -> np.ndarray:
    """Head pose in the world frame -> head pose in the rotating body frame."""
    T = np.array(T_world, dtype=float, copy=True)
    Rz = rot_z(-body_yaw)
    T[:3, :3] = Rz @ T[:3, :3]
    T[:3, 3] = Rz @ T[:3, 3]
    return T


def body_to_world(T_body: np.ndarray, body_yaw: float) -> np.ndarray:
    """Head pose in the rotating body frame -> world frame."""
    return world_to_body(T_body, -body_yaw)


def pose_from_xyzrpy(x, y, z, roll, pitch, yaw) -> np.ndarray:
    """4x4 pose from position [m] and extrinsic xyz Euler angles [rad]."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    T = np.eye(4)
    T[:3, :3] = [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ]
    T[:3, 3] = (x, y, z)
    return T


def xyzrpy_from_pose(T: np.ndarray) -> np.ndarray:
    """Inverse of pose_from_xyzrpy: (x, y, z [m], roll, pitch, yaw [rad])."""
    R = T[:3, :3]
    pitch = -math.asin(max(-1.0, min(1.0, R[2, 0])))
    roll = math.atan2(R[2, 1], R[2, 2])
    yaw = math.atan2(R[1, 0], R[0, 0])
    return np.array([T[0, 3], T[1, 3], T[2, 3], roll, pitch, yaw])


# ------------------------------------------------------------------ SO(3) helpers
def so3_exp(w: np.ndarray) -> np.ndarray:
    th = float(np.linalg.norm(w))
    if th < 1e-12:
        return np.eye(3)
    k = w / th
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(th) * K + (1 - math.cos(th)) * K @ K


def so3_log(R: np.ndarray) -> np.ndarray:
    c = max(-1.0, min(1.0, (np.trace(R) - 1.0) / 2.0))
    th = math.acos(c)
    v = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    if th < 1e-9:
        return 0.5 * v
    if th > math.pi - 1e-6:  # near pi: use the diagonal
        A = (R + np.eye(3)) / 2.0
        i = int(np.argmax(np.diag(A)))
        k = A[:, i] / math.sqrt(max(A[i, i], 1e-15))
        return th * k / np.linalg.norm(k)
    return th / (2 * math.sin(th)) * v


def interpolate(Ta: np.ndarray, Tb: np.ndarray, u: float) -> np.ndarray:
    """Linear translation, geodesic rotation (rotation about the pose origin)."""
    T = np.eye(4)
    T[:3, 3] = Ta[:3, 3] + u * (Tb[:3, 3] - Ta[:3, 3])
    T[:3, :3] = so3_exp(u * so3_log(Tb[:3, :3] @ Ta[:3, :3].T)) @ Ta[:3, :3]
    return T


def pose_delta(Ta: np.ndarray, Tb: np.ndarray) -> tuple[float, float]:
    """(translation [m], rotation angle [rad]) between two poses."""
    dt = float(np.linalg.norm(Tb[:3, 3] - Ta[:3, 3]))
    R = Tb[:3, :3] @ Ta[:3, :3].T
    v = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    return dt, math.atan2(0.5 * float(np.linalg.norm(v)), 0.5 * (np.trace(R) - 1.0))  # accurate at small angles

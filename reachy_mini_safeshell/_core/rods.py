"""Stewart-platform rods and motor horns as capsules (optional part of the collision model).

Geometry source (all Pollen's, reachy_mini 1.15.1, ``descriptions/reachy_mini/urdf/robot.urdf`` and
``assets/kinematics_data.json``):

* six motor joints ``stewart_1..6`` on ``body_down_3dprint`` (axis z of the joint frame);
* the horn link ``dc15_a01_horn_dummy[_i]``: hub disc (radius 8 mm), arm ``mp01062_stewart_arm_3``
  (40 mm, 16 mm wide at the hub tapering to 7 mm), ball ``stewart_link_ball`` at the tip; the ball
  joint ``passive_i_x`` is at (0.04, 0, 0.007) in the horn frame (``motor_arm_length`` = 0.04);
* the rod ``stewart_link_rod[_i]``: a 5 mm round shaft between two ball sockets (discs of radius 6 mm)
  85 mm apart (``rod_length`` = 0.085);
* the head end of each rod: ``closing_i_2`` on ``xl_330`` for rods 1..5, the ``xl_330`` origin for
  rod 6 (``passive_7``); they equal ``branch_position`` in kinematics_data.json.

Model (radii from the meshes, see docs/stewart_rods.md):

* rod shaft: capsule between the two ball centres, radius 2.5 mm;
* ball sockets: spheres of radius 6 mm at both ball centres (the head-end socket is reported with the rod);
* horn: capsule from the hub centre to the ball centre, radius 8.4 mm at the hub. To avoid inflating the
  thin end of the arm, the horn is split into a hub capsule (0 to 12 mm, radius 8.4 mm) and an arm
  capsule (12 to 40 mm, radius 4.5 mm); the tip ball is inside the lower socket sphere. A horn turns about
  a fixed axis, so the study (tools/rods_scene.py) also uses its exact meshes; the capsules over-cover the
  flat arm by up to 2 mm in thickness.

Everything is computed in the ``body_down_3dprint`` frame (where the shell pieces live). The stewart
joint angles come from the daemon's IK (``reachy_mini_rust_kinematics``) or from measured joints.
Joint angles depend only on the head pose in the rotating body frame, so the IK is called with body yaw 0
on a body-frame pose.
"""

from __future__ import annotations

import math
import os
import xml.etree.ElementTree as ET
from dataclasses import dataclass

import numpy as np

from .geometry import T_BD0, T_HEAD_XL, HEAD_Z_OFFSET, urdf_T

ROD_LENGTH = 0.085
HORN_LENGTH = 0.04
R_SHAFT = 0.0025  # rod shaft radius (mesh: 2.3-2.5 mm)
R_SOCKET = 0.006  # ball socket disc radius (mesh: 6.0 mm from the ball centre)
R_HUB = 0.0084  # hub capsule radius (hub disc 8 mm, arm root)
R_ARM = 0.0045  # arm capsule radius beyond 12 mm (arm half-width 3.5-4.7 mm, thickness 4.7 mm)
HUB_LEN = 0.012
HORN_Z = 0.001  # arm mid-plane in the horn frame
BALL_IN_HORN = np.array([0.04, 0.0, 0.007])  # passive_i_x origin


def _urdf_path() -> str:
    import reachy_mini

    return os.path.join(os.path.dirname(reachy_mini.__file__), "descriptions/reachy_mini/urdf/robot.urdf")


def _origin(j) -> np.ndarray:
    o = j.find("origin")
    return urdf_T([float(x) for x in o.get("xyz").split()], [float(x) for x in o.get("rpy").split()])


@dataclass
class RodGeometry:
    T_motor: list  # 6 x 4x4: stewart_i joint frame at angle 0, body_down frame
    head_ball: np.ndarray  # (6, 3) head-end ball centres, xl_330 frame


def load_rod_geometry(urdf: str | None = None) -> RodGeometry:
    r = ET.parse(urdf or _urdf_path()).getroot()
    J = {j.get("name"): j for j in r.findall("joint")}
    for i in range(1, 7):
        ax = J[f"stewart_{i}"].find("axis").get("xyz")
        if [float(v) for v in ax.split()] != [0, 0, 1]:
            raise ValueError(f"stewart_{i}: unexpected axis {ax}")
        if J[f"stewart_{i}"].find("parent").get("link") != "body_down_3dprint":
            raise ValueError(f"stewart_{i}: unexpected parent")
        px = _origin(J[f"passive_{i}_x"])[:3, 3]
        if not np.allclose(px, BALL_IN_HORN, atol=1e-6):
            raise ValueError(f"passive_{i}_x at {px}, expected {BALL_IN_HORN}")
    T_motor = [_origin(J[f"stewart_{i}"]) for i in range(1, 7)]
    head = [_origin(J[f"closing_{i}_2_frame"])[:3, 3] for i in range(1, 6)] + [np.zeros(3)]
    return RodGeometry(T_motor, np.array(head))


def _rz(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    R = np.eye(4)
    R[:2, :2] = [[c, -s], [s, c]]
    return R


def seg_seg(p1, q1, p2, q2) -> tuple[float, np.ndarray, np.ndarray]:
    """Closest points between segments [p1,q1] and [p2,q2] (Ericson, Real-Time Collision Detection 5.1.9)."""
    d1, d2, r = q1 - p1, q2 - p2, p1 - p2
    a, e, f = d1 @ d1, d2 @ d2, d2 @ r
    if a <= 1e-18 and e <= 1e-18:
        return float(np.linalg.norm(r)), p1, p2
    if a <= 1e-18:
        s, t = 0.0, min(max(f / e, 0.0), 1.0)
    else:
        c = d1 @ r
        if e <= 1e-18:
            t, s = 0.0, min(max(-c / a, 0.0), 1.0)
        else:
            b = d1 @ d2
            den = a * e - b * b
            s = min(max((b * f - c * e) / den, 0.0), 1.0) if den > 1e-18 else 0.0
            t = (b * s + f) / e
            if t < 0.0:
                t, s = 0.0, min(max(-c / a, 0.0), 1.0)
            elif t > 1.0:
                t, s = 1.0, min(max((b - c) / a, 0.0), 1.0)
    c1, c2 = p1 + s * d1, p2 + t * d2
    return float(np.linalg.norm(c1 - c2)), c1, c2


@dataclass
class Capsule:
    name: str  # e.g. "rod3", "socket3_head", "horn3_hub"
    branch: int  # 1..6
    a: np.ndarray  # segment ends, body_down frame [m]
    b: np.ndarray
    r: float  # radius [m]


class StewartRods:
    """Posed rod/horn capsules and their clearances.

    ``capsules(T_body, joints6)``: ``T_body`` is the SDK head pose in the rotating body frame (no z offset),
    ``joints6`` the six stewart joint angles [rad]. Coordinates are in the ``body_down_3dprint`` frame.
    """

    def __init__(self, urdf: str | None = None):
        self.geo = load_rod_geometry(urdf)
        self._T_bd0_inv = np.linalg.inv(T_BD0)
        hb = (T_HEAD_XL[:3, :3] @ self.geo.head_ball.T).T + T_HEAD_XL[:3, 3]
        self.head_ball_sdk = hb  # head-end ball centres, SDK head frame (= kinematics_data branch_position)

    def head_in_bd(self, T_body: np.ndarray) -> np.ndarray:
        T = np.array(T_body, dtype=float, copy=True)
        T[2, 3] += HEAD_Z_OFFSET
        return self._T_bd0_inv @ T

    def ends(self, T_body: np.ndarray, joints6) -> tuple[np.ndarray, np.ndarray, list]:
        """(horn-tip ball centres (6,3), head ball centres (6,3), horn frames) in the body_down frame."""
        X = self.head_in_bd(T_body)
        top = (X[:3, :3] @ self.head_ball_sdk.T).T + X[:3, 3]
        frames = [Tm @ _rz(float(q)) for Tm, q in zip(self.geo.T_motor, joints6)]
        low = np.array([F[:3, :3] @ BALL_IN_HORN + F[:3, 3] for F in frames])
        return low, top, frames

    def capsules(self, T_body: np.ndarray, joints6, horns: bool = True) -> list[Capsule]:
        low, top, frames = self.ends(T_body, joints6)
        out = []
        for i in range(6):
            k = i + 1
            if not horns:
                out += [Capsule(f"socket{k}_horn", k, low[i], low[i], R_SOCKET), Capsule(f"rod{k}", k, low[i], top[i], R_SHAFT),
                        Capsule(f"socket{k}_head", k, top[i], top[i], R_SOCKET)]
                continue
            F = frames[i]
            hub = F[:3, :3] @ np.array([0, 0, HORN_Z]) + F[:3, 3]
            mid = F[:3, :3] @ np.array([HUB_LEN, 0, HORN_Z]) + F[:3, 3]
            tip = F[:3, :3] @ np.array([HORN_LENGTH, 0, HORN_Z]) + F[:3, 3]
            out += [Capsule(f"horn{k}_hub", k, hub, mid, R_HUB), Capsule(f"horn{k}_arm", k, mid, tip, R_ARM),
                    Capsule(f"socket{k}_horn", k, low[i], low[i], R_SOCKET),
                    Capsule(f"rod{k}", k, low[i], top[i], R_SHAFT),
                    Capsule(f"socket{k}_head", k, top[i], top[i], R_SOCKET)]
        return out

    def closure_error_mm(self, T_body: np.ndarray, joints6) -> float:
        """max | |ball_low - ball_high| - 85 mm | over the six branches (checks pose/joint consistency)."""
        low, top, _ = self.ends(T_body, joints6)
        return float(np.abs(np.linalg.norm(top - low, axis=1) - ROD_LENGTH).max() * 1e3)

    @staticmethod
    def part(name: str) -> str:
        """'horn', 'rod' (shaft and both sockets)."""
        return "horn" if name.startswith("horn") else "rod"

    def internal(self, caps: list[Capsule]) -> list[tuple[float, str, str]]:
        """Signed distances [mm] between capsules of different branches, excluding pairs that cannot
        touch by construction (two head-end sockets: their centres are fixed on the head >= 14 mm apart,
        more than the 12 mm the two discs can reach)."""
        out = []
        for ii in range(len(caps)):
            for jj in range(ii + 1, len(caps)):
                A, B = caps[ii], caps[jj]
                if A.branch == B.branch:
                    continue
                if A.name.endswith("_head") and B.name.endswith("_head"):
                    continue
                d, _, _ = seg_seg(A.a, A.b, B.a, B.b)
                out.append(((d - A.r - B.r) * 1e3, A.name, B.name))
        return out

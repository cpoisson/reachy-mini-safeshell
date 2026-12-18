"""Stewart rods against the shell, with calibrated radii (filter v2).

The rods are placed exactly as in ``reachy_mini_safeshell._core.rods`` (daemon IK of the body-frame pose, horn tip to
head ball, 85 mm). This module measures the centre-line distance of each rod part to the shell pieces of a
geometry profile (radius 0) and subtracts a per-part radius:

* ``shaft``: the 5 mm round shaft between the two ball centres;
* ``socket_head`` / ``socket_horn``: the ball sockets at each end. The socket is a disc of 6 mm radius
  around the ball, about 4 mm thick, whose roll about the rod axis is free. ``reachy_mini_safeshell._core.rods`` covers
  every roll with a 6 mm sphere; ``RodRadii`` lets the effective radius be calibrated on the labelled runs
  (docs/filter_v2.md).

Clearances are in mm, positive = separated. The check is rod-shell only: rods never come closer than
1.5 mm to each other even with the 6 mm spheres (docs/stewart_rods.md), so rod-rod is left out.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import NamedTuple

import numpy as np

from .geometry import get_profile
from .kinematics import Kinematics
from .rods import StewartRods

PARTS = ("shaft", "socket_head", "socket_horn")


@dataclass(frozen=True)
class RodRadii:
    shaft_mm: float = 2.5
    socket_head_mm: float = 6.0
    socket_horn_mm: float = 6.0

    def of(self, part: str) -> float:
        return {"shaft": self.shaft_mm, "socket_head": self.socket_head_mm, "socket_horn": self.socket_horn_mm}[part]


class RodContact(NamedTuple):
    signed_mm: float  # min over rods and parts of (centre-line distance - part radius)
    rod: int  # 1..6
    part: str
    piece: str
    point_rod: np.ndarray  # closest point on the rod centre line, body frame [m]
    normal: np.ndarray  # body frame, from the shell toward the rod


class RodShell:
    """Rod-shell clearance for body-frame head poses (SDK head frame in the rotating body frame)."""

    def __init__(self, geometry: str = "rim60", radii: RodRadii | None = None, kinematics: Kinematics | None = None):
        from ._coal import coal

        self._coal = coal
        self.radii = radii or RodRadii()
        self.profile = get_profile(geometry)
        self.rods = StewartRods()
        self.kin = kinematics or Kinematics(automatic_body_yaw=False)
        self._T_bd0 = self.profile.T_bd0
        self._shell = [(s.name, s.convex, coal.Transform3s(s.T[:3, :3], s.T[:3, 3]), s.center, s.radius)
                       for s in self.profile.shell]
        self._c = np.array([s[3] for s in self._shell])
        self._r = np.array([s[4] for s in self._shell])
        self._req = coal.DistanceRequest()
        self._res = coal.DistanceResult()
        self._point = coal.Sphere(1e-9)
        self.calls = 0

    def segments(self, T_body: np.ndarray, joints6=None):
        """(horn ball centres (6,3), head ball centres (6,3)) in the shell frame, or None out of IK reach."""
        if joints6 is None:
            j = self.kin.ik(T_body, 0.0)
            if not np.all(np.isfinite(j)):
                return None
            joints6 = j[1:]
        low, top, _ = self.rods.ends(T_body, joints6)
        return low, top

    def parts_mm(self, T_body: np.ndarray, joints6=None, cutoff_mm: float = 12.0):
        """Centre-line distance [mm] per (rod, part) to the nearest shell piece, only for parts whose broad
        phase lower bound is below ``cutoff_mm``. Returns {(rod, part): (mm, piece, point, normal)} or None."""
        seg = self.segments(T_body, joints6)
        if seg is None:
            return None
        low, top = seg
        coal = self._coal
        out = {}
        for i in range(6):
            a, b = low[i], top[i]
            d = b - a
            L = float(np.linalg.norm(d))
            W = self._c - a
            t = np.clip(W @ d / (L * L), 0.0, 1.0)
            lb = (np.linalg.norm(W - t[:, None] * d, axis=1) - self._r) * 1e3
            near = np.where(lb < cutoff_mm)[0]
            if not len(near):
                continue
            z = d / L
            x = np.cross(z, [1.0, 0, 0] if abs(z[0]) < 0.9 else [0, 1.0, 0])
            x /= np.linalg.norm(x)
            shaft = (coal.Capsule(1e-9, L), coal.Transform3s(np.column_stack([x, np.cross(z, x), z]), 0.5 * (a + b)))
            shapes = {"shaft": shaft, "socket_horn": (self._point, coal.Transform3s(np.eye(3), a)),
                      "socket_head": (self._point, coal.Transform3s(np.eye(3), b))}
            for part, (g, tf) in shapes.items():
                best = None
                for p in near:
                    name, gs, ts, cs, rs = self._shell[p]
                    if part != "shaft":
                        pt = a if part == "socket_horn" else b
                        if best is not None and (np.linalg.norm(pt - cs) - rs) * 1e3 > best[0]:
                            continue
                    self._res.clear()
                    dist = coal.distance(g, tf, gs, ts, self._req, self._res) * 1e3
                    self.calls += 1
                    if best is None or dist < best[0]:
                        n = -self._res.normal.copy()  # from the shell toward the rod
                        best = (dist, name, self._res.getNearestPoint1().copy(), n)
                if best is not None:
                    out[(i + 1, part)] = best
        return out

    def to_body(self, p):
        q = self._T_bd0[:3, :3] @ p + self._T_bd0[:3, 3]
        q[2] -= self.profile.head_z_offset
        return q

    def clearance(self, T_body: np.ndarray, joints6=None, cutoff_mm: float = 12.0) -> RodContact | None:
        """Closest rod part (centre-line distance minus its radius), or None when nothing is within
        ``cutoff_mm`` of the shell (or the pose is out of IK reach)."""
        parts = self.parts_mm(T_body, joints6, cutoff_mm)
        if not parts:
            return None
        best = None
        for (rod, part), (mm, piece, p, n) in parts.items():
            s = mm - self.radii.of(part)
            if best is None or s < best[0]:
                best = (s, rod, part, piece, p, n)
        s, rod, part, piece, p, n = best
        nb = self._T_bd0[:3, :3] @ n
        nn = float(np.linalg.norm(nb))
        return RodContact(float(s), rod, part, piece, self.to_body(p), nb / nn if nn > 0 else np.array([0.0, 0, 1]))

    def clearance_mm(self, T_body: np.ndarray, joints6=None, cutoff_mm: float = 12.0) -> float:
        c = self.clearance(T_body, joints6, cutoff_mm)
        return math.inf if c is None else c.signed_mm

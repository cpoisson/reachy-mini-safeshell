"""Cheap Stewart-rod test against the rim of the shell opening (filter v2, step 2).

The rods only come near the shell where they cross the rim of the opening: at the back lip (rods 3/4, z about
121-133 mm) and on the sides (rods 2/5, z about 105 mm), see docs/stewart_rods.md and docs/filter_v2.md. The
rim is not flat (crest at z 150 mm at the front, about 133 at the back and 104 on the sides), so instead of
one horizontal plane and a 2D outline, the opening is a table per degree of azimuth: the lip (innermost point
of Pollen's visual shell within ``LIP_BAND_MM`` of the local crest) and the inner wall every mm down to 25 mm
below the crest (the back lip curls inward, and a rod tilted back touches the wall under it).

Per rod (horn-tip ball to head ball, from the daemon's IK of the pose, as in ``reachy_mini_safeshell._core.rods``):

1. intersect the rod with the lip height at its own azimuth (one segment-plane intersection, refined once
   with the azimuth of the crossing point);
2. distance from the rod segment to the rim-band points within ``WINDOW_DEG`` of the crossing azimuth;
3. subtract the effective rod radius (calibrated on the labelled runs, ``LipRadii``).

All in the ``body_down_3dprint`` (shell) frame. The full capsule model (``reachy_mini_safeshell._core.rod_shell`` and
``tools/rods_scene.py``) stays the reference; ``tools/v2_eval.py`` reports the agreement.
"""

from __future__ import annotations

import math
import os
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from functools import lru_cache
from typing import NamedTuple

import numpy as np

from .geometry import HEAD_Z_OFFSET, T_BD0, urdf_T
from .kinematics import Kinematics
from .rods import StewartRods, _urdf_path

LIP_BAND_MM = 8.0
WINDOW_DEG = 8
ROWS = 26  # rim band: the lip and the inner wall down to 25 mm below the crest


@lru_cache(maxsize=1)
def lip_table() -> np.ndarray:
    """(360, ROWS, 3) points of the rim band [m], shell frame: per degree of azimuth about the shell axis
    (x = y = 0), the innermost point of Pollen's visual shell at each depth 0, 1, ... ROWS-1 mm below the
    local crest (NaN where the section has no wall at that depth). Row 0 is the lip itself."""
    from ._coal import coal

    root = ET.parse(_urdf_path()).getroot()
    link = next(l for l in root.findall("link") if l.get("name") == "body_down_3dprint")
    for v in link.findall("visual"):
        g = v.find("geometry/mesh")
        if g is not None and g.get("filename").split("/")[-1] == "body_top_3dprint.stl":
            o = v.find("origin")
            T = urdf_T([float(x) for x in o.get("xyz").split()], [float(x) for x in o.get("rpy").split()])
            path = os.path.join(os.path.dirname(_urdf_path()), "assets", "body_top_3dprint.stl")
            break
    else:  # pragma: no cover
        raise RuntimeError("body_top_3dprint visual not found in the URDF")
    src = coal.MeshLoader().load(path, np.ones(3))
    V = np.array(src.vertices()) @ T[:3, :3].T + T[:3, 3]
    F = np.array([[t[0], t[1], t[2]] for t in (src.tri_indices(i) for i in range(src.num_tris))])
    P = V[F]
    out = np.full((360, ROWS, 3), np.nan)
    for deg in range(360):
        th = math.radians(deg)
        n = np.array([-math.sin(th), math.cos(th), 0.0])
        u = np.array([math.cos(th), math.sin(th), 0.0])
        s = P @ n
        cross = np.full((len(P), 3, 3), np.nan)
        for e, (a, b) in enumerate(((0, 1), (1, 2), (2, 0))):
            m = s[:, a] * s[:, b] < 0
            t = s[m, a] / (s[m, a] - s[m, b])
            cross[m, e] = P[m, a] + t[:, None] * (P[m, b] - P[m, a])
        two = np.sum(~np.isnan(cross[:, :, 0]), axis=1) == 2
        seg = np.array([c[~np.isnan(c[:, 0])] for c in cross[two]])  # (m, 2, 3): the section polyline
        rr = seg @ u
        keep = np.all(rr > 0, axis=1)
        seg, rr = seg[keep], rr[keep]
        zz = seg[:, :, 2]
        crest = zz.max()
        for k in range(ROWS):
            if k == 0:  # the lip: innermost section point within LIP_BAND_MM of the crest
                band = zz >= crest - LIP_BAND_MM * 1e-3
                i = np.argmin(np.where(band, rr, np.inf))
                out[deg, 0] = seg.reshape(-1, 3)[i]
                continue
            z = crest - k * 1e-3
            m = (np.minimum(zz[:, 0], zz[:, 1]) <= z) & (np.maximum(zz[:, 0], zz[:, 1]) >= z) & (zz[:, 0] != zz[:, 1])
            if m.any():
                f = (z - zz[m, 0]) / (zz[m, 1] - zz[m, 0])
                r = np.min(rr[m, 0] + f * (rr[m, 1] - rr[m, 0]))
                out[deg, k] = np.r_[r * u[:2], z]
    return out


@dataclass(frozen=True)
class LipRadii:
    """Effective rod radius [mm] per region of the rim (shell-frame azimuth: 90 deg = front, 270 = back).

    Calibrated on the operator's labels for use on PREDICTED measured poses (tracking model of
    results/overshoot_model.json), see docs/filter_v2.md: side_to_side_sway (sides) and dance2 (back lip) are
    rod hits at 3.7 and 3.7-4.0 mm centre-line distance, curious1 is a no-hit at 4.7 (sides) and 5.6 (back),
    downcast1 at 6.1 (back). One radius of 4.4 mm separates them in both regions; the nominal shaft radius is
    2.5 mm, the rest is the tracking model's error on the rods.

    First calibration, kept for ``clearance``. After the robot retest of filter v2, the filter uses the
    centre-line distances (``per_rod``) with a speed-dependent criterion instead (filter_v2.ROD_CONTACT_*,
    docs/stewart_rods.md)."""

    back_mm: float = 4.4
    side_mm: float = 4.4
    back_sector_deg: tuple = (225.0, 315.0)

    def at(self, deg: np.ndarray) -> np.ndarray:
        lo, hi = self.back_sector_deg
        return np.where((deg >= lo) & (deg <= hi), self.back_mm, self.side_mm)


class LipContact(NamedTuple):
    signed_mm: float  # min over rods of (centre-line distance to the lip - effective radius)
    rod: int  # 1..6
    azimuth_deg: float
    centre_mm: float  # centre-line distance
    point_rod: np.ndarray  # closest point on the rod, body frame [m]
    normal: np.ndarray  # body frame, from the lip toward the rod


class RodLip:
    def __init__(self, radii: LipRadii | None = None, kinematics: Kinematics | None = None):
        self.radii = radii or LipRadii()
        self.rods = StewartRods()
        self.kin = kinematics or Kinematics(automatic_body_yaw=False)
        self.band = lip_table()
        self.lip = self.band[:, 0]
        self.lip_z = self.lip[:, 2]
        self._R = T_BD0[:3, :3]
        self._t = T_BD0[:3, 3]

    def joints(self, T_body):
        j = self.kin.ik(T_body, 0.0)
        return j[1:] if np.all(np.isfinite(j)) else None

    def per_rod(self, T_body: np.ndarray, joints6=None):
        """(centre-line distance [mm] (6,), azimuth [deg] (6,), closest rod points (6,3), lip points (6,3)),
        shell frame; None out of IK reach."""
        if joints6 is None:
            joints6 = self.joints(T_body)
            if joints6 is None:
                return None
        low, top, _ = self.rods.ends(T_body, joints6)
        d = top - low
        # 1. crossing with the lip height at the rod's azimuth (refined once)
        mid = 0.5 * (low + top)
        az = np.degrees(np.arctan2(mid[:, 1], mid[:, 0])) % 360
        for _ in range(2):
            zl = self.lip_z[np.round(az).astype(int) % 360]
            t = np.clip((zl - low[:, 2]) / np.where(np.abs(d[:, 2]) > 1e-9, d[:, 2], 1e-9), 0.0, 1.0)
            X = low + t[:, None] * d
            az = np.degrees(np.arctan2(X[:, 1], X[:, 0])) % 360
        # 2. distance from each rod segment to the rim-band points around the crossing azimuth
        k = (np.round(az).astype(int)[:, None] + np.arange(-WINDOW_DEG, WINDOW_DEG + 1)[None, :]) % 360
        E = self.band[k].reshape(6, -1, 3)  # (6, w * ROWS, 3)
        dd = np.einsum("ij,ij->i", d, d)
        tt = np.clip(np.einsum("iwk,ik->iw", E - low[:, None, :], d) / dd[:, None], 0.0, 1.0)
        C = low[:, None, :] + tt[..., None] * d[:, None, :]
        dist = np.linalg.norm(E - C, axis=2)
        dist = np.where(np.isnan(dist), np.inf, dist)
        j = np.argmin(dist, axis=1)
        r = np.arange(6)
        return dist[r, j] * 1e3, np.repeat(k, ROWS, axis=1)[r, j].astype(float), C[r, j], E[r, j]

    def clearance(self, T_body: np.ndarray, joints6=None) -> LipContact | None:
        res = self.per_rod(T_body, joints6)
        if res is None:
            return None
        cen, az, C, E = res
        s = cen - self.radii.at(az)
        i = int(np.argmin(s))
        n = C[i] - E[i]
        nn = float(np.linalg.norm(n))
        n = self._R @ (n / nn) if nn > 1e-12 else np.array([0.0, 0.0, 1.0])
        p = self._R @ C[i] + self._t
        p[2] -= HEAD_Z_OFFSET
        return LipContact(float(s[i]), i + 1, float(az[i]), float(cen[i]), p, n)

    def clearance_mm(self, T_body: np.ndarray, joints6=None) -> float:
        c = self.clearance(T_body, joints6)
        return math.inf if c is None else c.signed_mm

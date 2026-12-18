"""Signed head/shell clearance (GJK distance, EPA penetration depth) with witness points and normal."""

from __future__ import annotations

import math
from typing import NamedTuple

import numpy as np

from .frames import world_to_body
from .geometry import GeometryProfile, get_profile


class Contact(NamedTuple):
    """Result of a clearance query.

    signed_mm     : signed distance [mm]; negative = penetration depth (EPA).
    witness_head  : closest (or deepest) point on the head, body frame [m].
    witness_shell : closest point on the shell piece, body frame [m].
    normal        : unit vector, body frame, pointing from the shell toward the head: translating the
                    head along it increases the clearance (to first order, by the same amount).
    piece         : name of the shell piece that realises the minimum.
    pair          : which check realises the minimum: "head-shell" (default), or with ``rods=True``
                    "rod-shell" / "rod-rod". For a rod pair, ``witness_head`` is the point on the rod,
                    ``normal`` points from the shell (or the other rod) toward that rod, and ``piece``
                    names both parts (e.g. "rod3/piece_17", "socket4_horn/rod5").
    """

    signed_mm: float
    witness_head: np.ndarray
    witness_shell: np.ndarray
    normal: np.ndarray
    piece: str
    pair: str = "head-shell"


class Envelope:
    """Head/shell clearance for a geometry profile.

    ``clearance(pose, body_yaw)`` takes the SDK world head pose (4x4, as given to ``set_target``) and the
    body yaw actually used by the kinematics. ``clearance_body(T_body)`` takes the pose already in the
    rotating body frame. A bounding-sphere broad phase per shell piece skips pieces that cannot hold the
    minimum (a sphere-sphere signed distance is a lower bound of the signed distance of their contents).

    ``rods=True`` adds the Stewart rods (optional, see docs/stewart_rods.md): each rod shaft (capsule,
    2.5 mm) and its two ball sockets (6 mm spheres) against the profile's shell pieces, and rods against
    each other (shafts and sockets; two sockets are never compared, see ``ROD_ROD_SOCKETS``). The rod
    positions come from the daemon's IK of the pose (body yaw 0 on a body-frame pose). The clearance is
    then the minimum over head-shell and rod checks, and ``Contact.pair`` says which one. Use it with the
    ``rim60`` profile: Pollen's coarse blocks bulge into the opening below the rim, where the rods pass.
    A pose the IK cannot reach has no rod check (the head-shell clearance is returned). ``contacts_body``
    (the filter's projection) stays head-shell only.
    """

    ROD_ROD_SOCKETS = False  # socket-socket pairs: 6 mm spheres around free-rolling discs, too conservative

    def __init__(self, geometry: str | GeometryProfile = "pollen-coarse", expect_pin: dict | None = None,
                 rods: bool = False, native: bool = False):
        from ._coal import coal

        self._coal = coal
        self.profile = get_profile(geometry)
        if expect_pin is not None:
            pin = self.profile.pin
            for k, v in expect_pin.items():
                if v is not None and pin.get(k) != v:
                    raise ValueError(f"geometry pin mismatch on {k}: expected {v!r}, got {pin.get(k)!r}")
        p = self.profile
        self._T_bd0 = p.T_bd0
        self._T_bd0_inv = np.linalg.inv(p.T_bd0)
        self._Tz = p.head_z_offset
        self._head = [(h.convex, p.T_head_xl @ h.T, p.T_head_xl[:3, :3] @ h.center + p.T_head_xl[:3, 3], h.radius)
                      for h in p.head]  # placements in the SDK head frame
        self._shell = [(s.name, s.convex, coal.Transform3s(s.T[:3, :3], s.T[:3, 3]), s.center, s.radius)
                       for s in p.shell]
        self._req = coal.DistanceRequest()
        self._res = coal.DistanceResult()
        self.calls = 0  # narrow-phase calls (for cost accounting)
        # native=True: witness-free head-shell clearances from the native wheel when it is installed (the checker's
        # scans); the filters keep one backend for all their queries
        self._nat = _native_clearance(self.profile) if native and not rods else None
        from ._coal import BACKEND

        # distance backend of the witness-free head-shell queries: native > coal > numpy (``_coal`` docstring)
        self.backend = "native" if self._nat is not None else BACKEND
        self.rods = None
        if rods:
            from .kinematics import Kinematics
            from .rods import StewartRods

            self.rods = StewartRods()
            self._rod_kin = Kinematics(automatic_body_yaw=False)

    @property
    def pin(self) -> dict:
        return self.profile.pin

    def _head_in_shell(self, T_body: np.ndarray) -> np.ndarray:
        """SDK head frame (body-frame pose) -> 4x4 in the shell link frame."""
        T = np.array(T_body, dtype=float, copy=True)
        T[2, 3] += self._Tz
        return self._T_bd0_inv @ T

    def _to_body(self, p_shell: np.ndarray) -> np.ndarray:
        q = self._T_bd0[:3, :3] @ p_shell + self._T_bd0[:3, 3]
        q[2] -= self._Tz
        return q

    def clearance_body(self, T_body: np.ndarray, witness: bool = True) -> Contact | float:
        if self._nat is not None and not witness:
            self.calls += 1
            return float(self._nat.contact_body(np.ascontiguousarray(T_body, float))[0])
        coal = self._coal
        X = self._head_in_shell(T_body)
        best = (np.inf, None, None, None, "")
        for gh, Th, ch, rh in self._head:
            Xh = X @ Th
            th = coal.Transform3s(Xh[:3, :3], Xh[:3, 3])
            c_h = X[:3, :3] @ ch + X[:3, 3]
            lbs = sorted(((float(np.linalg.norm(c_h - cs)) - rh - rs, i) for i, (_, _, _, cs, rs) in enumerate(self._shell)))
            for lb, i in lbs:
                if lb >= best[0]:
                    break
                name, gs, ts, _, _ = self._shell[i]
                self._res.clear()
                d = coal.distance(gh, th, gs, ts, self._req, self._res)
                self.calls += 1
                if d < best[0]:
                    best = (d, self._res.getNearestPoint1().copy(), self._res.getNearestPoint2().copy(),
                            self._res.normal.copy(), name) if witness else (d, None, None, None, name)
        rod = self._rod_check(T_body, best[0]) if self.rods is not None else None
        if rod is not None:
            return rod if witness else rod.signed_mm
        if not witness:
            return best[0] * 1e3
        d, p1, p2, n, name = best
        nb = -(self._T_bd0[:3, :3] @ n)  # coal's normal points from the head to the shell
        return Contact(float(d * 1e3), self._to_body(p1), self._to_body(p2), nb / np.linalg.norm(nb), name)

    # ------------------------------------------------------------------------------------ Stewart rods
    def rod_capsules(self, T_body: np.ndarray):
        """Rod shafts and sockets (reachy_mini_safeshell._core.rods.Capsule, shell frame) for a body-frame pose, or
        None when the IK cannot reach it."""
        j = self._rod_kin.ik(T_body, 0.0)
        if not np.all(np.isfinite(j)):
            return None
        return self.rods.capsules(T_body, j[1:], horns=False)

    def _rod_check(self, T_body: np.ndarray, head_best_m: float) -> Contact | None:
        """Closest rod pair if it is closer than ``head_best_m`` [m], else None."""
        from .rods import seg_seg

        coal = self._coal
        caps = self.rod_capsules(T_body)
        if caps is None:
            return None
        if not hasattr(self, "_shell_c"):
            self._shell_c = np.array([s[3] for s in self._shell])
            self._shell_r = np.array([s[4] for s in self._shell])
        A = np.array([c.a for c in caps])
        D = np.array([c.b - c.a for c in caps])
        R = np.array([c.r for c in caps])
        # broad phase, vectorised: segment-to-centre distance minus the radii bounds the signed distance
        W = self._shell_c[None, :, :] - A[:, None, :]  # (caps, pieces, 3)
        dd = np.einsum("ij,ij->i", D, D)
        t = np.clip(np.einsum("cpk,ck->cp", W, D) / np.where(dd > 0, dd, 1.0)[:, None], 0.0, 1.0)
        lb = np.linalg.norm(W - t[:, :, None] * D[:, None, :], axis=2) - R[:, None] - self._shell_r[None, :]
        best = (head_best_m, None)
        shapes = {}
        for flat in np.argsort(lb, axis=None):
            ci, pi = divmod(int(flat), lb.shape[1])
            if lb[ci, pi] >= best[0]:
                break
            c = caps[ci]
            if ci not in shapes:
                shapes[ci] = _rod_shape(coal, c)
            g, tf = shapes[ci]
            name, gs, ts, _, _ = self._shell[pi]
            self._res.clear()
            d = coal.distance(g, tf, gs, ts, self._req, self._res)
            self.calls += 1
            if d < best[0]:
                best = (d, ("rod-shell", f"{c.name}/{name}", self._res.getNearestPoint1().copy(),
                            self._res.getNearestPoint2().copy(), -self._res.normal.copy()))
        # rod vs rod. Socket (point) vs shaft (segment), vectorised; shaft vs shaft with a bounding-sphere
        # broad phase; socket vs socket only if ROD_ROD_SOCKETS.
        sh = [i for i, c in enumerate(caps) if c.name.startswith("rod")]
        so = [i for i, c in enumerate(caps) if not c.name.startswith("rod")]
        br = np.array([c.branch for c in caps])
        Pp = A[so]  # socket centres
        As, Ds = A[sh], D[sh]
        Wp = Pp[:, None, :] - As[None, :, :]
        tp = np.clip(np.einsum("pjk,jk->pj", Wp, Ds) / dd[sh][None, :], 0.0, 1.0)
        Cp = As[None, :, :] + tp[:, :, None] * Ds[None, :, :]
        dist = np.linalg.norm(Pp[:, None, :] - Cp, axis=2) - R[so][:, None] - R[sh][None, :]
        dist[br[so][:, None] == br[sh][None, :]] = np.inf
        k = int(np.argmin(dist))
        pi, si = divmod(k, dist.shape[1])
        if dist[pi, si] < best[0]:
            P, Q = caps[so[pi]], caps[sh[si]]
            v = Pp[pi] - Cp[pi, si]
            u = v / np.linalg.norm(v)
            best = (float(dist[pi, si]), ("rod-rod", f"{P.name}/{Q.name}", Pp[pi] - P.r * u, Cp[pi, si] + Q.r * u, u))
        pairs = [(i, j) for a, i in enumerate(sh) for j in sh[a + 1:]]
        if self.ROD_ROD_SOCKETS:
            pairs += [(i, j) for a, i in enumerate(so) for j in so[a + 1:] if br[i] != br[j]]
        M = A + 0.5 * D
        H = 0.5 * np.sqrt(dd) + R
        for ii, jj in pairs:
            if float(np.linalg.norm(M[ii] - M[jj])) - H[ii] - H[jj] >= best[0]:
                continue
            P, Q = caps[ii], caps[jj]
            dc, pa, pb = seg_seg(P.a, P.b, Q.a, Q.b)
            d = dc - P.r - Q.r
            if d < best[0]:
                u = (pa - pb) / dc if dc > 1e-12 else np.array([0.0, 0.0, 1.0])
                best = (d, ("rod-rod", f"{P.name}/{Q.name}", pa - P.r * u, pb + Q.r * u, u))
        if best[1] is None:
            return None
        d, (pair, name, p1, p2, n) = best
        nb = self._T_bd0[:3, :3] @ n
        return Contact(float(d * 1e3), self._to_body(p1), self._to_body(p2), nb / np.linalg.norm(nb), name, pair)

    def contacts_body(self, T_body: np.ndarray, within_mm: float) -> list[Contact]:
        """Contacts with every shell piece whose signed distance is within ``within_mm`` of the minimum,
        sorted by distance (used by the filter's projection when the head is pinched between pieces)."""
        coal = self._coal
        X = self._head_in_shell(T_body)
        out = []
        for gh, Th, ch, rh in self._head:
            Xh = X @ Th
            th = coal.Transform3s(Xh[:3, :3], Xh[:3, 3])
            c_h = X[:3, :3] @ ch + X[:3, 3]
            for name, gs, ts, cs, rs in self._shell:
                if out and float(np.linalg.norm(c_h - cs)) - rh - rs > min(o[0] for o in out) + within_mm * 1e-3:
                    continue
                self._res.clear()
                d = coal.distance(gh, th, gs, ts, self._req, self._res)
                self.calls += 1
                out.append((d, self._res.getNearestPoint1().copy(), self._res.getNearestPoint2().copy(),
                            self._res.normal.copy(), name))
        dmin = min(o[0] for o in out)
        res = []
        for d, p1, p2, n, name in sorted(out, key=lambda o: o[0]):
            if d <= dmin + within_mm * 1e-3:
                nb = -(self._T_bd0[:3, :3] @ n)
                res.append(Contact(float(d * 1e3), self._to_body(p1), self._to_body(p2), nb / np.linalg.norm(nb), name))
        return res

    def clearance(self, pose: np.ndarray, body_yaw: float = 0.0) -> Contact:
        """Signed clearance for a world head pose and the body yaw used by the kinematics."""
        return self.clearance_body(world_to_body(pose, body_yaw))

    def distance_mm(self, pose: np.ndarray, body_yaw: float = 0.0) -> float:
        """Signed clearance only [mm] (no witness copy)."""
        return self.clearance_body(world_to_body(pose, body_yaw), witness=False)


def _rod_shape(coal, c):
    """coal shape and transform (shell frame) of a rod capsule; a zero-length capsule is a sphere."""
    d = c.b - c.a
    L = float(np.linalg.norm(d))
    if L < 1e-9:
        return coal.Sphere(c.r), coal.Transform3s(np.eye(3), np.asarray(c.a, float))
    z = d / L
    x = np.array([0.0, z[2], -z[1]]) if abs(z[0]) < 0.9 else np.array([-z[2], 0.0, z[0]])  # z x e_x, or e_y x z
    x /= math.sqrt(x @ x)
    y = np.array([z[1] * x[2] - z[2] * x[1], z[2] * x[0] - z[0] * x[2], z[0] * x[1] - z[1] * x[0]])
    return coal.Capsule(c.r, L), coal.Transform3s(np.column_stack([x, y, z]), 0.5 * (c.a + c.b))


def _native_clearance(profile):
    """The native wheel's head-shell query object for a profile (witness-free clearances), or None: no wheel, a
    profile it cannot take (more than one head piece), or ``REACHY_SAFESHELL_BACKEND`` set to coal or numpy."""
    import os

    if os.environ.get("REACHY_SAFESHELL_BACKEND", "").lower() in ("coal", "numpy"):
        return None
    try:
        from ._native import build_filter

        return build_filter(profile)
    except Exception:  # noqa: BLE001 - ImportError without the wheel, ValueError for an unsupported profile
        return None

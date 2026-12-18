"""Distance backend: ``coal`` when it is installed, else a small pure-NumPy stand-in with the same calls.

Backend order for distance queries: the native wheel (``reachy-mini-safeshell-native``, parry3d) where a caller
can use it, then coal, then pure NumPy. The native wheel serves the filters (``SafePoseFilter``, filter v2, the
daemon hook) and the witness-free head-shell clearances of ``Envelope`` (``Envelope.backend``). This module
serves everything else: witness points, rods, mesh loading and convex hulls.

coal (the hpp-fcl successor) is optional: ``pip install "reachy-mini-safeshell[coal]"``. It has no Windows
wheels, no wheels for Python 3.14, and its dependencies need numpy < 2.4. Without it ``from ._coal import coal``
returns ``numpy_coal``: the subset of the
coal API this package uses (``MeshLoader``, ``Convex``, ``Sphere``, ``Capsule``, ``Transform3s``,
``DistanceRequest``, ``DistanceResult``, ``distance``), implemented with GJK for separated shapes and EPA
for overlapping ones, on convex hulls from scipy's Qhull. It returns the same signed distance, witness points
and normal convention as coal (the normal points from the first shape to the second). It is slower than
coal (about 10x per query); the native wheel (``reachy-mini-safeshell-native``) avoids it on the hot path.

Set ``REACHY_SAFESHELL_BACKEND=numpy`` to force the stand-in, or ``coal`` to keep coal; either value also keeps
``Envelope`` off the native wheel.
"""

from __future__ import annotations

import math
import os
import struct
import sys
import types

import numpy as np

__all__ = ["coal", "BACKEND", "numpy_coal"]

_EPS = 1e-12
_GJK_TOL = 1e-10  # [m] stop when the support gain is below this
_EPA_TOL = 1e-9  # [m]
_MAX_ITERS = 128


# ------------------------------------------------------------------------------------------- shapes
class Transform3s:
    def __init__(self, R=None, t=None):
        self._R = np.eye(3) if R is None else np.array(R, float)
        self._t = np.zeros(3) if t is None else np.array(t, float).reshape(3)

    def getRotation(self):
        return self._R

    def getTranslation(self):
        return self._t


class StdVec_Vec3s(list):
    pass


class Convex:
    """Convex polytope from its vertices (local frame)."""

    def __init__(self, vertices):
        self._v = np.ascontiguousarray(np.asarray(vertices, float).reshape(-1, 3))

    def points(self):
        return self._v

    def support(self, d):
        V = self._v
        return V[int(np.argmax(V @ d))]

    @staticmethod
    def convexHull(pts, keep_triangles=True, qhull_command="Qt"):  # noqa: ARG004 - coal signature
        return Convex(_hull_vertices(np.asarray([np.asarray(p, float) for p in pts])))


class Sphere:
    def __init__(self, radius):
        self.radius = float(radius)

    def support(self, d):  # core point; the radius is added after the core query
        return np.zeros(3)


class Capsule:
    """Capsule along local z, centred on the origin (coal's convention: total shaft length ``lz``)."""

    def __init__(self, radius, lz):
        self.radius, self.halfLength = float(radius), 0.5 * float(lz)

    def support(self, d):
        return np.array([0.0, 0.0, self.halfLength if d[2] >= 0 else -self.halfLength])


def _hull_vertices(P: np.ndarray) -> np.ndarray:
    from scipy.spatial import ConvexHull

    h = ConvexHull(P, qhull_options="Qt")
    return P[h.vertices]


class _Mesh:
    def __init__(self, V, F):
        self._V, self._F = V, F
        self.num_tris = len(F)
        self.convex = None

    def vertices(self):
        return self._V

    def tri_indices(self, i):
        return self._F[i]

    def buildConvexHull(self, keep_triangles=True, qhull_command="Qt"):  # noqa: ARG002
        self.convex = Convex(_hull_vertices(self._V))


def read_stl(path: str):
    """(vertices (n, 3), faces (m, 3)) of a binary or ASCII STL, duplicate vertices merged."""
    with open(path, "rb") as f:
        data = f.read()
    n = struct.unpack_from("<I", data, 80)[0] if len(data) >= 84 else -1
    if len(data) == 84 + 50 * n:
        rec = np.frombuffer(data, dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]),
                            count=n, offset=84)
        tri = rec["v"].astype(float)
    else:
        txt = data.decode("ascii", "replace").split()
        idx = [i for i, w in enumerate(txt) if w == "vertex"]
        vals = [[float(txt[i + 1]), float(txt[i + 2]), float(txt[i + 3])] for i in idx]
        tri = np.asarray(vals, float).reshape(-1, 3, 3)
    flat = tri.reshape(-1, 3)
    V, inv = np.unique(flat, axis=0, return_inverse=True)
    return V, inv.reshape(-1, 3)


class MeshLoader:
    def load(self, path, scale=None):
        V, F = read_stl(path)
        if scale is not None:
            V = V * np.asarray(scale, float)
        return _Mesh(V, F)


class DistanceRequest:
    pass


class DistanceResult:
    def __init__(self):
        self.clear()

    def clear(self):
        self.min_distance = math.inf
        self._p1 = np.zeros(3)
        self._p2 = np.zeros(3)
        self.normal = np.zeros(3)

    def getNearestPoint1(self):
        return self._p1

    def getNearestPoint2(self):
        return self._p2


# ------------------------------------------------------------------------------------------- GJK / EPA
def _cross(a, b):  # np.cross is slow on 3-vectors
    a0, a1, a2 = float(a[0]), float(a[1]), float(a[2])
    b0, b1, b2 = float(b[0]), float(b[1]), float(b[2])
    return np.array((a1 * b2 - a2 * b1, a2 * b0 - a0 * b2, a0 * b1 - a1 * b0))


def _norm(a):
    return math.sqrt(float(a @ a))


def _closest_on_simplex(S):
    """Closest point to the origin on the simplex S (list of (w, a, b), 1 to 4 points).
    Returns (v, reduced simplex, barycentric weights) or (None, S, None) if the origin is inside a tetrahedron."""
    k = len(S)
    if k == 1:
        return S[0][0], S, [1.0]
    if k == 2:
        return _seg(S)
    if k == 3:
        return _tri(S)
    return _tet(S)


def _seg(S):
    A, B = S[0][0], S[1][0]
    ab = B - A
    t = -float(A @ ab) / max(float(ab @ ab), _EPS)
    if t <= 0:
        return A, [S[0]], [1.0]
    if t >= 1:
        return B, [S[1]], [1.0]
    return A + t * ab, S, [1 - t, t]


def _tri(S):
    """Ericson, Real-Time Collision Detection 5.1.5, with the query point at the origin."""
    A, B, C = S[0][0], S[1][0], S[2][0]
    ab, ac, ap = B - A, C - A, -A
    d1, d2 = float(ab @ ap), float(ac @ ap)
    if d1 <= 0 and d2 <= 0:
        return A, [S[0]], [1.0]
    bp = -B
    d3, d4 = float(ab @ bp), float(ac @ bp)
    if d3 >= 0 and d4 <= d3:
        return B, [S[1]], [1.0]
    vc = d1 * d4 - d3 * d2
    if vc <= 0 and d1 >= 0 and d3 <= 0:
        v = d1 / (d1 - d3)
        return A + v * ab, [S[0], S[1]], [1 - v, v]
    cp = -C
    d5, d6 = float(ab @ cp), float(ac @ cp)
    if d6 >= 0 and d5 <= d6:
        return C, [S[2]], [1.0]
    vb = d5 * d2 - d1 * d6
    if vb <= 0 and d2 >= 0 and d6 <= 0:
        w = d2 / (d2 - d6)
        return A + w * ac, [S[0], S[2]], [1 - w, w]
    va = d3 * d6 - d5 * d4
    if va <= 0 and (d4 - d3) >= 0 and (d5 - d6) >= 0:
        w = (d4 - d3) / ((d4 - d3) + (d5 - d6))
        return B + w * (C - B), [S[1], S[2]], [1 - w, w]
    den = va + vb + vc
    if abs(den) < _EPS:  # degenerate triangle: best edge
        return min((_seg([S[i], S[j]]) for i, j in ((0, 1), (0, 2), (1, 2))), key=lambda r: float(r[0] @ r[0]))
    v, w = vb / den, vc / den
    return A + ab * v + ac * w, S, [1 - v - w, v, w]


def _tet(S):
    P = [s[0] for s in S]
    best, inside = None, True
    for i, j, k, l in ((0, 1, 2, 3), (0, 2, 3, 1), (0, 3, 1, 2), (1, 3, 2, 0)):
        n = _cross(P[j] - P[i], P[k] - P[i])
        so, sd = -float(n @ P[i]), float(n @ (P[l] - P[i]))
        if so * sd < 0 or abs(sd) < _EPS:  # origin on the other side of face ijk from l
            inside = False
            r = _tri([S[i], S[j], S[k]])
            if best is None or float(r[0] @ r[0]) < float(best[0] @ best[0]):
                best = r
    if inside:
        return None, S, None
    return best


def _support(sa, Ra, ta, sb, Rb, tb, d):
    a = Ra @ sa.support(Ra.T @ d) + ta
    b = Rb @ sb.support(Rb.T @ -d) + tb
    return (a - b, a, b)


def _gjk(sa, Ra, ta, sb, Rb, tb):
    """Distance between the cores. Returns (dist, pA, pB, simplex); simplex is not None on overlap."""
    d = (ta - tb)
    if float(d @ d) < _EPS:
        d = np.array([1.0, 0.0, 0.0])
    S = [_support(sa, Ra, ta, sb, Rb, tb, -d)]
    v = S[0][0]
    lam = [1.0]
    for _ in range(_MAX_ITERS):
        vv = float(v @ v)
        if vv < 1e-20:
            return 0.0, None, None, S
        w = _support(sa, Ra, ta, sb, Rb, tb, -v)
        if vv - float(v @ w[0]) <= _GJK_TOL * math.sqrt(vv) or any(np.array_equal(w[0], s[0]) for s in S):
            break
        v_new, S_new, lam_new = _closest_on_simplex(S + [w])
        if v_new is None:
            return 0.0, None, None, S + [w]
        if float(v_new @ v_new) >= vv - 1e-24:  # no progress
            break
        v, S, lam = v_new, S_new, lam_new
    pa = sum(l * s[1] for l, s in zip(lam, S))
    pb = sum(l * s[2] for l, s in zip(lam, S))
    return math.sqrt(float(v @ v)), pa, pb, None


def _epa(sa, Ra, ta, sb, Rb, tb, S):
    """Penetration depth from a simplex containing the origin. Returns (depth, pA, pB, normal o1->o2)."""
    sup = lambda d: _support(sa, Ra, ta, sb, Rb, tb, d)  # noqa: E731
    S = list(S)
    # grow the simplex to a tetrahedron that encloses the origin
    if len(S) == 1:
        S.append(sup(-S[0][0]) if float(S[0][0] @ S[0][0]) > _EPS else sup(np.array([1.0, 0, 0])))
    if len(S) == 2:
        ab = S[1][0] - S[0][0]
        e = np.eye(3)[int(np.argmin(np.abs(ab)))]
        n = _cross(ab, e)
        for d in (n, -n, _cross(ab, n), -_cross(ab, n)):
            w = sup(d)
            if float(_norm(_cross(w[0] - S[0][0], ab))) > 1e-12:
                S.append(w)
                break
    if len(S) == 3:
        n = _cross(S[1][0] - S[0][0], S[2][0] - S[0][0])
        w = sup(n)
        if abs(float(n @ (w[0] - S[0][0]))) < 1e-15:
            w = sup(-n)
        S.append(w)
    verts = S[:4]
    if float(_cross(verts[1][0] - verts[0][0], verts[2][0] - verts[0][0]) @ (verts[3][0] - verts[0][0])) > 0:
        verts[1], verts[2] = verts[2], verts[1]
    # faces (i, j, k) with outward normals (counter-clockwise seen from outside)
    faces = [(0, 1, 2), (0, 3, 1), (0, 2, 3), (1, 3, 2)]

    def face_info(f):
        A, B, C = verts[f[0]][0], verts[f[1]][0], verts[f[2]][0]
        n = _cross(B - A, C - A)
        ln = float(_norm(n))
        if ln < 1e-18:
            return None
        n = n / ln
        dist = float(n @ A)
        if dist < 0:  # origin outside / on the wrong side: flip (only possible on degenerate starts)
            n, dist = -n, -dist
        return n, dist

    info = {f: face_info(f) for f in faces}
    best = None
    for _ in range(_MAX_ITERS):
        cand = [(i[1], f, i[0]) for f, i in info.items() if i is not None]
        if not cand:
            break
        dist, f, n = min(cand, key=lambda c: c[0])
        best = (dist, f, n)
        w = sup(n)
        if float(n @ w[0]) - dist < _EPA_TOL:
            break
        verts.append(w)
        wi = len(verts) - 1
        visible = [g for g in info if info[g] is not None and float(info[g][0] @ (w[0] - verts[g[0]][0])) > 0]
        if not visible:
            break
        edges = {}
        for g in visible:
            for e in ((g[0], g[1]), (g[1], g[2]), (g[2], g[0])):
                if (e[1], e[0]) in edges:
                    del edges[(e[1], e[0])]
                else:
                    edges[e] = True
            del info[g]
        for a, b in edges:
            g = (a, b, wi)
            info[g] = face_info(g)
    dist, f, n = best
    # barycentric of the projection of the origin on face f
    A, B, C = (verts[i] for i in f)
    p = dist * n
    v0, v1, v2 = B[0] - A[0], C[0] - A[0], p - A[0]
    d00, d01, d11 = float(v0 @ v0), float(v0 @ v1), float(v1 @ v1)
    d20, d21 = float(v2 @ v0), float(v2 @ v1)
    den = d00 * d11 - d01 * d01
    if abs(den) < 1e-30:
        l1 = l2 = 1.0 / 3
    else:
        l1 = (d11 * d20 - d01 * d21) / den
        l2 = (d00 * d21 - d01 * d20) / den
    l0 = 1.0 - l1 - l2
    pa = l0 * A[1] + l1 * B[1] + l2 * C[1]
    pb = l0 * A[2] + l1 * B[2] + l2 * C[2]
    return dist, pa, pb, n


def distance(g1, t1, g2, t2, req=None, res=None):  # noqa: ARG001 - coal signature
    """Signed distance [m] between two shapes; fills ``res`` like coal (witness points, normal o1->o2)."""
    Ra, ta, Rb, tb = t1.getRotation(), t1.getTranslation(), t2.getRotation(), t2.getTranslation()
    ra = getattr(g1, "radius", 0.0)
    rb = getattr(g2, "radius", 0.0)
    d, pa, pb, S = _gjk(g1, Ra, ta, g2, Rb, tb)
    if S is None and d > 1e-15:
        n = (pb - pa) / d
        pa, pb = pa + ra * n, pb - rb * n
        d = d - ra - rb
    else:
        depth, pa, pb, n = _epa(g1, Ra, ta, g2, Rb, tb, S if S is not None else [_support(g1, Ra, ta, g2, Rb, tb, np.array([1.0, 0, 0]))])
        pa, pb = pa + ra * n, pb - rb * n
        d = -depth - ra - rb
    if res is not None:
        res.min_distance = d
        res._p1, res._p2, res.normal = pa, pb, n
    return d


numpy_coal = types.ModuleType("reachy_mini_safeshell._core._coal.numpy_coal")
for _n in ("Transform3s", "StdVec_Vec3s", "Convex", "Sphere", "Capsule", "MeshLoader", "DistanceRequest",
           "DistanceResult", "distance", "read_stl"):
    setattr(numpy_coal, _n, globals()[_n])


def _select():
    if os.environ.get("REACHY_SAFESHELL_BACKEND", "").lower() == "numpy":
        return numpy_coal, "numpy"
    try:
        import coal as _c

        return _c, "coal"
    except ImportError:
        return numpy_coal, "numpy"


coal, BACKEND = _select()
del sys

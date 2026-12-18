"""Collision geometry profiles (head and shell convex pieces) and geometry pinning.

A profile holds:

* the head pieces, placed in the ``xl_330`` link frame (the head link);
* the shell pieces, placed in the ``body_down_3dprint`` link frame (turns with the body);
* two kinematic constants: ``T_bd0`` (shell frame in the body frame) and ``T_head_xl`` (``xl_330``
  in the SDK head frame), plus the head z offset used by the SDK;
* a pin: a SHA-256 over the mesh bytes, the placements and the constants, and the reachy_mini version
  the profile was built from.

Profiles are pluggable. ``pollen-coarse`` is built in: Pollen's coarse convex decomposition shipped in
``descriptions/reachy_mini/urdf/assets/collision/coarse`` (one head hull, seven shell blocks), placed as
in the commented-out block of ``robot_simple_collision.urdf``. ``rim60`` is the refined model of ticket A1b
(geometry/README.md): 60 convex pieces of Pollen's visual shell near the rim and the exact hull of Pollen's
visual head parts. It is not the default yet. Other profiles can be registered with
``register_profile`` or loaded from a directory holding a ``profile.json`` manifest (see ``load_manifest``).
"""

from __future__ import annotations

import hashlib
import json
import math
import os
from dataclasses import dataclass, field
from typing import Callable

import numpy as np

# Constant transforms of reachy_mini 1.15.1 / 1.16.0 (identical URDF), extracted from the URDF with
# Placo/pinocchio at the zero configuration (tests/test_golden.py checks them against the URDF).
T_BD0 = np.array([
    [-3.673205103638111e-06, 0.999999999993254, 3.7403247506285933e-16, -2.45997e-07],
    [-0.999999999993254, -3.673205103638111e-06, -1.7763613739099805e-15, 6.93889e-18],
    [-1.7763600000000003e-15, -3.7403900000000004e-16, 1.0, 0.0348],
    [0.0, 0.0, 0.0, 1.0]])
T_HEAD_XL = np.array([
    [0.4821578608305457, -0.7067890653204325, -0.5176610999319742, 0.020648186722822436],
    [0.17664703625971537, -0.5003124359757886, 0.8476339369023818, -0.021763696061853435],
    [-0.8580906839139851, -0.5001366648741535, -0.1163773802273768, -8.95792011124108e-08],
    [0.0, 0.0, 0.0, 1.0]])
HEAD_Z_OFFSET = 0.177  # assets/kinematics_data.json "head_z_offset"


def urdf_T(xyz, rpy) -> np.ndarray:
    """URDF origin (xyz, fixed-axis rpy) -> 4x4."""
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    T = np.eye(4)
    T[:3, :3] = [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                 [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                 [-sp, cp * sr, cp * cr]]
    T[:3, 3] = xyz
    return T


@dataclass
class Piece:
    name: str
    mesh_path: str
    T: np.ndarray  # placement of the mesh in its link frame
    convex: object = None  # coal.Convex
    vertices: np.ndarray = None  # hull vertices in the link frame [m]
    center: np.ndarray = None  # bounding sphere in the link frame
    radius: float = 0.0
    sources: list | None = None  # all mesh files the piece is built from (hashed), when more than one


@dataclass
class GeometryProfile:
    name: str
    head: list[Piece]
    shell: list[Piece]
    T_bd0: np.ndarray = field(default_factory=lambda: T_BD0.copy())
    T_head_xl: np.ndarray = field(default_factory=lambda: T_HEAD_XL.copy())
    head_z_offset: float = HEAD_Z_OFFSET
    reachy_mini_version: str | None = None
    sha256: str = ""
    description: str = ""

    @property
    def pin(self) -> dict:
        return {"profile": self.name, "sha256": self.sha256, "reachy_mini": self.reachy_mini_version}

    def head_radius_m(self) -> float:
        """Max distance from the SDK head origin to any head vertex (for displacement bounds)."""
        r = 0.0
        for p in self.head:
            T = self.T_head_xl @ p.T  # include the piece placement (pollen-coarse has a non-identity p.T)
            v = (T[:3, :3] @ p.vertices.T).T + T[:3, 3]
            r = max(r, float(np.linalg.norm(v, axis=1).max()))
        return r


def _load_convex(path: str, T: np.ndarray, name: str) -> Piece:
    from ._coal import coal

    loader = coal.MeshLoader()
    bvh = loader.load(path, np.ones(3))
    bvh.buildConvexHull(True, "Qt")
    cv = bvh.convex
    v = np.asarray(cv.points())
    vl = (T[:3, :3] @ v.T).T + T[:3, 3]
    c = 0.5 * (vl.min(0) + vl.max(0))
    return Piece(name=name, mesh_path=path, T=np.asarray(T, float), convex=cv, vertices=v, center=c,
                 radius=float(np.linalg.norm(vl - c, axis=1).max()))


def _hash(profile: GeometryProfile) -> str:
    h = hashlib.sha256()
    for role, pieces in (("head", profile.head), ("shell", profile.shell)):
        for p in pieces:
            h.update(f"{role}:{p.name}".encode())
            for src in (p.sources or [p.mesh_path]):
                with open(src, "rb") as f:
                    h.update(hashlib.sha256(f.read()).digest())
            h.update(np.round(p.T, 9).tobytes())
    for M in (profile.T_bd0, profile.T_head_xl):
        h.update(np.round(M, 9).tobytes())
    h.update(f"{profile.head_z_offset:.6f}".encode())
    return h.hexdigest()


def _reachy_version() -> str | None:
    try:
        import importlib.metadata as md

        return md.version("reachy_mini")
    except Exception:
        return None


def _finish(profile: GeometryProfile) -> GeometryProfile:
    profile.sha256 = _hash(profile)
    return profile


# ------------------------------------------------------------------------------- built-in profile
SHELL_PIECES = ["front_0", "front_1", "front_2", "back_0", "back_1", "back_2", "back_3"]


def pollen_coarse() -> GeometryProfile:
    import reachy_mini

    coarse = os.path.join(os.path.dirname(reachy_mini.__file__),
                          "descriptions/reachy_mini/urdf/assets/collision/coarse")
    T_shell = urdf_T([0, 0, 0.195], [5.72119e-18, 0, -3.14159])
    T_head = urdf_T([-0.0535717, -0.0190178, 0.0256147], [1.79194, -1.01151, -1.23139])
    shell = [_load_convex(os.path.join(coarse, f"body_top_3dprint_collider_{s}.stl"), T_shell, s)
             for s in SHELL_PIECES]
    head = [_load_convex(os.path.join(coarse, "head_one_3dprint_collider_0.stl"), T_head, "head")]
    return _finish(GeometryProfile(
        name="pollen-coarse", head=head, shell=shell, reachy_mini_version=_reachy_version(),
        description="Pollen's coarse convex decomposition (1 head hull, 7 shell blocks), "
                    "placement from the commented-out block of robot_simple_collision.urdf"))


# Pollen's visual head parts that form the outside of the head, all placed with the head visual origin
HEAD_PARTS = ["head_front_3dprint", "head_back_3dprint", "head_mic_3dprint", "glasses_dolder_3dprint",
              "antenna_holder_l_3dprint", "antenna_holder_r_3dprint", "lens_cap_d30_3dprint", "lens_cap_d40_3dprint"]
T_HEAD_VISUAL = urdf_T([-0.0535717, -0.0190178, 0.0256147], [1.79194, -1.01151, -1.23139])


def _read_stl_vertices(path: str) -> np.ndarray:
    from ._coal import coal

    bvh = coal.MeshLoader().load(path, np.ones(3))
    return np.array(bvh.vertices(), dtype=float)


def exact_head_hull() -> Piece:
    """Exact convex hull of Pollen's visual head parts (never smaller than the real head), xl_330 frame."""
    from ._coal import coal
    import reachy_mini

    assets = os.path.join(os.path.dirname(reachy_mini.__file__), "descriptions/reachy_mini/urdf/assets")
    paths = [os.path.join(assets, f"{n}.stl") for n in HEAD_PARTS]
    V = np.vstack([_read_stl_vertices(p) for p in paths])
    V = (T_HEAD_VISUAL[:3, :3] @ V.T).T + T_HEAD_VISUAL[:3, 3]
    pts = coal.StdVec_Vec3s()
    for p in V:
        pts.append(np.asarray(p, dtype=float))
    cv = coal.Convex.convexHull(pts, True, "Qt")
    v = np.asarray(cv.points())
    c = 0.5 * (v.min(0) + v.max(0))
    return Piece(name="head_hull", mesh_path=paths[0], T=np.eye(4), convex=cv, vertices=v, center=c,
                 radius=float(np.linalg.norm(v - c, axis=1).max()), sources=paths)


def geometry_dir() -> str | None:
    """A directory holding the study's reference pieces (``shell_rim_60/``), set with
    ``REACHY_SAFESHELL_REFERENCE_GEOMETRY``; None when unset (the pieces are then built in the user cache)."""
    return os.environ.get("REACHY_SAFESHELL_REFERENCE_GEOMETRY") or None


def rim60() -> GeometryProfile:
    """Refined rim geometry (A1b, geometry/README.md): 60 convex pieces from a CoACD decomposition of
    Pollen's visual shell (body_down frame, metres), and the exact hull of Pollen's visual head parts."""
    import glob

    from .build_geometry import rim60_pieces_dir

    # the study's reference pieces when REACHY_SAFESHELL_REFERENCE_GEOMETRY is set, else the pieces built from the installed reachy_mini meshes
    # in the user cache (reachy_mini_safeshell._core.build_geometry; no mesh ships with the package)
    pieces = str(rim60_pieces_dir())
    files_ = sorted(glob.glob(os.path.join(pieces, "piece_*.stl")))
    if not files_:
        raise FileNotFoundError(f"no rim60 pieces in {pieces}")
    shell = [_load_convex(f, np.eye(4), os.path.basename(f)[:-4]) for f in files_]
    return _finish(GeometryProfile(
        name="rim60", head=[exact_head_hull()], shell=shell, reachy_mini_version=_reachy_version(),
        description="60 convex rim pieces of Pollen's visual shell (CoACD) + exact hull of Pollen's visual head"))


def load_manifest(path: str) -> GeometryProfile:
    """Load a profile from a directory (or file) with a ``profile.json`` manifest::

        {"name": "rim-refined",
         "description": "...",
         "head":  [{"name": "head", "mesh": "head_0.stl", "xyz": [..], "rpy": [..]}],
         "shell": [{"name": "rim_00", "mesh": "rim_00.stl", "xyz": [..], "rpy": [..]}]}

    Mesh paths are relative to the manifest. ``head`` meshes are placed in the ``xl_330`` frame and
    ``shell`` meshes in the ``body_down_3dprint`` frame, both with a URDF-style origin (default: identity).
    Every mesh is replaced by its convex hull. Omitting ``head`` reuses the pollen-coarse head hull.
    """
    mf = os.path.join(path, "profile.json") if os.path.isdir(path) else path
    base = os.path.dirname(os.path.abspath(mf))
    spec = json.load(open(mf))

    def pieces(items):
        return [_load_convex(os.path.join(base, it["mesh"]), urdf_T(it.get("xyz", [0, 0, 0]), it.get("rpy", [0, 0, 0])),
                             it.get("name", os.path.splitext(it["mesh"])[0])) for it in items]

    head = pieces(spec["head"]) if spec.get("head") else pollen_coarse().head
    return _finish(GeometryProfile(name=spec["name"], head=head, shell=pieces(spec["shell"]),
                                   reachy_mini_version=_reachy_version(), description=spec.get("description", "")))


_REGISTRY: dict[str, Callable[[], GeometryProfile]] = {"pollen-coarse": pollen_coarse, "rim60": rim60}
_CACHE: dict[str, GeometryProfile] = {}


def register_profile(name: str, factory: Callable[[], GeometryProfile]) -> None:
    _REGISTRY[name] = factory
    _CACHE.pop(name, None)


def available_profiles() -> list[str]:
    return sorted(_REGISTRY)


def get_profile(spec: str | GeometryProfile = "pollen-coarse") -> GeometryProfile:
    """A registered profile name, a GeometryProfile, or a path to a profile directory / manifest."""
    if isinstance(spec, GeometryProfile):
        return spec
    if spec in _REGISTRY:
        if spec not in _CACHE:
            _CACHE[spec] = _REGISTRY[spec]()
        return _CACHE[spec]
    if os.path.exists(spec):
        return load_manifest(spec)
    raise KeyError(f"unknown geometry profile {spec!r}; registered: {available_profiles()}")

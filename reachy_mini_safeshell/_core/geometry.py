"""Collision geometry profiles (head and shell convex pieces) and geometry pinning.

A profile lists, per piece, the STL meshes it is the convex hull of and their placement: head pieces in the
``xl_330`` link frame, shell pieces in the ``body_down_3dprint`` link frame (turns with the body), with two
kinematic constants (``T_bd0``: the shell frame in the body frame; ``T_head_xl``: ``xl_330`` in the SDK head frame)
and the head z offset. The hulls are computed by the Rust extension. A pin (SHA-256 over the mesh bytes, the
placements and the constants, and the reachy_mini version) identifies the geometry a result was computed with.

Built in: ``rim60`` (60 convex pieces of Pollen's visual shell near the rim, built once by
``safeshell-build-geometry``, and the exact hull of Pollen's visual head parts) and ``pollen-coarse`` (Pollen's
coarse convex decomposition shipped in reachy_mini). Other profiles: ``register_profile`` or a directory with a
``profile.json`` manifest (``load_manifest``).
"""

from __future__ import annotations

import hashlib
import json
import math
import os
from dataclasses import dataclass, field
from typing import Callable

import numpy as np

from ._cache import reachy_mini_dir
from ._ext import native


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
    sources: list  # STL files the piece is the convex hull of
    T: np.ndarray  # placement in its link frame


@dataclass
class GeometryProfile:
    name: str
    head: list[Piece]
    shell: list[Piece]
    T_bd0: np.ndarray
    T_head_xl: np.ndarray
    head_z_offset: float
    reachy_mini_version: str | None = None
    sha256: str = ""
    description: str = ""
    _native: object = field(default=None, repr=False)

    @property
    def pin(self) -> dict:
        return {"profile": self.name, "sha256": self.sha256, "reachy_mini": self.reachy_mini_version}

    def native(self):
        """A fresh ``_native.Geometry`` of this profile (its own query state; the hulls are computed once)."""
        if self._native is None:
            spec = lambda ps: [(p.name, [str(s) for s in p.sources], np.ascontiguousarray(p.T, float)) for p in ps]  # noqa: E731
            self._native = native.Geometry(self.name, spec(self.head), spec(self.shell),
                                           np.ascontiguousarray(self.T_bd0, float),
                                           np.ascontiguousarray(self.T_head_xl, float), float(self.head_z_offset))
        return self._native.copy()

    def head_radius_m(self) -> float:
        """Max distance from the SDK head origin to any head point (for displacement bounds)."""
        if self._native is None:
            self.native()
        return self._native.head_radius_mm * 1e-3

    @property
    def piece_names(self) -> list[str]:
        return [p.name for p in self.shell]


def _hash(profile: GeometryProfile) -> str:
    h = hashlib.sha256()
    for role, pieces in (("head", profile.head), ("shell", profile.shell)):
        for p in pieces:
            h.update(f"{role}:{p.name}".encode())
            for src in p.sources:
                with open(src, "rb") as f:
                    h.update(hashlib.sha256(f.read()).digest())
            h.update(np.round(np.asarray(p.T, float), 9).tobytes())
    for M in (profile.T_bd0, profile.T_head_xl):
        h.update(np.round(np.asarray(M, float), 9).tobytes())
    h.update(f"{profile.head_z_offset:.6f}".encode())
    return h.hexdigest()


def _reachy_version() -> str | None:
    try:
        import importlib.metadata as md

        return md.version("reachy_mini")
    except Exception:
        return None


def _from_spec(spec, description: str) -> GeometryProfile:
    name, head, shell, t_bd0, t_head_xl, z = spec
    pieces = lambda ps: [Piece(n, list(src), np.array(T, float)) for n, src, T in ps]  # noqa: E731
    p = GeometryProfile(name, pieces(head), pieces(shell), np.array(t_bd0, float), np.array(t_head_xl, float), float(z),
                        _reachy_version(), description=description)
    p.sha256 = _hash(p)
    return p


def pollen_coarse() -> GeometryProfile:
    return _from_spec(native.profile_spec("pollen-coarse", str(reachy_mini_dir())),
                      "Pollen's coarse convex decomposition (1 head hull, 7 shell blocks), placement from the "
                      "commented-out block of robot_simple_collision.urdf")


def pollen_fine() -> GeometryProfile:
    return _from_spec(native.profile_spec("pollen-fine", str(reachy_mini_dir())),
                      "Pollen's fine convex shell blocks, as shipped, and the exact hull of Pollen's visual head parts")


def geometry_dir() -> str | None:
    """A directory holding the study's reference pieces (``shell_rim_60/``), set with
    ``REACHY_SAFESHELL_REFERENCE_GEOMETRY``; None when unset (the pieces are then built in the user cache)."""
    return os.environ.get("REACHY_SAFESHELL_REFERENCE_GEOMETRY") or None


def rim60() -> GeometryProfile:
    """Refined rim geometry: the convex pieces of Pollen's visual shell built by ``safeshell-build-geometry``
    (or the study's reference pieces) and the exact hull of Pollen's visual head parts. Raises GeometryNotBuilt
    with the build command when the pieces are missing."""
    from .build_geometry import rim60_pieces_dir

    return _from_spec(native.profile_spec("rim60", str(reachy_mini_dir()), str(rim60_pieces_dir())),
                      "convex rim pieces of Pollen's visual shell (CoACD) + exact hull of Pollen's visual head")


def load_manifest(path: str) -> GeometryProfile:
    """Load a profile from a directory (or file) with a ``profile.json`` manifest::

        {"name": "rim-refined",
         "description": "...",
         "head":  [{"name": "head", "mesh": "head_0.stl", "xyz": [..], "rpy": [..]}],
         "shell": [{"name": "rim_00", "mesh": "rim_00.stl", "xyz": [..], "rpy": [..]}]}

    Mesh paths are relative to the manifest. ``head`` meshes are placed in the ``xl_330`` frame and ``shell`` meshes
    in the ``body_down_3dprint`` frame, both with a URDF-style origin (default: identity). Every mesh is replaced by
    its convex hull. Omitting ``head`` reuses the pollen-coarse head hull. One head piece.
    """
    mf = os.path.join(path, "profile.json") if os.path.isdir(path) else path
    base = os.path.dirname(os.path.abspath(mf))
    spec = json.load(open(mf))
    ref = pollen_coarse()

    def pieces(items):
        return [Piece(it.get("name", os.path.splitext(it["mesh"])[0]), [os.path.join(base, it["mesh"])],
                      urdf_T(it.get("xyz", [0, 0, 0]), it.get("rpy", [0, 0, 0]))) for it in items]

    p = GeometryProfile(spec["name"], pieces(spec["head"]) if spec.get("head") else ref.head, pieces(spec["shell"]),
                        ref.T_bd0, ref.T_head_xl, ref.head_z_offset, _reachy_version(),
                        description=spec.get("description", ""))
    p.sha256 = _hash(p)
    return p


_REGISTRY: dict[str, Callable[[], GeometryProfile]] = {"pollen-coarse": pollen_coarse, "pollen-fine": pollen_fine,
                                                       "rim60": rim60}
_CACHE: dict[str, GeometryProfile] = {}


def register_profile(name: str, factory: Callable[[], GeometryProfile]) -> None:
    _REGISTRY[name] = factory
    _CACHE.pop(name, None)


def available_profiles() -> list[str]:
    return sorted(_REGISTRY)


def get_profile(spec: str | GeometryProfile = "rim60") -> GeometryProfile:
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

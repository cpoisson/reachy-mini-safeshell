"""Build the ``rim60`` shell pieces from the meshes of the installed ``reachy_mini`` package.

    python -m reachy_mini_safeshell.build_geometry          # or: python -m reachy_mini_safeshell._core.build_geometry
    python -m reachy_mini_safeshell.build_geometry --force  # rebuild

No mesh is shipped with this package. The refined shell model (ticket A1b of the study,
``geometry/README.md`` there) is rebuilt on the user's machine from Pollen's visual shell ``body_top_3dprint.stl``:
the shell is made watertight, cut 65 mm above the shell origin, decomposed with CoACD (threshold 0.02,
seed 0) and every piece is replaced by its convex hull. The pieces go to the user cache directory. The exact
head hull needs no build: it is computed from the head meshes at load time.

The build needs the ``geometry`` extra (``pip install "reachy-mini-safeshell[geometry]"``: coacd, trimesh,
mapbox-earcut) and takes 5-10 s. CoACD has no wheel for macOS x86_64; there, copy a cache directory built
on another machine, or use ``geometry="pollen-coarse"``.

**Verification.** CoACD's output depends on its version and on the triangulation of the cut, so a rebuild
does not give the study's pieces byte for byte. Two checks are run instead and stored in ``build.json``:

1. the SHA-256 of the source meshes equals the study's (reachy_mini 1.15.1 and 1.16.0 ship the same files);
2. the clearance of the rebuilt model on 400 fixed probe poses near the rim (``data/rim60_reference.json``)
   is within ``PROBE_TOL_MM`` of the study's reference pieces.

A build that fails a check is kept but flagged ``verified: false`` and is not used unless
``REACHY_SAFESHELL_ALLOW_UNVERIFIED=1`` is set.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import shutil
import sys
import time
from importlib import resources
from pathlib import Path

import numpy as np

from ._cache import cache_dir, reachy_mini_assets

PARAMS = dict(z_low_m=0.065, threshold=0.02, preprocess_mode="off", resolution=2000, mcts_iterations=150,
              merge=True, decimate=False, max_ch_vertex=256, seed=0, cap_engine="earcut")
PROBE_TOL_MM = 0.5  # max |clearance(rebuilt) - clearance(reference)| over the probes
SHELL_MESH = "body_top_3dprint.stl"
T_SHELL_XYZ, T_SHELL_RPY = [0, 0, 0.195], [5.72119e-18, 0, -3.14159]  # body_top_3dprint visual origin


class GeometryNotBuilt(RuntimeError):
    """The rim60 pieces are not in the cache and cannot be built here."""


def reference() -> dict:
    return json.loads(resources.files("reachy_mini_safeshell._core").joinpath("data/rim60_reference.json").read_text())


def _sha(path: Path) -> str:
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def source_hashes() -> dict:
    from .geometry import HEAD_PARTS

    a = reachy_mini_assets()
    return {n: _sha(a / n) for n in [SHELL_MESH] + [f"{h}.stl" for h in HEAD_PARTS]}


def build_dir() -> Path:
    """Cache directory of the rim60 pieces for the installed meshes (keyed by the shell mesh hash)."""
    return cache_dir() / "geometry" / f"rim60-{_sha(reachy_mini_assets() / SHELL_MESH)[:12]}"


def study_dir() -> Path | None:
    """The study's reference pieces, when ``REACHY_SAFESHELL_REFERENCE_GEOMETRY`` points to them."""
    from .geometry import geometry_dir

    g = geometry_dir()
    if g is None:
        return None
    d = Path(g) / "shell_rim_60"
    return d if len(list(d.glob("piece_*.stl"))) == 60 else None


def _band(z_low: float):
    """Watertight rim band of the visual shell (body_down frame, metres): everything above z_low, capped."""
    from collections import Counter

    import trimesh

    from .geometry import urdf_T

    S = trimesh.load(str(reachy_mini_assets() / SHELL_MESH), force="mesh")
    S.apply_transform(urdf_T(T_SHELL_XYZ, T_SHELL_RPY))
    # the 1.15.1 STL has one duplicated face and one sliver triangle at the front rim: remove them
    S.merge_vertices()
    S.update_faces(S.unique_faces())
    S.remove_unreferenced_vertices()
    c = Counter(map(tuple, S.edges_sorted))
    bad = {v for e, n in c.items() if n != 2 for v in e}
    if bad:
        S.update_faces(~np.array([set(f) <= bad for f in S.faces]))
        S.remove_unreferenced_vertices()
    trimesh.repair.fix_normals(S)
    if not (S.is_watertight and S.volume > 0):
        raise RuntimeError("the visual shell mesh could not be made watertight (unexpected reachy_mini meshes)")
    B = S.slice_plane([0, 0, z_low], [0, 0, 1], cap=True, engine=PARAMS["cap_engine"])
    B.merge_vertices()
    if not (B.is_watertight and B.volume > 0):
        raise RuntimeError("the rim band is not watertight")
    return B


def probe_clearances(pieces_dir: Path, probes: list | None = None) -> np.ndarray:
    """Clearance [mm] of the rim60 model built from ``pieces_dir`` at the probe poses (body frame)."""
    from .envelope import Envelope
    from .frames import pose_from_xyzrpy
    from .geometry import GeometryProfile, _finish, _load_convex, exact_head_hull

    probes = probes if probes is not None else reference()["probes"]
    files = sorted(Path(pieces_dir).glob("piece_*.stl"))
    shell = [_load_convex(str(f), np.eye(4), f.stem) for f in files]
    prof = _finish(GeometryProfile(name="rim60-candidate", head=[exact_head_hull()], shell=shell))
    env = Envelope(prof)
    return np.array([env.clearance_body(pose_from_xyzrpy(*p["pose"]), witness=False) for p in probes])


def verify(pieces_dir: Path) -> dict:
    ref = reference()
    src = source_hashes()
    src_ok = all(src.get(k) == v for k, v in ref["sources"].items())
    c = probe_clearances(pieces_dir, ref["probes"])
    d = np.abs(c - np.array([p["clearance_mm"] for p in ref["probes"]]))
    probe_ok = bool(np.all(np.isfinite(d)) and d.max() <= PROBE_TOL_MM)
    return dict(verified=bool(src_ok and probe_ok), sources_match=src_ok, probes=len(d),
                probe_max_abs_diff_mm=float(d.max()), probe_mean_abs_diff_mm=float(d.mean()),
                probe_tolerance_mm=PROBE_TOL_MM)


def build(force: bool = False, quiet: bool = False) -> Path:
    """Build (or reuse) the rim60 pieces in the cache. Returns the directory."""
    out = build_dir()
    meta = out / "build.json"
    if meta.exists() and not force:
        return out
    try:
        import coacd
        import mapbox_earcut  # noqa: F401 - trimesh's cap triangulation
        import rtree  # noqa: F401 - trimesh's plane slicing
        import shapely  # noqa: F401
        import trimesh
    except ImportError as e:
        raise GeometryNotBuilt(
            "building the rim60 geometry needs the 'geometry' extra: pip install \"reachy-mini-safeshell[geometry]\" "
            f"({e}). CoACD has no wheel for macOS x86_64; there, copy a cache built elsewhere or use "
            "geometry='pollen-coarse'.") from e
    say = (lambda *a: None) if quiet else (lambda *a: print(*a, file=sys.stderr))
    say(f"reachy-mini-safeshell: building the rim60 shell pieces from the reachy_mini meshes into {out} ...")
    t0 = time.time()
    M = _band(PARAMS["z_low_m"])
    coacd.set_log_level("error")
    parts = coacd.run_coacd(coacd.Mesh(np.asarray(M.vertices), np.asarray(M.faces)), threshold=PARAMS["threshold"],
                            preprocess_mode=PARAMS["preprocess_mode"], resolution=PARAMS["resolution"],
                            mcts_iterations=PARAMS["mcts_iterations"], merge=PARAMS["merge"],
                            decimate=PARAMS["decimate"], max_ch_vertex=PARAMS["max_ch_vertex"], seed=PARAMS["seed"])
    # a build directory of its own per process (concurrent builds never share it), moved in place at the end
    import tempfile

    out.parent.mkdir(parents=True, exist_ok=True)
    tmp = Path(tempfile.mkdtemp(dir=out.parent, prefix=out.name + ".tmp-"))
    h = hashlib.sha256()
    for i, (v, f) in enumerate(parts):
        hull = trimesh.Trimesh(v, f).convex_hull
        if not (hull.is_watertight and hull.is_convex):
            raise RuntimeError(f"piece {i} is not a closed convex hull")
        hull.export(str(tmp / f"piece_{i:02d}.stl"))
        V = np.round(np.asarray(hull.vertices), 7)
        h.update(V[np.lexsort(V.T)].tobytes())
    t_build = time.time() - t0
    info = verify(tmp)
    import importlib.metadata as md

    info.update(pieces=len(parts), pieces_sha256=h.hexdigest(), build_s=round(t_build, 2), params=PARAMS,
                coacd=md.version("coacd"), trimesh=trimesh.__version__, reachy_mini=md.version("reachy_mini"),
                sources=source_hashes(), built_at=time.strftime("%Y-%m-%dT%H:%M:%S"))
    (tmp / "build.json").write_text(json.dumps(info, indent=1))
    shutil.rmtree(out, ignore_errors=True)
    try:
        os.replace(tmp, out)
    except OSError:  # another process installed its build meanwhile: keep it
        shutil.rmtree(tmp, ignore_errors=True)
    say(f"  {len(parts)} pieces in {t_build:.1f} s; probe clearance vs the study's reference: max "
        f"{info['probe_max_abs_diff_mm']:.2f} mm, mean {info['probe_mean_abs_diff_mm']:.3f} mm -> "
        + ("verified" if info["verified"] else "NOT verified"))
    return out


def rim60_pieces_dir(auto_build: bool = True) -> Path:
    """Where the rim60 pieces are: the study's reference pieces when set, else the cache (built now if possible)."""
    d = study_dir()
    if d is not None:
        return d
    out = build_dir()
    if not (out / "build.json").exists():
        if not auto_build:
            raise GeometryNotBuilt("rim60 geometry not built; run: python -m reachy_mini_safeshell.build_geometry")
        try:
            build()
        except GeometryNotBuilt:
            raise
        except Exception as e:  # noqa: BLE001 - any build failure: report it and let the caller fall back
            raise GeometryNotBuilt(f"building the rim60 geometry failed: {type(e).__name__}: {e}") from e
    info = json.loads((out / "build.json").read_text())
    if not info.get("verified") and os.environ.get("REACHY_SAFESHELL_ALLOW_UNVERIFIED") != "1":
        raise GeometryNotBuilt(f"the rim60 build in {out} did not pass verification (see build.json); "
                               "set REACHY_SAFESHELL_ALLOW_UNVERIFIED=1 to use it anyway")
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="python -m reachy_mini_safeshell.build_geometry", description=__doc__.split("\n\n")[0])
    ap.add_argument("--force", action="store_true", help="rebuild even if the cache holds a build")
    ap.add_argument("--verify-only", action="store_true", help="only re-run the verification of the cached build")
    a = ap.parse_args(argv)
    try:
        if a.verify_only:
            info = verify(build_dir())
            print(json.dumps(info, indent=1))
            return 0 if info.get("verified") else 1
        out = build(force=a.force)
    except GeometryNotBuilt as e:
        print(f"error: {e}", file=sys.stderr)
        return 2
    info = json.loads((out / "build.json").read_text())
    print(json.dumps({k: info[k] for k in ("verified", "pieces", "build_s", "probe_max_abs_diff_mm",
                                            "probe_mean_abs_diff_mm", "sources_match")}, indent=1))
    print(out)
    return 0 if info["verified"] else 1


if __name__ == "__main__":
    sys.exit(main())

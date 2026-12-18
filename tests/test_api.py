"""Public API of the package (D1a): protect, check, SafePoseFilter, the alias package, the distance backends,
the geometry build verification and the fallback when rim60 is not built."""

import importlib.util
import os
import sys
import warnings

import numpy as np
import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
os.environ.setdefault("HF_HUB_OFFLINE", "1")

import reachy_mini_safeshell as safeshell  # noqa: E402
from reachy_mini_safeshell._core import geometry  # noqa: E402
from reachy_mini_safeshell._core._coal import numpy_coal as nc  # noqa: E402


def _dataset():
    from reachy_mini_safeshell._core.moves import load_move

    try:
        load_move("curious1")
    except Exception:  # noqa: BLE001
        pytest.skip("emotions dataset not available")


@pytest.fixture
def cache(tmp_path, monkeypatch):
    monkeypatch.setenv("REACHY_SAFESHELL_CACHE", str(tmp_path))
    return tmp_path


def test_check_stays_callable_after_importing_the_cli_module():
    import reachy_mini_safeshell.check  # noqa: F401

    assert callable(safeshell.check) and hasattr(safeshell.check, "main")
    _dataset()
    assert safeshell.check("curious1").verdict == "OK"


def test_trajectory_is_a_reachy_mini_move():
    """A protected copy can replace a Move an app evaluates per tick: duration and evaluate(t)."""
    t = np.array([0.0, 0.02, 0.04])
    head = np.array([np.eye(4)] * 3)
    head[1, 2, 3] = 0.01
    tr = safeshell.Trajectory("m", "sdk", t, head, np.array([0.0, 0.1, 0.2]), [[0.0, 0.0], [0.2, -0.2], None])
    assert tr.duration == pytest.approx(0.04)
    h, a, b = tr.evaluate(0.01)
    assert h[2, 3] == pytest.approx(0.005) and b == pytest.approx(0.05) and np.allclose(a, [0.1, -0.1])
    h, a, b = tr.evaluate(1.0)  # held after the end
    assert np.allclose(h, head[2]) and b == pytest.approx(0.2) and a is None
    assert np.allclose(tr.evaluate(-1.0)[0], head[0])
    assert len(safeshell.load(tr)) == 3


def test_alias_exports():
    for n in ("protect", "check", "SafePoseFilter", "play", "to_dataset", "load", "Verdict", "Trajectory"):
        assert hasattr(safeshell, n), n
    import reachy_mini_safeshell._core
    import reachy_mini_safeshell._core.check  # noqa: F401

    assert safeshell.__version__ == reachy_mini_safeshell._core.__version__ == "0.1.0"
    assert hasattr(reachy_mini_safeshell._core.check, "main")  # the checker module is not shadowed by the function


def test_filter_v2_config_resolves_to_package_data():
    """The lag models of filter_v2_config.json are package data; a study-style results/<name> maps to data/<name>."""
    from reachy_mini_safeshell._core import filter_v2

    p = filter_v2.load_params()
    for key in ("track_model", "track_model_rods"):
        doc = filter_v2.load_track_model(p[key])
        assert "joints" in doc and "static" in doc
        assert filter_v2.load_track_model("results/" + os.path.basename(p[key])) == doc


def test_numpy_backend_matches_coal():
    coal = pytest.importorskip("coal")
    from scipy.spatial.transform import Rotation

    p = geometry.get_profile("pollen-coarse")
    h = p.head[0]
    hn = nc.Convex(np.asarray(h.convex.points()))
    shell = [(s.convex, nc.Convex(np.asarray(s.convex.points())), s.T) for s in p.shell]
    rng = np.random.default_rng(3)
    pen = 0
    for k in range(600):
        R = Rotation.from_rotvec(rng.normal(size=3) * 0.5).as_matrix()
        t = rng.normal(size=3) * 0.06 + [0, 0, 0.12]
        sc, sn, Ts = shell[k % len(shell)]
        kind = k % 3
        gc, gn = ((h.convex, hn), (coal.Capsule(0.003, 0.05), nc.Capsule(0.003, 0.05)),
                  (coal.Sphere(0.004), nc.Sphere(0.004)))[kind]
        rc, rn = coal.DistanceResult(), nc.DistanceResult()
        dc = coal.distance(gc, coal.Transform3s(R, t), sc, coal.Transform3s(Ts[:3, :3], Ts[:3, 3]), coal.DistanceRequest(), rc)
        dn = nc.distance(gn, nc.Transform3s(R, t), sn, nc.Transform3s(Ts[:3, :3], Ts[:3, 3]), None, rn)
        assert abs(dc - dn) < 2e-6, (k, dc, dn)
        if dc < 0:
            pen += 1
            assert np.linalg.norm(np.asarray(rc.normal) - rn.normal) < 1e-3
    assert pen > 50


def test_reference_probes_reproduce_on_the_study_pieces():
    from reachy_mini_safeshell._core.build_geometry import probe_clearances, reference, source_hashes, study_dir

    if study_dir() is None:
        pytest.skip("the study's reference pieces are not available (REACHY_SAFESHELL_REFERENCE_GEOMETRY)")
    ref = reference()
    assert source_hashes() == ref["sources"]
    c = probe_clearances(study_dir(), ref["probes"])
    assert np.max(np.abs(c - [p["clearance_mm"] for p in ref["probes"]])) < 1e-3


def test_check_and_protect(cache):
    _dataset()
    v = safeshell.check("dying1")
    assert v.verdict == "hits the model" and not v.ok and v.ranges
    assert safeshell.check("curious1").verdict == "OK"
    tr = safeshell.protect("curious1")
    assert tr.meta["filter"] == "v2" and tr.meta["geometry"] == "rim60" and not tr.meta.get("cached")
    again = safeshell.protect("curious1")
    assert again.meta["cached"] and np.allclose(again.head, tr.head) and np.allclose(again.body_yaw, tr.body_yaw)
    assert list((cache / "protected").glob("curious1-*.npz"))
    d = safeshell.to_dataset(tr)
    assert len(d["set_target_data"]) == len(tr) and d["set_target_data"][0]["check_collision"] is False


def test_fallback_without_rim60(cache, monkeypatch):
    _dataset()
    from reachy_mini_safeshell._core import build_geometry

    def missing(auto_build=True):
        raise build_geometry.GeometryNotBuilt("rim60 geometry not built (test)")

    monkeypatch.setattr(build_geometry, "rim60_pieces_dir", missing)
    monkeypatch.setattr(geometry, "_CACHE", {k: v for k, v in geometry._CACHE.items() if k != "rim60"})
    from reachy_mini_safeshell._core import api

    monkeypatch.setattr(api, "_RIM60_MISSING", False)
    with warnings.catch_warnings(record=True) as w:
        warnings.simplefilter("always")
        tr = safeshell.protect("curious1")
    assert tr.meta["geometry"] == "pollen-coarse" and tr.meta["filter"] == "v1"
    assert any("Falling back" in str(x.message) for x in w)


@pytest.mark.parametrize("native", [False, True])
def test_safe_pose_filter_one_tick(native):
    if native:
        pytest.importorskip("reachy_mini_safeshell_native")
    f = safeshell.SafePoseFilter(native=native)
    assert f.backend.startswith("native" if native else "python")
    pose, by = f.step(np.eye(4), 0.0)
    assert np.allclose(pose, np.eye(4)) and by == 0.0 and f.last["cls"] == "ordinary"
    # a target well inside the shell is not passed through
    from reachy_mini_safeshell._core.frames import pose_from_xyzrpy

    bad = pose_from_xyzrpy(0.0, 0.0, -0.045, 0.0, 0.0, 0.6)
    out, _ = f.step(bad, 0.0)
    assert not np.allclose(out, bad)


def test_to_dataset_keeps_every_frame_without_antennas():
    from reachy_mini_safeshell._core.moves import Trajectory

    tr = Trajectory("x", "sdk", np.arange(3) * 0.02, np.tile(np.eye(4), (3, 1, 1)), np.zeros(3))  # antennas: []
    d = safeshell.to_dataset(tr)
    assert len(d["set_target_data"]) == 3 and d["set_target_data"][0]["antennas"] == [0.0, 0.0]


def test_cache_write_uses_its_own_temporary_file(tmp_path):
    """Each writer has its own temporary file and renames it atomically (a stale or concurrent fixed-name
    temporary does not break or mix the write)."""
    from reachy_mini_safeshell._core.api import _load_npz, _save_npz
    from reachy_mini_safeshell._core.moves import Trajectory

    path = tmp_path / "m.npz"
    (tmp_path / "m.tmp.npz").mkdir()  # the old fixed temporary name, taken
    tr = Trajectory("m", "sdk", np.arange(2) * 0.02, np.tile(np.eye(4), (2, 1, 1)), np.zeros(2))
    _save_npz(path, tr)
    assert len(_load_npz(path)) == 2
    assert sorted(p.name for p in tmp_path.iterdir()) == ["m.npz", "m.tmp.npz"]


def test_verify_only_exit_code(monkeypatch):
    from reachy_mini_safeshell._core import build_geometry as bg

    monkeypatch.setattr(bg, "verify", lambda d: {"verified": False})
    monkeypatch.setattr(bg, "build_dir", lambda: "x")
    assert bg.main(["--verify-only"]) == 1
    monkeypatch.setattr(bg, "verify", lambda d: {"verified": True})
    assert bg.main(["--verify-only"]) == 0


def test_dataset_name_never_becomes_a_path(tmp_path):
    victim = tmp_path / "victim.json"
    victim.write_text("keep")
    d = {"name": str(tmp_path / "victim"), "time": [0.0, 0.02, 0.04],
         "set_target_data": [{"head": np.eye(4).tolist(), "antennas": [0, 0], "body_yaw": 0.0}] * 3}
    tr = safeshell.load(d)
    assert victim.read_text() == "keep" and tr.name == str(tmp_path / "victim")


def test_checker_scans_use_the_native_wheel_when_installed():
    """Backend order native > coal > numpy: the checker's witness-free clearances come from the native wheel when it
    is installed and agree with the coal/NumPy path; the filters' Envelope keeps one backend."""
    from reachy_mini_safeshell._core._coal import BACKEND
    from reachy_mini_safeshell._core.envelope import Envelope
    from reachy_mini_safeshell._core.frames import pose_from_xyzrpy

    has_native = (importlib.util.find_spec("reachy_mini_safeshell_native") is not None
                  and os.environ.get("REACHY_SAFESHELL_BACKEND", "").lower() not in ("coal", "numpy"))
    e_nat, e_ref = Envelope("pollen-coarse", native=True), Envelope("pollen-coarse")
    assert e_ref.backend == BACKEND and e_nat.backend == ("native" if has_native else BACKEND)
    rng = np.random.default_rng(0)
    for _ in range(30):
        T = pose_from_xyzrpy(*rng.uniform(-0.02, 0.02, 3), *rng.uniform(-0.4, 0.4, 3))
        a, b = e_nat.clearance_body(T, witness=False), e_ref.clearance_body(T, witness=False)
        assert a == pytest.approx(b, abs=1e-3)

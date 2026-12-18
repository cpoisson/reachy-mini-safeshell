"""Public API of the package: protect, check, SafePoseFilter (filter v2 causal), play, to_dataset, the geometry
setup, and the shipped data. Everything runs in the Rust extension; these tests go through the bindings."""

import json
import logging
import os
import sys

import numpy as np
import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
os.environ.setdefault("HF_HUB_OFFLINE", "1")

import reachy_mini_safeshell as safeshell  # noqa: E402
from reachy_mini_safeshell._core import geometry  # noqa: E402
from reachy_mini_safeshell._core._ext import native  # noqa: E402
from reachy_mini_safeshell._core.frames import pose_delta, pose_from_xyzrpy  # noqa: E402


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


class Mini:
    """A stand-in for ReachyMini: records the targets."""

    def __init__(self):
        self.sent = []

    def goto_target(self, **kw):
        pass

    def set_target(self, head, antennas=None, body_yaw=0.0):
        self.sent.append((np.array(head, float), float(body_yaw)))


def test_no_python_filter_in_the_package():
    import importlib.util

    for mod in ("filter", "filter_v2", "kinematics", "rods", "rod_lip", "rod_shell", "_coal", "offline", "_native"):
        assert importlib.util.find_spec(f"reachy_mini_safeshell._core.{mod}") is None, mod
    assert native.__name__ == "reachy_mini_safeshell._native"


def test_shipped_data_is_the_crates():
    from importlib import resources

    data = resources.files("reachy_mini_safeshell").joinpath("data")
    assert data.joinpath("filter_v2_config.json").read_text() == native.shipped_config()
    assert data.joinpath("tracking_model.json").read_text() == native.shipped_tracking_model()
    assert "coupled" in json.loads(native.shipped_tracking_model())
    native.check_config()
    with pytest.raises(ValueError):
        native.check_config(overrides=json.dumps({"no_such_key": 1}))


def test_config_env(tmp_path, monkeypatch):
    cfg = json.loads(native.shipped_config())
    cfg["head_target_mm"] = 4.5
    cfg["track_model"] = cfg["track_model_rods"] = "tracking_model.json"  # resolved next to the file, else shipped
    p = tmp_path / "v2.json"
    p.write_text(json.dumps(cfg))
    monkeypatch.setenv("SAFESHELL_V2_CONFIG", str(p))
    assert safeshell.SafePoseFilter().margin_mm == 4.5


def test_check_stays_callable_after_importing_the_cli_module():
    import reachy_mini_safeshell.check  # noqa: F401

    assert callable(safeshell.check) and hasattr(safeshell.check, "main")
    _dataset()
    assert safeshell.check("curious1").verdict == "OK"


def test_trajectory_is_a_reachy_mini_move():
    t = np.array([0.0, 0.02, 0.04])
    head = np.array([np.eye(4)] * 3)
    head[1, 2, 3] = 0.01
    tr = safeshell.Trajectory("m", "sdk", t, head, np.array([0.0, 0.1, 0.2]), [[0.0, 0.0], [0.2, -0.2], None])
    assert tr.duration == pytest.approx(0.04)
    h, a, b = tr.evaluate(0.01)
    assert h[2, 3] == pytest.approx(0.005) and b == pytest.approx(0.05) and np.allclose(a, [0.1, -0.1])
    assert len(safeshell.load(tr)) == 3


def test_check_and_protect(cache):
    _dataset()
    v = safeshell.check("dying1")
    assert v.verdict == "hits the model" and not v.ok and v.ranges
    tr = safeshell.protect("dying1")
    assert tr.meta["filter"] == "v2" and tr.meta["geometry"] == "rim60" and tr.meta["frames_modified"] > 0
    assert safeshell.check(tr).plain_verdict != "hits the model"
    again = safeshell.protect("dying1")
    assert again.meta["cached"] and np.allclose(again.head, tr.head)
    v1 = safeshell.protect("dying1", filter="v1", geometry="pollen-coarse")
    assert v1.meta["filter"] == "v1" and v1.meta["geometry"] == "pollen-coarse"
    with pytest.raises(ValueError):
        safeshell.protect("dying1", geometry="pollen-coarse")  # v2 is calibrated for rim60 only
    d = safeshell.to_dataset(tr)
    assert len(d["set_target_data"]) == len(tr)


def test_missing_rim60_fails_loudly_with_the_build_command(cache, monkeypatch):
    """No silent fallback to another geometry: the build command is in the error."""
    monkeypatch.delenv("REACHY_SAFESHELL_REFERENCE_GEOMETRY", raising=False)
    monkeypatch.delenv("REACHY_SAFESHELL_AUTO_BUILD", raising=False)
    monkeypatch.setattr(geometry, "_CACHE", {k: v for k, v in geometry._CACHE.items() if k != "rim60"})
    tr = safeshell.Trajectory("m", "sdk", np.zeros(1), np.eye(4)[None], np.zeros(1))
    for call in (lambda: safeshell.SafePoseFilter(), lambda: safeshell.check(tr), lambda: safeshell.protect(tr)):
        with pytest.raises(safeshell.GeometryNotBuilt, match="safeshell-build-geometry"):
            call()


def test_safe_pose_filter_is_v2_causal_and_never_passes_an_unchecked_target():
    f = safeshell.SafePoseFilter()
    assert f.filter == "v2" and f.backend == "native" and f.margin_mm == 3.0
    pose, by = f.step(np.eye(4), 0.0)
    assert np.allclose(pose, np.eye(4), atol=1e-9) and f.last["cls"] == "ordinary"
    bad = pose_from_xyzrpy(0.0, 0.0, -0.045, 0.0, 0.0, 0.6)  # well inside the shell
    out, _ = f.step(bad, 0.0)
    assert not np.allclose(out, bad) and safeshell.Envelope("rim60").clearance(out).signed_mm >= 3.0 - 1e-6
    # a seed inside the margins gives no output (enforce): NoSafeOutput, nothing to send
    with pytest.raises(safeshell.NoSafeOutput):
        h = safeshell.SafePoseFilter()
        h._f = native.FilterV2(geometry.get_profile("rim60").native(), str(geometry.reachy_mini_dir()), causal=True,
                               overrides=json.dumps({"proj_iters": 0}))
        h.step(pose_from_xyzrpy(0.0, 0.0, -0.02, 0.0, np.radians(40), 0.0), 0.0)
    # log mode: the target passes, the filter reports
    lg = safeshell.SafePoseFilter(mode="log")
    out, _ = lg.step(bad, 0.0)
    assert np.allclose(out, bad) and "log" in lg.last["flags"]


def test_latch_is_cleared_only_by_unlatch_and_logged(caplog):
    f = safeshell.SafePoseFilter()
    f.step(np.eye(4), 0.0)
    f._f.set_budget(1e-9, 600)  # every tick overruns its deadline: holds, then latches
    for _ in range(4):
        f.step(np.eye(4), 0.0)
    assert f.latched
    f.reset()
    assert f.latched
    with pytest.raises(safeshell.NoSafeOutput):
        f.step(np.eye(4), 0.0)
    f._f.set_budget(None, 600)
    with caplog.at_level(logging.WARNING, logger="reachy_mini_safeshell"):
        f.unlatch()
    assert "unlatched" in caplog.text and not f.latched
    f.step(np.eye(4), 0.0)


def test_retract_move_reaches_its_end_pose_with_its_tag():
    """Pollen's sleep motion, tagged: followed down to the shell gently (G6), not held up by the margins."""
    from reachy_mini_safeshell._core.moves import sdk_sleep_trajectory

    tr = sdk_sleep_trajectory()
    end = tr.head[-1]
    assert safeshell.Envelope("rim60").clearance(end).signed_mm < 3.0  # the end pose is inside the margin

    def run(tag, extra):
        f = safeshell.SafePoseFilter()
        out = None
        for H, by in zip(list(tr.head) + [end] * extra, list(tr.body_yaw) + [0.0] * extra):
            out, _ = f.step(H, by, tag)
        return pose_delta(out, end)

    dl, da = run("sleep", 400)
    assert dl < 1e-4 and da < 1e-3, (dl, da)
    dl, _ = run(None, 100)  # untagged: held at the margin, short of the end pose
    assert dl > 1e-3


def test_play_filters_live_moves_and_bypasses_protected_copies(cache):
    _dataset()
    tr = safeshell.protect("dying1")
    mini = Mini()
    safeshell.play(tr, mini, goto_start_s=0.0, safe_filter=safeshell.SafePoseFilter())
    assert len(mini.sent) == len(tr)
    assert all(np.allclose(h, tr.head[k]) for k, (h, _) in enumerate(mini.sent)), "a protected copy is not filtered twice"
    raw = safeshell.load("dying1")
    raw.t = raw.t * 0.0  # no waiting in the test
    mini = Mini()
    f = safeshell.SafePoseFilter()
    safeshell.play(raw, mini, goto_start_s=0.0, safe_filter=f)
    assert not all(np.allclose(h, raw.head[k]) for k, (h, _) in enumerate(mini.sent))  # the live move is filtered


def test_protected_targets_then_live_targets_continue_from_the_last_one():
    f = safeshell.SafePoseFilter()
    p = pose_from_xyzrpy(0.0, 0.0, 0.01, 0.0, 0.2, 0.0)
    assert np.allclose(f.step(p, 0.0, protected=True)[0], p)
    far = pose_from_xyzrpy(0.0, 0.0, 0.01, 0.0, -0.4, 0.0)
    out, _ = f.step(far, 0.0)
    assert pose_delta(out, p)[1] < np.radians(2)  # rate limited from the protected pose, not seeded elsewhere


def test_to_dataset_keeps_every_frame_without_antennas():
    from reachy_mini_safeshell._core.moves import Trajectory

    tr = Trajectory("x", "sdk", np.arange(3) * 0.02, np.tile(np.eye(4), (3, 1, 1)), np.zeros(3))
    d = safeshell.to_dataset(tr)
    assert len(d["set_target_data"]) == 3 and d["set_target_data"][0]["antennas"] == [0.0, 0.0]


def test_cache_write_uses_its_own_temporary_file(tmp_path):
    from reachy_mini_safeshell._core.api import _load_npz, _save_npz
    from reachy_mini_safeshell._core.moves import Trajectory

    path = tmp_path / "m.npz"
    (tmp_path / "m.tmp.npz").mkdir()
    tr = Trajectory("m", "sdk", np.arange(2) * 0.02, np.tile(np.eye(4), (2, 1, 1)), np.zeros(2))
    _save_npz(path, tr)
    assert len(_load_npz(path)) == 2


def test_verify_only_exit_code(monkeypatch):
    from reachy_mini_safeshell._core import build_geometry as bg

    monkeypatch.setattr(bg, "verify", lambda d: {"verified": False})
    monkeypatch.setattr(bg, "build_dir", lambda: "x")
    assert bg.main(["--verify-only"]) == 1
    monkeypatch.setattr(bg, "verify", lambda d: {"verified": True})
    assert bg.main(["--verify-only"]) == 0


def test_reference_probes_reproduce_on_the_study_pieces():
    from reachy_mini_safeshell._core.build_geometry import probe_clearances, reference, source_hashes, study_dir

    if study_dir() is None:
        pytest.skip("the study's reference pieces are not available (REACHY_SAFESHELL_REFERENCE_GEOMETRY)")
    ref = reference()
    assert source_hashes() == ref["sources"]
    c = probe_clearances(study_dir(), ref["probes"])
    assert np.max(np.abs(c - [p["clearance_mm"] for p in ref["probes"]])) < 1e-3


def test_dataset_name_never_becomes_a_path(tmp_path):
    victim = tmp_path / "victim.json"
    victim.write_text("keep")
    d = {"name": str(tmp_path / "victim"), "time": [0.0, 0.02, 0.04],
         "set_target_data": [{"head": np.eye(4).tolist(), "antennas": [0, 0], "body_yaw": 0.0}] * 3}
    tr = safeshell.load(d)
    assert victim.read_text() == "keep" and tr.name == str(tmp_path / "victim")


def test_envelope_contacts():
    env = safeshell.Envelope("rim60")
    T = pose_from_xyzrpy(0.0, 0.0, -0.01, 0.4, 0.0, 0.0)
    c = env.clearance_body(T)
    assert np.isclose(np.linalg.norm(c.normal), 1.0) and c.piece.startswith("piece_")
    assert np.isclose(np.linalg.norm(c.witness_head - c.witness_shell) * 1e3, abs(c.signed_mm), atol=1e-3)
    cs = env.contacts_body(T, 5.0)
    assert cs[0].signed_mm == pytest.approx(c.signed_mm) and all(x.signed_mm <= c.signed_mm + 5.0 for x in cs)

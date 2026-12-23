"""Public API of the package: adjust, check, SafePoseFilter (Predictive clearance, live), play, to_dataset, the geometry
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
    assert data.joinpath("predictive_config.json").read_text() == native.shipped_config()
    assert data.joinpath("tracking_model.json").read_text() == native.shipped_tracking_model()
    assert "coupled" in json.loads(native.shipped_tracking_model())
    native.check_config()
    with pytest.raises(ValueError):
        native.check_config(overrides=json.dumps({"no_such_key": 1}))


def _config_file(path, head_target_mm):
    cfg = json.loads(native.shipped_config())
    cfg["head_target_mm"] = head_target_mm
    cfg["track_model"] = cfg["track_model_rods"] = "tracking_model.json"  # resolved next to the file, else shipped
    path.write_text(json.dumps(cfg))
    return str(path)


def test_config_env(tmp_path, monkeypatch):
    monkeypatch.delenv("SAFESHELL_V2_CONFIG", raising=False)
    monkeypatch.setenv("SAFESHELL_PREDICTIVE_CONFIG", _config_file(tmp_path / "new.json", 4.5))
    assert safeshell.SafePoseFilter().margin_mm == 4.5


def test_config_env_older_name(tmp_path, monkeypatch):
    """SAFESHELL_V2_CONFIG, the older name, is read when SAFESHELL_PREDICTIVE_CONFIG is unset; the new name wins."""
    from reachy_mini_safeshell._core.api import _predictive_settings_hash

    old = _config_file(tmp_path / "old.json", 4.5)
    monkeypatch.delenv("SAFESHELL_PREDICTIVE_CONFIG", raising=False)
    monkeypatch.setenv("SAFESHELL_V2_CONFIG", old)
    assert safeshell.SafePoseFilter().margin_mm == 4.5
    assert _predictive_settings_hash() == _predictive_settings_hash(old)
    new = _config_file(tmp_path / "new.json", 3.5)
    monkeypatch.setenv("SAFESHELL_PREDICTIVE_CONFIG", new)
    assert safeshell.SafePoseFilter().margin_mm == 3.5
    assert _predictive_settings_hash() == _predictive_settings_hash(new) != _predictive_settings_hash(old)


def test_shipped_settings_ignore_a_tracking_model_in_the_current_directory(tmp_path, monkeypatch):
    """The shipped settings use the built-in tracking model, whatever the current directory holds (#70); a parameter
    file still reads the model beside it."""
    from reachy_mini_safeshell._core._ext import native

    monkeypatch.delenv("SAFESHELL_PREDICTIVE_CONFIG", raising=False)
    monkeypatch.delenv("SAFESHELL_V2_CONFIG", raising=False)
    (tmp_path / "tracking_model.json").write_text("not a tracking model")
    monkeypatch.chdir(tmp_path)
    native.check_config()
    beside = tmp_path / "beside"
    beside.mkdir()
    (beside / "tracking_model.json").write_text("not a tracking model")
    config = beside / "config.json"
    config.write_text(native.shipped_config())
    with pytest.raises(ValueError, match="tracking_model.json"):
        native.check_config(str(config))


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


def test_check_and_adjust(cache):
    _dataset()
    v = safeshell.check("dying1")
    assert v.verdict == "hits the model" and not v.ok and v.ranges
    tr = safeshell.adjust("dying1")
    assert tr.meta["filter"] == "predictive" and tr.meta["geometry"] == "pollen-fine" and tr.meta["frames_modified"] > 0
    assert safeshell.check(tr).plain_verdict != "hits the model"
    again = safeshell.adjust("dying1")
    assert again.meta["cached"] and np.allclose(again.head, tr.head)
    target = safeshell.adjust("dying1", filter="target", geometry="pollen-coarse")
    assert target.meta["filter"] == "target" and target.meta["geometry"] == "pollen-coarse"
    with pytest.raises(ValueError):
        safeshell.adjust("dying1", geometry="pollen-coarse")  # predictive needs pollen-fine
    with pytest.raises(ValueError, match="pollen-fine"):
        safeshell.adjust("dying1", filter="predictive", geometry="pollen-coarse")
    d = safeshell.to_dataset(tr)
    assert len(d["set_target_data"]) == len(tr)


def test_safe_pose_filter_is_predictive_and_never_passes_an_unchecked_target():
    f = safeshell.SafePoseFilter()
    assert f.filter == "predictive" and f.backend == "native" and f.margin_mm == 3.0
    pose, by = f.step(np.eye(4), 0.0)
    assert np.allclose(pose, np.eye(4), atol=1e-9) and f.last["cls"] == "ordinary"
    bad = pose_from_xyzrpy(0.0, 0.0, -0.045, 0.0, 0.0, 0.6)  # well inside the shell
    out, _ = f.step(bad, 0.0)
    assert not np.allclose(out, bad) and safeshell.Envelope("pollen-fine").clearance(out).signed_mm >= 3.0 - 1e-6
    # a seed inside the margins gives no output (enforce): NoSafeOutput, nothing to send
    with pytest.raises(safeshell.NoSafeOutput):
        h = safeshell.SafePoseFilter()
        h._f = native.PredictiveFilter(geometry.get_profile("pollen-fine").native(), str(geometry.reachy_mini_dir()),
                                       causal=True, overrides=json.dumps({"proj_iters": 0}))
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


def test_a_name_lets_no_move_down_to_the_shell(cache):
    """#44: Pollen's sleep motion (min-jerk over 2 s, 27 mm/s near the shell) is not a slow contact: held at the
    margin, whatever its tag. Live, the head left there settles onto the shell after 2 s."""
    from reachy_mini_safeshell._core.moves import sdk_sleep_trajectory

    tr = sdk_sleep_trajectory()
    end = tr.head[-1]
    assert safeshell.Envelope("pollen-fine").clearance(end).signed_mm < 3.0  # the end pose is inside the margin
    for tag in ("sleep", None):
        f = safeshell.SafePoseFilter()
        for H, by in zip(list(tr.head) + [end] * 50, list(tr.body_yaw) + [0.0] * 50):
            out, _ = f.step(H, by, tag)
        assert pose_delta(out, end)[0] > 1e-3 and "allowed" not in f.last["flags"]
        for _ in range(250):
            out, _ = f.step(end, 0.0, tag)
        assert pose_delta(out, end)[0] < 1e-4 and "allowed" in f.last["flags"]
    assert safeshell.check(safeshell.adjust(tr, cache=False)).min_clearance_mm >= 0.0


def test_play_filters_live_moves_and_bypasses_adjusted_copies(cache):
    _dataset()
    tr = safeshell.adjust("dying1")
    mini = Mini()
    safeshell.play(tr, mini, goto_start_s=0.0, safe_filter=safeshell.SafePoseFilter())
    assert len(mini.sent) == len(tr)
    assert all(np.allclose(h, tr.head[k]) for k, (h, _) in enumerate(mini.sent)), "an adjusted copy is not filtered twice"
    raw = safeshell.load("dying1")
    raw.t = raw.t * 0.0  # no waiting in the test
    mini = Mini()
    f = safeshell.SafePoseFilter()
    safeshell.play(raw, mini, goto_start_s=0.0, safe_filter=f)
    assert not all(np.allclose(h, raw.head[k]) for k, (h, _) in enumerate(mini.sent))  # the live move is filtered


def test_play_lets_a_slow_contact_rest_after_its_start(cache):
    """#44: play has no measured pose to seed from: the start is held at the margins, then the move's own requests show
    a slow contact and it settles on the shell as main sent it with its name as tag."""
    _dataset()
    raw = _renamed("waiting")
    raw.t = raw.t * 0.0  # no waiting in the test
    mini = Mini()
    safeshell.play(raw, mini, goto_start_s=0.0, safe_filter=safeshell.SafePoseFilter())
    sent = np.asarray([h for h, _ in mini.sent])
    env = safeshell.Envelope("pollen-fine")
    assert env.clearance(sent[0]).signed_mm > 2.0 and env.clearance(sent[-1]).signed_mm < 0.0
    dev = np.linalg.norm(sent[:, :3, 3] * 1e3 - np.asarray(BASELINE["waiting"]["live"]["xyz"]), axis=1)
    assert dev[150:].max() < 0.05, dev[150:].max()  # settled within 3 s


def _play_adjusted(tr, caplog, **filter_kwargs):
    """play() an adjusted copy through a filter; returns (frames that bypassed the filter, warnings)."""
    f = safeshell.SafePoseFilter(**filter_kwargs)
    passed, step = [], f.step
    f.step = lambda *a, **kw: (passed.append(kw["adjusted"]), step(*a, **kw))[1]
    caplog.clear()
    with caplog.at_level(logging.WARNING, "reachy_mini_safeshell"):
        safeshell.play(tr, Mini(), goto_start_s=0.0, safe_filter=f)
    assert len(passed) == len(tr)  # goto_start_s=0: one step per frame
    return sum(passed), [r.getMessage() for r in caplog.records if "not trusted" in r.getMessage()]


def _short_copy(**kwargs):
    from reachy_mini_safeshell._core.moves import Trajectory

    n = 5
    tr = Trajectory("short", "sdk", np.arange(n) * 0.001,
                    np.tile(pose_from_xyzrpy(0.0, 0.0, 0.01, 0.0, 0.1, 0.0), (n, 1, 1)), np.zeros(n))
    return safeshell.adjust(tr, **kwargs)


def test_play_trusts_a_matching_adjusted_copy(cache, caplog):
    for _ in range(2):  # made, then read back from the cache
        assert _play_adjusted(_short_copy(), caplog) == (5, [])
    assert _play_adjusted(_short_copy(filter="target"), caplog, filter="target") == (5, [])


@pytest.mark.parametrize("name, alias", [("predictive", "v2"), ("target", "v1")])
def test_older_filter_names_are_aliases(cache, caplog, name, alias):
    a, b = _short_copy(filter=name), _short_copy(filter=alias)
    assert b.meta["cached"] and a.meta["filter"] == b.meta["filter"] == name and a.meta["key"] == b.meta["key"]
    assert np.array_equal(a.head, b.head) and np.array_equal(a.body_yaw, b.body_yaw)
    assert safeshell.SafePoseFilter(filter=alias).filter == name
    assert _play_adjusted(a, caplog, filter=alias) == (5, [])
    with pytest.raises(ValueError, match="predictive"):
        safeshell.SafePoseFilter(filter="v3")


@pytest.mark.parametrize("made, played, differs", [
    (dict(filter="target"), {}, "filter"),
    (dict(filter="target", geometry="pollen-coarse"), {}, "geometry"),
    (dict(filter="target"), dict(filter="target", margin_mm=10.0), "settings"),
])
def test_play_filters_a_copy_made_for_another_filter(cache, caplog, made, played, differs):
    bypassed, warnings = _play_adjusted(_short_copy(**made), caplog, **played)
    assert bypassed == 0 and len(warnings) == 1 and differs in warnings[0]


def test_play_filters_a_copy_made_with_other_predictive_settings(cache, caplog, tmp_path):
    from importlib import resources

    data = resources.files("reachy_mini_safeshell") / "data"
    cfg = json.loads((data / "predictive_config.json").read_text())
    for k, v in cfg.items():
        if k.startswith("track_model") and isinstance(v, str):
            (tmp_path / v).write_text((data / v).read_text())
    cfg["head_target_mm"] += 1.0
    (tmp_path / "other.json").write_text(json.dumps(cfg))
    bypassed, warnings = _play_adjusted(_short_copy(), caplog, config=str(tmp_path / "other.json"))
    assert bypassed == 0 and len(warnings) == 1 and "settings" in warnings[0]


@pytest.mark.parametrize("edit, differs", [
    (lambda tr: tr.head.__setitem__((2, 2, 3), tr.head[2, 2, 3] + 0.001), "output_sha256"),
    (lambda tr: tr.body_yaw.__setitem__(2, 0.1), "output_sha256"),
    (lambda tr: setattr(tr, "t", tr.t * 0.5), "output_sha256"),
    (lambda tr: tr.meta.update(package_version="0.0.0"), "package_version"),
    (lambda tr: tr.meta.update(geometry_sha256="0" * 64), "geometry_sha256"),
    (lambda tr: tr.meta.pop("output_sha256"), "output_sha256"),
    (lambda tr: tr.meta.update(reachy_mini_version="0"), "reachy_mini_version"),
    (lambda tr: setattr(tr, "name", "other"), "tag"),
])
def test_play_filters_an_edited_adjusted_copy(cache, caplog, edit, differs):
    tr = _short_copy()
    edit(tr)
    bypassed, warnings = _play_adjusted(tr, caplog)
    assert bypassed == 0 and len(warnings) == 1 and differs in warnings[0]


def test_play_approaches_the_first_frame_through_the_filter(cache):
    class Goto(Mini):
        def goto_target(self, **kw):
            self.start = kw["head"]

    _dataset()
    raw = safeshell.load("dying1")
    hit = raw.head[int(np.argmax([pose_delta(h, np.eye(4))[1] for h in raw.head]))]
    tr = _short_copy()
    tr.head[:] = hit  # edited: no longer trusted
    f = safeshell.SafePoseFilter()
    f.step(pose_from_xyzrpy(0.0, 0.0, 0.01, 0.0, 0.1, 0.0), 0.0)
    mini = Goto()
    safeshell.play(tr, mini, goto_start_s=0.01, safe_filter=f)
    assert not np.allclose(mini.start, tr.head[0])  # the filter's output, not the raw frame

    f, mini = safeshell.SafePoseFilter(), Goto()

    def nothing(*a, **kw):
        raise safeshell.NoSafeOutput("none")

    f.step = nothing
    safeshell.play(tr, mini, goto_start_s=0.01, safe_filter=f)
    assert not hasattr(mini, "start") and not mini.sent


def test_cached_adjusted_copy_keeps_missing_frames(cache, caplog):
    from reachy_mini_safeshell._core.moves import Trajectory

    n = 5
    tr = Trajectory("gaps", "sdk", np.arange(n) * 0.001,
                    np.tile(pose_from_xyzrpy(0.0, 0.0, 0.01, 0.0, 0.1, 0.0), (n, 1, 1)), np.zeros(n),
                    missing=np.arange(n) == 2)
    safeshell.adjust(tr)
    copy = safeshell.adjust(tr)
    assert copy.meta["cached"] and copy.missing.tolist() == tr.missing.tolist()
    f, mini = safeshell.SafePoseFilter(), Mini()
    safeshell.play(copy, mini, goto_start_s=0.0, safe_filter=f)
    assert len(mini.sent) == n - 1 and f.last["cls"] == "adjusted"


def test_adjusted_targets_then_live_targets_continue_from_the_last_one():
    f = safeshell.SafePoseFilter()
    p = pose_from_xyzrpy(0.0, 0.0, 0.01, 0.0, 0.2, 0.0)
    assert np.allclose(f.step(p, 0.0, adjusted=True)[0], p)
    far = pose_from_xyzrpy(0.0, 0.0, 0.01, 0.0, -0.4, 0.0)
    out, _ = f.step(far, 0.0)
    assert pose_delta(out, p)[1] < np.radians(2)  # rate limited from the adjusted pose, not seeded elsewhere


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


def test_dataset_name_never_becomes_a_path(tmp_path):
    victim = tmp_path / "victim.json"
    victim.write_text("keep")
    d = {"name": str(tmp_path / "victim"), "time": [0.0, 0.02, 0.04],
         "set_target_data": [{"head": np.eye(4).tolist(), "antennas": [0, 0], "body_yaw": 0.0}] * 3}
    tr = safeshell.load(d)
    assert victim.read_text() == "keep" and tr.name == str(tmp_path / "victim")


def test_envelope_contacts():
    env = safeshell.Envelope("pollen-fine")
    T = pose_from_xyzrpy(0.0, 0.0, -0.01, 0.4, 0.0, 0.0)
    c = env.clearance_body(T)
    assert np.isclose(np.linalg.norm(c.normal), 1.0) and c.piece.startswith(("front_", "back_"))
    assert np.isclose(np.linalg.norm(c.witness_head - c.witness_shell) * 1e3, abs(c.signed_mm), atol=1e-3)
    cs = env.contacts_body(T, 5.0)
    assert cs[0].signed_mm == pytest.approx(c.signed_mm) and all(x.signed_mm <= c.signed_mm + 5.0 for x in cs)


# ---------------------------------------------------------------- #21: adjust never returns a copy that still hits
def _held(pose, n=50, name="x", missing=None):
    from reachy_mini_safeshell._core.moves import Trajectory

    return Trajectory(name, "sdk", np.arange(n) * 0.02, np.tile(pose, (n, 1, 1)), np.zeros(n), missing=missing)


DYING1_LOWEST = pose_from_xyzrpy(-0.010131, -0.003512, -0.009469, np.radians(30), np.radians(22.5), np.radians(45))
OUT_OF_REACH = pose_from_xyzrpy(0.0, 0.0, 0.08, 0.0, 0.0, 0.0)


@pytest.mark.parametrize("filter_", ["predictive", "target"])
@pytest.mark.parametrize("case", ["held", "first out of reach"])
def test_adjust_corrects_a_first_pose_it_cannot_accept(cache, filter_, case):
    tr = _held(DYING1_LOWEST)  # its shaped first pose is clear but past a joint limit
    if case == "first out of reach":
        tr.head[0] = OUT_OF_REACH  # then into the shell in one tick: a fast approach
    v0 = safeshell.check(tr)
    assert v0.plain_verdict == "hits the model"
    out = safeshell.adjust(tr, filter=filter_, cache=False)
    v = safeshell.check(out)
    if filter_ == "predictive" and case == "held":
        # never approaches the shell: a slow contact (#44), it rests where it is asked, no deeper
        assert abs(v.min_clearance_mm - v0.min_clearance_mm) < 0.1 and safeshell.check(out, allow_retract=True).ok
        return
    assert out.meta["adjusted"] and v.plain_verdict != "hits the model" and v.min_clearance_mm >= 0.0, v.min_clearance_mm


def _renamed(name, new="any-name", dz_mm=0.0):
    from reachy_mini_safeshell._core.moves import Trajectory

    tr = safeshell.load(name)
    head = tr.head.copy()
    head[:, 2, 3] += dz_mm * 1e-3
    return Trajectory(new, tr.source, tr.t, head, tr.body_yaw, tr.antennas)


BASELINE = json.load(open(os.path.join(ROOT, "tests", "data", "slow_contact_baseline.json")))["moves"]


@pytest.mark.parametrize("name", ["waiting", "mini-deep-sleep", "toc-toc-toc"])
def test_resting_moves_are_adjusted_as_with_their_names(cache, name):
    """#44: Pollen's resting moves are slow contacts under any name: the copy is the one main made with the name list,
    first frame included."""
    _dataset()
    out = safeshell.adjust(_renamed(name), cache=False)
    want = np.asarray(BASELINE[name]["adjust"]["xyz"])
    dev = np.linalg.norm(out.head[:, :3, 3] * 1e3 - want, axis=1)
    # a few frames differ: the lift-off (0.35 mm), and main itself between macOS and Linux (1.05 mm, mini-deep-sleep)
    assert np.percentile(dev, 95) < 0.1 and dev.max() < 1.5 and dev[0] < 0.05, dev.max()
    assert safeshell.check(out).plain_verdict == "hits the model" and safeshell.check(out, allow_retract=True).ok


@pytest.mark.parametrize("name", ["lonely1", "side_peekaboo", "headbanger_combo", "fear1"])
def test_moves_that_are_not_slow_are_adjusted_as_before(cache, name):
    _dataset()
    out = safeshell.adjust(name, cache=False)
    dev = np.linalg.norm(out.head[:, :3, 3] * 1e3 - np.asarray(BASELINE[name]["adjust"]["xyz"]), axis=1)
    assert dev.max() < 0.05, dev.max()


def test_a_slow_contact_rests_as_deep_as_asked_and_target_clearance_keeps_its_margin(cache):
    """No depth limit for a slow contact (motor control bounds a static press); the copy is no deeper than the move."""
    _dataset()
    deep = _renamed("waiting", dz_mm=-5.0)  # 5 mm lower, at the same speeds
    low = safeshell.check(deep).min_clearance_mm
    out = safeshell.adjust(deep, cache=False)
    assert abs(safeshell.check(out).min_clearance_mm - low) < 0.1 and low < -8.0
    assert safeshell.check(safeshell.adjust(_renamed("waiting"), filter="target", cache=False)).min_clearance_mm >= 0.0


@pytest.mark.parametrize("frame", [0, 20])
def test_adjust_rejects_a_non_finite_frame_and_check_never_calls_it_ok(cache, frame):
    tr = _held(np.eye(4))
    tr.head[frame, 0, 0] = np.nan
    v = safeshell.check(tr)
    assert not v.ok and v.plain_verdict == "hits the model"
    for f in ("predictive", "target"):
        with pytest.raises(ValueError, match=f"frame {frame}"):
            safeshell.adjust(tr, filter=f)
    tr.missing = np.arange(len(tr)) == frame  # a missing frame is not sent: allowed, and not judged
    assert safeshell.check(tr).ok
    assert safeshell.adjust(tr).meta["adjusted"]


def test_a_copy_that_still_hits_raises_and_is_not_cached(cache, monkeypatch):
    class Passthrough:  # a filter that sends the request as it is
        def __init__(self, *a, **kw):
            pass

        def run(self, heads, body_yaws, tag=None):
            return dict(pose=heads, body_yaw=body_yaws, modified=[False] * len(heads), flags=[[]] * len(heads))

    monkeypatch.setattr(native, "PredictiveFilter", Passthrough)
    with pytest.raises(safeshell.NoSafeCopy, match="nothing returned or cached"):
        safeshell.adjust(_held(DYING1_LOWEST))
    assert not list(cache.rglob("*.npz"))


def test_a_copy_with_only_the_old_protected_key_is_filtered_like_any_move(cache):
    """0.1.0a2 wrote meta["protected"]: such a copy is not trusted, and every frame goes through the filter."""
    _dataset()
    tr = safeshell.adjust("dying1")
    tr.meta = {"protected": True, **{k: v for k, v in tr.meta.items() if k != "adjusted"}}
    f, mini = safeshell.SafePoseFilter(), Mini()
    safeshell.play(tr, mini, goto_start_s=0.0, safe_filter=f)
    assert f.last["cls"] != "adjusted" and not all(np.allclose(h, tr.head[k]) for k, (h, _) in enumerate(mini.sent))

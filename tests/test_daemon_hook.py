"""The daemon pose-filter adapter (reachy_mini_safeshell._core.daemon_hook), without a daemon."""

import numpy as np
import pytest

pytest.importorskip("reachy_mini_safeshell_native")

from reachy_mini_safeshell._core.daemon_hook import DaemonPoseFilter, make_filter  # noqa: E402
from reachy_mini_safeshell._core.frames import pose_from_xyzrpy  # noqa: E402


def _sweep(n=60):
    """Neutral, then the head lowered and rolled into the rim (the request penetrates)."""
    for k in range(n):
        a = min(1.0, k / 30)
        yield pose_from_xyzrpy(0.0, 0.0, -0.02 * a, np.radians(35) * a, np.radians(8) * a, 0.0)


def _run(f, t0=100.0):
    out = []
    for k, p in enumerate(_sweep()):
        q, by = f(p, 0.0, t0 + 0.02 * k)
        out.append((q, by))
    return out


def test_enforce_keeps_margin():
    f = DaemonPoseFilter(mode="enforce", summary_s=0)
    out = _run(f)
    ticks = list(f.ticks)
    assert min(k.request_clearance_mm for k in ticks) < 0  # the request does penetrate
    assert min(k.clearance_mm for k in ticks) >= f.margin_mm - 0.1
    assert any(k.modified for k in ticks)
    # the returned pose is the one the filter checked
    assert np.allclose(out[-1][0], ticks[-1].pose_out)


def test_log_mode_observes():
    f = make_filter("log")
    _run(f)
    assert f.calls == 60 and f.reseeds == 1
    assert min(k.request_clearance_mm for k in f.ticks) < 0


def test_gap_reseeds():
    f = DaemonPoseFilter(mode="enforce", summary_s=0)
    p = pose_from_xyzrpy(0, 0, 0, 0, 0, 0)
    f(p, 0.0, 1.0)
    f(p, 0.0, 1.02)
    f(p, 0.0, 2.0)  # IK not run for ~1 s (joint-space command): stale state
    assert f.reseeds == 2


def test_rejects_unknown_profile_and_mode():
    with pytest.raises(ValueError):
        DaemonPoseFilter(mode="enforce", profile="no-such-profile")
    with pytest.raises(ValueError):
        DaemonPoseFilter(mode="off")


# ------------------------------------------------------------------------------ v2-causal
def test_v2_causal_enforce_keeps_margin_and_settles():
    from reachy_mini_safeshell._core.daemon_hook import FACTORIES, DaemonPoseFilterV2

    assert set(FACTORIES) == {"v1", "v2-causal"}
    f = DaemonPoseFilterV2(mode="enforce", summary_s=0)
    out = _run(f)
    ticks = list(f.ticks)
    assert min(k.request_clearance_mm for k in ticks) < 0  # the request penetrates (rim60)
    first = ticks[0].clearance_mm
    # rim60 target clearance >= head_target_mm (3 mm), or non-decreasing from a start inside it
    assert min(k.clearance_mm for k in ticks) >= min(f.margin_mm, first) - 0.05
    assert any(k.modified for k in ticks)
    assert np.allclose(out[-1][0], ticks[-1].pose_out)
    # a constant request settles: the same output, at a small cost
    p = pose_from_xyzrpy(0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    res = [f(p, 0.0, 200.0 + 0.02 * k) for k in range(80)]
    assert np.allclose(res[-1][0], p) and np.allclose(res[-1][0], res[-2][0])
    assert ticks[-1].cost_s < 1.0 and list(f.ticks)[-1].cost_s < 2e-4


def test_v2_causal_log_and_reseed():
    from reachy_mini_safeshell._core.daemon_hook import make_filter_v2_causal

    f = make_filter_v2_causal("log")
    out = _run(f)
    assert f.calls == 60 and f.reseeds == 1
    p = list(_sweep())[-1]
    assert np.allclose(out[-1][0], p)  # log: the request goes to IK unchanged
    f(p, 0.0, 500.0)
    assert f.reseeds == 2


def test_v2_causal_enforce_never_passes_an_unchecked_request():
    """Enforce: a failed seed (deadline overrun on the first tick, or right after a gap reset) has no accepted
    output to hold; the adapter raises so that the daemon keeps its previous joints. Log mode passes through."""
    from reachy_mini_safeshell._core.daemon_hook import DaemonPoseFilterV2

    p = next(iter(_sweep()))
    f = DaemonPoseFilterV2(mode="enforce", deadline_ms=1e-6, summary_s=0)
    with pytest.raises(RuntimeError, match="no safe output"):
        f(p, 0.0, 100.0)
    assert "no_safe_output" in f.native.last["flags"]
    assert np.isnan(np.asarray(f.native.last["pose"])).all()
    g = DaemonPoseFilterV2(mode="log", deadline_ms=1e-6, summary_s=0)
    q, by = g(p, 0.0, 100.0)
    np.testing.assert_allclose(q, p)
    # after an accepted seed, a gap reset followed by a failure has nothing to hold either
    h = DaemonPoseFilterV2(mode="enforce", summary_s=0)
    h(p, 0.0, 100.0)
    h.native.set_budget(1e-9, None)
    with pytest.raises(RuntimeError, match="no safe output"):
        h(p, 0.0, 101.0)  # > 100 ms later: reseed


def test_v2_config_env_sets_the_defaults(tmp_path):
    """SAFESHELL_V2_CONFIG sets the defaults of V2Config(), so FilterV2() and the native build_v2() too."""
    import json
    import subprocess
    import sys
    from pathlib import Path

    import reachy_mini_safeshell._core.filter_v2 as fv2

    d = json.loads(Path(fv2.CONFIG_PATH).read_text())
    d["head_target_mm"] = 4.25
    cfg = tmp_path / "v2.json"
    cfg.write_text(json.dumps(d))
    code = ("from reachy_mini_safeshell._core.filter_v2 import V2Config; from reachy_mini_safeshell._core._native import v2_config_dict; "
            "print(V2Config().head_target_mm, v2_config_dict()['head_target_mm'], V2Config(head_target_mm=3.0).head_target_mm)")
    root = str(Path(fv2.__file__).resolve().parents[1])
    env = dict(__import__("os").environ, SAFESHELL_V2_CONFIG=str(cfg), PYTHONPATH=root)
    out = subprocess.run([sys.executable, "-c", code], env=env, capture_output=True, text=True, check=True).stdout
    assert out.split() == ["4.25", "4.25", "3.0"]


def test_v2_causal_enforce_recovers_after_unreachable_requests():
    """An unreachable request before any accepted output: the adapter raises (the daemon keeps its joints),
    without latching; the first checkable request is filtered normally."""
    from reachy_mini_safeshell._core.daemon_hook import DaemonPoseFilterV2

    far = np.eye(4)
    far[2, 3] = 0.25
    f = DaemonPoseFilterV2(mode="enforce", summary_s=0)
    for k in range(5):
        with pytest.raises(RuntimeError, match="no safe output"):
            f(far, 0.0, 100.0 + 0.02 * k)
    q, by = f(np.eye(4), 0.0, 100.1)
    assert np.isfinite(q).all() and f.native.last["cls"] == "ordinary"


# ------------------------------------------------------------------------------ v2-causal, pipelined
def _wait(f):
    from concurrent.futures import wait

    if f._job is not None:
        wait([f._job])


def test_v2_pipelined_is_the_same_outputs_one_tick_later():
    """Pipelined (worker thread, one tick behind): call k returns the output of request k-1, the seed is held
    one tick, and the outputs are exactly the unpipelined ones."""
    from reachy_mini_safeshell._core.daemon_hook import DaemonPoseFilterV2

    ref = DaemonPoseFilterV2(mode="enforce", summary_s=0)
    a = _run(ref)
    f = DaemonPoseFilterV2(mode="enforce", summary_s=0, pipeline=True)
    b = []
    for k, p in enumerate(_sweep()):
        _wait(f)  # never late here
        b.append(f(p, 0.0, 100.0 + 0.02 * k))
    assert f.late == 0 and "pipelined" in repr(f)
    np.testing.assert_array_equal(b[0][0], a[0][0])
    np.testing.assert_array_equal(b[1][0], a[0][0])  # the seed, held
    for k in range(2, len(a)):
        np.testing.assert_array_equal(b[k][0], a[k - 1][0])
        assert b[k][1] == a[k - 1][1]
    assert any(t.modified for t in f.ticks)
    f.close()


def test_v2_pipelined_late_result_holds_the_last_output():
    """A result that is not ready is not waited for: the last output is held (flagged late), that tick's
    request is not filtered, and the late result is returned on the next call."""
    import threading

    from reachy_mini_safeshell._core.daemon_hook import DaemonPoseFilterV2

    f = DaemonPoseFilterV2(mode="enforce", summary_s=0, pipeline=True)
    poses = list(_sweep())
    seed, _ = f(poses[0], 0.0, 100.0)
    q1, _ = f(poses[1], 0.0, 100.02)  # holds the seed, hands request 1 to the worker
    np.testing.assert_array_equal(q1, seed)
    _wait(f)
    gate = threading.Event()
    step = f._step
    f._step = lambda *a: (gate.wait(5), step(*a))[1]  # the worker is slow on request 2
    out1, _ = f(poses[2], 0.0, 100.04)  # the result of request 1
    q3, _ = f(poses[3], 0.0, 100.06)  # request 2 still running: hold
    assert f.late == 1 and list(f.ticks)[-1].late
    np.testing.assert_array_equal(q3, out1)
    gate.set()
    _wait(f)
    f._step = step
    out2, _ = f(poses[4], 0.0, 100.08)  # the late result (request 2), request 4 handed over
    ref = DaemonPoseFilterV2(mode="enforce", summary_s=0)
    r = [ref(p, 0.0, 100.0 + 0.02 * k)[0] for k, p in enumerate(poses[:3])]
    np.testing.assert_array_equal(out1, r[1])
    np.testing.assert_array_equal(out2, r[2])
    assert f.calls == 5
    f.close()


def test_v2_pipelined_enforce_never_passes_an_unchecked_request():
    """Pipelined enforce: an unreachable seed raises, as unpipelined; the following calls (nothing accepted to
    hold) raise too, until a checkable request has been filtered."""
    from reachy_mini_safeshell._core.daemon_hook import DaemonPoseFilterV2

    far = np.eye(4)
    far[2, 3] = 0.25
    f = DaemonPoseFilterV2(mode="enforce", summary_s=0, pipeline=True)
    for k in range(3):
        with pytest.raises(RuntimeError, match="no safe output"):
            _wait(f)
            f(far, 0.0, 100.0 + 0.02 * k)
    _wait(f)
    with pytest.raises(RuntimeError, match="no safe output"):
        f(np.eye(4), 0.0, 100.06)  # returns the result of the last unreachable request
    _wait(f)
    q, _ = f(np.eye(4), 0.0, 100.08)  # the first checkable request's result
    assert np.isfinite(q).all()
    g = DaemonPoseFilterV2(mode="log", summary_s=0, pipeline=True)
    q, by = g(far, 0.0, 100.0)
    np.testing.assert_array_equal(q, far)  # log: the request passes
    f.close()
    g.close()


def test_v2_pipeline_env(monkeypatch):
    from reachy_mini_safeshell._core.daemon_hook import make_filter_v2_causal

    monkeypatch.setenv("SAFESHELL_PIPELINE", "1")
    f = make_filter_v2_causal("enforce")
    assert f.pipeline
    f.close()

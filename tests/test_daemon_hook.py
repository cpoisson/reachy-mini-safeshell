"""The daemon pose-filter adapter (reachy_mini_safeshell._core.daemon_hook), without a daemon. The per-call logic of
Predictive clearance is Rust (safeshell::hook, with its own cargo tests); these tests go through the Python adapter."""

import logging
import time

import numpy as np
import pytest

from reachy_mini_safeshell._core.daemon_hook import (_REFUSED, FACTORIES, DaemonPredictiveFilter, DaemonTargetFilter,
                                                     make_filter, make_filter_v2_causal, make_predictive_filter,
                                                     make_target_filter)
from reachy_mini_safeshell._core.frames import pose_delta, pose_from_xyzrpy


def _sweep(n=60):
    """Neutral, then the head lowered and rolled into the rim (the request penetrates)."""
    for k in range(n):
        a = min(1.0, k / 30)
        yield pose_from_xyzrpy(0.0, 0.0, -0.02 * a, np.radians(35) * a, np.radians(8) * a, 0.0)


def _run(f, t0=100.0):
    return [f(p, 0.0, t0 + 0.02 * k) for k, p in enumerate(_sweep())]


def test_factories():
    from reachy_mini_safeshell import daemon_hook as public  # the path given to --pose-filter

    assert public.make_predictive_filter is public.make_filter_v2_causal is make_predictive_filter
    assert public.make_target_filter is public.make_filter is make_target_filter
    assert FACTORIES == {"predictive": make_predictive_filter, "target": make_target_filter,
                         "v2-causal": make_predictive_filter, "v1": make_target_filter}
    assert make_filter is make_target_filter and make_filter_v2_causal is make_predictive_filter
    with pytest.raises(ValueError):
        DaemonTargetFilter(mode="enforce", profile="no-such-profile")
    with pytest.raises(ValueError):
        DaemonPredictiveFilter(mode="off")


def test_older_class_names_are_aliases():
    from reachy_mini_safeshell import daemon_hook as public

    assert public.DaemonPoseFilterV2 is public.DaemonPredictiveFilter is DaemonPredictiveFilter
    assert public.DaemonPoseFilter is public.DaemonTargetFilter is DaemonTargetFilter
    assert {"DaemonPoseFilter", "DaemonPoseFilterV2", "DaemonPredictiveFilter", "DaemonTargetFilter"} <= set(public.__all__)


def test_target_enforce_keeps_margin():
    f = DaemonTargetFilter(mode="enforce", summary_s=0)
    out = _run(f)
    ticks = list(f.ticks)
    assert min(k.request_clearance_mm for k in ticks) < 0
    assert min(k.clearance_mm for k in ticks) >= f.margin_mm - 0.1
    assert np.allclose(out[-1][0], ticks[-1].pose_out)


def test_target_gap_carries_on_and_reseeds_only_from_a_measured_pose():
    f = DaemonTargetFilter(mode="enforce", summary_s=0)
    p = pose_from_xyzrpy(0, 0, 0, 0, 0, 0)
    f(p, 0.0, 1.0)
    f(p, 0.0, 1.02)
    far = pose_from_xyzrpy(0, 0, 0.02, 0, -0.4, 0)
    q, _ = f(far, 0.0, 2.0)  # IK not run for ~1 s: no reseed from the request
    assert f.reseeds == 0 and pose_delta(q, p)[1] < np.radians(2)
    f(far, 0.0, 4.0, measured=p)
    assert f.reseeds == 1


@pytest.mark.parametrize("cls", [DaemonTargetFilter, DaemonPredictiveFilter])
def test_a_measured_pose_the_head_cannot_have_is_not_used(cls, caplog):
    """#101: the daemon's forward kinematics on a wrong assembly of the platform."""
    f = cls(mode="enforce", summary_s=0)
    p, wrong = np.eye(4), pose_from_xyzrpy(0.0, 0.0, -0.0581, 0.003, 0.031, -3.124)
    f(p, 0.0, 1.0)
    for now in (2.0, 3.0):
        assert pose_delta(f(p, 0.0, now, measured=wrong)[0], p)[0] < 1e-6
    assert f.reseeds == 0 and [r.getMessage() for r in caplog.records if "measured" in r.getMessage()] == [_REFUSED]


def test_target_seed_failure_gives_no_output_in_enforce():
    f = DaemonTargetFilter(mode="enforce", summary_s=0)
    with pytest.raises(RuntimeError, match="no safe output"):
        f(pose_from_xyzrpy(0, 0, 0.12, 0, 0, 0), 0.0, 1.0)  # out of reach: no checked seed
    g = DaemonTargetFilter(mode="log", summary_s=0)
    far = pose_from_xyzrpy(0, 0, 0.12, 0, 0, 0)
    assert np.allclose(g(far, 0.0, 1.0)[0], far)


def test_predictive_enforce_keeps_margin_and_settles():
    f = DaemonPredictiveFilter(mode="enforce", summary_s=0)
    out = _run(f)
    ticks = list(f.ticks)
    assert min(k.request_clearance_mm for k in ticks) < 0  # the request penetrates
    assert min(k.clearance_mm for k in ticks) >= f.margin_mm - 1e-6
    assert any(k.modified for k in ticks) and np.allclose(out[-1][0], ticks[-1].pose_out)
    p = pose_from_xyzrpy(0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    res = [f(p, 0.0, 101.2 + 0.02 * k) for k in range(80)]
    assert np.allclose(res[-1][0], p) and list(f.ticks)[-1].cost_s < 2e-4


def test_predictive_log_passes_the_request():
    f = make_predictive_filter("log")
    out = _run(f)
    assert f.calls == 60
    assert np.allclose(out[-1][0], list(_sweep())[-1])


def test_predictive_gap_without_measured_pose_carries_on():
    f = DaemonPredictiveFilter(mode="enforce", summary_s=0)
    out = _run(f)
    last = out[-1][0]
    far = pose_from_xyzrpy(0.0, 0.0, 0.015, 0.0, np.radians(-25), 0.0)
    q, _ = f(far, 0.0, 200.0)
    assert f.reseeds == 0 and pose_delta(last, q)[0] < 0.002, "rate limited from the last output"
    measured = pose_from_xyzrpy(0, 0, 0.005, 0, 0, 0)
    q, _ = f(far, 0.0, 300.0, measured=measured)
    assert f.reseeds == 1 and pose_delta(measured, q)[0] < 0.002


def test_predictive_enforce_never_passes_an_unchecked_request():
    p = next(iter(_sweep()))
    f = DaemonPredictiveFilter(mode="enforce", deadline_ms=1e-6, summary_s=0)
    with pytest.raises(RuntimeError, match="no safe output"):
        f(p, 0.0, 100.0)
    g = DaemonPredictiveFilter(mode="log", deadline_ms=1e-6, summary_s=0)
    np.testing.assert_allclose(g(p, 0.0, 100.0)[0], p)


def test_predictive_latch_survives_gaps_and_unlatch_logs(caplog):
    f = DaemonPredictiveFilter(mode="enforce", deadline_ms=None, summary_s=0)
    p = pose_from_xyzrpy(0, 0, 0, 0, 0, 0)
    q0, _ = f(p, 0.0, 1.0)
    f2 = DaemonPredictiveFilter(mode="enforce", deadline_ms=1e-6, summary_s=0)
    with pytest.raises(RuntimeError):
        f2(p, 0.0, 1.0)
    with caplog.at_level(logging.WARNING):
        f.unlatch()
    assert "unlatched" in caplog.text
    f(p, 0.0, 5.0)


def test_predictive_pipelined_same_outputs_one_tick_later():
    a = DaemonPredictiveFilter(mode="enforce", summary_s=0)
    b = DaemonPredictiveFilter(mode="enforce", summary_s=0, pipeline=True)
    ra, rb = [], []
    for k, p in enumerate(_sweep()):
        ra.append(a(p, 0.0, 100.0 + 0.02 * k)[0])
        time.sleep(0.004)  # the worker is on time
        rb.append(b(p, 0.0, 100.0 + 0.02 * k)[0])
    assert b.late == 0
    assert np.allclose(rb[0], ra[0]) and np.allclose(rb[1], ra[0])
    for k in range(2, len(ra)):
        assert np.allclose(rb[k], ra[k - 1]), k
    b.close()


def test_predictive_pipeline_env(monkeypatch):
    monkeypatch.setenv("SAFESHELL_PIPELINE", "1")
    f = make_predictive_filter("enforce")
    assert f.pipeline and "pipelined" in repr(f)
    f.close()
    assert make_target_filter("log").mode == "log"

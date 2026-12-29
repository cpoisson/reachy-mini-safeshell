"""safeshell as a reachy_mini daemon pose filter (after tracking and wobble, before IK).

Needs the ``--pose-filter`` hook proposed in the collision study::

    reachy-mini-daemon --pose-filter reachy_mini_safeshell.daemon_hook:make_predictive_filter --pose-filter-mode log
    reachy-mini-daemon --pose-filter reachy_mini_safeshell.daemon_hook:make_target_filter --pose-filter-mode log

Two factories (``FACTORIES``): "predictive" (``make_predictive_filter``: Predictive clearance, live, with the
tracking model and the rods) and "target" (``make_target_filter``: Target clearance, commanded poses only). The older
names (``make_filter_v2_causal``, ``make_filter``, "v2-causal", "v1", and the classes ``DaemonPoseFilterV2`` and
``DaemonPoseFilter`` for ``DaemonPredictiveFilter`` and ``DaemonTargetFilter``) are aliases. Both are the Rust
filters; the per-call logic of Predictive clearance (gaps, pipelining, holds) is ``safeshell::hook`` in Rust, this module only logs.

The daemon calls the filter from its control-loop thread on every tick where it runs IK, with the final head pose
(target + tracking + speech offsets) and the requested body yaw. In "log" mode the daemon discards the output; in
"enforce" mode it sends it to IK.

Enforce semantics: the output is one the filter accepted, or the last one (held); a call with nothing accepted to
send raises (the daemon's hook keeps the previous joints). After a gap (no call for ``GAP_S``: IK was not run, e.g.
a joint-space command), a filter that has an accepted output carries on from it (the motors held the last joints);
it seeds again only from a measured pose (``measured=``) or, before any output, from the request, accepted only
outside the margins. A measured pose the head cannot have (the daemon's forward kinematics can give one) counts as
none, and is logged once. A latch (repeated failures) holds until ``unlatch()``, which logs; a gap never clears it.

Settings (environment, read once when the daemon starts the backend):

* Predictive clearance: ``SAFESHELL_PREDICTIVE_CONFIG`` (parameter file, default: the shipped one; the older name
  ``SAFESHELL_V2_CONFIG`` is read when it is unset), ``SAFESHELL_MAX_QUERIES`` (GJK calls per
  tick, default 600), ``SAFESHELL_DEADLINE_MS`` (default off), ``SAFESHELL_EXTRAPOLATE`` (velocity | accel | hold),
  ``SAFESHELL_PIPELINE`` (1: pipelined, one tick behind on a worker thread);
* Target clearance: ``SAFESHELL_PROFILE`` (``pollen-coarse`` default, or ``pollen-fine``), ``SAFESHELL_MARGIN_MM`` (default 5),
  ``SAFESHELL_MAX_QUERIES`` (default 256);
* ``SAFESHELL_SUMMARY_S``: period of the INFO summary line (default 5 s, 0 to disable).

Not covered: the joint-space paths (``set_target_head_joint_positions``, ``goto_joint_positions``, the
``set_head_joints`` command) do not go through IK, so they bypass this hook.
"""

from __future__ import annotations

import collections
import json
import logging
import os
import time
from dataclasses import dataclass

import numpy as np

logger = logging.getLogger("reachy_mini_safeshell._core.daemon_hook")

KNOWN_PROFILES = ("pollen-coarse", "pollen-fine")
MODES = ("log", "enforce")
GAP_S = 0.1  # no call for this long: IK was not run meanwhile (same value as safeshell::hook::GAP_S)


_REFUSED = ("safeshell: the head cannot have the measured pose: it is not used, and the filter carries on without. Restart "
            "the daemon to correct it")


def _native():
    from ._ext import native

    return native


def _rm() -> str:
    from ._cache import reachy_mini_dir

    return str(reachy_mini_dir())


@dataclass
class HookTick:
    t: float  # daemon monotonic time
    cost_s: float  # whole call, Python included
    cls: str
    request_clearance_mm: float  # final daemon pose (with offsets), before the filter
    clearance_mm: float  # filter output
    modified: bool
    body_yaw_in: float
    body_yaw_out: float
    pose_in: np.ndarray
    pose_out: np.ndarray
    filter_cost_s: float = float("nan")  # the Rust step alone (pipelined: on the worker thread)
    late: bool = False  # pipelined: the worker's result was not ready, the last output was held


class _Summary:
    def _init_summary(self, history: int, summary_s: float):
        self.ticks: collections.deque[HookTick] = collections.deque(maxlen=history)
        self.calls = 0
        self._summary_s = summary_s
        self._summary_t = time.monotonic()
        self._summary_from = 0

    def _record(self, tick: HookTick, now: float) -> None:
        self.calls += 1
        self.ticks.append(tick)
        if self._summary_s and now - self._summary_t >= self._summary_s:
            self._log_summary(now)

    def _log_summary(self, now: float) -> None:
        if getattr(self, "pipeline", False):
            logger.info("safeshell Predictive clearance, pipelined: %d late ticks (last output held) since start", self.late)
        new = self.calls - self._summary_from
        recent = list(self.ticks)[-new:] if new else []
        self._summary_t, self._summary_from = now, self.calls
        if not recent:
            return
        cost = np.array([k.cost_s for k in recent]) * 1e6
        logger.info("safeshell %s: %d ticks, %d modified, min clearance in %.1f / out %.1f mm, cost p50 %.0f / "
                    "p99 %.0f / max %.0f us", self.mode, len(recent), sum(k.modified for k in recent),
                    np.nanmin([k.request_clearance_mm for k in recent]), np.nanmin([k.clearance_mm for k in recent]),
                    *np.percentile(cost, [50, 99]), cost.max())


class DaemonTargetFilter(_Summary):
    """Target clearance: callable ``(head_pose, body_yaw, now, measured=None) -> (head_pose, body_yaw)``."""

    def __init__(self, mode: str = "log", profile: str = "pollen-coarse", margin_mm: float = 5.0,
                 max_queries: int = 256, history: int = 30_000, summary_s: float = 5.0):
        if mode not in MODES:
            raise ValueError(f"mode must be one of {MODES}, got {mode!r}")
        if profile not in KNOWN_PROFILES:
            raise ValueError(f"unknown geometry profile {profile!r} (known: {KNOWN_PROFILES})")
        from .geometry import get_profile

        self.mode, self.profile, self.margin_mm = mode, profile, margin_mm
        cfg = dict(margin_mm=margin_mm, mode=mode, rate_hz=50.0, max_queries=max_queries)
        self.native = _native().TargetFilter(get_profile(profile).native(), _rm(), json.dumps(cfg))
        self.reseeds = self.refused = 0
        self._last_now: float | None = None
        self._init_summary(history, summary_s)

    def __repr__(self) -> str:
        return f"safeshell Target clearance ({self.profile}, {self.margin_mm:g} mm, {self.mode})"

    def unlatch(self, measured_pose, body_yaw: float = 0.0) -> None:
        """Clear a latch and reseed from the measured pose (an explicit decision: logged). Raises ValueError for a pose the
        head cannot have."""
        if self.native.measured_pose(np.ascontiguousarray(measured_pose, float), float(body_yaw)) is None:
            raise ValueError("the head cannot have the measured pose")
        logger.warning("safeshell Target clearance: unlatched by the caller")
        self.native.unlatch(np.ascontiguousarray(measured_pose, float), float(body_yaw))

    def __call__(self, pose, body_yaw, now, measured=None, measured_body_yaw=0.0):
        t0 = time.perf_counter()
        pose = np.ascontiguousarray(pose, float)
        body_yaw = float(body_yaw)
        gap = self._last_now is None or now - self._last_now > GAP_S
        self._last_now = now
        if gap and measured is not None and not self.native.latched:
            # reseed only from where the robot is; without a measured pose, an accepted output carries on, and a
            # filter that has none seeds from the request on its first step
            seed = self.native.measured_pose(np.ascontiguousarray(measured, float), float(measured_body_yaw))
            if seed is not None:
                self.native.reset(seed, float(measured_body_yaw))
                self.reseeds += 1
            else:
                self.refused += 1
                if self.refused == 1: logger.warning(_REFUSED)
        out_pose, out_by, cls, _slack, flags = self.native.step(pose, body_yaw, now, None)
        last = self.native.last
        if self.mode == "enforce" and "no_safe_output" in flags:
            raise RuntimeError(f"safeshell Target clearance: no safe output ({last.get('error') or ', '.join(flags)})")
        self._record(HookTick(now, time.perf_counter() - t0, cls, float(last["request_clearance_mm"]),
                              float(last["clearance_mm"]), "modified" in flags, body_yaw, float(out_by), pose,
                              np.asarray(out_pose), float(last["cost_s"])), now)
        return np.asarray(out_pose), float(out_by)


def make_target_filter(mode: str = "log") -> DaemonTargetFilter:
    """Factory for ``--pose-filter reachy_mini_safeshell.daemon_hook:make_target_filter`` (settings from the environment)."""
    f = DaemonTargetFilter(mode=mode,
                           profile=os.environ.get("SAFESHELL_PROFILE", "pollen-coarse"),
                           margin_mm=float(os.environ.get("SAFESHELL_MARGIN_MM", "5")),
                           max_queries=int(os.environ.get("SAFESHELL_MAX_QUERIES", "256")),
                           summary_s=float(os.environ.get("SAFESHELL_SUMMARY_S", "5")))
    logger.info("pose filter ready: %r", f)
    return f


class DaemonPredictiveFilter(_Summary):
    """Predictive clearance, live (pollen-fine, tracking model, rods), same callable interface; the per-call logic,
    including the pipelined mode, is ``safeshell::hook::PredictiveHook`` in Rust (see the module docstring)."""

    def __init__(self, mode: str = "log", max_queries: int | None = 600, deadline_ms: float | None = None,
                 extrapolate: str = "velocity", config_path: str | None = None, history: int = 30_000,
                 summary_s: float = 5.0, pipeline: bool = False):
        if mode not in MODES:
            raise ValueError(f"mode must be one of {MODES}, got {mode!r}")
        from .geometry import get_profile

        over = dict(mode=mode, max_queries=max_queries, rate_hz=50.0, extrapolate=extrapolate,
                    deadline_s=None if deadline_ms is None else deadline_ms * 1e-3)
        self.native = _native().PredictiveHook(get_profile("pollen-fine").native(), _rm(), config_path, json.dumps(over), pipeline)
        self.mode, self.profile, self.pipeline = mode, "pollen-fine", bool(pipeline)
        self.margin_mm = self.native.head_target_mm
        self._init_summary(history, summary_s)

    def __repr__(self) -> str:
        return f"safeshell Predictive clearance, live (pollen-fine + rods, {self.mode}{', pipelined' if self.pipeline else ''})"

    @property
    def late(self) -> int:
        return self.native.late

    @property
    def reseeds(self) -> int:
        return self.native.reseeds

    def unlatch(self) -> None:
        """Clear a latch (an explicit decision: logged); the next call seeds."""
        logger.warning("safeshell Predictive clearance: unlatched by the caller")
        self.native.unlatch()

    def __call__(self, pose, body_yaw, now, measured=None, measured_body_yaw=0.0):
        t0 = time.perf_counter()
        pose = np.ascontiguousarray(pose, float)
        body_yaw = float(body_yaw)
        meas = None if measured is None else np.ascontiguousarray(measured, float)
        refused = self.native.refused
        out_pose, out_by, last, late = self.native(pose, body_yaw, now, meas, float(measured_body_yaw))
        if refused == 0 and self.native.refused: logger.warning(_REFUSED)
        if last is not None:
            if not late and last.get("error"):
                logger.warning("safeshell Predictive clearance: %s (%s)", last["error"], ", ".join(last["flags"]))
            self._record(HookTick(now, time.perf_counter() - t0, last["cls"], float(last["request_head_mm"]),
                                  float(last["target_head_mm"]), "modified" in last["flags"], body_yaw, float(out_by),
                                  pose, np.asarray(out_pose), float(last["cost_s"]), late), now)
        return np.asarray(out_pose), float(out_by)

    def drain(self) -> None:
        """Pipelined: wait for the step in flight, if any."""
        self.native.drain()

    def close(self) -> None:
        self.drain()


def make_predictive_filter(mode: str = "log") -> DaemonPredictiveFilter:
    """Factory for ``--pose-filter reachy_mini_safeshell.daemon_hook:make_predictive_filter`` (environment settings)."""
    q = os.environ.get("SAFESHELL_MAX_QUERIES", "600")
    d = os.environ.get("SAFESHELL_DEADLINE_MS")
    from .api import _predictive_config_env

    f = DaemonPredictiveFilter(mode=mode, max_queries=None if q.lower() == "none" else int(q),
                               pipeline=os.environ.get("SAFESHELL_PIPELINE", "0").lower() in ("1", "true", "yes", "on"),
                               deadline_ms=float(d) if d else None,
                               extrapolate=os.environ.get("SAFESHELL_EXTRAPOLATE", "velocity"),
                               config_path=_predictive_config_env(),
                               summary_s=float(os.environ.get("SAFESHELL_SUMMARY_S", "5")))
    logger.info("pose filter ready: %r", f)
    return f


# the older names, kept as aliases
DaemonPoseFilter = DaemonTargetFilter
DaemonPoseFilterV2 = DaemonPredictiveFilter
make_filter = make_target_filter
make_filter_v2_causal = make_predictive_filter

FACTORIES = {"predictive": make_predictive_filter, "target": make_target_filter,
             "v2-causal": make_predictive_filter, "v1": make_target_filter}

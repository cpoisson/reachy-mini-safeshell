"""``safeshell-monitor``: watch a robot run from a computer, read-only, and keep a record of it.

    safeshell-monitor --url http://<robot>:8000 [--trace FILE | --trace -] [--out DIR] [--port 8770]
    safeshell-monitor --summary DIR

It reads the daemon's state stream (``/api/state/ws/full``, reachy_mini 1.15.1 and 1.16.0) and never sends a
command. For each sample it computes, with the rim60 shell model, the head clearance of the measured head pose and
the rods' centre-line distance to the rim from the measured joints. These are model readings from the joint
encoders, on a shell model calibrated on one robot: not contact sensing. With a filter trace (``SAFESHELL_TRACE``
in the app, read here from a file or stdin) it also shows what the filter changed, its timing and the current move.

The page (http://127.0.0.1:PORT, this computer only) shows one status and its reasons. Everything received is
written to DIR (``state.jsonl``, ``trace.jsonl``, ``monitor.json``); the end-of-run summary (``summary.txt``,
``summary.json``) is computed from those files, on exit or with ``--summary``.
"""

from __future__ import annotations

import argparse
import bisect
import collections
import json
import math
import os
import signal
import sys
import threading
import time
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlencode, urlsplit

import numpy as np

from .check import DEFAULT_MARGIN, KNOWN_SAFE_RETRACT, RETRACT_ALLOWANCE

# --------------------------------------------------------------------------------------------- thresholds
GEOMETRY = "rim60"
HEAD_NEAR_MM = DEFAULT_MARGIN[GEOMETRY]  # the margin on commanded poses (3 mm): closer is "look"
HEAD_FLOOR_MM = 0.0  # below: the model places the head inside the shell ("contact predicted")
RETRACT_FLOOR_MM = RETRACT_ALLOWANCE[GEOMETRY]  # retract moves and Pollen's sleep pose may read down to -2 mm
# Pollen's Backend.SLEEP_POSE_MAGIC_ATOL (identical in reachy_mini 1.15.1 and 1.16.0): within this distance
# (mm + deg) of SLEEP_HEAD_POSE the daemon counts the head as asleep; the retract allowance applies there.
SLEEP_ATOL = 10.0
# Pollen's goto_sleep and wake_up pass below the 3 mm margin up to about 12 (mm + deg) from the sleep pose: within
# this distance a reading under the margin is not flagged (the contact floor stays at 0 outside SLEEP_ATOL)
SLEEP_APPROACH = 20.0
ROD_TOUCH_MM = 2.5  # the rod shaft's radius: a centre line closer than this reaches the rim band on the model
# Rod hit criterion on measured poses (collision study, docs/stewart_rods.md): a rod hits when its centre-line
# distance c < tau * v, v its approach speed toward the rim over the last 100 ms, counted within 12 mm of the rim.
ROD_HIT_TAU_S = 0.0275
ROD_SPEED_WINDOW_S = 0.1
ROD_SPEED_BAND_MM = 12.0
STREAM_HZ = 50.0  # the daemon's control loop rate: the measured pose does not change faster
STALE_S = 0.5  # no new state (or filter step) for this long: the data is stale, never "all right"
RECONNECT_S = 5.0  # silence on an open stream for this long: reconnect
WINDOW_S = 10.0  # the status and the filter figures cover this much of the recent run
PLOT_S = 30.0
LATE_FACTOR = 1.5  # a tick is late when its period exceeds this many tick budgets (1 / rate_hz); over STALE_S: a pause
LATE_SHARE = 0.01  # more late ticks than this share of the window's ticks: "look"
# a change where the request has no IK solution, above these and above the change on reachable requests, is noted
# (a reason that leaves the status "all right"): the original would have frozen there, the filtered move goes on
CHANGE_NOTE_MM = HEAD_NEAR_MM
CHANGE_NOTE_DEG = 5.0
THRESHOLDS = dict(head_near_mm=HEAD_NEAR_MM, head_floor_mm=HEAD_FLOOR_MM, retract_floor_mm=RETRACT_FLOOR_MM,
                  sleep_atol=SLEEP_ATOL, sleep_approach=SLEEP_APPROACH, rod_touch_mm=ROD_TOUCH_MM, rod_hit_tau_s=ROD_HIT_TAU_S,
                  rod_speed_window_s=ROD_SPEED_WINDOW_S, rod_speed_band_mm=ROD_SPEED_BAND_MM, stale_s=STALE_S,
                  window_s=WINDOW_S, late_factor=LATE_FACTOR, late_share=LATE_SHARE,
                  change_note_mm=CHANGE_NOTE_MM, change_note_deg=CHANGE_NOTE_DEG)

OK, LOOK, CONTACT = 0, 1, 2
STATUS = {OK: "all right", LOOK: "look", CONTACT: "contact predicted", None: "no data"}


# --------------------------------------------------------------------------------------------- clearance
class Clearance:
    """Head clearance and rod centre-line distances of a measured state, with the package's Rust geometry."""

    def __init__(self):
        from reachy_mini.reachy_mini import SLEEP_HEAD_POSE

        from ._ext import native
        from .api import _rm
        from .geometry import get_profile

        prof = get_profile(GEOMETRY)
        self.geometry_sha256 = prof.sha256
        self._g = prof.native()
        self._f = native.FilterV2(prof.native(), _rm(), causal=False)  # exact rod distances (no far-rod bound)
        self._sleep = np.asarray(SLEEP_HEAD_POSE, float)

    def __call__(self, pose_world, joints, body_yaw) -> tuple[float, list, float]:
        """(head clearance [mm], six rod centre-line distances [mm], distance to the sleep pose [mm + deg])."""
        from .frames import world_to_body

        tb = np.ascontiguousarray(world_to_body(pose_world, body_yaw))
        head = float(self._g.distance_body(tb))
        q6 = tuple(float(x) for x in joints[1:7]) if joints is not None and len(joints) == 7 else None
        rods = self._f.rod_centres(tb, q6)
        R = pose_world[:3, :3].T @ self._sleep[:3, :3]
        s = math.hypot(R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]) / 2.0
        d = float(np.linalg.norm(pose_world[:3, 3] - self._sleep[:3, 3])) * 1e3 + math.degrees(
            math.atan2(s, (float(np.trace(R)) - 1.0) / 2.0))
        return head, [float("nan")] * 6 if rods is None else [float(x) for x in rods], d


class Effective:
    """The change the filter makes to what the motors do: the requested and the sent pose of each trace step, each
    through the daemon's IK, clamped to the joint limits, and FK (the pose the robot reaches; filter v1's
    ``reachable_request``, in Rust). A pose with no IK solution leaves the motors where they were: it holds the
    previous reachable pose of its stream (per filter, requested and sent apart). Where the request has no IK
    solution and the filter sends a reachable pose that moves, the difference is real motion and counts; the step
    is also marked unreachable, so that "SafeShell reshaped this" (reachable request) can be told from "the
    original would have frozen here". Raw poses stay in the trace."""

    def __init__(self):
        from ._ext import native
        from .api import _rm
        from .geometry import get_profile

        self._f = native.Filter(get_profile(GEOMETRY).native(), _rm())
        self._prev: dict = {}

    def _reach(self, key, xyzrpy, by_deg):
        """(reached pose, no IK solution): the previous reached pose of the stream when there is no solution."""
        from .frames import pose_from_xyzrpy

        x = [float(v) for v in xyzrpy]
        T = pose_from_xyzrpy(x[0] * 1e-3, x[1] * 1e-3, x[2] * 1e-3, *np.radians(x[3:6]))
        p, _, ok = self._f.reachable_request(T, math.radians(float(by_deg or 0.0)))
        if ok:
            self._prev[key] = np.asarray(p)
        return self._prev.get(key), not ok

    def __call__(self, st: dict) -> tuple:
        """(translation [mm], rotation [deg], requested pose unreachable) between reachable requested and reachable
        sent; (None, None, False) when nothing was sent or the step is unreadable."""
        from .trace import _delta

        try:
            f = st.get("f")
            a, unr = self._reach((f, "req"), st["req"], st.get("req_by"))
            if st.get("sent") is None:
                return None, None, unr
            b, _ = self._reach((f, "sent"), st["sent"], st.get("sent_by"))
            if a is None or b is None:  # nothing reachable yet on one side
                return None, None, unr
            dl, da = _delta(a, b)
            return round(dl, 3), round(da, 3), unr
        except (KeyError, TypeError, ValueError, IndexError):
            return None, None, False


def rod_speeds(hist, ts, rods) -> list:
    """Approach speed of each rod toward the rim [mm/s] over ROD_SPEED_WINDOW_S, from (ts, rods) history."""
    while hist and ts - hist[0][0] > ROD_SPEED_WINDOW_S + 1e-6:
        hist.popleft()
    v = [0.0] * 6
    if hist and ts - hist[0][0] >= ROD_SPEED_WINDOW_S / 2:  # not from samples too close in time
        t0, r0 = hist[0]
        for i in range(6):
            if rods[i] < ROD_SPEED_BAND_MM and math.isfinite(r0[i]):
                v[i] = max(0.0, (r0[i] - rods[i]) / (ts - t0))
    hist.append((ts, rods))
    return v


def _severity(r) -> tuple:
    """Order of reasons (level, kind, text, value): higher level first, then the lower clearance."""
    return (r[0], -r[3])


def assess(s: dict, tag: str | None) -> tuple[int, list]:
    """Level of one measured sample and its reasons [(level, kind, text, clearance)]."""
    sd = s.get("sleep_d", 1e9)
    retract = (tag in KNOWN_SAFE_RETRACT) or sd <= SLEEP_ATOL
    approach = retract or sd <= SLEEP_APPROACH
    motors = s.get("mode")
    out = []
    h = s.get("head_mm")
    if h is not None and math.isfinite(h):
        floor = RETRACT_FLOOR_MM if retract else HEAD_FLOOR_MM
        if h < floor:
            out.append((CONTACT, "head", f"Head {-h:.1f} mm into the shell model", h))
        elif h < HEAD_NEAR_MM and not approach:
            out.append((LOOK, "head", f"Head {h:.1f} mm from the shell model", h))
    rods, v = s.get("rods") or [], s.get("rod_v") or [0.0] * 6
    hit = [(rods[i], i) for i in range(min(6, len(rods))) if v[i] > 0 and rods[i] < ROD_HIT_TAU_S * v[i]]
    if hit:
        c, i = min(hit)
        out.append((CONTACT, "rod", f"Rod {i + 1} closing on the rim at {v[i]:.0f} mm/s, {c:.1f} mm", c))
    elif rods and min(rods) < ROD_TOUCH_MM:
        c = min(rods)
        out.append((LOOK, "rod", f"Rod {rods.index(c) + 1} {c:.1f} mm from the rim", c))
    if motors not in (None, "enabled") and out:
        out = [(min(lv, LOOK), k, f"{t} (motors {motors})", x) for lv, k, t, x in out]
    if tag and out:
        out = [(lv, k, f"{t}, {tag}", x) for lv, k, t, x in out]
    return max((r[0] for r in out), default=OK), out


# --------------------------------------------------------------------------------------------- trace parsing
def parse_trace_line(line: str):
    """A trace record (dict with "k"), or None when the line is malformed."""
    line = line.strip()
    if not line:
        return None
    try:
        r = json.loads(line)
    except ValueError:
        return None
    if not isinstance(r, dict) or not isinstance(r.get("k"), str):
        return None
    if r["k"] == "step" and not isinstance(r.get("w"), (int, float)):
        return None
    return r


def _budget_ms(headers: dict, f, steps=None) -> float | None:
    h = headers.get(f)
    if h and h.get("rate_hz"):
        return 1000.0 / float(h["rate_hz"])
    if steps:  # no header seen (the trace was joined late): the median period
        per = [s["per"] for s in steps if isinstance(s.get("per"), (int, float))]
        return float(np.median(per)) if per else None
    return None


def step_stats(steps: list, headers: dict) -> dict:
    """Filter figures over trace steps: effective changes (``e_mm``, ``e_deg``, see ``Effective``), classes, late
    ticks, step time; ``raw_max_mm`` and ``raw_max_deg`` compare the raw poses."""
    sent = [s for s in steps if s.get("sent") is not None]
    num = (int, float)
    ev = [s for s in sent if isinstance(s.get("e_mm"), num) and isinstance(s.get("e_deg"), num)]
    dm, dd = [s["e_mm"] for s in ev], [s["e_deg"] for s in ev]
    rv = [s for s in ev if not s.get("e_unr")]
    uv = [s for s in ev if s.get("e_unr")]
    ms = [s["ms"] for s in steps if isinstance(s.get("ms"), (int, float))]
    budgets = {}
    late = 0
    for s in steps:
        f = s.get("f")
        if f not in budgets:
            budgets[f] = _budget_ms(headers, f, [x for x in steps if x.get("f") == f])
        b, per = budgets[f], s.get("per")
        if b and isinstance(per, (int, float)) and LATE_FACTOR * b < per <= STALE_S * 1e3:  # longer: a pause
            late += 1
    b = [x for x in budgets.values() if x]
    return dict(ticks=len(steps), sent=len(sent), max_mm=max(dm, default=None), max_deg=max(dd, default=None),
                mean_mm=float(np.mean(dm)) if dm else None, late=late,
                unreachable=sum(bool(s.get("e_unr")) for s in steps),
                reach_max_mm=max((s["e_mm"] for s in rv), default=None),
                reach_max_deg=max((s["e_deg"] for s in rv), default=None),
                unr_max_mm=max((s["e_mm"] for s in uv), default=None),
                unr_max_deg=max((s["e_deg"] for s in uv), default=None),
                raw_max_mm=max((s["d_mm"] for s in sent if isinstance(s.get("d_mm"), num)), default=None),
                raw_max_deg=max((s["d_deg"] for s in sent if isinstance(s.get("d_deg"), num)), default=None),
                holds=sum(s.get("cls") == "held" for s in steps),
                nso=sum("no_safe_output" in (s.get("flags") or ()) for s in steps),
                errors=sum(s.get("cls") == "error" for s in steps),
                protected=sum(bool(s.get("prot")) for s in steps),
                p50=float(np.percentile(ms, 50)) if ms else None, p99=float(np.percentile(ms, 99)) if ms else None,
                max_ms=max(ms, default=None), budget_ms=min(b) if b else None)


def filter_reasons(st: dict, latched: bool) -> list:
    out = []
    if st["nso"]:
        out.append((LOOK, "nso", f"{st['nso']} NoSafeOutput"))
    if latched:
        out.append((LOOK, "latch", "Filter latched"))
    if st["holds"]:
        out.append((LOOK, "holds", f"{st['holds']} holds"))
    if st["errors"]:
        out.append((LOOK, "errors", f"{st['errors']} filter errors"))
    um, ud = st.get("unr_max_mm"), st.get("unr_max_deg")
    if um is not None and (um > CHANGE_NOTE_MM or ud > CHANGE_NOTE_DEG) and (
            st["reach_max_mm"] is None or um > st["reach_max_mm"] or ud > st["reach_max_deg"]):
        out.append((OK, "unreachable", f"Change up to {um:.1f} mm / {ud:.0f}° where the requested pose has no IK "
                    f"solution ({st['unreachable']} steps): the original would have frozen there"))
    if st["ticks"] and st["late"] > LATE_SHARE * st["ticks"]:
        out.append((LOOK, "late", f"{st['late']} late ticks of {st['ticks']}"))
    if st["p99"] is not None and st["budget_ms"] and st["p99"] > st["budget_ms"]:
        out.append((LOOK, "step", f"Filter step p99 {st['p99']:.1f} ms over the {st['budget_ms']:.1f} ms tick"))
    return out


# --------------------------------------------------------------------------------------------- live monitor
def state_url(url: str, hz: float) -> str:
    u = urlsplit(url if "://" in url else f"http://{url}")
    scheme = {"https": "wss", "wss": "wss"}.get(u.scheme, "ws")
    q = urlencode(dict(frequency=hz, with_head_pose="true", with_head_joints="true", with_body_yaw="true",
                       with_target_head_pose="true", with_target_body_yaw="true", with_antenna_positions="false",
                       use_pose_matrix="true"))
    return f"{scheme}://{u.netloc}/api/state/ws/full?{q}"


def _ts(v) -> float | None:
    try:
        return datetime.fromisoformat(str(v).replace("Z", "+00:00")).timestamp()
    except (TypeError, ValueError):
        return None


def _pose(v):
    if isinstance(v, dict) and "m" in v and len(v["m"]) == 16:
        return np.asarray(v["m"], float).reshape(4, 4)
    return None


class Monitor:
    """The live state: samples from the daemon, steps from the trace, the files of the record."""

    def __init__(self, out: Path, clearance=None, trace_source: str | None = None, url: str = "", effective=None):
        self.lock = threading.Lock()
        self.effective = effective
        self.out = out
        self.url = url
        self.clear = clearance
        self.trace_source = trace_source
        self.samples: collections.deque = collections.deque()
        self.rod_hist: collections.deque = collections.deque()
        self.state_rx: float | None = None
        self.state_error: str | None = "connecting"
        self.n_samples = 0
        self.bad_samples = 0
        self.min_head = None
        self.min_rod = None
        self.worst = None  # (level, text, wall time)
        self.steps: collections.deque = collections.deque()
        self.headers: dict = {}
        self.trace_rx: float | None = None
        self.trace_ended = False
        self.n_steps = 0
        self.malformed: collections.deque = collections.deque()  # robot wall times (or rx) of malformed lines
        self.n_malformed = 0
        self.dropped = 0
        self.dropped_at: float | None = None
        self.last_step: dict | None = None
        self.totals = collections.Counter()
        self.events: collections.deque = collections.deque()
        out.mkdir(parents=True, exist_ok=True)
        self._state_fh = open(out / "state.jsonl", "a", buffering=1, encoding="utf-8")  # noqa: SIM115
        self._trace_fh = open(out / "trace.jsonl", "a", buffering=1, encoding="utf-8") if trace_source else None  # noqa: SIM115

    def close(self):
        for fh in (self._state_fh, self._trace_fh):
            if fh is not None:
                fh.close()

    # ---- ingest
    def on_state(self, msg: str, rx: float | None = None) -> None:
        rx = time.monotonic() if rx is None else rx
        try:
            d = json.loads(msg)
            T = _pose(d.get("head_pose"))
            if T is None or not np.all(np.isfinite(T)):
                raise ValueError("no head pose")
            joints = d.get("head_joints")
            by = d.get("body_yaw")
            by = float(by) if by is not None else (float(joints[0]) if joints else 0.0)
            ts = _ts(d.get("timestamp")) or time.time()
            head, rods, sleep_d = self.clear(T, joints, by)
        except Exception as e:  # noqa: BLE001 - a bad sample is counted, never fatal
            with self.lock:
                self.bad_samples += 1
                self.state_error = f"bad state message: {e}"
            return
        with self.lock:
            v = rod_speeds(self.rod_hist, ts, rods)
            tg = _pose(d.get("target_head_pose"))
            s = dict(rx=time.time(), ts=ts, mode=d.get("control_mode"), head_mm=round(head, 3),
                     rods=[round(x, 3) for x in rods], rod_v=[round(x, 1) for x in v], sleep_d=round(sleep_d, 2),
                     by=by, pose=[round(float(x), 6) for x in T.ravel()],
                     joints=None if joints is None else [round(float(x), 6) for x in joints],
                     target=None if tg is None else [round(float(x), 6) for x in tg.ravel()],
                     target_by=d.get("target_body_yaw"))
            tag = self._tag_now(ts)
            s["level"], s["reasons"] = assess(s, tag)
            s["tag"] = tag
            self._state_fh.write(json.dumps({k: v for k, v in s.items() if k not in ("level", "reasons")}) + "\n")
            self.samples.append(s)
            while self.samples and ts - self.samples[0]["ts"] > max(PLOT_S, WINDOW_S):
                self.samples.popleft()
            self.state_rx, self.state_error = rx, None
            self.n_samples += 1
            if self.min_head is None or head < self.min_head[0]:
                self.min_head = (head, ts, tag)
            r = min(rods)
            if math.isfinite(r) and (self.min_rod is None or r < self.min_rod[0]):
                self.min_rod = (r, rods.index(r) + 1, ts, tag)
            if s["level"]:
                w = max(s["reasons"], key=_severity)
                if self.worst is None or _severity(w) > self.worst[3]:
                    self.worst = (w[0], w[2], ts, _severity(w))

    def _tag_now(self, ts):
        st = self.last_step
        if st is None or self.trace_rx is None or time.monotonic() - self.trace_rx > STALE_S:
            return None
        return st.get("tag")

    def on_trace_line(self, line: str, rx: float | None = None) -> None:
        rx = time.monotonic() if rx is None else rx
        r = parse_trace_line(line)
        with self.lock:
            if self._trace_fh is not None and line.strip():
                self._trace_fh.write(line.rstrip("\n") + "\n")
            if r is None:
                if line.strip():
                    self.n_malformed += 1
                    self.malformed.append(rx)
                return
            self.trace_rx = rx
            k = r["k"]
            if k == "header":
                self.headers[r.get("f")] = r
            elif k == "step":
                if self.effective is not None:
                    r["e_mm"], r["e_deg"], r["e_unr"] = self.effective(r)
                self.n_steps += 1
                self.last_step = r
                self.steps.append(r)
                while self.steps and r["w"] - self.steps[0]["w"] > WINDOW_S:
                    self.steps.popleft()
            elif k == "dropped":
                if r.get("total", 0) != self.dropped:
                    self.dropped, self.dropped_at = int(r.get("total", 0)), rx
            elif k in ("reset", "unlatch"):
                self.totals[k] += 1
                if isinstance(r.get("w"), (int, float)):
                    self.events.append(r)
                while self.events and self.events[-1]["w"] - self.events[0]["w"] > WINDOW_S:
                    self.events.popleft()

    def on_trace_end(self) -> None:
        with self.lock:
            self.trace_ended = True

    # ---- page
    def snapshot(self, now: float | None = None) -> dict:
        now = time.monotonic() if now is None else now
        with self.lock:
            return self._snapshot(now)

    def _snapshot(self, now: float) -> dict:
        reasons = []
        level = OK
        state_age = None if self.state_rx is None else now - self.state_rx
        fresh = state_age is not None and state_age <= STALE_S
        if self.state_rx is None:
            reasons.append((None, "state", f"No robot state ({self.state_error})"))
        elif not fresh:
            reasons.append((None, "state", f"No robot state for {state_age:.1f} s"
                            + (f" ({self.state_error})" if self.state_error else "")))
        cur = self.samples[-1] if self.samples else None
        recent = [s for s in self.samples if cur and cur["ts"] - s["ts"] <= WINDOW_S]
        worst = {}
        for s in recent:
            for r in s["reasons"]:
                if r[1] not in worst or _severity(r) > _severity(worst[r[1]]):
                    worst[r[1]] = r
        reasons += sorted(worst.values(), key=lambda x: -x[0])
        # filter
        filt = None
        if self.trace_source:
            trace_age = None if self.trace_rx is None else now - self.trace_rx
            ls = self.last_step
            # the window ends now on the robot's clock (state and trace come from the same machine)
            if cur is not None:
                robot_now = cur["ts"] + (now - self.state_rx)
            elif ls is not None:
                robot_now = ls["w"] + trace_age
            else:
                robot_now = 0.0
            st = step_stats([x for x in self.steps if robot_now - x["w"] <= WINDOW_S], self.headers)
            if trace_age is not None and trace_age > STALE_S:
                ls = None  # the figures "now" need a current step
            latched = bool(self.last_step and self.last_step.get("latched"))
            reasons += filter_reasons(st, latched)
            if self.trace_rx is None:
                reasons.append((LOOK, "trace", "No trace data" + (" (trace ended)" if self.trace_ended else "")))
            elif trace_age > STALE_S:
                reasons.append((LOOK, "trace", f"No filter step for {trace_age:.0f} s"
                                + (" (trace ended)" if self.trace_ended else "")))
            if self.dropped_at is not None and now - self.dropped_at <= WINDOW_S:
                reasons.append((LOOK, "dropped", f"Trace dropped {self.dropped} records"))
            while self.malformed and now - self.malformed[0] > WINDOW_S:
                self.malformed.popleft()
            if self.malformed:
                reasons.append((LOOK, "malformed", f"{len(self.malformed)} malformed trace lines"))
            filt = dict(st, latched=latched, age_s=trace_age, steps_total=self.n_steps, dropped=self.dropped,
                        malformed=self.n_malformed, resets=self.totals["reset"], unlatches=self.totals["unlatch"],
                        unlatches_window=sum(e["k"] == "unlatch" and robot_now - e["w"] <= WINDOW_S
                                             for e in self.events),
                        ended=self.trace_ended, cls=ls.get("cls") if ls else None,
                        e_mm=ls.get("e_mm") if ls else None, e_deg=ls.get("e_deg") if ls else None,
                        protected=bool(ls and ls.get("prot")))
        reasons.sort(key=lambda r: -(3 if r[0] is None else r[0]))
        lv = [r[0] for r in reasons]
        status = None if None in lv else max(lv, default=OK)
        level = status
        tag = self._tag_now(cur["ts"]) if cur else None
        plot = []
        if cur:
            pts = [s for s in self.samples if cur["ts"] - s["ts"] <= PLOT_S]
            step = max(1, len(pts) // 400)
            plot = [[round(s["ts"] - cur["ts"], 2), s["head_mm"], min(s["rods"])] for s in pts[::step]]
        return dict(
            status=STATUS[level], level=level,
            reasons=[dict(level=STATUS[r[0]], text=r[2]) for r in reasons],
            move=tag, sleep=bool(cur and cur["sleep_d"] <= SLEEP_ATOL), mode=cur["mode"] if cur else None,
            state_age_s=state_age, samples=self.n_samples, bad_samples=self.bad_samples,
            head_mm=cur["head_mm"] if cur and fresh else None,
            rod_mm=min(cur["rods"]) if cur and fresh else None,
            rod=(cur["rods"].index(min(cur["rods"])) + 1) if cur and fresh else None,
            min_head=None if self.min_head is None else dict(mm=self.min_head[0], ago_s=_ago(cur, self.min_head[1]),
                                                             move=self.min_head[2]),
            min_rod=None if self.min_rod is None else dict(mm=self.min_rod[0], rod=self.min_rod[1],
                                                           ago_s=_ago(cur, self.min_rod[2]), move=self.min_rod[3]),
            worst=None if self.worst is None else dict(level=STATUS[self.worst[0]], text=self.worst[1],
                                                       ago_s=_ago(cur, self.worst[2])),
            plot=plot, thresholds=dict(head_near=HEAD_NEAR_MM, rod_touch=ROD_TOUCH_MM, window_s=WINDOW_S),
            filter=filt, trace=bool(self.trace_source), out=str(self.out))


def _ago(cur, ts):
    return None if cur is None else round(cur["ts"] - ts, 1)


# --------------------------------------------------------------------------------------------- readers
def read_state(mon: Monitor, url: str, stop: threading.Event) -> None:
    """The daemon's state stream into ``mon``; reconnects. Never sends a message."""
    from websockets.sync.client import connect

    while not stop.is_set():
        try:
            with connect(url, open_timeout=3, close_timeout=1, max_size=1 << 20) as ws:
                last = time.monotonic()
                while not stop.is_set():
                    try:
                        msg = ws.recv(timeout=0.25)
                    except TimeoutError:
                        if time.monotonic() - last > RECONNECT_S:
                            with mon.lock:
                                mon.state_error = "stream silent, reconnecting"
                            break
                        continue
                    last = time.monotonic()
                    mon.on_state(msg if isinstance(msg, str) else msg.decode("utf-8", "replace"))
        except Exception as e:  # noqa: BLE001
            with mon.lock:
                mon.state_error = f"{type(e).__name__}: {e}"[:200]
        stop.wait(1.0)


def read_trace(mon: Monitor, source: str, stop: threading.Event) -> None:
    """Trace lines from stdin ("-") or a file followed like ``tail -F``."""
    if source == "-":
        for line in sys.stdin:
            if stop.is_set():
                break
            mon.on_trace_line(line)
        mon.on_trace_end()
        return
    fh, pos, buf = None, 0, ""
    while not stop.is_set():
        try:
            if fh is None:
                fh, pos, buf = open(source, encoding="utf-8", errors="replace"), 0, ""  # noqa: SIM115
            if os.stat(source).st_size < pos:  # truncated: a new run
                fh.close()
                fh = None
                continue
            chunk = fh.read()
            if not chunk:
                stop.wait(0.1)
                continue
            pos = fh.tell()
            buf += chunk
            *lines, buf = buf.split("\n")
            for line in lines:
                mon.on_trace_line(line)
        except OSError:
            if fh is not None:
                fh.close()
            fh = None
            stop.wait(0.5)


# --------------------------------------------------------------------------------------------- summary
def _load_jsonl(path: Path):
    good, bad = [], 0
    if not path.is_file():
        return None, 0
    with open(path, encoding="utf-8", errors="replace") as fh:
        for line in fh:
            if not line.strip():
                continue
            try:
                r = json.loads(line)
                if not isinstance(r, dict):
                    raise ValueError
                good.append(r)
            except ValueError:
                bad += 1
    return good, bad


def summarize(out: Path, effective: Effective | None = None) -> dict:
    """The run's summary from the files in ``out``: per move and overall."""
    samples, bad_samples = _load_jsonl(out / "state.jsonl")
    samples = sorted(samples or [], key=lambda s: s.get("ts", 0))
    trace, _ = _load_jsonl(out / "trace.jsonl")
    malformed = 0
    recs = []
    if trace is not None:
        with open(out / "trace.jsonl", encoding="utf-8", errors="replace") as fh:
            for line in fh:
                r = parse_trace_line(line)
                if r is None:
                    malformed += bool(line.strip())
                else:
                    recs.append(r)
    has_trace = trace is not None and any(r["k"] == "step" for r in recs)
    if has_trace:
        eff = effective or Effective()
        for r in recs:  # in file order: the hold of an unreachable pose follows each filter's own sequence
            if r["k"] == "step":
                r["e_mm"], r["e_deg"], r["e_unr"] = eff(r)
    headers = {r.get("f"): r for r in recs if r["k"] == "header"}
    steps = sorted((r for r in recs if r["k"] == "step"), key=lambda r: r["w"])
    dropped = max((int(r.get("total", 0)) for r in recs if r["k"] == "dropped"), default=0)
    sw = [s["w"] for s in steps]
    hist: collections.deque = collections.deque()
    rows: dict = collections.OrderedDict()

    def row(tag):
        return rows.setdefault(tag, dict(move=tag, steps=[], head=None, rod=None, level=OK, reasons={}))

    gaps, gap_s = 0, 0.0
    prev = None
    for s in samples:
        ts = s.get("ts")
        if not isinstance(ts, (int, float)):
            continue
        if prev is not None and ts - prev > STALE_S:
            gaps, gap_s = gaps + 1, gap_s + ts - prev
        prev = ts
        tag = None
        if has_trace:
            i = bisect.bisect_right(sw, ts) - 1
            if i >= 0 and ts - sw[i] <= STALE_S:
                tag = steps[i].get("tag") or "(untagged)"
            else:
                tag = "(no filter step)"
        rods = s.get("rods") or []
        s = dict(s, rod_v=rod_speeds(hist, ts, rods) if len(rods) == 6 else [0.0] * 6)
        lv, reasons = assess(s, None if tag and tag.startswith("(") else tag)
        r = row(tag or "(whole run)")
        h = s.get("head_mm")
        if isinstance(h, (int, float)) and (r["head"] is None or h < r["head"]):
            r["head"] = h
        if rods and (r["rod"] is None or min(rods) < r["rod"][0]):
            r["rod"] = (min(rods), rods.index(min(rods)) + 1)
        r["level"] = max(r["level"], lv)
        for x in reasons:
            if x[1] not in r["reasons"] or _severity(x) > _severity(r["reasons"][x[1]]):
                r["reasons"][x[1]] = x + (ts,)
    for st in steps:
        row(st.get("tag") or "(untagged)")["steps"].append(st)
    unlatches = 0
    for ev in recs:  # an unlatch counts for the move of the next step
        if ev["k"] != "unlatch" or not isinstance(ev.get("w"), (int, float)):
            continue
        unlatches += 1
        i = min(bisect.bisect_left(sw, ev["w"]), len(steps) - 1)
        if i >= 0:
            r = row(steps[i].get("tag") or "(untagged)")
            r["unlatch"] = r.get("unlatch", 0) + 1
    table = []
    overall, why = OK, []
    for r in rows.values():
        ss = step_stats(r["steps"], headers) if has_trace else None
        table.append(dict(move=r["move"], ticks=ss["ticks"] if ss else None, head_min_mm=r["head"],
                          rod_min_mm=r["rod"][0] if r["rod"] else None, rod=r["rod"][1] if r["rod"] else None,
                          change_max_mm=ss and ss["max_mm"], change_max_deg=ss and ss["max_deg"],
                          reach_change_max_mm=ss and ss["reach_max_mm"], reach_change_max_deg=ss and ss["reach_max_deg"],
                          unreachable=ss and ss["unreachable"],
                          change_mean_mm=ss and ss["mean_mm"], late=ss and ss["late"], holds=ss and ss["holds"],
                          nso=ss and ss["nso"], unlatch=r.get("unlatch", 0) if ss else None,
                          step_p99_ms=ss and ss["p99"], raw_change_max_mm=ss and ss["raw_max_mm"],
                          raw_change_max_deg=ss and ss["raw_max_deg"], level=STATUS[r["level"]]))
        for rl, _, text, _, ts in r["reasons"].values():
            if rl > OK:
                why.append((rl, f"{text} at {datetime.fromtimestamp(ts).strftime('%H:%M:%S')}"))
        if ss:
            for rl, _, text in filter_reasons(ss, any(x.get("latched") for x in r["steps"])):
                why.append((rl, f"{text}, {r['move']}"))
        overall = max(overall, r["level"])
    all_st = step_stats(steps, headers) if has_trace else None
    if dropped:
        why.append((LOOK, f"Trace dropped {dropped} records"))
    if malformed:
        why.append((LOOK, f"{malformed} malformed trace lines"))
    if gaps:
        why.append((LOOK, f"Robot state missing {gaps} times, {gap_s:.1f} s in all"))
    if bad_samples:
        why.append((LOOK, f"{bad_samples} unreadable state lines"))
    overall = max([overall] + [w[0] for w in why])
    if not samples:
        overall = None
        why.insert(0, (None, "No robot state recorded"))
    why.sort(key=lambda w: -(w[0] if w[0] is not None else 3))
    dur = samples[-1]["ts"] - samples[0]["ts"] if len(samples) > 1 else 0.0
    return dict(verdict=STATUS[overall], reasons=[w[1] for w in why], moves=table, trace=has_trace,
                samples=len(samples), duration_s=dur, steps=len(steps), unlatches=unlatches, dropped=dropped,
                malformed=malformed,
                filter=all_st, thresholds=THRESHOLDS)


def _f(x, fmt="{:.1f}"):
    return "-" if x is None else fmt.format(x)


def format_summary(r: dict) -> str:
    L = [f"Run: {r['duration_s']:.0f} s of robot state ({r['samples']} samples)"
         + (f", {r['steps']} filter steps" if r["trace"] else "")]
    L.append("Clearance: measured head and rod positions (joint encoders) on the rim60 shell model, not contact "
             "sensing.")
    if not r["trace"]:
        L.append("No trace: per-move and filter data are missing.")
    else:
        L.append("Change: the pose the robot reaches for the requested vs the sent pose (daemon IK, joint limits, FK; "
                 "a pose with no IK solution holds the previous one), max and mean over all ticks; 'reach' only where "
                 "the requested pose has an IK solution; 'unr': ticks whose requested pose has none.")
    L.append("")
    hdr = (f"{'move':<24s} {'ticks':>6s} {'head min':>8s} {'rod min':>8s} {'chg max':>7s} {'max°':>6s} {'mean':>6s} "
           f"{'reach':>6s} {'reach°':>6s} {'unr':>5s} "
           f"{'late':>5s} {'holds':>5s} {'NSO':>4s} {'unl':>4s} {'p99 ms':>6s}  status")
    L.append(hdr)
    for m in r["moves"]:
        rod = "-" if m["rod_min_mm"] is None else f"{m['rod_min_mm']:.1f} r{m['rod']}"
        L.append(f"{str(m['move'])[:24]:<24s} {_f(m['ticks'], '{:d}'):>6s} {_f(m['head_min_mm']):>8s} {rod:>8s} "
                 f"{_f(m['change_max_mm']):>7s} {_f(m['change_max_deg']):>6s} {_f(m['change_mean_mm'], '{:.2f}'):>6s} "
                 f"{_f(m['reach_change_max_mm']):>6s} {_f(m['reach_change_max_deg']):>6s} {_f(m['unreachable'], '{:d}'):>5s} "
                 f"{_f(m['late'], '{:d}'):>5s} {_f(m['holds'], '{:d}'):>5s} {_f(m['nso'], '{:d}'):>4s} "
                 f"{_f(m['unlatch'], '{:d}'):>4s} "
                 f"{_f(m['step_p99_ms'], '{:.2f}'):>6s}  {m['level']}")
    L.append("")
    L.append(f"Verdict: {r['verdict']}")
    L += [f"  - {w}" for w in r["reasons"]]
    return "\n".join(L)


def write_summary(out: Path) -> str:
    r = summarize(out)
    text = format_summary(r)
    (out / "summary.json").write_text(json.dumps(r, indent=1))
    (out / "summary.txt").write_text(text + "\n")
    return text


# --------------------------------------------------------------------------------------------- http
def serve(mon: Monitor, port: int) -> ThreadingHTTPServer:
    from .monitor_page import PAGE

    class H(BaseHTTPRequestHandler):
        def do_GET(self):  # noqa: N802
            if self.path == "/":
                body, ctype = PAGE.encode(), "text/html; charset=utf-8"
            elif self.path == "/status.json":
                body, ctype = json.dumps(mon.snapshot(), allow_nan=False, default=str).encode(), "application/json"
            else:
                self.send_error(404)
                return
            self.send_response(200)
            self.send_header("Content-Type", ctype)
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def log_message(self, *a):
            pass

    httpd = ThreadingHTTPServer(("127.0.0.1", port), H)
    httpd.daemon_threads = True
    threading.Thread(target=httpd.serve_forever, name="safeshell-monitor-http", daemon=True).start()
    return httpd


# --------------------------------------------------------------------------------------------- cli
def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="safeshell-monitor", description=__doc__.split("\n\n")[0])
    ap.add_argument("--url", help="the daemon, e.g. http://<robot>:8000")
    ap.add_argument("--trace", help="the app's SAFESHELL_TRACE file, or - for stdin "
                    "(ssh <robot> tail -n +1 -F <file> | safeshell-monitor ... --trace -)")
    ap.add_argument("--out", help="record directory (default: ./safeshell-run-<date>-<time>)")
    ap.add_argument("--port", type=int, default=8770, help="local page port (default 8770)")
    ap.add_argument("--hz", type=float, default=STREAM_HZ, help=f"state stream rate (default {STREAM_HZ:g})")
    ap.add_argument("--summary", metavar="DIR", help="print the summary of a recorded run and exit")
    a = ap.parse_args(argv)
    if a.summary:
        if not (Path(a.summary) / "state.jsonl").is_file():
            print(f"error: {a.summary}: no state.jsonl", file=sys.stderr)
            return 2
        print(write_summary(Path(a.summary)))
        return 0
    if not a.url:
        ap.error("give --url, or --summary DIR")
    out = Path(a.out or f"safeshell-run-{datetime.now().strftime('%Y%m%d-%H%M%S')}")
    try:
        clear = Clearance()
    except RuntimeError as e:  # GeometryNotBuilt: the build command is in the message
        print(f"error: {e}", file=sys.stderr)
        return 2
    url = state_url(a.url, a.hz)
    mon = Monitor(out, clear, a.trace, url, Effective() if a.trace else None)
    (out / "monitor.json").write_text(json.dumps(dict(
        started=time.time(), url=url, trace=a.trace, geometry=GEOMETRY, geometry_sha256=clear.geometry_sha256,
        package=_version(), thresholds=THRESHOLDS), indent=1))
    try:
        httpd = serve(mon, a.port)
    except OSError as e:
        print(f"error: port {a.port}: {e}", file=sys.stderr)
        return 2
    stop = threading.Event()
    threading.Thread(target=read_state, args=(mon, url, stop), name="safeshell-monitor-state", daemon=True).start()
    if a.trace:
        threading.Thread(target=read_trace, args=(mon, a.trace, stop), name="safeshell-monitor-trace",
                         daemon=True).start()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop.set())
    print(f"safeshell-monitor: http://127.0.0.1:{a.port}  reading {url}  recording to {out}", file=sys.stderr)
    while not stop.wait(0.5):
        pass
    httpd.shutdown()
    with mon.lock:
        mon.close()
    print(write_summary(out))
    return 0


def _version() -> str:
    from . import __version__

    return __version__


if __name__ == "__main__":
    sys.exit(main())

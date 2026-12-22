"""Gate for #33 option 2: ``guard(robot)`` with the filter on the time elapsed between calls (``rate_hz=None``),
against the fixed-rate filter given the correct rate on the same call times (the control).

Both go through ``guard`` itself, with a fake robot (its measured pose: the last head sent, the first request at the
start) and a fake clock (``api.time.monotonic``). The outputs are scored with ``rate_experiment``'s scorer: held over
their true intervals, resampled at 400 Hz (borderline cases also at 800 Hz), the achieved motion predicted from rest
(``predict_move``), the head rule and the study's rod criterion. Nothing is sent anywhere.

    python tools/guard_rate/elapsed_experiment.py main      # results/elapsed/main.<machine>.jsonl
    python tools/guard_rate/elapsed_experiment.py wide      # results/elapsed/wide.<machine>.jsonl
    python tools/guard_rate/elapsed_experiment.py bitcheck --dump X.npz [--native path/_native.abi3.so]
    python tools/guard_rate/elapsed_experiment.py bitcheck --compare A.npz B.npz
    python tools/guard_rate/elapsed_experiment.py timing [--native ...] --label today|elapsed
    python tools/guard_rate/elapsed_report.py               # results/elapsed/summary.md

Schedules (call times over the move; realisation ``seed`` 0..4, a phase of the call grid or a random seed):
    u30 u50 u60 u100   uniform (rate_experiment)
    jit                santa-like loop (rate_experiment): 1/60 s sleep plus 2.6 to 5.0 ms, 46 to 52 Hz
    altfull            10 and 30 ms alternating over the whole move (rate_experiment's ``alt``)
    cold               the guard starts 0.3 s before the approach to the shell (measured pose: the request then,
                       at rest), 60 Hz
    switch             50 Hz, then 60 Hz from 0.25 s before the approach to 0.15 s after, then 46 Hz
    alt                50 Hz, with 10/30 ms alternating from 0.5 s before the approach to 0.5 s after
    stall              50 Hz, with one stall of 0.2 s starting 0.15 s before the approach
    burst              50 Hz, with 8 more calls 1 ms apart after the call 0.1 s before the approach
The approach: the time of the lowest predicted head-rule or rod value of the unfiltered request (400 Hz).

Controls: uniform: that rate; the others: the time-weighted mean rate (calls / time) on the same call times; for
``switch`` also stationary runs of the fixed filter on u50, u60 and u46 (``stat50``, ``stat60``, ``stat46``).
"""

from __future__ import annotations

import argparse
import json
import os
import sys
import time
import zlib
from concurrent.futures import ProcessPoolExecutor, as_completed
from functools import lru_cache
from types import SimpleNamespace

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
if os.environ.get("SS33_NATIVE"):
    # another build of the extension (the one before the change: bit identity, today's timing), installed as the
    # package's before anything imports it
    import importlib.machinery
    import importlib.util

    _ld = importlib.machinery.ExtensionFileLoader("_native", os.environ["SS33_NATIVE"])
    _mod = importlib.util.module_from_spec(importlib.util.spec_from_file_location("_native", _ld.path, loader=_ld))
    _ld.exec_module(_mod)
    sys.modules["reachy_mini_safeshell._native"] = _mod
import rate_experiment as R  # noqa: E402

RES = os.path.join(R.RES, "elapsed")
MAIN_MOVES = ["dance2", "dying1", "headbanger_combo", "reprimand2", "curious1", "helpful1", "side_to_side_sway"]
MAIN_SCHEDS = ["cold", "switch", "alt", "jit", "u30", "u50", "u60", "u100", "stall", "burst"]
WIDE_SCHEDS = ["u30", "u50", "u60", "u100", "jit", "altfull"]
SEEDS = 5
BORDER_MM = 0.5  # a minimum within this of 0 (or a verdict that differs) is also scored at 800 Hz
MIN_DT_S, GAP_S, RELEASE_MM_S, RELEASE_DEG_S, SPEED_FACTOR, SPEED_WINDOW_S = 0.005, 0.1, 25.0, 30.0, 1.2, 0.5


def direct_filter(rate: float | None):
    """The filter of SafePoseFilter: fixed ``rate`` or elapsed (None)."""
    _, geo, rm = R._env()
    o = dict(max_queries=600, mode="enforce")
    o.update(dict(elapsed=True) if rate is None else dict(rate_hz=rate))
    return R._env()[0].FilterV2(geo, rm, None, causal=True, overrides=json.dumps(o))


# ------------------------------------------------------------------------------------------- schedules
@lru_cache(maxsize=8)
def approach(name: str) -> float:
    """Time [s] of the lowest predicted head-rule or rod value of the unfiltered request (400 Hz)."""
    from reachy_mini_safeshell._core.frames import world_to_body

    m = R.move(name)
    t = np.arange(0.0, m.duration, 1 / 400)
    body = np.array([world_to_body(*m.at(x)) for x in t])
    p = R.predict(R.evaluator(400.0), body)
    v = np.minimum(np.nan_to_num(p["head"], nan=1e3), np.nan_to_num(p["rod"], nan=1e3))
    return float(t[int(np.argmin(v))])


def _grid(t0: float, t1: float, dt: float) -> list[float]:
    n = int(np.floor((t1 - t0) / dt + 1e-9))
    return [t0 + k * dt for k in range(n + 1)]


def schedule(kind: str, name: str, seed: int) -> tuple[np.ndarray, float]:
    """(call times, control rate)."""
    dur = R.move(name).duration
    if kind in ("u30", "u50", "u60", "u100", "u46", "jit"):
        t = R.schedule(kind, dur, seed)
    elif kind == "altfull":
        t = R.schedule("alt", dur, seed)
    else:
        ta = min(max(approach(name), 0.6), dur - 0.6)
        ph = seed / SEEDS * 0.02
        if kind == "cold":
            t = np.array(_grid(max(0.0, ta - 0.3) + seed / SEEDS / 60, dur - 1 / 60, 1 / 60))
        elif kind == "switch":
            a = _grid(ph, ta - 0.25, 1 / 50)
            b = _grid(a[-1] + 1 / 60, ta + 0.15, 1 / 60)
            c = _grid(b[-1] + 1 / 46, dur - 1 / 46, 1 / 46)
            t = np.array(a + b + c)
        elif kind == "alt":
            a = _grid(ph, ta - 0.5, 0.02)
            b, x, k = [], a[-1], 0
            while x < ta + 0.5:
                x += 0.010 if k % 2 == 0 else 0.030
                b.append(x)
                k += 1
            c = _grid(b[-1] + 0.02, dur - 0.02, 0.02)
            t = np.array(a + b + c)
        elif kind in ("stall", "burst"):
            g = _grid(ph, dur - 0.02, 0.02)
            if kind == "stall":
                ks = next(k for k, x in enumerate(g) if x >= ta - 0.15)
                t = np.array(g[: ks + 1] + [x + 0.2 - 0.02 for x in g[ks + 1:]])
                t = t[t < dur]
            else:
                kb = next(k for k, x in enumerate(g) if x >= ta - 0.1)
                t = np.array(g[: kb + 1] + [g[kb] + i * 0.001 for i in range(1, 9)] + g[kb + 1:])
        else:
            raise ValueError(kind)
    if kind.startswith("u"):
        rate = float(kind[1:])
    else:
        rate = float(round((len(t) - 1) / (t[-1] - t[0]), 3))  # time-weighted mean rate
    return np.asarray(t, float), rate


# ------------------------------------------------------------------------------------------- guard runs
CLOCK = [0.0]
GRID_HZ = [None]  # --grid: diagnostic internal grid of the elapsed filter (None: the shipped 50 Hz)
T0 = 1000.0  # the fake monotonic clock at the move's start


class Robot:
    """The part of ReachyMini the guard uses: the measured pose is the last head sent (at rest: the first one)."""

    def __init__(self, pose, yaw):
        self.pose, self.yaw = np.asarray(pose, float), float(yaw)

    def get_current_head_pose(self):
        return self.pose

    def get_current_joint_positions(self):
        return [self.yaw] + [0.0] * 6, [0.0, 0.0]

    def set_target(self, head=None, antennas=None, body_yaw=None):
        if head is not None:
            self.pose, self.yaw = np.asarray(head, float), float(body_yaw)


def run_guard(name: str, times: np.ndarray, rate: float | None, member: int = 0) -> dict:
    """One run through ``safeshell.guard`` (``rate`` None: elapsed). Outputs and requests in the filter's body frame,
    as rate_experiment.run_filter; a call with no head sent keeps the previous output."""
    import reachy_mini_safeshell as safeshell
    from reachy_mini_safeshell._core import api
    from reachy_mini_safeshell._core.frames import world_to_body

    api.time = SimpleNamespace(monotonic=lambda: CLOCK[0])
    heads, yaws = R.requests(name, times, member)
    g = safeshell.guard(Robot(heads[0], yaws[0]), rate)
    if rate is None and GRID_HZ[0]:
        # diagnostic only (--grid): the elapsed filter on another internal grid than the shipped 50 Hz
        native, geo, rm = R._env()
        g._f._f = native.FilterV2(geo, rm, None, causal=True, overrides=json.dumps(
            dict(elapsed=True, rate_hz=GRID_HZ[0], max_queries=600, mode="enforce")))
    f = g._f._f
    out, req, cls, flags, cost = [], [], [], [], []
    prev = world_to_body(heads[0], yaws[0])
    for k, t in enumerate(times):
        CLOCK[0] = T0 + float(t)
        sent = g.set_target(heads[k], None, yaws[k], name)
        L = f.last or {}
        fl = list(L.get("flags", []))
        bp = np.asarray(L.get("body_pose", np.full((4, 4), np.nan)))
        if sent is not None and np.all(np.isfinite(bp)):
            prev = bp
        out.append(prev)
        failed = any(x in fl for x in ("deadline", "budget", "error", "latched", "no_safe_output", "unsafe_seed"))
        rb = L.get("request_body_pose")
        req.append(world_to_body(heads[k], yaws[k]) if failed or rb is None else np.asarray(rb))
        cls.append(L.get("cls"))
        flags.append(fl)
        cost.append(float(L.get("cost_s", 0.0)))
    return dict(out=np.array(out), req=np.array(req), cls=cls, flags=flags, cost=np.array(cost))


def jumps(times: np.ndarray, out: np.ndarray, req: np.ndarray) -> dict:
    """Output steps against the limits in real speed (the elapsed filter's rule, recomputed from the effective
    requests): per processed call (MIN_DT_S apart), step <= max(1.2 x the request's speed over the last 0.5 s since
    the last gap, release speed) x min(interval, GAP_S). Worst ratio per axis (> 1: above the limit), and the worst
    output speed [mm/s, deg/s]."""
    lin, ang = R._dev(out[1:], out[:-1])
    rl, ra = R._dev(req[1:], req[:-1])
    worst = [0.0, 0.0]
    vmax_out = [0.0, 0.0]
    speeds: list[tuple[float, float, float]] = []
    last = 0  # index of the last processed call
    for k in range(1, len(times)):
        d = times[k] - times[last]
        if d < MIN_DT_S:
            continue
        dl, da = R._dev(out[k:k + 1], out[last:last + 1])
        sl, sa = R._dev(req[k:k + 1], req[last:last + 1])
        if d > GAP_S:
            speeds.clear()
        else:
            speeds.append((times[k], sl[0] / d, sa[0] / d))
        speeds = [s for s in speeds if s[0] > times[k] - SPEED_WINDOW_S + 1e-9]
        vl = max([s[1] for s in speeds], default=0.0)
        va = max([s[2] for s in speeds], default=0.0)
        lim_l = max(SPEED_FACTOR * vl, RELEASE_MM_S) * min(d, GAP_S)
        lim_a = max(SPEED_FACTOR * va, RELEASE_DEG_S) * min(d, GAP_S)
        worst = [max(worst[0], dl[0] / lim_l), max(worst[1], da[0] / lim_a)]
        vmax_out = [max(vmax_out[0], dl[0] / d), max(vmax_out[1], da[0] / d)]
        last = k
    del lin, ang, rl, ra
    return dict(jump_ratio_mm=worst[0], jump_ratio_deg=worst[1], out_speed_mm_s=vmax_out[0],
                out_speed_deg_s=vmax_out[1])


def run_and_score(name, times, rate, eval_hz=400.0, member=0) -> dict:
    r = run_guard(name, times, rate, member)
    n = len(r["cls"])
    fl = [x for f in r["flags"] for x in f]
    row = dict(rate=rate, n=n, app=R.score(times, r["out"], r["req"], eval_hz),
               vel_corr=R.vel_corr(times, r["req"], r["out"]),
               held=sum(c in ("held", "fallback") for c in r["cls"]) / n,
               fail=sorted({x for x in fl if x in ("deadline", "budget", "latched", "error", "no_safe_output")}),
               budget=fl.count("budget"), cost_p99_us=float(np.percentile(r["cost"], 99) * 1e6), **jumps(times, r["out"], r["req"]))
    row["_r"] = r
    return row


def _border(a: dict, b: dict) -> bool:
    vals = [a["app"]["head"], a["app"]["rod"], b["app"]["head"], b["app"]["rod"]]
    return a["app"]["contact"] != b["app"]["contact"] or min(abs(v) for v in vals if np.isfinite(v)) < BORDER_MM


def job(args) -> list[dict]:
    """One (move, schedule): every realisation, elapsed and control (and the stationary runs for ``switch``);
    borderline pairs rescored at 800 Hz; a new contact gets the 1 nm noise of both variants (members 1 to 4)."""
    name, sched, machine, commit = args
    rows = []
    for seed in range(SEEDS):
        times, rate = schedule(sched, name, seed)
        base = dict(move=name, sched=sched, seed=seed, machine=machine, commit=commit, control_rate=rate, n=len(times),
                    min_dt_ms=float(np.min(np.diff(times)) * 1e3), approach_s=approach(name))
        el, ct = run_and_score(name, times, None), run_and_score(name, times, rate)
        if _border(el, ct):
            for x in (el, ct):
                x["app800"] = R.score(times, x["_r"]["out"], x["_r"]["req"], 800.0)
        new = [c for c in "HR" if c in el["app"]["contact"] and c not in ct["app"]["contact"]]
        if new:
            for x, rr in ((el, None), (ct, rate)):
                x["nm"] = [R.score(times, (y := run_guard(name, times, rr, m))["out"], y["req"], 400.0)["contact"]
                           for m in range(1, 5)]
        for v, x in (("elapsed", el), ("control", ct)):
            x.pop("_r")
            rows.append(dict(base, variant=v, **x))
        if sched == "switch":
            for hz in (50, 60, 46):
                st, _ = schedule(f"u{hz}", name, seed)
                x = run_and_score(name, st, float(hz))
                x.pop("_r")
                rows.append(dict(base, variant=f"stat{hz}", **x))
    return rows


def _init(grid):
    GRID_HZ[0] = grid


def cmd_grid(a, scheds, moves, tag):
    os.makedirs(RES, exist_ok=True)
    if a.grid:
        tag = f"{tag}_grid{a.grid:g}"
    out = os.path.join(RES, f"{tag}.{a.machine}.jsonl")
    done = set()
    if os.path.exists(out):
        done = {(r["move"], r["sched"]) for r in map(json.loads, open(out))}
    commit = a.commit or R.git_commit()
    jobs = [(m, s, a.machine, commit) for m in (a.moves or moves) for s in (a.schedules or scheds) if (m, s) not in done]
    jobs.sort(key=lambda j: -R.move(j[0]).duration)
    print(f"{len(jobs)} jobs ({len(done)} done) -> {out}, commit {commit}", flush=True)
    t0 = time.time()
    with ProcessPoolExecutor(a.jobs, initializer=_init, initargs=(a.grid,)) as ex, open(out, "a") as fh:
        futs = {ex.submit(job, j): j for j in jobs}
        for i, fu in enumerate(as_completed(futs)):
            for r in fu.result():
                fh.write(json.dumps(r) + "\n")
            fh.flush()
            print(f"  {i + 1}/{len(jobs)} {futs[fu][:2]} {time.time() - t0:.0f} s", flush=True)


# ------------------------------------------------------------------------------------------- bit identity
BIT_CASES = [(m, s, g) for m in ("dance2", "dying1", "helpful1", "reprimand2") for s, g in
             (("u50", 50.0), ("u60", 60.0), ("jit", 60.0), ("alt", 50.0), ("u30", 30.0), ("u100", 100.0))]


def cmd_bitcheck(a):
    if a.compare:
        x, y = np.load(a.compare[0]), np.load(a.compare[1])
        bad = [k for k in x.files if not np.array_equal(x[k], y[k], equal_nan=True)]
        print(f"{len(x.files)} arrays compared, {len(bad)} differ: {bad}")
        return 1 if bad or set(x.files) != set(y.files) else 0
    arrays = {}
    for name, s, g in BIT_CASES:
        times = R.schedule(s, R.move(name).duration, 0)
        heads, yaws = R.requests(name, times)
        f = direct_filter(g)
        f.seed_measured(heads[0], yaws[0])
        pose, by, sl, cl = [], [], [], []
        for k, t in enumerate(times):
            p, b, c, slack, fl = f.step(heads[k], yaws[k], float(t), name)
            pose.append(np.asarray(p))
            by.append(b)
            sl.append(slack)
            cl.append(zlib.crc32(repr((c, list(fl))).encode()))
        key = f"{name}_{s}_{g:g}"
        arrays[key + "_pose"], arrays[key + "_by"] = np.array(pose), np.array(by)
        arrays[key + "_slack"], arrays[key + "_cls"] = np.array(sl), np.array(cl)
    np.savez(a.dump, **arrays)
    print(f"{len(BIT_CASES)} runs -> {a.dump}")


# ------------------------------------------------------------------------------------------- timing
TIMING = [("u50", 50.0), ("u60", 60.0), ("jit", None), ("alt", None), ("u100", 100.0)]


def cmd_timing(a):
    """Single process, the Rust step cost (cost_s) per call over the main moves; elapsed (None) or fixed at the
    schedule's rate (None: its time-weighted mean). Load averages recorded before and after."""
    import platform

    load0 = os.getloadavg()
    rows = []
    for s, g in TIMING:
        cost = []
        for name in MAIN_MOVES:
            times = R.schedule(s, R.move(name).duration, 0)
            heads, yaws = R.requests(name, times)
            rate = g if g is not None else float(round((len(times) - 1) / (times[-1] - times[0]), 3))
            f = direct_filter(None if a.label == "elapsed" else rate)
            f.seed_measured(heads[0], yaws[0])
            for k, t in enumerate(times):
                f.step(heads[k], yaws[k], T0 + float(t), name)
                cost.append(float(f.last["cost_s"]))
        c = np.array(cost) * 1e3
        rows.append(dict(sched=s, n=len(c), p50_ms=float(np.percentile(c, 50)), p99_ms=float(np.percentile(c, 99)),
                         max_ms=float(c.max())))
        print(a.label, rows[-1], flush=True)
    os.makedirs(RES, exist_ok=True)
    json.dump(dict(label=a.label, native=os.environ.get("SS33_NATIVE") or "this build", commit=R.git_commit(),
                   host=f"{platform.machine()} {platform.system()} {platform.release()}", load_before=load0,
                   load_after=os.getloadavg(), rows=rows),
              open(os.path.join(RES, f"timing_{a.label}.json"), "w"), indent=1)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    for n in ("main", "wide"):
        g = sub.add_parser(n)
        g.add_argument("--moves", nargs="*")
        g.add_argument("--schedules", nargs="*")
        g.add_argument("--jobs", type=int, default=os.cpu_count())
        g.add_argument("--machine", default="mac")
        g.add_argument("--commit")
        g.add_argument("--grid", type=float, help="diagnostic: the elapsed filter's internal grid [Hz] (default 50)")
    b = sub.add_parser("bitcheck")
    b.add_argument("--dump")
    b.add_argument("--compare", nargs=2)
    t = sub.add_parser("timing")
    t.add_argument("--label", required=True, choices=("today", "fixed", "elapsed"))
    a = ap.parse_args(argv)
    if a.cmd == "main":
        return cmd_grid(a, MAIN_SCHEDS, MAIN_MOVES, "main")
    if a.cmd == "wide":
        return cmd_grid(a, WIDE_SCHEDS, R.MOVES, "wide")
    return {"bitcheck": cmd_bitcheck, "timing": cmd_timing}[a.cmd](a)


if __name__ == "__main__":
    sys.exit(main())

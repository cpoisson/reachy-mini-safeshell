"""Timing bench of the native filter v2 in its causal mode (the daemon hook's per-tick call), offline.

Feeds recorded moves tick by tick to ``reachy_mini_safeshell_native.FilterV2.step`` in one process and reports the
cost per tick by tick class (p50 / p99 / max), the GJK/EPA queries per tick, and the cascade's stage-1 figures
(share of head requests settled without narrow phase), and the rod stage 1 (share of rod values settled without
the exact rod search). Nothing is sent anywhere: no robot motion, no daemon
call, no network (the moves come from the local Hugging Face cache; set HF_HUB_OFFLINE=1). Needs the native
wheel (reachy-mini-safeshell-native) and the rim60 geometry (``python -m reachy_mini_safeshell.build_geometry``).

    python -m reachy_mini_safeshell.bench                         # labelled + typical moves
    python -m reachy_mini_safeshell.bench --library               # every emotion and dance
    python -m reachy_mini_safeshell.bench --set cascade=False     # a causal config override (repeatable)
    python -m reachy_mini_safeshell.bench --json bench.json       # per-move figures for later comparison

Run it on an idle machine (on the robot: daemon backend stopped), single process: the figures are per-tick
latencies, contention distorts them.
"""

from __future__ import annotations

import argparse
import ast
import json
import os
import platform
import sys
import time
from collections import defaultdict

import numpy as np

LABELLED = ["helpful1", "lonely1", "fear1", "headbanger_combo", "dance2", "dance3", "side_to_side_sway", "dying1",
            "side_peekaboo", "waiting", "mini-deep-sleep"]
TYPICAL = ["yes1", "no1", "curious1", "cheerful1", "welcoming2", "laughing2", "understanding2", "thoughtful2",
           "simple_nod", "yeah_nod"]


def run_move(name: str, overrides: dict) -> dict:
    """One move through a fresh causal filter: per tick (class, cost in Rust [s], wall time of the call [s],
    queries), and the cascade counters."""
    from ._native import build_v2
    from .filter_v2 import V2Config
    from .moves import load_move

    m = load_move(name)
    rate = 1.0 / float(np.median(np.diff(m.t)))
    f = build_v2(V2Config(rate_hz=rate), causal=True, **overrides)
    heads = [np.ascontiguousarray(h, float) for h in m.head]
    ticks = []
    for k in range(len(m.t)):
        t0 = time.perf_counter()
        f.step(heads[k], float(m.body_yaw[k]), float(m.t[k]), m.name)
        wall = time.perf_counter() - t0
        last = f.last
        ticks.append((last["cls"], float(last["cost_s"]), wall, int(last["queries"]), list(last["flags"])))
    calls, accepts, exact = f.cascade_stats if hasattr(f, "cascade_stats") else (0, 0, 0)
    rods, rods_settled = f.rod_stats if hasattr(f, "rod_stats") else (0, 0)
    return {"move": name, "n": len(ticks), "ticks": ticks, "stage1_calls": calls, "stage1_accepts": accepts,
            "exact_requests": exact, "rod_stage1": rods, "rod_settled": rods_settled}


def _pct(v):
    v = np.asarray(v, float)
    return float(np.percentile(v, 50)), float(np.percentile(v, 99)), float(v.max())


def summarize(rows: list[dict]) -> dict:
    by = defaultdict(list)
    wall = []
    q = []
    flags = defaultdict(int)
    for r in rows:
        for cls, cost, w, n, fl in r["ticks"]:
            by[cls].append(cost * 1e6)
            wall.append(w * 1e6)
            q.append(n)
            for x in fl:
                flags[x] += 1
    allc = [x for v in by.values() for x in v]
    acc = sum(r["stage1_accepts"] for r in rows)
    exact = sum(r["exact_requests"] for r in rows)
    calls = sum(r["stage1_calls"] for r in rows)
    rods = sum(r.get("rod_stage1", 0) for r in rows)
    rods_settled = sum(r.get("rod_settled", 0) for r in rows)
    return {
        "classes": {c: dict(n=len(v), p50=_pct(v)[0], p99=_pct(v)[1], max=_pct(v)[2]) for c, v in by.items()},
        "all": dict(n=len(allc), p50=_pct(allc)[0], p99=_pct(allc)[1], max=_pct(allc)[2]),
        "wall": dict(p50=_pct(wall)[0], p99=_pct(wall)[1], max=_pct(wall)[2]),
        "queries": dict(p50=_pct(q)[0], p99=_pct(q)[1], max=_pct(q)[2]),
        "stage1": dict(calls=calls, settled=acc, exact_requests=exact,
                       to_gjk=(calls - acc) / calls if calls else float("nan")),
        "rod_stage1": dict(bounded=rods, settled=rods_settled, share=rods_settled / rods if rods else float("nan")),
        "flags": dict(flags),
    }


def report(s: dict, overrides: dict, n_moves: int) -> str:
    lines = [f"safeshell native filter v2, causal, {n_moves} moves, overrides {overrides or 'none'}",
             f"host: {platform.machine()} {platform.system()} {platform.release()}, "
             f"Python {platform.python_version()}, {os.cpu_count()} CPUs",
             "cost per tick in the filter, us p50 / p99 / max, by tick class:"]
    for c, v in sorted(s["classes"].items(), key=lambda kv: -kv[1]["n"]):
        lines.append(f"  {c:10s} {v['n']:6d} ticks  {v['p50']:7.0f} / {v['p99']:7.0f} / {v['max']:7.0f}")
    a, w, q, g = s["all"], s["wall"], s["queries"], s["stage1"]
    lines.append(f"  {'all':10s} {a['n']:6d} ticks  {a['p50']:7.0f} / {a['p99']:7.0f} / {a['max']:7.0f}")
    lines.append(f"with the Python call: {w['p50']:.0f} / {w['p99']:.0f} / {w['max']:.0f} us")
    lines.append(f"GJK/EPA queries per tick: p50 {q['p50']:.0f}, p99 {q['p99']:.0f}, max {q['max']:.0f}")
    lines.append(f"cascade: {g['calls']} stage-1 bounds, {100 * (1 - g['to_gjk']):.0f} % settled without narrow phase, "
                 f"{100 * g['to_gjk']:.0f} % sent to GJK/EPA; exact head requests in all: {g['exact_requests']}")
    r1 = s["rod_stage1"]
    lines.append(f"rod stage 1: {r1['bounded']} rod values bounded, {100 * r1['share']:.0f} % settled without the exact rod search")
    fl = {k: v for k, v in s["flags"].items() if k in ("budget", "deadline", "latched", "error")}
    lines.append(f"fail-safe flags: {fl or 'none'}")
    return "\n".join(lines)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--moves", nargs="*", help="move names (default: labelled + typical)")
    ap.add_argument("--library", action="store_true", help="every emotion and dance")
    ap.add_argument("--set", action="append", default=[], metavar="KEY=VALUE",
                    help="causal config override, e.g. max_queries=300 or cascade=False")
    ap.add_argument("--json", help="write the summary and per-move figures to this file")
    a = ap.parse_args(argv)
    try:
        from . import _native  # noqa: F401
    except ImportError:
        print("the native wheel is not installed (pip install 'reachy-mini-safeshell[native]')", file=sys.stderr)
        return 2
    overrides = {k: ast.literal_eval(v) for k, v in (s.split("=", 1) for s in a.set)}
    if a.library:
        from .moves import dance_names, emotion_names

        names = emotion_names() + dance_names()
    else:
        names = a.moves or LABELLED + TYPICAL
    rows = [run_move(n, overrides) for n in names]
    s = summarize(rows)
    print(report(s, overrides, len(rows)))
    if a.json:
        per = [{"move": r["move"], "n": r["n"], **summarize([r])} for r in rows]
        with open(a.json, "w") as fh:
            json.dump({"host": {"machine": platform.machine(), "system": platform.system(), "release": platform.release(),
                                "python": platform.python_version(), "cpus": os.cpu_count()}, "overrides": {k: repr(v) for k, v in overrides.items()},
                       "summary": s, "moves": per}, fh, indent=1)
    return 0


if __name__ == "__main__":
    sys.exit(main())

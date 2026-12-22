"""Offline experiment for #33: what a wrong ``rate_hz`` costs the causal filter v2 that ``guard`` runs.

The app calls ``guard.set_target`` on its own schedule; the filter counts one call as one tick of 1/rate_hz. Here,
for each move, the requests are sampled at the times of a real call schedule, one causal filter (the settings of
``SafePoseFilter``) is seeded from the first pose at rest (as ``guard`` seeds from the measured pose) and stepped
once per call, with a given rate that may differ from the real one. The outputs are then scored in real time,
independently of the given rate: each output is held over its true interval, resampled at ``--eval-hz``, the achieved
motion is predicted from rest over the whole move with the tracking model of a filter built at that rate
(``predict_move``: no memory cut-off), and the criteria of the package's causal reference test
(``tests/test_causal_reference.py``) are applied: a head contact when the head rule is missed (``head_rule`` < 0), a
rod contact when the study's rod criterion is negative. Variant ``daemon``: the daemon forwards the latest target at
50 Hz (``reachy_mini`` robot backend), so the motors see the app's outputs sampled at 50 Hz.

Nothing is sent anywhere: no robot, no daemon, no network once the emotions dataset is cached (HF_HUB_OFFLINE=1).

    python tools/guard_rate/rate_experiment.py validate                       # results/validate.json
    python tools/guard_rate/rate_experiment.py grid --rates core              # results/runs_phase_core.jsonl
    python tools/guard_rate/rate_experiment.py grid --rates extra             # results/runs_phase_extra.jsonl
    python tools/guard_rate/rate_experiment.py grid --rates matched --noise nm  # results/runs_nm_matched.jsonl
    python tools/guard_rate/rate_experiment.py timing                         # results/timing.json (idle machine)
    python tools/guard_rate/rate_experiment.py report                         # results/summary.md

``grid`` appends each finished (move, schedule) job to its output and skips the jobs already there, so it can be
resumed, and split by move across machines (``--moves``, ``--machine``).
"""

from __future__ import annotations

import argparse
import json
import math
import os
import subprocess
import sys
import time
from concurrent.futures import ProcessPoolExecutor, as_completed
from functools import lru_cache

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
RES = os.path.join(HERE, "results")

LABELLED = ["helpful1", "lonely1", "fear1", "headbanger_combo", "dance2", "dance3", "side_to_side_sway", "dying1",
            "side_peekaboo", "waiting", "mini-deep-sleep"]
TYPICAL = ["yes1", "no1", "curious1", "cheerful1", "welcoming2", "laughing2", "understanding2", "thoughtful2",
           "simple_nod", "yeah_nod"]
# the fastest library moves by p99 requested head translation speed (``fastest``; LABELLED and TYPICAL excluded)
FAST = ["chicken_peck", "neck_recoil", "reprimand1", "reprimand2", "oops1"]
# retract moves: toc-toc-toc, and the SDK's goto_sleep (tag "sleep"); waiting and mini-deep-sleep are in LABELLED
RETRACT = ["toc-toc-toc", "sleep"]
MOVES = LABELLED + TYPICAL + FAST + RETRACT
# they rest on the shell by design (allowed by their tag): a contact there is accepted (#35), not counted as new
ACCEPTED = {"waiting", "mini-deep-sleep", "toc-toc-toc", "sleep"}

# the study's rod contact rule (reachy_collision/filter_v2.py ROD_CONTACT_*, tests/test_causal_reference.py)
ROD_STATIC, ROD_VCAP, ROD_TAU, ROD_CAP = 0.0, 20.0, 0.1, 8.0
SCALE = np.array([1e3, 1e3, 1e3, 180 / math.pi, 180 / math.pi, 180 / math.pi])  # m, rad -> mm, deg
TAIL_S = 0.4  # the last output is held this long after the last call (the motors settle)
CORE = (0.8, 0.9, 0.95, 1.0, 1.05, 1.1, 1.2)  # factors of the matched rate: the decision rule's mismatches
EXTRA_FIXED = (30.0, 50.0, 60.0, 100.0)
EXTRA_FACTORS = (0.5, 2.0)


# ------------------------------------------------------------------------------------------- moves
class Move:
    """A move as a function of continuous time: (world head pose, body yaw) at t. Emotions: the dataset keyframes
    (50 Hz) interpolated (linear translation, geodesic rotation); dances: ``DanceMove.evaluate`` over 4 cycles, as
    the package's loader; ``sleep``: the SDK's goto_sleep (min-jerk, 2 s)."""

    def __init__(self, name: str):
        from reachy_mini_safeshell._core.moves import (DANCE_CYCLES, Trajectory, emotions_dir,
                                                       sdk_sleep_trajectory)

        self.name, self._dance = name, None
        p = os.path.join(emotions_dir(), name + ".json")
        if name == "sleep":
            self._tr = sdk_sleep_trajectory(dt=0.001)
            self.duration = float(self._tr.t[-1])
        elif os.path.exists(p):
            d = json.load(open(p))
            t0 = np.array(d["time"], float)
            st = d["set_target_data"]
            self._tr = Trajectory(name, "emotions", t0 - t0[0], np.array([s["head"] for s in st], float),
                                  np.array([s.get("body_yaw", 0.0) for s in st], float), [None] * len(st))
            self.duration = float(t0[-1] - t0[0])
        else:
            from reachy_mini_dances_library.dance_move import DanceMove

            self._dance = DanceMove(name)
            self.duration = float(self._dance.duration * DANCE_CYCLES)

    def at(self, t: float):
        if self._dance is not None:
            e = self._dance.evaluate(float(t))
            return np.asarray(e[0], float), float(e[2])
        h, _, by = self._tr.evaluate(float(t))
        return h, by


@lru_cache(maxsize=4)
def move(name: str) -> Move:
    return Move(name)


# ------------------------------------------------------------------------------------------- schedules
SCHEDULES = ["u30", "u50", "u60", "u100", "jit", "alt"]


def schedule(kind: str, duration: float, seed: int = 0) -> np.ndarray:
    """Call times [s] of a loop over the move. ``uN``: uniform N Hz; ``jit``: santa_factory's loop (sleep 1/60 minus
    the compute, plus the sleep's overshoot and the untimed work: 2.6 to 5.0 ms, uniform; 46 to 52 Hz); ``alt``:
    10 ms and 30 ms alternating. ``seed`` picks a realisation: the phase of the calls against the move (uniform:
    seed / 5 of a period; alt: 4 ms per seed) or the random intervals (jit)."""
    if kind.startswith("u"):
        per = 1.0 / float(kind[1:])
        return (seed % 5) / 5 * per + np.arange(0.0, duration - per, per)
    if kind == "jit":
        rng = np.random.default_rng(seed)
        n = int(duration / 0.0192) + 2
        dt = 1.0 / 60.0 + rng.uniform(2.6e-3, 5.0e-3, n)
        t0 = 0.0
    elif kind == "alt":
        n = int(duration / 0.02) * 2 + 2
        dt = np.where(np.arange(n) % 2 == 0, 0.010, 0.030)
        t0 = 0.004 * seed
    else:
        raise ValueError(kind)
    t = t0 + np.concatenate([[0.0], np.cumsum(dt)])
    t = t[t <= duration]
    if kind == "alt" and len(t) % 2 == 0:
        t = t[:-1]  # an even number of intervals: their median is 20 ms (with an odd number it is 10 or 30 ms)
    return t


def median_rate(t: np.ndarray) -> float:
    return float(round(1.0 / float(np.median(np.diff(t))), 3))


def given_rates(matched: float, which: str) -> list[float]:
    core = {round(matched * f, 3) for f in CORE}
    if which == "core":
        return sorted(core)
    if which == "matched":
        return [matched]
    extra = {*EXTRA_FIXED, *(round(matched * f, 3) for f in EXTRA_FACTORS)}
    return sorted(extra - core)


# ------------------------------------------------------------------------------------------- filter
@lru_cache(maxsize=1)
def _env():
    from reachy_mini_safeshell._core._cache import reachy_mini_dir
    from reachy_mini_safeshell._core._ext import native
    from reachy_mini_safeshell._core.geometry import get_profile

    return native, get_profile("pollen-fine").native(), str(reachy_mini_dir())


def causal_filter(rate: float):
    """The filter of ``SafePoseFilter`` (``guard``): causal v2, 600 queries per tick, enforce, no deadline."""
    native, geo, rm = _env()
    return native.FilterV2(geo, rm, None, causal=True,
                           overrides=json.dumps(dict(rate_hz=rate, max_queries=600, mode="enforce")))


@lru_cache(maxsize=4)
def evaluator(rate: float):
    return causal_filter(rate)


# the 1 nm ensemble: member k adds this offset [m] to every requested head position (the study found such changes
# can move the outputs: the filter's decisions near the shell branch on them)
PERTURB = [(0.0, 0.0, 0.0), (1e-9, 0.0, 0.0), (0.0, 1e-9, 0.0), (0.0, 0.0, 1e-9), (-1e-9, 0.0, 0.0)]


def requests(name: str, times: np.ndarray, member: int = 0):
    m = move(name)
    heads, yaws = [], []
    for t in times:
        h, by = m.at(t)
        h = h.copy()
        h[:3, 3] += PERTURB[member]
        heads.append(np.ascontiguousarray(h))
        yaws.append(by)
    return heads, yaws


def run_filter(name: str, times: np.ndarray, rate: float, seed: bool = True, reqs=None) -> dict:
    """One causal run: seeded from the first request as a measured pose at rest (guard), one step per call.
    Outputs and requests are the filter's body poses (``body_pose``, ``request_body_pose``: the effective request,
    after the IK's body yaw and the joint limits), as in the study's evaluation."""
    from reachy_mini_safeshell._core.frames import world_to_body

    heads, yaws = reqs if reqs is not None else requests(name, times)
    f = causal_filter(rate)
    if seed:
        f.seed_measured(heads[0], yaws[0])
    out, req, cls, flags, cost, wall, slack = [], [], [], [], [], [], []
    prev = world_to_body(heads[0], yaws[0])
    for k, t in enumerate(times):
        t0 = time.perf_counter()
        _, _, c, sl, fl = f.step(heads[k], yaws[k], float(t), name)
        wall.append(time.perf_counter() - t0)
        L = f.last
        cost.append(float(L["cost_s"]))
        slack.append(float(sl))
        bp = np.asarray(L["body_pose"])
        if "no_safe_output" not in fl and np.all(np.isfinite(bp)):
            prev = bp  # guard sends it; otherwise the previous target stays
        out.append(prev)
        # a failed tick (hold_tick) reports the world request: the effective request is then not computed
        failed = any(x in fl for x in ("deadline", "budget", "error", "latched", "no_safe_output", "unsafe_seed"))
        req.append(world_to_body(heads[k], yaws[k]) if failed else np.asarray(L["request_body_pose"]))
        cls.append(c)
        flags.append(fl)
    return dict(out=np.array(out), req=np.array(req), cls=cls, flags=flags, cost=np.array(cost), wall=np.array(wall),
                slack=slack)


# ------------------------------------------------------------------------------------------- scoring
def hold(times: np.ndarray, poses: np.ndarray, grid: np.ndarray, daemon_hz: float | None = None) -> np.ndarray:
    """The target the motors follow at each grid time: the latest output sent (app variant), or the latest output
    the daemon read at its own last tick (daemon variant, ticks at k / daemon_hz)."""
    at = np.floor(grid * daemon_hz + 1e-9) / daemon_hz if daemon_hz else grid
    k = np.clip(np.searchsorted(times, at + 1e-12, side="right") - 1, 0, len(times) - 1)
    return poses[k]


def predict(ev, body: np.ndarray) -> dict:
    """Per sample: the head rule's slack (clearance minus the speed-dependent need, < 0: contact) and the study's rod
    criterion (< 0: contact), on the poses predicted from rest over the whole sequence."""
    p = ev.predict_move(np.ascontiguousarray(body, float))
    need = ROD_STATIC + np.minimum(ROD_TAU * np.maximum(p["rod_v"] - ROD_VCAP, 0.0), ROD_CAP)
    return dict(head=p["head_rule"], rod=np.min(p["rod_c"] - need, axis=1))


def contact(head: float, rod: float) -> str:
    return ("H" if head < 0 else "-") + ("R" if rod < 0 else "-")


def _axes(body: np.ndarray) -> np.ndarray:
    from reachy_mini_safeshell._core.frames import xyzrpy_from_pose

    a = np.array([xyzrpy_from_pose(T) for T in body])
    a[:, 3:] = np.unwrap(a[:, 3:], axis=0)
    return a * SCALE


def _dev(a: np.ndarray, b: np.ndarray):
    """Translation [mm] and rotation [deg] between body poses, per sample."""
    lin = np.linalg.norm(a[:, :3, 3] - b[:, :3, 3], axis=1) * 1e3
    r = np.einsum("nji,njk->nik", a[:, :3, :3], b[:, :3, :3])
    ang = np.degrees(np.arccos(np.clip((np.trace(r, axis1=1, axis2=2) - 1) / 2, -1.0, 1.0)))
    return lin, ang


def vel_corr(times: np.ndarray, req: np.ndarray, out: np.ndarray) -> float:
    """The study's velocity correlation, on the commanded signals per call with the true times: mean over the
    axes moving in the request (range > 2 mm or deg) of the correlation of d(axis)/dt, output against request."""
    x, y = _axes(req), _axes(out)
    cs = []
    for k in range(6):
        if np.ptp(x[:, k]) <= 2.0:
            continue
        vx, vy = np.gradient(x[:, k], times), np.gradient(y[:, k], times)
        cs.append(float(np.corrcoef(vx, vy)[0, 1]) if vx.std() > 1e-9 and vy.std() > 1e-9 else 1.0)
    return float(np.mean(cs)) if cs else 1.0


def _grid(times, eval_hz):
    return np.arange(float(times[0]), float(times[-1]) + TAIL_S, 1.0 / eval_hz)


def score(times, out, req_body, eval_hz, daemon_hz=None) -> dict:
    """Real-time metrics of a run's outputs (held over their true intervals, resampled at eval_hz): minimum head
    rule slack and rod criterion, contacts, deviation from the (equally held) effective request."""
    grid = _grid(times, eval_hz)
    body = hold(times, out, grid, daemon_hz)
    p = predict(evaluator(eval_hz), body)
    hs, rod = float(np.nanmin(p["head"])), float(np.nanmin(p["rod"]))
    lin, ang = _dev(body, hold(times, req_body, grid, daemon_hz))
    return dict(head=hs, rod=rod, contact=contact(hs, rod), dev_max_mm=float(lin.max()), dev_mean_mm=float(lin.mean()),
                dev_max_deg=float(ang.max()), dev_mean_deg=float(ang.mean()),
                unsolved=int(np.sum(~np.isfinite(p["head"]))))


def request_score(times, req_body, eval_hz, daemon_hz=None) -> dict:
    """The same criteria on the effective request held at the schedule (no filter)."""
    p = predict(evaluator(eval_hz), hold(times, req_body, _grid(times, eval_hz), daemon_hz))
    hs, rod = float(np.nanmin(p["head"])), float(np.nanmin(p["rod"]))
    return dict(head=hs, rod=rod, contact=contact(hs, rod))


def tick_stats(r: dict) -> dict:
    n = len(r["cls"])
    fl = [x for f in r["flags"] for x in f]
    return dict(held=sum(c in ("held", "fallback") for c in r["cls"]) / n,
                modified=sum("modified" in f for f in r["flags"]) / n,
                rate_limited=sum("rate_limited" in f for f in r["flags"]) / n,
                fail=sorted({x for x in fl if x in ("deadline", "budget", "latched", "error", "no_safe_output")}),
                deadline=fl.count("deadline"), budget=fl.count("budget"))


# ------------------------------------------------------------------------------------------- grid
def grid_job(args) -> list[dict]:
    """One (move, schedule): each given rate run on every member of the noise ensemble, scored in real time as the
    app holds it (``app``), and for the first ``daemon_members`` members as the daemon forwards it at 50 Hz
    (``daemon``). Noise ``phase``: member k is realisation k of the schedule (with its own matched rate); ``nm``:
    member k offsets the requests of realisation 0 by 1 nm (``PERTURB``)."""
    name, sched, eval_hz, which, members, noise, daemon_members, machine, commit = args
    m = move(name)
    rows = []
    for k in range(members):
        seed, pert = (k, 0) if noise == "phase" else (0, k)
        times = schedule(sched, m.duration, seed)
        matched = median_rate(times)
        reqs = requests(name, times, pert)
        base = dict(move=name, sched=sched, seed=seed, member=k, noise=noise, machine=machine, commit=commit,
                    matched=matched, eval_hz=eval_hz, n=len(times), min_dt_ms=float(np.min(np.diff(times)) * 1e3),
                    med_dt_ms=float(np.median(np.diff(times)) * 1e3))
        for g in given_rates(matched, which):
            r = run_filter(name, times, g, reqs=reqs)
            row = dict(base, given=g, **tick_stats(r), vel_corr=vel_corr(times, r["req"], r["out"]),
                       cost_p99_us=float(np.percentile(r["cost"], 99) * 1e6),
                       req_app=request_score(times, r["req"], eval_hz),
                       app=score(times, r["out"], r["req"], eval_hz))
            if k < daemon_members:
                row["daemon"] = score(times, r["out"], r["req"], eval_hz, 50.0)
            rows.append(row)
    return rows


def git_commit() -> str:
    try:
        return subprocess.run(["git", "rev-parse", "--short", "HEAD"], cwd=HERE, capture_output=True,
                              text=True).stdout.strip() or "unknown"
    except OSError:
        return "unknown"


def cmd_grid(a):
    os.makedirs(RES, exist_ok=True)
    out = os.path.join(RES, a.out or f"runs_{a.noise}_{a.rates}.{a.machine}.jsonl")
    done = set()
    if os.path.exists(out):
        done = {(r["move"], r["sched"]) for r in map(json.loads, open(out))}
    commit = a.commit or git_commit()
    jobs = [(mv, s, a.eval_hz, a.rates, a.members, a.noise, a.daemon_members, a.machine, commit)
            for mv in (a.moves or MOVES) for s in a.schedules if (mv, s) not in done]
    jobs.sort(key=lambda j: -move(j[0]).duration)  # the long moves first: a shorter tail
    print(f"{len(jobs)} jobs ({len(done)} already in {os.path.basename(out)}), commit {commit}", flush=True)
    t0, n = time.time(), 0
    with ProcessPoolExecutor(a.jobs) as ex, open(out, "a") as fh:
        futs = {ex.submit(grid_job, j): j for j in jobs}
        for i, fu in enumerate(as_completed(futs)):
            rows = fu.result()
            for r in rows:
                fh.write(json.dumps(r) + "\n")
            fh.flush()
            n += len(rows)
            print(f"  {i + 1}/{len(jobs)} {futs[fu][:2]} {time.time() - t0:.0f} s", flush=True)
    print(f"{n} runs in {time.time() - t0:.0f} s -> {out}")


# ------------------------------------------------------------------------------------------- validation
def validate_job(args):
    name, ref = args
    out = dict(move=name)
    if ref is not None:
        # (1) the package's causal reference test: SafePoseFilter at 50 Hz on the package loader's 50 Hz samples,
        # no seeding, scored on the outputs themselves at 50 Hz; against the study's Python reference
        from reachy_mini_safeshell._core.moves import load_move

        tr = load_move(name)
        times = np.asarray(tr.t, float)
        reqs = ([np.ascontiguousarray(h, float) for h in tr.head], [float(x) for x in tr.body_yaw])
        r = run_filter(name, times, 50.0, seed=False, reqs=reqs)
        ev50 = evaluator(50.0)
        p, q = predict(ev50, r["out"]), predict(ev50, r["req"])
        hs, rod, rh, rr = (float(np.nanmin(x)) for x in (p["head"], p["rod"], q["head"], q["rod"]))
        out["reference_test"] = dict(head=hs, rod=rod, contact=contact(hs, rod), req_head=rh, req_rod=rr,
                                     req_contact=contact(rh, rr), ref_head=ref["head_rule"], ref_rod=ref["rod"],
                                     ref_contact=("H" if ref["head_contact"] else "-") + ("R" if ref["rod_contact"] else "-"),
                                     **tick_stats(r))
        # (2) the same run held and scored in real time at 400 Hz
        out["reference_test_400"] = score(times, r["out"], r["req"], 400.0)
    # (3) evaluation-rate dependence: the same runs scored at 100 to 800 Hz, and what a wrong rate changes
    for sched, given in (("u50", None), ("u50", 60.0), ("jit", None), ("jit", 60.0), ("u30", None)):
        times = schedule(sched, move(name).duration)
        r = run_filter(name, times, given or median_rate(times))
        key = f"{sched}@{'matched' if given is None else given}"
        out[key] = {str(hz): dict(score(times, r["out"], r["req"], hz), req=request_score(times, r["req"], hz))
                    for hz in (100.0, 200.0, 400.0, 800.0)}
    # (4) determinism: the same run twice gives identical outputs
    times = schedule("jit", move(name).duration)
    r1, r2 = run_filter(name, times, 60.0), run_filter(name, times, 60.0)
    out["deterministic"] = bool(np.array_equal(r1["out"], r2["out"]))
    return out


def cmd_validate(a):
    os.makedirs(RES, exist_ok=True)
    ref = json.load(open(os.path.join(HERE, "..", "..", "tests", "data", "causal_reference.json")))["moves"]
    names = list(dict.fromkeys((a.moves or MOVES) + ([] if a.moves else sorted(ref))))
    native = _env()[0]
    f = causal_filter(50.0)
    info = dict(commit=a.commit or git_commit(), machine=a.machine, rate_hz=f.rate_hz,
                memory_s=_memory_s(native), moves=[])
    with ProcessPoolExecutor(a.jobs) as ex:
        futs = {ex.submit(validate_job, (n, ref.get(n))): n for n in names}
        for i, fu in enumerate(as_completed(futs)):
            info["moves"].append(fu.result())
            print(f"  {i + 1}/{len(names)} {futs[fu]}", flush=True)
    info["moves"].sort(key=lambda r: names.index(r["move"]))
    json.dump(info, open(os.path.join(RES, a.out or "validate.json"), "w"), indent=1)


def _memory_s(native) -> float | None:
    """The causal memory of the built extension, read back through track_predict's history length."""
    f = causal_filter(50.0)
    for m in range(1, 200):
        try:
            f.track_predict([[0.0] * 6] * m, [0.0] * 6)
            return m / 50.0
        except ValueError:
            continue
    return None


# ------------------------------------------------------------------------------------------- timing
def cmd_timing(a):
    """Single process, no scoring: cost of one step (Rust, and the Python call) per given rate."""
    import platform

    rows = []
    for sched, given in (("u30", 30.0), ("u50", 50.0), ("u60", 60.0), ("u100", 100.0), ("jit", None), ("jit", 60.0),
                         ("alt", None), ("u50", 100.0), ("u100", 50.0)):
        cost, wall, per = [], [], []
        for name in a.moves or MOVES:
            times = schedule(sched, move(name).duration)
            g = given or median_rate(times)
            r = run_filter(name, times, g)
            cost += list(r["cost"])
            wall += list(r["wall"])
            per.append(float(np.min(np.diff(times))))
        rows.append(dict(sched=sched, given=g, n=len(cost), cost_p50_us=float(np.percentile(cost, 50) * 1e6),
                         cost_p99_us=float(np.percentile(cost, 99) * 1e6), cost_max_us=float(np.max(cost) * 1e6),
                         wall_p99_us=float(np.percentile(wall, 99) * 1e6), min_period_ms=min(per) * 1e3))
        print(rows[-1], flush=True)
    json.dump(dict(host=f"{platform.machine()} {platform.system()} {platform.release()}", commit=git_commit(),
                   rows=rows), open(os.path.join(RES, "timing.json"), "w"), indent=1)


# ------------------------------------------------------------------------------------------- fastest moves
def cmd_fastest(a):
    """p99 requested head translation speed over the library at 50 Hz."""
    from reachy_mini_safeshell._core.moves import dance_names, emotion_names, load_move

    rows = []
    for n in emotion_names() + dance_names():
        p = load_move(n).head
        v = np.linalg.norm(np.diff(p[:, :3, 3], axis=0), axis=1) * 1e3 / 0.02
        rows.append((float(np.percentile(v, 99)), n))
    for v, n in sorted(rows, reverse=True)[:12]:
        print(f"{n:24s} p99 {v:6.0f} mm/s{'  (in LABELLED/TYPICAL)' if n in LABELLED + TYPICAL else ''}")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    g = sub.add_parser("grid")
    g.add_argument("--moves", nargs="*")
    g.add_argument("--schedules", nargs="*", default=SCHEDULES)
    g.add_argument("--rates", choices=("core", "extra", "matched"), default="core",
                   help="core: matched and +-5, 10, 20 %%; extra: 30, 50, 60, 100 Hz and x0.5, x2; matched only")
    g.add_argument("--eval-hz", type=float, default=400.0)
    g.add_argument("--members", type=int, default=5, help="noise ensemble members (nm: 1 to 5)")
    g.add_argument("--noise", choices=("phase", "nm"), default="phase",
                   help="ensemble: realisations of the schedule (phase) or 1 nm request offsets (nm)")
    g.add_argument("--daemon-members", type=int, default=1, help="members also scored with the daemon's 50 Hz")
    g.add_argument("--jobs", type=int, default=os.cpu_count())
    g.add_argument("--machine", default="mac", help="label recorded in each row")
    g.add_argument("--commit", help="the measured commit (default: git rev-parse)")
    g.add_argument("--out", help="default: runs_<noise>_<rates>.<machine>.jsonl (appended, finished jobs skipped)")
    v = sub.add_parser("validate")
    v.add_argument("--moves", nargs="*")
    v.add_argument("--jobs", type=int, default=os.cpu_count())
    v.add_argument("--machine", default="mac")
    v.add_argument("--commit")
    v.add_argument("--out")
    t = sub.add_parser("timing")
    t.add_argument("--moves", nargs="*")
    sub.add_parser("fastest")
    sub.add_parser("report")
    a = ap.parse_args(argv)
    if a.cmd == "report":
        from report import main as rep

        return rep(RES)
    return {"grid": cmd_grid, "validate": cmd_validate, "timing": cmd_timing, "fastest": cmd_fastest}[a.cmd](a)


if __name__ == "__main__":
    sys.exit(main())

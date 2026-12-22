"""Move checker: ``safeshell-check``. The geometry (IK, clearances, wobble corners, the proposed fix) runs in Rust;
this module loads the moves and formats the report.

Checks a move against the head/shell model and reports where it comes close to, or reaches, the shell.
Optionally simulates a face-tracking anchor and the worst-case speech wobble (reported separately from
the plain move), proposes a corrected move (reference filter plus smoothing) and scans the libraries.

The checker works on commanded targets. It cannot see overshoot, lag or tracking the robot adds at run
time, and the findings hold for one unit and one shell (see docs/plan.md).
"""

from __future__ import annotations

import argparse
import json
import os
import sys
from dataclasses import dataclass, field

import numpy as np

from ._ext import native
from .moves import DT, Trajectory

SCHEMA = "reachy-collision-trajectory/1"
DEFAULT_MARGIN = {"pollen-fine": 2.0, "pollen-coarse": 5.0}
# Face-tracking anchors: (x, y, z in mm; roll, pitch, yaw in degrees), as in gestures_eval.py.
ANCHORS = {"neutral": (0, 0, 0, 0, 0, 0), "face-down-left": (0, 0, 0, 0, 10, 20),
           "face-down-right": (0, 0, 0, 0, 10, -20)}
# Worst-case wobble: every axis at once at the corner of this box, in the world frame. These are the
# full speech-wobble amplitudes used in gestures_eval.py: 6.75, 5.625, 3.375 mm and 3.375, 6.75, 11.25 deg.
WOBBLE_MM = (6.75, 5.625, 3.375)
WOBBLE_DEG = (3.375, 6.75, 11.25)
GAP_FRAMES = 2  # risky frames closer than this many frames are merged into one range


def checker(geometry: str = "pollen-fine"):
    """The Rust checker of a geometry profile, and its piece names."""
    from ._cache import reachy_mini_dir
    from .geometry import get_profile

    prof = get_profile(geometry)
    return native.Checker(prof.native(), str(reachy_mini_dir())), prof.piece_names


def _names(idx, names):
    return [names[i] if i >= 0 else "" for i in idx]


# ---------------------------------------------------------------------------------------------- loading
def load_dataset_file(path: str, dt: float = DT) -> Trajectory:
    """Pollen dataset format (time + set_target_data), resampled at 1/dt like ``moves.load_emotion``."""
    d = json.load(open(path))
    t0 = np.array(d["time"], dtype=float)
    ts = np.arange(t0[0], t0[-1], dt)
    idx = np.clip(np.searchsorted(t0, ts), 0, len(t0) - 1)
    st = [d["set_target_data"][i] for i in idx]
    return Trajectory(os.path.splitext(os.path.basename(path))[0], "emotions", ts - ts[0],
                      np.array([s["head"] for s in st], dtype=float),
                      np.array([s.get("body_yaw", 0.0) or 0.0 for s in st], dtype=float),
                      [s.get("antennas") for s in st])


def load_trajectory_file(path: str) -> Trajectory:
    d = json.load(open(path))
    if d.get("schema") != SCHEMA:
        raise ValueError(f"unsupported schema {d.get('schema')!r}")
    fr = d["frames"]
    return Trajectory(d["move"], d["source"], np.array([f["t"] for f in fr], dtype=float),
                      np.array([f["head"] for f in fr], dtype=float),
                      np.array([f.get("body_yaw") or 0.0 for f in fr], dtype=float), [f.get("antennas") for f in fr])


def load_input(spec: str) -> Trajectory:
    from .moves import load_move

    if os.path.isfile(spec):
        d = json.load(open(spec))
        if isinstance(d, dict) and d.get("schema"):
            return load_trajectory_file(spec)
        if isinstance(d, dict) and "set_target_data" in d:
            return load_dataset_file(spec)
        raise ValueError(f"{spec}: not an emotions-dataset file or a {SCHEMA} file")
    try:
        return load_move(spec)
    except Exception as e:  # unknown name, missing dataset, ...
        raise ValueError(f"cannot load {spec!r} as a file or as an emotion/dance name: {e}") from e


# ---------------------------------------------------------------------------------------------- report
def ranges(t, clearance, pieces, pose, margin: float, gap: int = GAP_FRAMES):
    """Contiguous runs of frames below the margin (merged over short gaps), worst frame of each."""
    bad = np.flatnonzero(clearance < margin)
    groups = []
    for k in bad:
        if groups and k - groups[-1][-1] <= gap:
            groups[-1].append(int(k))
        else:
            groups.append([int(k)])
    out = []
    for g in groups:
        sub = np.arange(g[0], g[-1] + 1)
        w = int(sub[np.argmin(clearance[sub])])
        x, y, z, r, p, yw = pose[w]
        out.append(dict(t_start=float(t[g[0]]), t_end=float(t[g[-1]]), frames=len(g), first_frame=g[0], last_frame=g[-1],
                        min_clearance_mm=float(clearance[w]), t_worst=float(t[w]), piece=pieces[w],
                        roll_deg=float(r), pitch_deg=float(p), yaw_deg=float(yw), x_mm=float(x), y_mm=float(y),
                        z_mm=float(z), hits=bool(clearance[w] < 0)))
    return out


def verdict(min_clear: float, margin: float, floor: float = 0.0) -> str:
    if min_clear < floor:
        return "hits the model"
    return "near the margin" if min_clear < margin else "OK"


@dataclass
class Scenario:
    label: str
    simulated: bool
    clearance: np.ndarray
    pieces: list
    pose: np.ndarray
    verdict: str = ""
    ranges: list = field(default_factory=list)
    min_clearance_mm: float = 0.0
    retract_allowed: bool = False
    note: str = ""


def slow_contact(traj: Trajectory, clearance) -> bool:
    """Whether the move rests on the shell slowly (#44): its head comes within 3 mm of the shell and never
    approaches it faster than 20 mm/s once within 6 mm (Predictive clearance's rule, on the frames sent)."""
    gone = np.zeros(len(traj), bool) if traj.missing is None else np.asarray(traj.missing, bool)
    dt = np.diff(np.asarray(traj.t, float))
    rate = 1.0 / float(np.median(dt)) if len(dt) else 50.0
    return bool(native.slow_contact([float(x) for x in np.asarray(clearance, float)[~gone]], rate))


def check(traj: Trajectory, geometry="pollen-fine", margin=None, anchor=None, wobble=False, allow_retract=False,
          tools=None) -> dict:
    margin = DEFAULT_MARGIN[geometry] if margin is None else margin
    ck, names = tools or checker(geometry)
    thr = margin  # a slow contact still lists its ranges below the margin; only its verdict is relaxed
    by = [float(x) for x in traj.body_yaw]
    gone = np.zeros(len(traj), bool) if traj.missing is None else np.asarray(traj.missing, bool)  # not sent
    heads = np.ascontiguousarray(traj.head, float)
    retract = False
    if allow_retract:
        cl = np.asarray(ck.resolve(heads, by)[0], float)
        retract = bool(np.isfinite(cl[~gone]).all()) and slow_contact(traj, cl)  # a non-finite pose is never OK
    floor = -np.inf if retract else 0.0  # no depth limit for a slow contact

    def scen(label, simulated, poses, wob=False):
        poses = np.ascontiguousarray(poses, float)
        cl, piece, pose, _ = ck.resolve(poses, by)
        cl = np.asarray(cl, float)
        cl[~np.isfinite(cl) & ~gone] = -np.inf  # a non-finite pose has no clearance: never OK (#21)
        pc = _names(piece, names)
        if wob:
            cl, wp = ck.wobble_worst(poses, by, float(margin), [float(x) for x in cl])
            cl = np.asarray(cl)
            pc = [names[w] if w >= 0 else p for w, p in zip(wp, pc)]
        s = Scenario(label, simulated, cl, pc, np.asarray(pose))
        s.min_clearance_mm = float(cl[~gone].min()) if (~gone).any() else float("inf")
        s.verdict = verdict(s.min_clearance_mm, margin, floor)
        s.retract_allowed = retract
        if retract and s.verdict == "near the margin":
            s.verdict = "OK"
            s.note = "slow contact, allowed (approaches the shell at 20 mm/s or less)"
        s.ranges = ranges(traj.t, cl, pc, np.asarray(pose), thr)
        return s

    scens = [scen("plain move", False, heads)]
    if anchor and anchor != "neutral":
        scens.append(scen(f"simulated: anchor {anchor}", True, native.compose_offset(heads, list(ANCHORS[anchor]))))
    if wobble:
        lab = "simulated: worst-case wobble" + (f" on anchor {anchor}" if anchor and anchor != "neutral" else "")
        scens.append(scen(lab, True, native.compose_offset(heads, list(ANCHORS[anchor or "neutral"])), wob=True))
    order = ["OK", "near the margin", "hits the model"]
    worst = max((s.verdict for s in scens), key=order.index)
    return dict(move=traj.name, source=traj.source, geometry=geometry, margin_mm=margin, frames=len(traj),
                duration_s=float(traj.t[-1]), retract_allowed=retract, scenarios=scens, verdict=worst, t=traj.t)


def format_report(r: dict) -> str:
    L = [f"Move {r['move']} ({r['source']}), {r['frames']} frames, {r['duration_s']:.2f} s; geometry {r['geometry']}, "
         f"margin {r['margin_mm']:g} mm"]
    for s in r["scenarios"]:
        L.append("")
        L.append(f"[{s.label}]" + ("  (simulated, not observed on the robot)" if s.simulated else ""))
        L.append(f"  min clearance {s.min_clearance_mm:.1f} mm -> {s.verdict}" + (f"  ({s.note})" if s.note else ""))
        if s.ranges:
            L.append("  risky frame ranges (clearance below the margin):")
            L.append(f"    {'time (s)':>13s} {'min mm':>7s} {'piece':<14s} {'at worst frame: roll':>20s} {'pitch':>6s} {'z mm':>6s}")
            for g in s.ranges:
                L.append(f"    {g['t_start']:6.2f}-{g['t_end']:6.2f} {g['min_clearance_mm']:7.1f} {g['piece']:<14s} "
                         f"{g['roll_deg']:18.1f}° {g['pitch_deg']:5.1f}° {g['z_mm']:6.1f}" + ("  HIT" if g["hits"] else ""))
        else:
            L.append("  no frame below the margin")
    L.append("")
    plain = r["scenarios"][0]
    L.append(f"Verdict: {plain.verdict} (plain move)"
             + "".join(f"; {s.verdict} (simulated: {s.label[11:]})" for s in r["scenarios"][1:]))
    return "\n".join(L)


def to_json(r: dict) -> dict:
    sc = []
    for s in r["scenarios"]:
        sc.append(dict(label=s.label, simulated=s.simulated, verdict=s.verdict, min_clearance_mm=s.min_clearance_mm,
                       retract_allowed=s.retract_allowed, ranges=s.ranges))
    return dict(move=r["move"], source=r["source"], geometry=r["geometry"], margin_mm=r["margin_mm"], frames=r["frames"],
                duration_s=r["duration_s"], verdict=r["verdict"], plain_verdict=r["scenarios"][0].verdict, scenarios=sc)


# ---------------------------------------------------------------------------------------------- fix
def propose_fix(traj: Trajectory, geometry="pollen-fine", margin=None, allow_retract=False, tools=None,
                smooth_window: int = 7):
    """Target clearance, then smoothing of the changed stretches (in Rust). Returns (poses, body_yaw, info).

    Smoothing: a centred moving average (``smooth_window`` frames, on translation and rotation vector) of the filter
    output over the frames the filter changed and their neighbours; each smoothed frame is kept only if it stays
    above the margin (or the filter's own clearance, when the move starts inside the margin), has finite IK within
    the joint limits, and no step exceeds the filter's speed rule: no faster than the original move or the filter
    output at the same tick, except the filter's release floor. Frames that fail go back to the filter output until
    the whole stretch passes. ``allow_retract`` is not used: Target clearance keeps its margin on every move."""
    margin = DEFAULT_MARGIN[geometry] if margin is None else margin
    ck, _ = tools or checker(geometry)
    cfg = dict(margin_mm=margin)
    S, SB, info = ck.propose_fix(np.ascontiguousarray(traj.head, float), [float(x) for x in traj.body_yaw],
                                 [float(x) for x in traj.t], float(margin), traj.name, json.dumps(cfg), smooth_window)
    touched = info.pop("touched")
    info["share_touched"] = len(touched) / max(len(traj), 1)
    info["touched_ranges"] = _runs(None, traj.t, touched)
    return np.asarray(S), np.asarray(SB), info


def _runs(_, t, idx):
    out = []
    for k in idx:
        if out and k - out[-1][1] <= GAP_FRAMES:
            out[-1][1] = k
        else:
            out.append([k, k])
    return [(float(t[a]), float(t[b])) for a, b in out]


def export_dataset(path: str, traj: Trajectory, poses, body_yaw, note: str):
    """Emotions-dataset format: ``time`` plus ``set_target_data`` (head, antennas, body_yaw, check_collision)."""
    data = []
    for T, by, ant in zip(poses, body_yaw, traj.antennas):
        data.append({"head": np.asarray(T).tolist(), "antennas": [float(a) for a in ant] if ant is not None else [0.0, 0.0],
                     "body_yaw": float(by), "check_collision": False})
    with open(path, "w") as fh:
        json.dump({"description": note, "time": [float(x) for x in traj.t], "set_target_data": data}, fh)


# ---------------------------------------------------------------------------------------------- library
def library_names() -> list[str]:
    from .moves import dance_names, emotion_names

    return [f"emo:{n}" for n in emotion_names()] + [f"dance:{n}" for n in dance_names()]


def scan_library(geometry, margin, anchor, wobble, allow_retract, progress=None) -> list[dict]:
    tools = checker(geometry)
    rows = []
    for i, spec in enumerate(library_names()):
        from .moves import load_move

        tr = load_move(spec)
        r = check(tr, geometry, margin, anchor, wobble, allow_retract, tools)
        plain = r["scenarios"][0]
        worst = min(r["scenarios"], key=lambda s: s.min_clearance_mm)
        rows.append(dict(move=spec, source=tr.source, verdict=r["verdict"], plain_verdict=plain.verdict,
                         min_clearance_mm=plain.min_clearance_mm, worst_scenario=worst.label,
                         worst_min_clearance_mm=worst.min_clearance_mm,
                         risky_ranges=len(worst.ranges), risky_frames=sum(g["frames"] for g in worst.ranges),
                         seconds=float(sum(g["t_end"] - g["t_start"] + DT for g in worst.ranges))))
        if progress:
            progress(i + 1, spec)
    rows.sort(key=lambda x: x["worst_min_clearance_mm"])
    return rows


def format_table(rows: list[dict], simulated: bool) -> str:
    L = [f"{'move':<28s} {'verdict':<16s} {'min mm':>7s} " + (f"{'worst sim mm':>12s} " if simulated else "")
         + f"{'ranges':>6s} {'frames':>6s}"]
    for r in rows:
        L.append(f"{r['move']:<28s} {r['verdict']:<16s} {r['min_clearance_mm']:7.1f} "
                 + (f"{r['worst_min_clearance_mm']:12.1f} " if simulated else "") + f"{r['risky_ranges']:6d} {r['risky_frames']:6d}")
    c = {v: sum(r["verdict"] == v for r in rows) for v in ("OK", "near the margin", "hits the model")}
    L.append("")
    L.append(f"{len(rows)} moves: {c['OK']} OK, {c['near the margin']} near the margin, {c['hits the model']} hit the model")
    return "\n".join(L)


# ---------------------------------------------------------------------------------------------- cli
def exit_code(r: dict) -> int:
    """0 OK or near the margin; 1 the plain move hits the model; 3 only a simulated anchor/wobble hits."""
    if r["scenarios"][0].verdict == "hits the model":
        return 1
    return 3 if r["verdict"] == "hits the model" else 0


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="safeshell-check", description=__doc__.split("\n\n")[0])
    ap.add_argument("move", nargs="?", help="emotion or dance name (emo:NAME / dance:NAME to force one), an "
                    "emotions-dataset JSON file, or a reachy-collision-trajectory file")
    ap.add_argument("--geometry", choices=sorted(DEFAULT_MARGIN), default="pollen-fine")
    ap.add_argument("--margin", type=float, help="clearance margin in mm (default 2 for pollen-fine, 5 for pollen-coarse)")
    ap.add_argument("--anchor", choices=sorted(ANCHORS), help="simulate a face-tracking anchor (head offset the "
                    "move is composed onto)")
    ap.add_argument("--wobble", action="store_true", help="also simulate worst-case speech wobble: all six axes at "
                    "full amplitude (6.75/5.6/3.4 mm, 3.4/6.8/11.3 deg), tried at the 64 corners of that box; an upper "
                    "bound, not a typical wobble")
    ap.add_argument("--allow-retract", action="store_true", help="accept a slow contact: a move whose head never "
                    "approaches the shell faster than 20 mm/s once within 6 mm may rest on it, at any depth")
    ap.add_argument("--json", action="store_true", help="print JSON instead of the text report")
    ap.add_argument("--propose-fix", metavar="OUT.json", help="write a corrected move in the emotions-dataset format")
    ap.add_argument("--all-library", action="store_true", help="scan every emotion and dance, print a sorted table")
    a = ap.parse_args(argv)
    margin = DEFAULT_MARGIN[a.geometry] if a.margin is None else a.margin
    if a.all_library:
        rows = scan_library(a.geometry, margin, a.anchor, a.wobble, a.allow_retract,
                            None if a.json else (lambda i, s: print(f"\r{i} {s:<30s}", end="", file=sys.stderr, flush=True)))
        if not a.json:
            print("\r" + " " * 40, end="\r", file=sys.stderr)
        print(json.dumps(rows, indent=1) if a.json else format_table(rows, bool(a.anchor or a.wobble)))
        return 1 if any(r["plain_verdict"] == "hits the model" for r in rows) else (
            3 if any(r["verdict"] == "hits the model" for r in rows) else 0)
    if not a.move:
        ap.error("give a move, or use --all-library")
    try:
        traj = load_input(a.move)
    except (ValueError, OSError, KeyError) as e:
        print(f"error: {e}", file=sys.stderr)
        return 2
    if a.move.startswith(("emo:", "dance:")):
        traj.name = a.move.split(":", 1)[1]
    tools = checker(a.geometry)
    r = check(traj, a.geometry, margin, a.anchor, a.wobble, a.allow_retract, tools)
    fix = None
    if a.propose_fix:
        poses, by, info = propose_fix(traj, a.geometry, margin, a.allow_retract, tools)
        export_dataset(a.propose_fix, traj, poses, by,
                       f"Proposed fix of {traj.name}: Target clearance ({a.geometry}, margin {margin:g} mm) plus smoothing, "
                       "no faster than the original. Review before re-recording.")
        fix = dict(info, out=a.propose_fix)
    if a.json:
        out = to_json(r)
        if fix:
            out["proposed_fix"] = fix
        print(json.dumps(out, indent=1))
    else:
        print(format_report(r))
        if fix:
            tr = ", ".join(f"{s:.2f}-{e:.2f} s" for s, e in fix["touched_ranges"]) or "none"
            print(f"\nProposed fix written to {a.propose_fix}\n  max deviation {fix['max_dev_mm']:.1f} mm / {fix['max_dev_deg']:.1f}° "
                  f"(body yaw {fix['max_body_yaw_dev_deg']:.1f}°); frames touched {fix['frames_touched']} of {fix['frames']} "
                  f"({100 * fix['share_touched']:.1f} %); {fix['joint_limit_frames']} of them ask for joints beyond the motor limits\n  touched time ranges: {tr}")
    return exit_code(r)


if __name__ == "__main__":
    sys.exit(main())

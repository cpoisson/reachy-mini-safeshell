"""Animation checker (ticket A5): ``safeshell-check``.

Checks a move against the head/shell model and reports where it comes close to, or reaches, the shell.
Optionally simulates a face-tracking anchor and the worst-case speech wobble (reported separately from
the plain move), proposes a corrected move (reference filter plus smoothing) and scans the libraries.

The checker works on commanded targets. It cannot see overshoot, lag or tracking the robot adds at run
time, and the findings hold for one unit and one shell (see docs/plan.md).
"""

from __future__ import annotations

import argparse
import itertools
import json
import math
import os
import sys
from dataclasses import dataclass, field

import numpy as np

from .envelope import Envelope
from .filter import KNOWN_SAFE_RETRACT, FilterConfig, move_allowlist
from .frames import interpolate, pose_delta, world_to_body, xyzrpy_from_pose
from .kinematics import JOINT_LIMITS, Kinematics
from .moves import DT, Trajectory

SCHEMA = "reachy-collision-trajectory/1"
DEFAULT_MARGIN = {"rim60": 3.0, "pollen-coarse": 5.0}
# How far into the shell a known-safe retract pose may read and still count as OK (mm). The retract poses
# read -0.8 to -1.8 mm with rim60 and -4.5 to -5.9 mm with the coarse blocks (docs/plan.md).
RETRACT_ALLOWANCE = {"rim60": -2.0, "pollen-coarse": -6.0}
# Face-tracking anchors: (x, y, z in mm; roll, pitch, yaw in degrees), as in gestures_eval.py.
ANCHORS = {"neutral": (0, 0, 0, 0, 0, 0), "face-down-left": (0, 0, 0, 0, 10, 20),
           "face-down-right": (0, 0, 0, 0, 10, -20)}
# Worst-case wobble: every axis at once at the corner of this box, in the world frame. These are the
# full speech-wobble amplitudes used in gestures_eval.py: 6.75, 5.625, 3.375 mm and 3.375, 6.75, 11.25 deg.
WOBBLE_MM = (6.75, 5.625, 3.375)
WOBBLE_DEG = (3.375, 6.75, 11.25)
GAP_FRAMES = 2  # risky frames closer than this many frames are merged into one range


@dataclass
class Frames:
    """Per-frame results for one scenario."""

    t: np.ndarray
    clearance: np.ndarray
    piece: list
    pose: np.ndarray  # (n, 6) body-frame x, y, z [mm], roll, pitch, yaw [deg] at each frame
    body_yaw: np.ndarray  # resolved body yaw [rad]


def _resolve(env, kin, poses, by_req):
    out = Frames(np.zeros(len(poses)), np.zeros(len(poses)), [], np.zeros((len(poses), 6)), np.zeros(len(poses)))
    for k, (T, b) in enumerate(zip(poses, by_req)):
        j = kin.ik(T, b)
        by = float(j[0]) if np.isfinite(j[0]) else float(b)
        Tb = world_to_body(T, by)
        c = env.clearance_body(Tb)
        out.clearance[k] = c.signed_mm
        out.piece.append(c.piece)
        q = xyzrpy_from_pose(Tb)
        out.pose[k] = [q[0] * 1e3, q[1] * 1e3, q[2] * 1e3, *np.degrees(q[3:])]
        out.body_yaw[k] = by
    return out


def head_offset(x, y, z, roll, pitch, yaw, degrees=True, mm=True) -> np.ndarray:
    from reachy_mini.utils import create_head_pose

    return create_head_pose(x, y, z, roll, pitch, yaw, degrees=degrees, mm=mm)


def compose(T: np.ndarray, off: np.ndarray) -> np.ndarray:
    """Translations add, rotations multiply in the world frame (R = R_off @ R_move), as the daemon does."""
    out = np.eye(4)
    out[:3, :3] = off[:3, :3] @ T[:3, :3]
    out[:3, 3] = T[:3, 3] + off[:3, 3]
    return out


def wobble_bound_mm(head_radius_mm: float) -> float:
    """Largest displacement of any head point under the wobble box: the translation corner plus the rotation
    corner times the head radius. Clearance is 1-Lipschitz in point displacement, so a frame whose
    clearance exceeds margin + this bound cannot be pushed below the margin and is skipped."""
    return float(np.linalg.norm(WOBBLE_MM) + math.radians(float(np.linalg.norm(WOBBLE_DEG))) * head_radius_mm)


def wobble_worst(env, kin, poses, by_req, margin: float, plain_clear: np.ndarray):
    """Worst-case clearance over the 64 corners of the wobble box for each frame; frames that provably stay
    above the margin keep their plain clearance (a valid lower bound is not needed there)."""
    bound = wobble_bound_mm(env.profile.head_radius_m() * 1e3)
    corners = [head_offset(*c[:3], *c[3:]) for c in
               (tuple(s * v for s, v in zip(sg, WOBBLE_MM + WOBBLE_DEG)) for sg in itertools.product((-1, 1), repeat=6))]
    # corners as (mm, mm, mm, deg, deg, deg)
    out = np.array(plain_clear, copy=True)
    pieces = [""] * len(poses)
    for k in np.flatnonzero(plain_clear < margin + bound):
        for off in corners:
            T = compose(poses[k], off)
            j = kin.ik(T, by_req[k])
            by = float(j[0]) if np.isfinite(j[0]) else float(by_req[k])
            c = env.clearance_body(world_to_body(T, by), witness=True)
            if c.signed_mm < out[k]:
                out[k], pieces[k] = c.signed_mm, c.piece
    return out, pieces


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


def check(traj: Trajectory, geometry="rim60", margin=None, anchor=None, wobble=False, allow_retract=False,
          env=None, kin=None) -> dict:
    margin = DEFAULT_MARGIN[geometry] if margin is None else margin
    env = env or Envelope(geometry, native=True)
    kin = kin or Kinematics()
    retract = allow_retract and traj.name in KNOWN_SAFE_RETRACT
    floor = RETRACT_ALLOWANCE[geometry] if retract else 0.0
    thr = margin  # a retract move still lists its ranges below the margin; only its verdict is relaxed

    def scen(label, simulated, poses, wob=False):
        base = _resolve(env, kin, poses, traj.body_yaw)
        cl, pc = base.clearance, list(base.piece)
        if wob:
            cl, wp = wobble_worst(env, kin, poses, traj.body_yaw, margin, base.clearance)
            pc = [w or p for w, p in zip(wp, pc)]
        s = Scenario(label, simulated, cl, pc, base.pose)
        s.min_clearance_mm = float(cl.min())
        s.verdict = verdict(s.min_clearance_mm, margin, floor)
        s.retract_allowed = retract
        if retract and s.verdict == "near the margin":
            s.verdict = "OK"
            s.note = "retract pose, allowed (known-safe, gentle approach advised)"
        s.ranges = ranges(traj.t, cl, pc, base.pose, thr)
        return s

    scens = [scen("plain move", False, list(traj.head))]
    if anchor and anchor != "neutral":
        A = head_offset(*ANCHORS[anchor])
        scens.append(scen(f"simulated: anchor {anchor}", True, [compose(T, A) for T in traj.head]))
    if wobble:
        A = head_offset(*ANCHORS[anchor or "neutral"])
        lab = "simulated: worst-case wobble" + (f" on anchor {anchor}" if anchor and anchor != "neutral" else "")
        scens.append(scen(lab, True, [compose(T, A) for T in traj.head], wob=True))
    order = ["OK", "near the margin", "hits the model"]
    worst = max((s.verdict for s in scens), key=order.index)
    return dict(move=traj.name, source=traj.source, geometry=geometry, margin_mm=margin, frames=len(traj),
                duration_s=float(traj.t[-1]), retract_allowed=retract, retract_allowance_mm=floor if retract else None,
                scenarios=scens, verdict=worst, t=traj.t)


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
def propose_fix(traj: Trajectory, geometry="rim60", margin=None, allow_retract=False, env=None, kin=None,
                smooth_window: int = 7):
    """Reference filter, then smoothing of the changed stretches. Returns (poses, body_yaw, info).

    Smoothing: a centred moving average (``smooth_window`` frames, on translation and rotation vector) of the
    filter output over the frames the filter changed and their neighbours; each smoothed frame is kept only if
    it stays above the margin (or the filter's own clearance, when the move starts inside the margin), has
    finite IK within the joint limits, and no step exceeds the filter's speed rule: no faster than the
    original move or the filter output at the same tick, except the filter's release floor. Frames that fail go back to the filter
    output until the whole stretch passes."""
    from .frames import so3_exp, so3_log
    from .offline import run

    margin = DEFAULT_MARGIN[geometry] if margin is None else margin
    env = env or Envelope(geometry)  # the filter: one backend for all its queries
    kin = kin or Kinematics()
    cfg = FilterConfig(margin_mm=margin)
    if allow_retract and traj.name in KNOWN_SAFE_RETRACT:
        cfg.allowlist = move_allowlist()
    f, res = run(traj, cfg, env, kin, tag=traj.name)
    P = [np.array(r.pose) for r in res]
    B = np.array([r.body_yaw for r in res])
    clr = np.array([r.clearance_mm for r in res])
    n = len(P)
    changed = np.array([pose_delta(P[k], traj.head[k])[0] > 1e-6 or pose_delta(P[k], traj.head[k])[1] > 1e-5
                        or abs(B[k] - traj.body_yaw[k]) > 1e-9 for k in range(n)])
    half = smooth_window // 2
    zone = np.zeros(n, bool)
    for k in np.flatnonzero(changed):
        zone[max(0, k - half):k + half + 1] = True
    S, SB = list(P), B.copy()
    for k in np.flatnonzero(zone):
        a, b = max(0, k - half), min(n, k + half + 1)
        R0 = P[k][:3, :3]
        w = np.mean([so3_log(P[i][:3, :3] @ R0.T) for i in range(a, b)], axis=0)
        T = np.eye(4)
        T[:3, :3] = so3_exp(w) @ R0
        T[:3, 3] = np.mean([P[i][:3, 3] for i in range(a, b)], axis=0)
        S[k], SB[k] = T, float(np.mean(B[a:b]))
    dt = 1.0 / f.cfg.rate_hz
    floor_mm, floor_deg = f.cfg.release_mm_s * dt, f.cfg.release_deg_s * dt

    def frame_ok(k):
        j = kin.ik(S[k], SB[k])
        if not np.all(np.isfinite(j)) or np.any(j < JOINT_LIMITS[:, 0] - 1e-3) or np.any(j > JOINT_LIMITS[:, 1] + 1e-3):
            return False
        by = float(j[0])
        c = env.clearance_body(world_to_body(S[k], by), witness=False)
        return c >= min(margin, clr[k]) - 1e-6 or (allowed[k] and c >= clr[k] - 1e-6)

    def step_ok(k):  # step from frame k-1 to k: no faster than the original, the filter output or the floor
        if k == 0:
            return True
        lin, ang = pose_delta(S[k - 1], S[k])
        fl, fa = pose_delta(P[k - 1], P[k])
        rl, ra = pose_delta(traj.head[k - 1], traj.head[k])
        by = math.degrees(abs(SB[k] - SB[k - 1]))
        fby = math.degrees(abs(B[k] - B[k - 1]))
        rby = math.degrees(abs(traj.body_yaw[k] - traj.body_yaw[k - 1]))
        return (lin * 1e3 <= max(max(rl, fl) * 1e3, floor_mm) + 1e-9
                and math.degrees(ang) <= max(math.degrees(max(ra, fa)), floor_deg) + 1e-9
                and by <= max(rby, fby, floor_deg) + 1e-9)

    def seg_ok(k):
        if k == 0:
            return True
        Ta, Tb = world_to_body(S[k - 1], SB[k - 1]), world_to_body(S[k], SB[k])
        c = env.clearance_body(interpolate(Ta, Tb, 0.5), witness=False)
        return c >= min(margin, clr[k], clr[k - 1]) - 1e-6

    allowed = np.array([bool(r.allowed) for r in res])
    smoothed = {int(k) for k in np.flatnonzero(zone)}
    while True:  # revert frames that fail, until the remaining smoothed frames all pass
        bad = [k for k in smoothed if not (frame_ok(k) and step_ok(k) and seg_ok(k) and (k + 1 >= n or step_ok(k + 1)))]
        if not bad:
            break
        for k in bad:
            S[k], SB[k] = P[k], B[k]
            smoothed.discard(k)
    dev = [pose_delta(S[k], traj.head[k]) for k in range(n)]
    touched = [k for k in range(n) if dev[k][0] > 1e-6 or dev[k][1] > 1e-5 or abs(SB[k] - traj.body_yaw[k]) > 1e-9]
    info = dict(frames=n, frames_touched=len(touched), share_touched=len(touched) / max(n, 1),
                max_dev_mm=max(d[0] for d in dev) * 1e3, max_dev_deg=math.degrees(max(d[1] for d in dev)),
                max_body_yaw_dev_deg=float(math.degrees(np.max(np.abs(SB - traj.body_yaw)))),
                filter_modified=int(changed.sum()), joint_limit_frames=int(sum(r.limit_clamped for r in res)), frames_smoothed=len(smoothed),
                touched_ranges=_runs([traj.t[k] for k in touched], traj.t, touched))
    return S, SB, info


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
    env, kin = Envelope(geometry, native=True), Kinematics()
    rows = []
    for i, spec in enumerate(library_names()):
        from .moves import load_move

        tr = load_move(spec)
        r = check(tr, geometry, margin, anchor, wobble, allow_retract, env, kin)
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
    ap.add_argument("--geometry", choices=sorted(DEFAULT_MARGIN), default="rim60")
    ap.add_argument("--margin", type=float, help="clearance margin in mm (default 3 for rim60, 5 for pollen-coarse)")
    ap.add_argument("--anchor", choices=sorted(ANCHORS), help="simulate a face-tracking anchor (head offset the "
                    "move is composed onto)")
    ap.add_argument("--wobble", action="store_true", help="also simulate worst-case speech wobble: all six axes at "
                    "full amplitude (6.75/5.6/3.4 mm, 3.4/6.8/11.3 deg), tried at the 64 corners of that box; an upper "
                    "bound, not a typical wobble")
    ap.add_argument("--allow-retract", action="store_true", help="treat Pollen's retract moves (mini-deep-sleep, "
                    "sleep, waiting, toc-toc-toc) as known-safe: reading up to the allowance inside the shell is OK")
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
    env, kin = Envelope(a.geometry, native=True), Kinematics()
    r = check(traj, a.geometry, margin, a.anchor, a.wobble, a.allow_retract, env, kin)
    fix = None
    if a.propose_fix:
        poses, by, info = propose_fix(traj, a.geometry, margin, a.allow_retract, None, kin)
        export_dataset(a.propose_fix, traj, poses, by,
                       f"Proposed fix of {traj.name}: B2a filter ({a.geometry}, margin {margin:g} mm) plus smoothing, "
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

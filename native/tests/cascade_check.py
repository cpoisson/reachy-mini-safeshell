"""Stage 1 of the native filter v2 cascades (head and rods) is conservative: its bounds never exceed the exact values.

Over every head pose of the library (emotions and dances) and perturbed copies
of each (random offsets up to 12 mm and 12 deg, which reach deep inside the shell), compares on the rim60 model:

* the stage-1 lower bound of the signed head-shell distance (``FilterV2.lower_bound_body``) with the exact
  GJK/EPA distance (``contact_body``);
* the stage-1 lower bound of the regional slack (``FilterV2.regional_lower_bound``, per-piece bias bounds) with
  the exact regional slack (``FilterV2.regional``);
* per rod, the rod stage-1 lower bound (``FilterV2.rod_lower_bounds``: capsules around the band window) with the
  value of the causal rod test (the window's sphere bound when far, else the exact distance) and with the exact
  window distance.

Poses are visited in move order, so the separating directions cached by the exact queries are warm, as in the
filter; each pose is checked both before its own exact query (directions from the previous pose) and after.
A violation is a bound above the exact value by more than ``--tol`` mm (numerical tolerance of GJK/EPA).

    HF_HUB_OFFLINE=1 python native/tests/cascade_check.py            # the whole library
    HF_HUB_OFFLINE=1 python native/tests/cascade_check.py --quick    # a sample (the test)

Ported from the study (native/cascade_check.py there), library moves only: the live UI's limit sweeps stay in
the study.
"""
import argparse
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", ".."))


def poses_of(name):
    """Body-frame head poses of a library move (world pose with the requested body yaw)."""
    from reachy_mini_safeshell._core.frames import world_to_body
    from reachy_mini_safeshell._core.moves import load_move

    m = load_move(name)
    return [world_to_body(np.asarray(h, float), float(y)) for h, y in zip(m.head, m.body_yaw)]


def perturbed(T, rng, mm=12.0, deg=12.0):
    from reachy_mini_safeshell._core.frames import pose_from_xyzrpy, xyzrpy_from_pose

    x = np.asarray(xyzrpy_from_pose(T), float)
    x[:3] += rng.uniform(-mm, mm, 3) * 1e-3
    x[3:] += np.deg2rad(rng.uniform(-deg, deg, 3))
    return pose_from_xyzrpy(*x)


def check(names, every=1, perturb=1, tol=1e-9, seed=0):
    from reachy_mini_safeshell._core._native import build_v2

    f = build_v2(causal=True)
    rng = np.random.default_rng(seed)
    out = {"poses": 0, "dist_viol": 0, "reg_viol": 0, "accept_viol": 0, "dist_max_excess": -np.inf, "reg_max_excess": -np.inf,
           "dist_gap": [], "reg_gap": [], "near": 0, "rods": 0, "rod_viol": 0, "rod_max_excess": -np.inf, "rod_gap": []}
    for name in names:
        for k, T in enumerate(poses_of(name)):
            if k % every:
                continue
            for P in [T] + [perturbed(T, rng) for _ in range(perturb)]:
                P = np.ascontiguousarray(P, float)
                rb = f.rod_lower_bounds(P)
                if rb is not None:
                    lb6, val6, ex6 = (np.asarray(x, float) for x in rb)
                    e = np.maximum(lb6 - val6, lb6 - ex6)
                    out["rods"] += 6
                    out["rod_viol"] += int((e > tol).sum())
                    out["rod_max_excess"] = max(out["rod_max_excess"], float(e.max()))
                    out["rod_gap"] += list((ex6 - lb6)[ex6 < 20.0])
                lb_cold = f.lower_bound_body(P)
                rb_cold = f.regional_lower_bound(P)
                d = f.contact_body(P)[0]  # exact; refreshes the cached directions
                r = f.regional(P)[1]
                lb, rb = f.lower_bound_body(P), f.regional_lower_bound(P)
                # with a finite acceptance threshold (as the filter calls it), pieces may be skipped: the value
                # returned must still be a lower bound
                for acc in (5.0, 13.0, 30.0):
                    out["accept_viol"] += int(f.lower_bound_body(P, acc) - d > tol)
                if not (np.isfinite(d) and np.isfinite(r)):
                    continue
                out["poses"] += 1
                ed = max(lb_cold, lb) - d
                er = max(rb_cold, rb) - r
                out["dist_viol"] += int(ed > tol)
                out["reg_viol"] += int(er > tol)
                out["dist_max_excess"] = max(out["dist_max_excess"], ed)
                out["reg_max_excess"] = max(out["reg_max_excess"], er)
                if d < 20.0:  # tightness where it matters (within the band of the gate)
                    out["near"] += 1
                    out["dist_gap"].append(d - lb)
                    out["reg_gap"].append(r - rb)
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--quick", action="store_true", help="labelled moves, every 4th tick")
    ap.add_argument("--perturb", type=int, default=2, help="perturbed copies per pose")
    ap.add_argument("--tol", type=float, default=1e-9)
    ap.add_argument("--out", help="also write the report to this file")
    a = ap.parse_args()
    from reachy_mini_safeshell._core.moves import dance_names, emotion_names

    if a.quick:
        names, every = ["dying1", "side_peekaboo", "dance2", "lonely1", "dance3", "fear1"], 4
    else:
        names, every = emotion_names() + dance_names(), 1
    r = check(names, every=every, perturb=a.perturb, tol=a.tol)
    g = np.asarray(r["dist_gap"])
    rg = np.asarray(r["rod_gap"])
    h = np.asarray(r["reg_gap"])
    text = "\n".join([
        f"Stage-1 conservativeness (native filter v2 cascade), rim60: {len(names)} moves, {r['poses']} poses "
        f"(every pose{'' if every == 1 else f' / {every}'} + {a.perturb} perturbed copies of up to 12 mm / 12 deg)",
        f"distance bound > exact + {a.tol:g} mm: {r['dist_viol']} poses (max bound - exact {r['dist_max_excess']:+.2e} mm)",
        f"regional-slack bound > exact + {a.tol:g} mm: {r['reg_viol']} poses (max bound - exact {r['reg_max_excess']:+.2e} mm)",
        f"distance bound with an acceptance threshold of 5, 13 or 30 mm > exact: {r['accept_viol']} cases",
        f"tightness on the {r['near']} poses within 20 mm (exact - bound, mm): distance p50 {np.median(g):.3f} "
        f"p90 {np.percentile(g, 90):.3f} max {g.max():.2f}; regional slack p50 {np.median(h):.3f} "
        f"p90 {np.percentile(h, 90):.3f} max {h.max():.2f}",
        f"rod stage-1 bound > rod-test value or exact window distance + {a.tol:g} mm: {r['rod_viol']} of {r['rods']} rods "
        f"(max bound - value {r['rod_max_excess']:+.2e} mm); tightness on the {len(rg)} rods within 20 mm (exact - "
        f"bound, mm): p50 {np.median(rg):.3f} p90 {np.percentile(rg, 90):.3f} max {rg.max():.2f}",
    ])
    print(text)
    if a.out:
        with open(a.out, "w") as fh:
            fh.write(text + "\n")
    return 0 if r["dist_viol"] == 0 and r["reg_viol"] == 0 and r["accept_viol"] == 0 and r["rod_viol"] == 0 else 1


if __name__ == "__main__":
    sys.exit(main())

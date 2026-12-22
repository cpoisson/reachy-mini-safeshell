"""Tables of the rate experiment (#33) from the results directory: results/summary.md and results/summary.json.

A condition is a (schedule, given rate) pair, given as a factor of the schedule's matched (median-interval) rate or as
a fixed rate. Each (move, condition) runs on five realisations of the schedule (call phase, or random intervals for
jit) and is compared with the matched-rate run on the same realisation: a loss is the paired difference matched minus
given, averaged over the realisations (positive: less clearance than with the right rate). A loss is significant when
its mean exceeds the decision rule's 0.3 mm and twice its standard error. The moves resting on the shell by design
(``ACCEPTED``) never count as new contacts; their losses are listed apart.
"""

from __future__ import annotations

import glob
import json
import math
import os
import sys
from collections import defaultdict

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from rate_experiment import ACCEPTED, CORE, EXTRA_FACTORS, EXTRA_FIXED, MOVES, SCHEDULES  # noqa: E402

TOL = 0.3  # mm, the decision rule's slack loss
NEAR = 3.0  # mm: a reference slack below this counts as near the shell
FACTORS = tuple(f for f in CORE if f != 1.0) + EXTRA_FACTORS


def _open(p):
    import gzip

    return gzip.open(p, "rt") if p.endswith(".gz") else open(p)


def load(pattern):
    rows = []
    for p in sorted(glob.glob(pattern + "*")):
        rows += [json.loads(x) for x in _open(p)]
    return rows


def cond(r) -> str:
    """'matched', 'x0.9' (a factor of the matched rate) or '60 Hz' (a fixed rate that is not one of the factors)."""
    if r["given"] == r["matched"]:
        return "matched"
    f = r["given"] / r["matched"]
    near = [x for x in FACTORS if abs(f - x) < 2e-3]
    if r["given"] in EXTRA_FIXED and not (r["sched"].startswith("u") and near):
        return f"{r['given']:g} Hz"
    return f"x{near[0]:g}" if near else f"{r['given']:g} Hz"


def cond_order(c):
    return 1.0 if c == "matched" else float(c[1:]) if c.startswith("x") else 10 + float(c.split()[0])


def build(rows, var="app"):
    cases = defaultdict(dict)
    for r in rows:
        if var in r:
            cases[(r["move"], r["sched"], cond(r))][r["member"]] = r
    return cases


def has(r, var, c):
    return c in r[var]["contact"]


def paired(g: dict, m: dict, var: str) -> dict:
    ks = sorted(set(g) & set(m))
    out = {"n": len(ks)}
    for q in ("head", "rod"):
        d = np.array([m[k][var][q] - g[k][var][q] for k in ks])
        se = float(d.std(ddof=1) / math.sqrt(len(d))) if len(d) > 1 else 0.0
        out[q] = (float(d.mean()), se, bool(d.mean() > TOL and d.mean() > 2 * se))
        out[q + "_ref"] = float(np.mean([m[k][var][q] for k in ks]))
        out[q + "_val"] = float(np.mean([g[k][var][q] for k in ks]))
    for c in ("H", "R"):
        out[c] = (float(np.mean([has(g[k], var, c) for k in ks])), float(np.mean([has(m[k], var, c) for k in ks])))
    out["vel"] = float(np.mean([g[k]["vel_corr"] - m[k]["vel_corr"] for k in ks]))
    out["dev_max"] = float(np.mean([g[k]["app"]["dev_max_mm"] - m[k]["app"]["dev_max_mm"] for k in ks]))
    out["dev_mean"] = float(np.mean([g[k]["app"]["dev_mean_mm"] - m[k]["app"]["dev_mean_mm"] for k in ks]))
    out["held"] = float(np.mean([g[k]["held"] for k in ks]))
    out["held_ref"] = float(np.mean([m[k]["held"] for k in ks]))
    out["mod"] = float(np.mean([g[k]["modified"] - m[k]["modified"] for k in ks]))
    return out


def unpaired(g: dict, m: dict, var: str) -> dict:
    out = {"n": min(len(g), len(m))}
    for q in ("head", "rod"):
        a = np.array([x[var][q] for x in m.values()])
        b = np.array([x[var][q] for x in g.values()])
        se = math.sqrt(a.var(ddof=1) / len(a) + b.var(ddof=1) / len(b)) if min(len(a), len(b)) > 1 else 0.0
        d = float(a.mean() - b.mean())
        out[q] = (d, se, bool(d > TOL and d > 2 * se))
        out[q + "_ref"], out[q + "_val"] = float(a.mean()), float(b.mean())
    for c in ("H", "R"):
        out[c] = (float(np.mean([has(x, var, c) for x in g.values()])), float(np.mean([has(x, var, c) for x in m.values()])))
    mean = lambda d, f: float(np.mean([f(x) for x in d.values()]))
    out["vel"] = mean(g, lambda x: x["vel_corr"]) - mean(m, lambda x: x["vel_corr"])
    out["dev_max"] = mean(g, lambda x: x["app"]["dev_max_mm"]) - mean(m, lambda x: x["app"]["dev_max_mm"])
    out["dev_mean"] = mean(g, lambda x: x["app"]["dev_mean_mm"]) - mean(m, lambda x: x["app"]["dev_mean_mm"])
    out["held"], out["held_ref"] = mean(g, lambda x: x["held"]), mean(m, lambda x: x["held"])
    out["mod"] = mean(g, lambda x: x["modified"]) - mean(m, lambda x: x["modified"])
    return out


def summary(pm: dict) -> dict:
    """pm: {move: paired()/unpaired()} -> one row; accepted (resting) moves apart."""
    act = {k: v for k, v in pm.items() if k not in ACCEPTED}
    s = {"n": len(pm)}
    for q in ("head", "rod"):
        w = max(act.items(), key=lambda kv: kv[1][q][0])
        s[q + "_worst"] = (w[1][q][0], w[1][q][1], w[0])
        s[q + "_sig"] = sorted(mv for mv, p in act.items() if p[q][2])
        near = [p[q][0] for p in act.values() if p[q + "_ref"] < NEAR]
        s[q + "_near_mean"] = float(np.mean(near)) if near else float("nan")
    s["H"] = (sum(p["H"][0] for p in act.values()), sum(p["H"][1] for p in act.values()))
    s["R"] = (sum(p["R"][0] for p in act.values()), sum(p["R"][1] for p in act.values()))
    s["new_always"] = sorted(mv for mv, p in act.items() if (p["H"][0] == 1 and p["H"][1] == 0)
                             or (p["R"][0] == 1 and p["R"][1] == 0))
    s["new_more"] = sorted(mv for mv, p in act.items() if p["H"][0] > p["H"][1] or p["R"][0] > p["R"][1])
    s["accepted_worse"] = sorted(f"{mv} {max(p['head'][0], p['rod'][0]):+.2f}" for mv, p in pm.items()
                                 if mv in ACCEPTED and (p["head"][2] or p["rod"][2]))
    v = min(act.items(), key=lambda kv: kv[1]["vel"])
    s["vel_worst"] = (v[1]["vel"], v[0])
    s["vel_median"] = float(np.median([p["vel"] for p in act.values()]))
    s["dev_max_median"] = float(np.median([p["dev_max"] for p in act.values()]))
    s["dev_mean_median"] = float(np.median([p["dev_mean"] for p in act.values()]))
    s["held"] = 100 * float(np.mean([p["held"] for p in act.values()]))
    s["held_ref"] = 100 * float(np.mean([p["held_ref"] for p in act.values()]))
    return s


HEADER = ("| {0} | worst head loss [mm] ±SE (move) | worst rod loss [mm] ±SE (move) | mean loss near the shell, head / "
          "rod [mm] | significant losses (> 0.3 mm and 2 SE) | contacts H / R vs reference | new contact in every "
          "realisation | more contacts | d vel corr median / worst | median d max / mean dev [mm] | held ticks % (ref.) "
          "| resting moves worse |\n|---|---|---|---|---|---|---|---|---|---|---|---|")


def row_md(s, first):
    def w(q):
        v, se, mv = s[q + "_worst"]
        return f"{v:+.2f} ±{se:.2f} ({mv})"

    lst = lambda x: ", ".join(x) if x else "-"
    sig = s["head_sig"] + [m + " (rod)" for m in s["rod_sig"]]
    return (f"| {first} | {w('head')} | {w('rod')} | {s['head_near_mean']:+.2f} / {s['rod_near_mean']:+.2f} | "
            f"{lst(sig)} | {s['H'][0]:.1f} / {s['R'][0]:.1f} vs {s['H'][1]:.1f} / {s['R'][1]:.1f} | "
            f"{lst(s['new_always'])} | {lst(s['new_more'])} | {s['vel_median']:+.3f} / {s['vel_worst'][0]:+.3f} "
            f"({s['vel_worst'][1]}) | {s['dev_max_median']:+.2f} / {s['dev_mean_median']:+.2f} | "
            f"{s['held']:.1f} ({s['held_ref']:.1f}) | {lst(s['accepted_worse'])} |")


def conditions(cases, var):
    by = defaultdict(dict)
    for (mv, s, c), g in cases.items():
        if c != "matched" and (mv, s, "matched") in cases:
            by[(s, c)][mv] = paired(g, cases[(mv, s, "matched")], var)
    return {k: (summary(v), v) for k, v in by.items()}


def cross(cases, var):
    out = {}
    for s in SCHEDULES:
        if s == "u50":
            continue
        pm = {mv: unpaired(g, cases[(mv, "u50", "matched")], var)
              for (mv, s2, c), g in cases.items() if s2 == s and c == "matched" and (mv, "u50", "matched") in cases}
        if pm:
            out[s] = (summary(pm), pm)
    return out


def spread(cases):
    """Per (move, condition): the range (max - min) of the head and rod minima over the members."""
    return [(float(np.ptp([x["app"]["head"] for x in g.values()])), float(np.ptp([x["app"]["rod"] for x in g.values()])),
             k, float(np.std([x["app"]["head"] for x in g.values()], ddof=1)),
             float(np.std([x["app"]["rod"] for x in g.values()], ddof=1)),
             len({x["app"]["contact"] for x in g.values()}) > 1) for k, g in cases.items() if len(g) > 1]


def check_complete(rows, which, members=5):
    """Each (move, schedule) of the grid exactly once per (member, given), from one machine."""
    from rate_experiment import given_rates

    seen, dup, mach = set(), 0, defaultdict(set)
    for r in rows:
        k = (r["move"], r["sched"], r["member"], r["given"])
        dup += k in seen
        seen.add(k)
        mach[r["move"]].add(r["machine"])
    jobs = {(r["move"], r["sched"]) for r in rows}
    missing = [(m, s) for m in MOVES for s in SCHEDULES if (m, s) not in jobs]
    incomplete = []
    for m, s in jobs:
        n = sum(1 for k in seen if k[:2] == (m, s))
        mr = {r["member"]: r["matched"] for r in rows if (r["move"], r["sched"]) == (m, s)}
        want = sum(len(given_rates(mr[k], which)) for k in mr)
        if len(mr) != members or n != want:
            incomplete.append((m, s, n, want))
    return dict(runs=len(rows), jobs=len(jobs), duplicates=dup, missing=missing, incomplete=incomplete,
                split_moves={m: sorted(v) for m, v in mach.items() if len(v) > 1},
                machines={k: sorted(m for m, v in mach.items() if k in v) for k in {x for v in mach.values() for x in v}})


def xcheck_lines(res):
    files = sorted(glob.glob(os.path.join(res, "runs_xcheck.*.jsonl*")))
    if not files:
        return []
    key = lambda r: (r["move"], r["sched"], r["member"], r["given"])
    data = {os.path.basename(p).split(".")[1]: {key(r): r for r in map(json.loads, _open(p))} for p in files}
    ref = data.pop("mac")
    L = ["| machine | runs | identical to the Mac | head: diff > 0.01 / > 0.1 mm, max (case) | rod: diff > 0.01 / "
         "> 0.1 mm, max | contact verdicts differing |", "|---|---|---|---|---|---|"]
    for m, d in data.items():
        ks = sorted(set(ref) & set(d))
        dh = [(abs(ref[k]["app"]["head"] - d[k]["app"]["head"]), k) for k in ks]
        dr = [(abs(ref[k]["app"]["rod"] - d[k]["app"]["rod"]), k) for k in ks]
        same = sum(ref[k]["app"] == d[k]["app"] for k in ks)
        dc = sum(ref[k]["app"]["contact"] != d[k]["app"]["contact"] for k in ks)
        wh, wr = max(dh), max(dr)
        L.append(f"| {m} | {len(ks)} | {same} | {sum(x[0] > 0.01 for x in dh)} / {sum(x[0] > 0.1 for x in dh)}, "
                 f"{wh[0]:.2f} ({' '.join(map(str, wh[1]))}) | {sum(x[0] > 0.01 for x in dr)} / "
                 f"{sum(x[0] > 0.1 for x in dr)}, {wr[0]:.2f} | {dc} |")
    return L


def validation_lines(res):
    p = os.path.join(res, "validate.json")
    if not os.path.exists(p):
        return []
    V = json.load(open(p))
    ms = V["moves"]
    rt = [m for m in ms if "reference_test" in m]
    dh = max(abs(m["reference_test"]["head"] - m["reference_test"]["ref_head"]) for m in rt)
    dr = max(abs(m["reference_test"]["rod"] - m["reference_test"]["ref_rod"]) for m in rt)
    agree = sum(m["reference_test"]["contact"] == m["reference_test"]["ref_contact"] for m in rt)
    unf = [m["move"] for m in rt if m["reference_test"]["req_contact"] != "--"]
    fine = [(m["move"], m["reference_test_400"]["contact"], m["reference_test_400"]["head"] - m["reference_test"]["head"],
             m["reference_test_400"]["rod"] - m["reference_test"]["rod"]) for m in rt]
    newc = [f"{x[0]} ({x[1]})" for x in fine if x[1] != "--" and x[0] not in ACCEPTED]
    L = [f"Built extension: commit {V['commit']}, causal memory_s {V['memory_s']} s (read back from the history the "
         f"tracking model takes), rate {V['rate_hz']} Hz. The scorer's prediction (`predict_move`) runs from rest over "
         "the whole move: it has no memory cut-off.", "",
         f"- **Against the study's reference** (`tests/data/causal_reference.json`, the package's causal reference "
         f"test protocol: 50 Hz, unseeded, outputs scored at 50 Hz): {len(rt)} moves, contact verdicts agree on "
         f"{agree}; largest difference {dh:.3f} mm (head rule), {dr:.3f} mm (rod).",
         f"- **Unfiltered requests** with contacts at 50 Hz: {', '.join(unf)}; the filtered runs have none except the "
         "resting moves.",
         f"- **Same runs held and scored at 400 Hz**: head minus up to {-min(x[2] for x in fine):.2f} mm, rod minus up "
         f"to {-min(x[3] for x in fine):.2f} mm against 50 Hz scoring; new contacts: {', '.join(newc) or 'none'}.",
         f"- **Deterministic**: {all(m['deterministic'] for m in ms)} (the same run twice, bit for bit)."]
    for key in ("u50@matched", "u50@60.0", "jit@matched", "jit@60.0", "u30@matched"):
        a = [(abs(m[key]["400.0"][q] - m[key]["800.0"][q]), abs(m[key]["200.0"][q] - m[key]["800.0"][q]), m["move"])
             for m in ms for q in ("head", "rod")]
        ch = [m["move"] for m in ms if m[key]["400.0"]["contact"] != m[key]["800.0"]["contact"]]
        L.append(f"- Evaluation rate, {key}: |400 - 800 Hz| up to {max(a)[0]:.2f} mm ({max(a)[2]}), |200 - 800 Hz| "
                 f"up to {max(a, key=lambda x: x[1])[1]:.2f} mm; verdicts changing 400 -> 800 Hz: {', '.join(ch) or 'none'}.")
    dd = []
    for m in ms:
        for s in ("u50", "jit"):
            for q in ("head", "rod"):
                d4 = m[f"{s}@matched"]["400.0"][q] - m[f"{s}@60.0"]["400.0"][q]
                d8 = m[f"{s}@matched"]["800.0"][q] - m[f"{s}@60.0"]["800.0"][q]
                dd.append((abs(d4 - d8), m["move"], s, q))
    w = max(dd)
    L.append(f"- The loss a wrong rate (60 Hz on u50 and jit) causes changes by up to {w[0]:.2f} mm between 400 and "
             f"800 Hz scoring ({w[1]}, {w[2]}, {w[3]}).")
    return L


def main(res):
    core = load(os.path.join(res, "runs_phase_core*.jsonl"))
    extra = load(os.path.join(res, "runs_phase_extra*.jsonl"))
    nm = load(os.path.join(res, "runs_nm_matched*.jsonl"))
    rows = core + extra
    commits = sorted({r["commit"] for r in rows + nm})
    fails = defaultdict(int)
    for r in rows + nm:
        for f in r["fail"]:
            fails[f] += 1
    cc, ce = check_complete(core, "core"), check_complete(extra, "extra") if extra else None
    L = [f"# Rate experiment (#33): results at commit {', '.join(commits)}", "",
         f"Scored at {rows[0]['eval_hz']:g} Hz. Fail-safe flags over all runs (deadline, budget, latched, error, no "
         f"output): {dict(fails) or 'none'}.", "",
         "Head: the head rule's slack on the predicted achieved poses (contact H below 0); rod: the study's rod "
         "criterion (contact R below 0); both as in `tests/test_causal_reference.py`. A loss is the reference minus "
         "this run, paired by realisation and averaged (positive: less clearance). Near the shell: moves whose "
         "reference slack is below 3 mm. Contacts: summed over moves, each the share of realisations in contact. "
         f"Resting moves ({', '.join(sorted(ACCEPTED))}) are left out of the worst cases and contact counts and "
         "listed apart when a loss is significant. Motion: velocity correlation of the commanded outputs with the "
         "effective request (true times); deviation from the equally held request.", "",
         "## Runs and machines", ""]
    for lab, c in (("core", cc), ("extra", ce)):
        if c:
            L.append(f"- {lab}: {c['runs']} runs, {c['jobs']} (move, schedule) jobs of {len(MOVES) * len(SCHEDULES)}; "
                     f"duplicates {c['duplicates']}; missing {c['missing'] or 'none'}; incomplete {c['incomplete'] or 'none'};"
                     f" moves split across machines {c['split_moves'] or 'none'}.")
    for m, mv in sorted(cc["machines"].items()):
        L.append(f"- {m}: {', '.join(mv)}")
    L += ["", "Cross-machine check (the same jobs on each machine: dying1, helpful1, chicken_peck on jit and u50, core "
          "rates, five realisations):", ""] + xcheck_lines(res)
    L += ["", "## Scorer validation", ""] + validation_lines(res)
    # noise
    L += ["", "## Noise", ""]
    for lab, rr in (("1 nm request offsets (matched rate, realisation 0, five members)", nm),
                    ("realisations of the schedule (matched rate)", [r for r in core if r["given"] == r["matched"]])):
        sp = spread(build(rr))
        if not sp:
            continue
        L.append(f"- {lab}: {len(sp)} (move, schedule) cases; head range > 0.1 mm in {sum(x[0] > 0.1 for x in sp)}, "
                 f"rod in {sum(x[1] > 0.1 for x in sp)}; median SD head / rod {np.median([x[3] for x in sp]):.2f} / "
                 f"{np.median([x[4] for x in sp]):.2f} mm, 90th percentile {np.percentile([x[3] for x in sp], 90):.2f} / "
                 f"{np.percentile([x[4] for x in sp], 90):.2f} mm; largest range head {max(sp)[0]:.2f} mm "
                 f"({' '.join(max(sp)[2][:2])}), rod {max(sp, key=lambda x: x[1])[1]:.2f} mm "
                 f"({' '.join(max(sp, key=lambda x: x[1])[2][:2])}); members disagreeing on a contact in "
                 f"{sum(x[5] for x in sp)}.")
    detail = {}
    for var in ("app", "daemon"):
        cases = build(rows, var)
        tab = conditions(cases, var)
        detail[var] = {f"{k[0]} {k[1]}": v[0] for k, v in tab.items()}
        note = "" if var == "app" else " (realisation 0 only: no standard error)"
        L += ["", f"## Schedule x given rate against the same schedule at its matched rate, {var} scoring{note}", "",
              HEADER.format("schedule, given")]
        for (s, c), (sm, _) in sorted(tab.items(), key=lambda kv: (SCHEDULES.index(kv[0][0]), cond_order(kv[0][1]))):
            L.append(row_md(sm, f"{s} {c}"))
        cr = cross(cases, var)
        detail[var + "_cross"] = {k: v[0] for k, v in cr.items()}
        L += ["", f"## Matched runs of each schedule against matched u50, {var} scoring (unpaired)", "",
              HEADER.format("schedule (matched)")]
        L += [row_md(sm, s) for s, (sm, _) in cr.items()]
        if var == "app":
            app_tab = tab
    L += ["", "## Worst cases by move (app scoring; head / rod in mm; loss ± SE; contact shares H / R)", ""]
    for key in [("jit", "60 Hz"), ("jit", "50 Hz"), ("u50", "60 Hz"), ("u60", "50 Hz"), ("jit", "x0.9"), ("jit", "x1.1"),
                ("alt", "x0.9"), ("alt", "x1.1"), ("u50", "x0.9"), ("u50", "x1.1"), ("u100", "50 Hz"), ("u30", "50 Hz")]:
        if key not in app_tab:
            continue
        pm = app_tab[key][1]
        worst = sorted(pm.items(), key=lambda kv: -max(kv[1]["head"][0], kv[1]["rod"][0]))[:5]
        L += [f"**{key[0]} given {key[1]}**", "",
              "| move | matched head / rod | given head / rod | loss head / rod | contacts matched -> given |",
              "|---|---|---|---|---|"]
        for mv, p in worst:
            L.append(f"| {mv} | {p['head_ref']:+.2f} / {p['rod_ref']:+.2f} | {p['head_val']:+.2f} / {p['rod_val']:+.2f} | "
                     f"{p['head'][0]:+.2f} ±{p['head'][1]:.2f} / {p['rod'][0]:+.2f} ±{p['rod'][1]:.2f} | "
                     f"{p['H'][1]:.1f}/{p['R'][1]:.1f} -> {p['H'][0]:.1f}/{p['R'][0]:.1f} |")
        L.append("")
    for s in ("u50", "jit"):
        L += [f"## Matched {s}: request without filter and filtered run (means over realisations, app scoring)", "",
              "| move | request: contact shares H / R, head / rod [mm] | filtered: head / rod [mm], contact shares H / R |",
              "|---|---|---|"]
        cases = build(core)
        for (mv, s2, c), g in sorted(cases.items()):
            if s2 == s and c == "matched":
                q, a = [x["req_app"] for x in g.values()], [x["app"] for x in g.values()]
                mean = lambda v, k: float(np.mean([x[k] for x in v]))
                share = lambda v, k: float(np.mean([k in x["contact"] for x in v]))
                L.append(f"| {mv} | {share(q, 'H'):.1f} / {share(q, 'R'):.1f}, {mean(q, 'head'):+.2f} / "
                         f"{mean(q, 'rod'):+.2f} | {mean(a, 'head'):+.2f} / {mean(a, 'rod'):+.2f}, {share(a, 'H'):.1f} / "
                         f"{share(a, 'R'):.1f} |")
        L.append("")
    tp = os.path.join(res, "timing.json")
    if os.path.exists(tp):
        t = json.load(open(tp))
        L += [f"## Step cost (Mac, single process, nothing else of this experiment running; {t['host']}, commit "
              f"{t.get('commit')})", "",
              "| schedule | given [Hz] | ticks | Rust cost p50 / p99 / max [us] | Python call p99 [us] | shortest "
              "interval [ms] |", "|---|---|---|---|---|---|"]
        for r in t["rows"]:
            L.append(f"| {r['sched']} | {r['given']:g} | {r['n']} | {r['cost_p50_us']:.0f} / {r['cost_p99_us']:.0f} / "
                     f"{r['cost_max_us']:.0f} | {r['wall_p99_us']:.0f} | {r['min_period_ms']:.1f} |")
    out = os.path.join(res, "summary.md")
    open(out, "w").write("\n".join(L) + "\n")
    json.dump(dict(detail, complete=dict(core=cc, extra=ce)), open(os.path.join(res, "summary.json"), "w"), indent=1)
    print(f"-> {out}")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.dirname(os.path.abspath(__file__)), "results")))

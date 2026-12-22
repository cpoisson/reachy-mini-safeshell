"""Report of the elapsed-time gate (#33): results/elapsed/{main,wide}.*.jsonl -> results/elapsed/summary.md, .json.

Per (move, schedule, realisation) the elapsed run is paired with its control (the fixed-rate filter at the correct or
time-weighted mean rate on the same call times). Verdicts at 400 Hz; pairs near a verdict were also scored at 800 Hz
(listed next to them). Moves that rest on the shell by design (rate_experiment.ACCEPTED) are listed apart, not
counted.

Gate items, fixed before the runs:
1. no new contact beyond the control, every realisation paired; new and resolved listed separately, with the 1 nm
   noise (contacts in members 1 to 4) of both variants next to each new one;
2. mean clearance loss (control - elapsed) under 0.3 mm on moves near the shell (the control's minimum head-rule or
   rod value below 2 mm in at least one realisation of that schedule), per schedule and channel;
3. no output step above the limits in real speed (``jump_ratio`` <= 1);
4. motion: velocity correlation and mean deviation no worse than the control beyond the spread (flagged: the mean
   paired worsening exceeds both 2 standard errors of the paired differences and the control's own SD across
   realisations);
5. contacts already in the control: not worse (elapsed below the control's value by more than 0.3 mm: listed).
"""

from __future__ import annotations

import glob
import json
import os
import sys
from collections import defaultdict

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from rate_experiment import ACCEPTED  # noqa: E402

RES = os.path.join(os.path.dirname(os.path.abspath(__file__)), "results", "elapsed")
NEAR_MM, LOSS_MM, JUMP_TOL = 2.0, 0.3, 1e-6
CH = {"H": "head", "R": "rod"}


def load(tag):
    rows = []
    import gzip

    for p in sorted(glob.glob(os.path.join(RES, f"{tag}.*.jsonl*"))):
        rows += [json.loads(x) for x in (gzip.open(p, "rt") if p.endswith(".gz") else open(p))]
    return rows


def pairs(rows, ctrl="control"):
    by = defaultdict(dict)
    for r in rows:
        by[(r["move"], r["sched"], r["seed"])][r["variant"]] = r
    return {k: (v["elapsed"], v[ctrl]) for k, v in by.items() if "elapsed" in v and ctrl in v}


def f2(x):
    return f"{x:+.2f}"


def analyse(rows, title, scheds):
    P = pairs(rows)
    out, js = [f"## {title}\n"], dict(title=title)
    machines = sorted({r["machine"] for r in rows})
    out.append(f"{len(P)} pairs (moves x schedules x realisations), machines {', '.join(machines)}; each move ran on one "
               "machine.\n")
    # ---- 1. contacts
    new, res, acc = [], [], []
    for (m, s, k), (e, c) in sorted(P.items()):
        for ch in "HR":
            ie, ic = ch in e["app"]["contact"], ch in c["app"]["contact"]
            if ie == ic:
                continue
            item = dict(move=m, sched=s, seed=k, ch=CH[ch], elapsed=e["app"][CH[ch]], control=c["app"][CH[ch]],
                        e800=e.get("app800", {}).get(CH[ch]), c800=c.get("app800", {}).get(CH[ch]),
                        nm_e=e.get("nm"), nm_c=c.get("nm"))
            (acc if m in ACCEPTED else new if ie else res).append(item)
    js["new"], js["resolved"], js["accepted"] = new, res, acc

    def table(items, nm):
        lines = ["| move | schedule | realisation | channel | elapsed 400 Hz | control 400 Hz | elapsed 800 Hz | "
                 "control 800 Hz |" + (" 1 nm: elapsed / control in contact (of 4) |" if nm else ""),
                 "|---|---|---|---|---|---|---|---|" + ("---|" if nm else "")]
        for i in items:
            row = (f"| {i['move']} | {i['sched']} | {i['seed']} | {i['ch']} | {f2(i['elapsed'])} | {f2(i['control'])} | "
                   f"{'' if i['e800'] is None else f2(i['e800'])} | {'' if i['c800'] is None else f2(i['c800'])} |")
            if nm:
                c = i["ch"][0].upper()
                ne = "" if i["nm_e"] is None else sum(c in x for x in i["nm_e"])
                nc = "" if i["nm_c"] is None else sum(c in x for x in i["nm_c"])
                row += f" {ne} / {nc} |"
            lines.append(row)
        return "\n".join(lines) + "\n"

    out.append(f"### 1. Contacts\n\n**New: {len(new)}** (in the elapsed run, not in its control); **resolved: {len(res)}** "
               f"(in the control, not in the elapsed run). Values: the minimum head-rule or rod value [mm], < 0 a contact.\n")
    per = defaultdict(lambda: [0, 0, 0, 0])  # sched: new H, new R, resolved H, resolved R
    for i in new:
        per[i["sched"]][0 if i["ch"] == "head" else 1] += 1
    for i in res:
        per[i["sched"]][2 if i["ch"] == "head" else 3] += 1
    tot_e = defaultdict(lambda: [0, 0])
    tot_c = defaultdict(lambda: [0, 0])
    for (m, s, k), (e, c) in P.items():
        if m in ACCEPTED:
            continue
        for j, ch in enumerate("HR"):
            tot_e[s][j] += ch in e["app"]["contact"]
            tot_c[s][j] += ch in c["app"]["contact"]
    out.append("| schedule | new head | new rod | resolved head | resolved rod | contacts elapsed (head/rod) | "
               "contacts control (head/rod) |\n|---|---|---|---|---|---|---|")
    for s in scheds:
        p = per[s]
        out.append(f"| {s} | {p[0]} | {p[1]} | {p[2]} | {p[3]} | {tot_e[s][0]}/{tot_e[s][1]} | {tot_c[s][0]}/{tot_c[s][1]} |")
    out.append("\nNew contacts:\n\n" + (table(new, True) if new else "none\n"))
    out.append("Resolved contacts:\n\n" + (table(res, False) if res else "none\n"))
    if acc:
        out.append(f"Moves resting on the shell by design (not counted): {len(acc)} verdicts differ "
                   f"({', '.join(sorted({i['move'] for i in acc}))}).\n")
    # ---- 2. clearance loss near the shell
    cells = defaultdict(list)
    for (m, s, k), (e, c) in P.items():
        cells[(m, s)].append((e, c))
    out.append(f"### 2. Clearance loss near the shell\n\nLoss = control - elapsed [mm] (> 0: the elapsed run is closer). "
               f"Near the shell: the control's minimum below {NEAR_MM} mm in at least one realisation. Mean over the "
               "near moves and their realisations; in brackets the number of moves; worst: the move with the largest "
               "mean loss (its SD over realisations).\n")
    out.append("| schedule | head mean loss | head worst move | rod mean loss | rod worst move |\n|---|---|---|---|---|")
    loss_js = {}
    for s in scheds:
        cols = []
        for ch in ("head", "rod"):
            mv = {}
            for (m, s2), lst in cells.items():
                if s2 != s or m in ACCEPTED:
                    continue
                if min(c["app"][ch] for _, c in lst) >= NEAR_MM:
                    continue
                d = np.array([c["app"][ch] - e["app"][ch] for e, c in lst])
                mv[m] = d
            if not mv:
                cols += ["(none near)", ""]
                continue
            pooled = float(np.mean(np.concatenate(list(mv.values()))))
            w = max(mv, key=lambda m: mv[m].mean())
            loss_js[(s, ch)] = dict(mean=pooled, moves=len(mv), worst=w, worst_mean=float(mv[w].mean()))
            cols += [f"{pooled:+.3f} ({len(mv)})", f"{w} {mv[w].mean():+.2f} (SD {mv[w].std(ddof=1):.2f})"]
        out.append(f"| {s} | " + " | ".join(cols) + " |")
    js["loss"] = {f"{s}/{ch}": v for (s, ch), v in loss_js.items()}
    # ---- 3. jumps
    bad = [(m, s, k, e["jump_ratio_mm"], e["jump_ratio_deg"]) for (m, s, k), (e, c) in P.items()
           if max(e["jump_ratio_mm"], e["jump_ratio_deg"]) > 1 + JUMP_TOL]
    cmax = defaultdict(float)
    for (m, s, k), (e, c) in P.items():
        cmax[s] = max(cmax[s], c["jump_ratio_mm"], c["jump_ratio_deg"])
    emax = defaultdict(float)
    for (m, s, k), (e, c) in P.items():
        emax[s] = max(emax[s], e["jump_ratio_mm"], e["jump_ratio_deg"])
    out.append("\n### 3. Output steps against the limits in real speed\n\nLargest step / limit (the larger of 1.2 x the "
               "request's speed over 0.5 s and the release speed, times the interval up to 0.1 s). For the control "
               "the same real-time limit is shown for information: it limits per call, not per second.\n")
    out.append("| schedule | elapsed max ratio | control max ratio |\n|---|---|---|")
    for s in scheds:
        out.append(f"| {s} | {emax[s]:.4f} | {cmax[s]:.2f} |")
    out.append(f"\nElapsed runs above the limit: {len(bad)}" + ("".join(f"\n- {b}" for b in bad) if bad else "") + "\n")
    js["jumps_above"] = bad
    # ---- 4. motion
    flags, summ = [], defaultdict(lambda: defaultdict(list))
    for (m, s), lst in sorted(cells.items()):
        for key, worse_sign in (("vel_corr", -1), ("dev_mean_mm", +1)):
            ev = np.array([e[key] if key == "vel_corr" else e["app"][key] for e, _ in lst])
            cv = np.array([c[key] if key == "vel_corr" else c["app"][key] for _, c in lst])
            d = (ev - cv) * worse_sign  # > 0: the elapsed run is worse
            summ[s][key].append(float(d.mean()))
            se = d.std(ddof=1) / np.sqrt(len(d)) if len(d) > 1 else 0.0
            if d.mean() > 2 * se and d.mean() > cv.std(ddof=1):
                flags.append((m, s, key, float(d.mean()), float(se), float(cv.std(ddof=1))))
    out.append("### 4. Motion\n\nPer schedule, over the moves: median and worst mean paired worsening (elapsed - control; "
               "velocity correlation: lower is worse, deviation: higher is worse).\n")
    out.append("| schedule | vel. corr. median | vel. corr. worst | mean deviation median [mm] | worst [mm] |\n"
               "|---|---|---|---|---|")
    for s in scheds:
        a, b = np.array(summ[s]["vel_corr"]), np.array(summ[s]["dev_mean_mm"])
        if len(a):
            out.append(f"| {s} | {np.median(a):+.4f} | {a.max():+.3f} | {np.median(b):+.3f} | {b.max():+.2f} |")
    out.append(f"\nWorse beyond the spread: {len(flags)}" +
               "".join(f"\n- {m} {s} {k}: worse by {d:.3f} (paired SE {se:.3f}, control SD {sd:.3f})"
                       for m, s, k, d, se, sd in flags) + "\n")
    js["motion_flags"] = flags
    # ---- 5. contacts already in the control
    worse = []
    for (m, s, k), (e, c) in sorted(P.items()):
        for ch in "HR":
            if m not in ACCEPTED and ch in c["app"]["contact"] and ch in e["app"]["contact"]:
                d = c["app"][CH[ch]] - e["app"][CH[ch]]
                if d > LOSS_MM:
                    worse.append((m, s, k, CH[ch], round(e["app"][CH[ch]], 3), round(c["app"][CH[ch]], 3)))
    out.append(f"### 5. Contacts in both runs, deeper in the elapsed one by over {LOSS_MM} mm: {len(worse)}" +
               "".join(f"\n- {w[0]} {w[1]} #{w[2]} {w[3]}: elapsed {w[4]:+.2f}, control {w[5]:+.2f}" for w in worse) + "\n")
    js["control_contacts_worse"] = worse
    # ---- other
    fails = sorted({(r["move"], r["sched"], r["variant"], tuple(r["fail"])) for r in rows if r["fail"]})
    out.append(f"Runs with failure flags (budget, error, latch, no output): {len(fails)}" +
               "".join(f"\n- {f}" for f in fails[:30]) + "\n")
    return out, js


def stationary(rows):
    """``switch``: the elapsed run against stationary fixed-rate runs at 50, 60 and 46 Hz (same realisation index;
    other call times, so unpaired in time)."""
    by = defaultdict(dict)
    for r in rows:
        if r["sched"] == "switch":
            by[(r["move"], r["seed"])][r["variant"]] = r
    out = ["### Switch against stationary runs\n\nContacts summed over the realisations (head/rod), per move.\n",
           "| move | elapsed | control (mean rate) | 50 Hz | 60 Hz | 46 Hz |\n|---|---|---|---|---|---|"]
    for m in sorted({k[0] for k in by}):
        cnt = defaultdict(lambda: [0, 0])
        for (m2, _), v in by.items():
            if m2 != m:
                continue
            for var, r in v.items():
                cnt[var][0] += "H" in r["app"]["contact"]
                cnt[var][1] += "R" in r["app"]["contact"]
        out.append(f"| {m} | " + " | ".join(f"{cnt[v][0]}/{cnt[v][1]}" for v in
                                            ("elapsed", "control", "stat50", "stat60", "stat46")) + " |")
    return out


def main():
    import elapsed_experiment as E

    md, js = ["# Elapsed-time gate (#33)\n", __doc__.split("\n\n", 2)[2]], {}
    for tag, scheds in (("main", E.MAIN_SCHEDS), ("wide", E.WIDE_SCHEDS), ("main_grid100", E.MAIN_SCHEDS)):
        rows = load(tag)
        if not rows:
            continue
        title = f"{tag}: {len({r['move'] for r in rows})} moves"
        if tag == "main_grid100":
            title = ("Diagnostic, not the gate: the main test with the elapsed filter on a 100 Hz internal grid "
                     f"(the shipped grid is 50 Hz), {len({r['move'] for r in rows})} moves")
        o, j = analyse(rows, title, scheds)
        md += o
        if tag == "main":
            md += stationary(rows)
        js[tag] = j
    tim = {}
    for lab in ("today", "fixed", "elapsed"):
        p = os.path.join(RES, f"timing_{lab}.json")
        if os.path.exists(p):
            js[f"timing_{lab}"] = tim[lab] = json.load(open(p))
    if tim:
        md.append("## Step time (Mac, single process; ms per call over the 7 main moves)\n")
        md.append("today: the build before the change (fixed rate); fixed: this build with a fixed rate (the schedule's, "
                  "or its time-weighted mean); elapsed: this build, rate_hz None. Load average (1, 5, 15 min) before "
                  "each: " + "; ".join(f"{k} {', '.join(f'{x:.1f}' for x in v['load_before'])}" for k, v in tim.items())
                  + ".\n")
        md.append("| schedule | " + " | ".join(f"{k} p99 | {k} max" for k in tim) + " |\n|---|" + "---|---|" * len(tim))
        for i, r in enumerate(next(iter(tim.values()))["rows"]):
            md.append(f"| {r['sched']} | " + " | ".join(f"{v['rows'][i]['p99_ms']:.2f} | {v['rows'][i]['max_ms']:.2f}"
                                                      for v in tim.values()) + " |")
    open(os.path.join(RES, "summary.md"), "w").write("\n".join(md) + "\n")
    json.dump(js, open(os.path.join(RES, "summary.json"), "w"), indent=1, default=str)
    print("\n".join(md))


if __name__ == "__main__":
    main()

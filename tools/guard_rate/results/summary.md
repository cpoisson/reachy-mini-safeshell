# Rate experiment (#33): results at commit afbe52a

Scored at 400 Hz. Fail-safe flags over all runs (deadline, budget, latched, error, no output): {'budget': 11}.

Head: the head rule's slack on the predicted achieved poses (contact H below 0); rod: the study's rod criterion (contact R below 0); both as in `tests/test_causal_reference.py`. A loss is the reference minus this run, paired by realisation and averaged (positive: less clearance). Near the shell: moves whose reference slack is below 3 mm. Contacts: summed over moves, each the share of realisations in contact. Resting moves (mini-deep-sleep, sleep, toc-toc-toc, waiting) are left out of the worst cases and contact counts and listed apart when a loss is significant. Motion: velocity correlation of the commanded outputs with the effective request (true times); deviation from the equally held request.

## Runs and machines

- core: 5880 runs, 168 (move, schedule) jobs of 168; duplicates 0; missing none; incomplete none; moves split across machines none.
- extra: 3360 runs, 168 (move, schedule) jobs of 168; duplicates 0; missing none; incomplete none; moves split across machines none.
- linux-aarch64: cheerful1, chicken_peck, dance2, mini-deep-sleep, oops1, reprimand1, reprimand2, side_peekaboo, side_to_side_sway, sleep, thoughtful2, waiting, welcoming2, yeah_nod, yes1
- linux-x86_64: curious1, dance3, helpful1, laughing2, lonely1, neck_recoil, no1, simple_nod
- mac: dying1, fear1, headbanger_combo, toc-toc-toc, understanding2

Cross-machine check (the same jobs on each machine: dying1, helpful1, chicken_peck on jit and u50, core rates, five realisations):

| machine | runs | identical to the Mac | head: diff > 0.01 / > 0.1 mm, max (case) | rod: diff > 0.01 / > 0.1 mm, max | contact verdicts differing |
|---|---|---|---|---|---|
| linux-aarch64 | 210 | 0 | 2 / 2, 0.44 (dying1 jit 4 46.175) | 2 / 1, 0.21 | 0 |
| linux-x86_64 | 210 | 0 | 2 / 2, 0.60 (dying1 jit 4 46.175) | 2 / 0, 0.03 | 0 |

## Scorer validation

Built extension: commit afbe52a, causal memory_s 1.0 s (read back from the history the tracking model takes), rate 50.0 Hz. The scorer's prediction (`predict_move`) runs from rest over the whole move: it has no memory cut-off.

- **Against the study's reference** (`tests/data/causal_reference.json`, the package's causal reference test protocol: 50 Hz, unseeded, outputs scored at 50 Hz): 39 moves, contact verdicts agree on 39; largest difference 0.006 mm (head rule), 0.004 mm (rod).
- **Unfiltered requests** with contacts at 50 Hz: helpful1, lonely1, fear1, headbanger_combo, dance2, dance3, side_to_side_sway, dying1, side_peekaboo, waiting, mini-deep-sleep, curious1, chicken_peck, toc-toc-toc, enthusiastic2, furious1, grid_snap, irritated1, irritated2, jackson_square, scared1, wake-mini-up; the filtered runs have none except the resting moves.
- **Same runs held and scored at 400 Hz**: head minus up to 0.91 mm, rod minus up to 2.24 mm against 50 Hz scoring; new contacts: side_to_side_sway (-R).
- **Deterministic**: True (the same run twice, bit for bit).
- Evaluation rate, u50@matched: |400 - 800 Hz| up to 0.18 mm (dance2), |200 - 800 Hz| up to 0.38 mm; verdicts changing 400 -> 800 Hz: none.
- Evaluation rate, u50@60.0: |400 - 800 Hz| up to 0.15 mm (jackson_square), |200 - 800 Hz| up to 0.46 mm; verdicts changing 400 -> 800 Hz: none.
- Evaluation rate, jit@matched: |400 - 800 Hz| up to 0.23 mm (side_to_side_sway), |200 - 800 Hz| up to 0.44 mm; verdicts changing 400 -> 800 Hz: none.
- Evaluation rate, jit@60.0: |400 - 800 Hz| up to 0.13 mm (jackson_square), |200 - 800 Hz| up to 0.45 mm; verdicts changing 400 -> 800 Hz: none.
- Evaluation rate, u30@matched: |400 - 800 Hz| up to 0.36 mm (dying1), |200 - 800 Hz| up to 0.56 mm; verdicts changing 400 -> 800 Hz: headbanger_combo, dying1.
- The loss a wrong rate (60 Hz on u50 and jit) causes changes by up to 0.23 mm between 400 and 800 Hz scoring (side_to_side_sway, jit, rod).

## Noise

- 1 nm request offsets (matched rate, realisation 0, five members): 168 (move, schedule) cases; head range > 0.1 mm in 4, rod in 8; median SD head / rod 0.00 / 0.00 mm, 90th percentile 0.00 / 0.00 mm; largest range head 2.37 mm (reprimand2 jit), rod 1.30 mm (dying1 alt); members disagreeing on a contact in 7.
- realisations of the schedule (matched rate): 168 (move, schedule) cases; head range > 0.1 mm in 85, rod in 70; median SD head / rod 0.04 / 0.03 mm, 90th percentile 0.65 / 0.44 mm; largest range head 6.37 mm (oops1 alt), rod 7.11 mm (reprimand1 u50); members disagreeing on a contact in 13.

## Schedule x given rate against the same schedule at its matched rate, app scoring

| schedule, given | worst head loss [mm] ±SE (move) | worst rod loss [mm] ±SE (move) | mean loss near the shell, head / rod [mm] | significant losses (> 0.3 mm and 2 SE) | contacts H / R vs reference | new contact in every realisation | more contacts | d vel corr median / worst | median d max / mean dev [mm] | held ticks % (ref.) | resting moves worse |
|---|---|---|---|---|---|---|---|---|---|---|---|
| u30 x0.5 | +5.36 ±0.77 (dying1) | +6.97 ±0.26 (dance3) | +1.67 / +3.77 | curious1, dance2, dance3, dying1, fear1, headbanger_combo, helpful1, lonely1, oops1, reprimand1, reprimand2, side_peekaboo, simple_nod, welcoming2, dance2 (rod), dance3 (rod), reprimand2 (rod), side_to_side_sway (rod), simple_nod (rod), understanding2 (rod) | 8.4 / 4.8 vs 0.4 / 2.2 | curious1, dance2, dance3, fear1, headbanger_combo, helpful1, lonely1 | curious1, dance2, dance3, dying1, fear1, headbanger_combo, helpful1, lonely1, reprimand1, reprimand2 | +0.012 / -0.029 (reprimand1) | -0.21 / -0.11 | 0.9 (2.4) | sleep +1.04, toc-toc-toc +0.32 |
| u30 x0.8 | +2.13 ±0.06 (helpful1) | +2.75 ±0.17 (dance3) | +0.81 / +1.46 | curious1, dance2, dance3, dying1, headbanger_combo, helpful1, reprimand1, side_to_side_sway, simple_nod, dance2 (rod), dance3 (rod), reprimand2 (rod), side_to_side_sway (rod), simple_nod (rod) | 5.6 / 4.6 vs 0.4 / 2.2 | curious1, dance2, dance3, helpful1 | curious1, dance2, dance3, dying1, helpful1, reprimand1, reprimand2 | +0.001 / -0.081 (reprimand1) | -0.02 / -0.03 | 2.1 (2.4) | sleep +0.48 |
| u30 x0.9 | +0.74 ±0.03 (curious1) | +1.36 ±1.43 (dying1) | +0.17 / +0.44 | curious1, dance2, dance3, dying1, fear1, helpful1, side_to_side_sway (rod) | 5.6 / 3.0 vs 0.4 / 2.2 | curious1, dance2, dance3, helpful1 | curious1, dance2, dance3, dying1, fear1, helpful1, reprimand2 | +0.000 / -0.029 (reprimand1) | +0.00 / +0.00 | 2.5 (2.4) | - |
| u30 x0.95 | +0.79 ±0.35 (dying1) | +0.17 ±0.47 (dance3) | +0.14 / +0.00 | curious1, dying1, fear1, helpful1 | 3.8 / 2.4 vs 0.4 / 2.2 | helpful1 | dance2, dance3, dying1, fear1, helpful1, reprimand1, reprimand2 | +0.000 / -0.014 (headbanger_combo) | +0.00 / +0.00 | 2.7 (2.4) | - |
| u30 x1.05 | +0.71 ±0.82 (reprimand2) | +0.65 ±0.24 (dance2) | -0.04 / +0.10 | dance2 (rod) | 0.2 / 3.2 vs 0.4 / 2.2 | - | dance2, dying1, reprimand2 | -0.000 / -0.045 (dying1) | +0.00 / +0.00 | 2.2 (2.4) | - |
| u30 x1.1 | +0.31 ±0.29 (headbanger_combo) | +2.10 ±1.39 (headbanger_combo) | -0.81 / -0.35 | chicken_peck (rod) | 0.2 / 2.0 vs 0.4 / 2.2 | - | reprimand2 | -0.003 / -0.048 (oops1) | +0.16 / +0.10 | 2.1 (2.4) | - |
| u30 x1.2 | +0.70 ±0.25 (headbanger_combo) | +2.75 ±0.93 (headbanger_combo) | -0.40 / -0.15 | headbanger_combo, side_to_side_sway, headbanger_combo (rod) | 0.8 / 2.8 vs 0.4 / 2.2 | - | dance2, dying1, reprimand2 | -0.003 / -0.055 (neck_recoil) | +0.09 / +0.08 | 2.3 (2.4) | - |
| u30 x2 | +1.63 ±0.01 (neck_recoil) | +4.07 ±0.18 (side_to_side_sway) | -1.18 / +2.36 | dying1, neck_recoil, side_to_side_sway, dance2 (rod), dance3 (rod), dying1 (rod), oops1 (rod), reprimand2 (rod), side_to_side_sway (rod) | 1.0 / 5.6 vs 0.4 / 2.2 | dance3 | dance2, dance3, dying1, headbanger_combo, reprimand2 | -0.012 / -0.170 (neck_recoil) | +0.12 / +0.27 | 3.7 (2.4) | - |
| u30 50 Hz | +1.89 ±0.24 (side_to_side_sway) | +4.23 ±1.20 (headbanger_combo) | -1.33 / +1.02 | dying1, neck_recoil, side_to_side_sway, dance2 (rod), dance3 (rod), dying1 (rod), headbanger_combo (rod), oops1 (rod), reprimand2 (rod), side_to_side_sway (rod) | 1.0 / 5.8 vs 0.4 / 2.2 | dance3 | dance2, dance3, dying1, headbanger_combo, reprimand2 | -0.009 / -0.136 (neck_recoil) | +0.46 / +0.29 | 2.8 (2.4) | - |
| u30 100 Hz | +3.75 ±0.05 (side_to_side_sway) | +6.20 ±0.02 (side_to_side_sway) | -1.32 / +2.79 | chicken_peck, dance2, dance3, dying1, neck_recoil, side_to_side_sway, chicken_peck (rod), dance2 (rod), dance3 (rod), oops1 (rod), reprimand1 (rod), reprimand2 (rod), side_to_side_sway (rod), welcoming2 (rod) | 3.0 / 4.8 vs 0.4 / 2.2 | dance3 | chicken_peck, dance2, dance3, dying1, reprimand2 | -0.038 / -0.319 (yeah_nod) | +0.46 / +0.85 | 5.4 (2.4) | - |
| u50 x0.5 | +4.94 ±0.27 (dying1) | +8.02 ±0.28 (dance3) | +1.57 / +3.23 | curious1, dance2, dance3, dying1, fear1, headbanger_combo, helpful1, lonely1, oops1, reprimand1, side_peekaboo, welcoming2, dance2 (rod), dance3 (rod), dying1 (rod), reprimand2 (rod), side_to_side_sway (rod), simple_nod (rod), understanding2 (rod) | 7.8 / 4.8 vs 0.4 / 1.4 | curious1, dance2, dance3, fear1, helpful1, lonely1 | curious1, dance2, dance3, dying1, fear1, helpful1, lonely1, reprimand1, reprimand2 | +0.012 / -0.013 (yes1) | -0.09 / -0.07 | 0.8 (2.7) | sleep +1.03, toc-toc-toc +0.34 |
| u50 x0.8 | +2.63 ±0.21 (dying1) | +1.53 ±0.24 (dance3) | +0.70 / +0.50 | curious1, dance2, dance3, dying1, fear1, headbanger_combo, helpful1, side_peekaboo, dance2 (rod), dance3 (rod), reprimand2 (rod), side_to_side_sway (rod), understanding2 (rod) | 5.6 / 3.0 vs 0.4 / 1.4 | curious1, dance2, dance3, helpful1 | curious1, dance2, dance3, dying1, fear1, helpful1, reprimand2 | +0.001 / -0.024 (reprimand1) | -0.06 / -0.04 | 2.5 (2.7) | sleep +0.46 |
| u50 x0.9 | +3.16 ±0.29 (oops1) | +0.86 ±0.21 (reprimand2) | +0.49 / +0.04 | curious1, dance2, dance3, dying1, headbanger_combo, helpful1, oops1, reprimand1, side_peekaboo, dance2 (rod), dance3 (rod), reprimand2 (rod), side_to_side_sway (rod) | 5.0 / 2.0 vs 0.4 / 1.4 | curious1, dance2, dance3, helpful1 | curious1, dance2, dance3, dying1, helpful1, reprimand2 | +0.002 / -0.014 (cheerful1) | -0.13 / -0.04 | 2.7 (2.7) | - |
| u50 x0.95 | +2.50 ±0.96 (oops1) | +0.05 ±0.01 (curious1) | +0.11 / -0.35 | curious1, dying1, oops1 | 2.2 / 1.4 vs 0.4 / 1.4 | - | dance2, dance3, dying1, helpful1 | +0.000 / -0.026 (headbanger_combo) | +0.00 / +0.00 | 3.0 (2.7) | - |
| u50 x1.05 | +1.87 ±0.18 (headbanger_combo) | +0.89 ±0.09 (dying1) | -0.05 / +0.35 | headbanger_combo, oops1, dance2 (rod), dying1 (rod), side_to_side_sway (rod) | 0.4 / 2.0 vs 0.4 / 1.4 | - | dying1 | +0.000 / -0.023 (neck_recoil) | +0.00 / +0.00 | 2.7 (2.7) | - |
| u50 x1.1 | +2.05 ±0.50 (oops1) | +0.77 ±0.22 (dying1) | -0.43 / -0.02 | headbanger_combo, oops1, dying1 (rod) | 0.4 / 2.2 vs 0.4 / 1.4 | - | dying1, headbanger_combo | -0.002 / -0.038 (neck_recoil) | +0.01 / +0.04 | 3.0 (2.7) | - |
| u50 x1.2 | +1.82 ±0.59 (side_to_side_sway) | +2.54 ±0.31 (headbanger_combo) | -0.19 / +0.93 | headbanger_combo, side_to_side_sway, dance2 (rod), dance3 (rod), dying1 (rod), headbanger_combo (rod), side_to_side_sway (rod) | 0.6 / 3.6 vs 0.4 / 1.4 | dying1 | dance2, dying1, headbanger_combo | -0.003 / -0.050 (dying1) | +0.00 / +0.04 | 2.7 (2.7) | - |
| u50 x2 | +1.72 ±0.30 (side_to_side_sway) | +4.36 ±0.26 (side_to_side_sway) | -0.42 / +2.40 | dying1, neck_recoil, side_to_side_sway, yeah_nod, chicken_peck (rod), dance2 (rod), dance3 (rod), dying1 (rod), oops1 (rod), reprimand2 (rod), side_to_side_sway (rod) | 1.2 / 5.0 vs 0.4 / 1.4 | dance2, dance3, dying1 | dance2, dance3, dying1, reprimand2 | -0.008 / -0.112 (neck_recoil) | +0.11 / +0.36 | 4.5 (2.7) | - |
| u50 30 Hz | +4.54 ±0.26 (dying1) | +5.54 ±0.19 (dance3) | +1.45 / +1.89 | curious1, dance2, dance3, dying1, fear1, helpful1, lonely1, oops1, reprimand1, side_peekaboo, welcoming2, dance2 (rod), dance3 (rod), reprimand2 (rod), side_to_side_sway (rod), simple_nod (rod), understanding2 (rod) | 8.6 / 4.2 vs 0.4 / 1.4 | curious1, dance2, dance3, helpful1, lonely1, reprimand1, side_peekaboo | curious1, dance2, dance3, dying1, fear1, helpful1, lonely1, reprimand1, reprimand2, side_peekaboo | +0.008 / -0.019 (yes1) | -0.14 / -0.10 | 1.9 (2.7) | sleep +0.81, toc-toc-toc +0.32 |
| u60 x0.5 | +4.99 ±0.57 (dying1) | +7.77 ±0.28 (dance3) | +1.82 / +2.81 | curious1, dance2, dance3, dying1, fear1, headbanger_combo, helpful1, lonely1, oops1, reprimand1, side_peekaboo, welcoming2, dance2 (rod), dance3 (rod), reprimand2 (rod), side_to_side_sway (rod), understanding2 (rod) | 10.0 / 4.2 vs 1.2 / 1.8 | curious1, dance2, dance3, fear1, headbanger_combo, lonely1, reprimand1, side_peekaboo | curious1, dance2, dance3, dying1, fear1, headbanger_combo, helpful1, lonely1, reprimand1, reprimand2, side_peekaboo | +0.015 / -0.028 (yes1) | -0.19 / -0.09 | 1.3 (2.8) | sleep +1.01, toc-toc-toc +0.35 |
| u60 x0.8 | +1.96 ±0.83 (headbanger_combo) | +0.94 ±0.13 (dance3) | +0.65 / +0.18 | curious1, dance2, dance3, dying1, fear1, headbanger_combo, helpful1, side_peekaboo, dance2 (rod), dance3 (rod), reprimand2 (rod), side_to_side_sway (rod), understanding2 (rod) | 5.4 / 2.2 vs 1.2 / 1.8 | curious1, dance2, dance3 | curious1, dance2, dance3, fear1, helpful1, reprimand2, side_peekaboo | +0.000 / -0.022 (reprimand1) | -0.02 / -0.02 | 2.8 (2.8) | sleep +0.46 |
| u60 x0.9 | +0.97 ±0.22 (dying1) | +0.40 ±0.33 (reprimand2) | +0.07 / -0.24 | curious1, dance2, dying1, helpful1 | 4.6 / 2.0 vs 1.2 / 1.8 | curious1, dance2 | curious1, dance2, dance3, helpful1, reprimand2 | +0.000 / -0.016 (cheerful1) | +0.03 / +0.00 | 3.0 (2.8) | - |
| u60 x0.95 | +1.59 ±0.61 (oops1) | +0.06 ±0.01 (curious1) | +0.08 / -0.42 | curious1, dying1, oops1 | 2.6 / 1.8 vs 1.2 / 1.8 | dance2 | dance2, helpful1 | +0.000 / -0.041 (headbanger_combo) | +0.00 / +0.00 | 2.9 (2.8) | - |
| u60 x1.05 | +0.86 ±0.59 (headbanger_combo) | +0.28 ±0.45 (reprimand2) | -0.39 / -0.24 | - | 0.6 / 1.8 vs 1.2 / 1.8 | - | dying1 | -0.001 / -0.025 (neck_recoil) | +0.01 / +0.02 | 2.8 (2.8) | - |
| u60 x1.1 | +2.34 ±0.49 (headbanger_combo) | +0.87 ±0.20 (dying1) | -0.17 / +0.05 | headbanger_combo, dance2 (rod), dying1 (rod) | 0.6 / 2.2 vs 1.2 / 1.8 | - | dying1 | -0.002 / -0.036 (neck_recoil) | +0.00 / +0.02 | 2.7 (2.8) | - |
| u60 x1.2 | +1.11 ±0.52 (headbanger_combo) | +1.57 ±0.11 (headbanger_combo) | -0.38 / +0.24 | headbanger_combo, dance2 (rod), headbanger_combo (rod) | 0.6 / 1.8 vs 1.2 / 1.8 | - | dying1 | -0.006 / -0.044 (neck_recoil) | +0.05 / +0.07 | 2.9 (2.8) | - |
| u60 x2 | +1.33 ±0.66 (headbanger_combo) | +3.94 ±0.32 (side_to_side_sway) | -0.40 / +1.73 | headbanger_combo, neck_recoil, side_to_side_sway, yeah_nod, chicken_peck (rod), dance2 (rod), dance3 (rod), dying1 (rod), oops1 (rod), reprimand2 (rod), side_to_side_sway (rod) | 1.2 / 5.0 vs 1.2 / 1.8 | dance2, dance3, dying1 | dance2, dance3, dying1, reprimand2 | -0.007 / -0.159 (dying1) | +0.14 / +0.37 | 4.8 (2.8) | - |
| u60 50 Hz | +1.84 ±0.45 (headbanger_combo) | +0.66 ±0.17 (dance3) | +0.62 / -0.16 | curious1, dance2, dance3, dying1, headbanger_combo, helpful1, side_peekaboo, dance2 (rod), dance3 (rod), side_to_side_sway (rod), understanding2 (rod) | 5.0 / 2.0 vs 1.2 / 1.8 | curious1, dance2, dance3 | curious1, dance2, dance3, helpful1, reprimand2 | +0.000 / -0.017 (cheerful1) | +0.00 / -0.02 | 2.9 (2.8) | sleep +0.40 |
| u60 100 Hz | +0.74 ±0.03 (neck_recoil) | +3.04 ±0.07 (dance2) | -0.37 / +1.30 | dance2, neck_recoil, yeah_nod, chicken_peck (rod), dance2 (rod), dance3 (rod), dying1 (rod), reprimand2 (rod), side_to_side_sway (rod) | 2.0 / 5.0 vs 1.2 / 1.8 | dance2, dance3, dying1 | dance2, dance3, dying1, reprimand2 | -0.011 / -0.203 (dying1) | +0.04 / +0.24 | 3.8 (2.8) | - |
| u100 x0.5 | +5.84 ±0.74 (dying1) | +8.05 ±0.34 (dance3) | +1.78 / +3.19 | chicken_peck, curious1, dance2, dance3, dying1, fear1, helpful1, lonely1, oops1, reprimand1, side_peekaboo, welcoming2, chicken_peck (rod), dance2 (rod), dance3 (rod), reprimand2 (rod), side_to_side_sway (rod), understanding2 (rod), yeah_nod (rod) | 8.6 / 4.0 vs 0.4 / 0.6 | curious1, dance2, dance3, fear1, helpful1, lonely1, side_peekaboo | curious1, dance2, dance3, dying1, fear1, helpful1, lonely1, reprimand1, reprimand2, side_peekaboo, side_to_side_sway | +0.010 / -0.061 (yes1) | -0.17 / -0.09 | 1.4 (2.7) | sleep +1.00, toc-toc-toc +0.36 |
| u100 x0.8 | +2.30 ±0.36 (dying1) | +1.41 ±0.12 (dance3) | +0.74 / +0.52 | chicken_peck, curious1, dance2, dance3, dying1, helpful1, reprimand1, reprimand2, side_peekaboo, welcoming2, dance2 (rod), dance3 (rod), reprimand2 (rod), side_to_side_sway (rod), understanding2 (rod) | 5.0 / 2.0 vs 0.4 / 0.6 | curious1, dance2, dance3, helpful1 | curious1, dance2, dance3, dying1, helpful1, reprimand2, side_to_side_sway | +0.000 / -0.023 (cheerful1) | -0.00 / -0.03 | 3.1 (2.7) | sleep +0.45 |
| u100 x0.9 | +1.11 ±0.35 (dying1) | +0.37 ±0.06 (dance3) | +0.24 / -0.08 | curious1, dance2, dying1, helpful1, reprimand2, dance3 (rod) | 4.2 / 1.0 vs 0.4 / 0.6 | curious1, dance2, helpful1 | curious1, dance2, dance3, dying1, helpful1, reprimand2 | +0.000 / -0.038 (yeah_nod) | +0.00 / -0.01 | 3.3 (2.7) | - |
| u100 x0.95 | +0.72 ±0.12 (dying1) | +0.59 ±0.14 (headbanger_combo) | +0.19 / +0.17 | curious1, dying1, headbanger_combo (rod) | 1.8 / 1.4 vs 0.4 / 0.6 | - | dance2, dying1, helpful1, side_to_side_sway | +0.000 / -0.010 (dying1) | +0.00 / -0.01 | 2.8 (2.7) | - |
| u100 x1.05 | +0.73 ±0.16 (headbanger_combo) | +0.41 ±0.09 (dying1) | -0.03 / -0.01 | headbanger_combo, dying1 (rod), yeah_nod (rod) | 0.4 / 0.0 vs 0.4 / 0.6 | - | - | -0.000 / -0.054 (yeah_nod) | +0.00 / +0.01 | 2.9 (2.7) | - |
| u100 x1.1 | +0.59 ±0.13 (side_to_side_sway) | +1.51 ±0.22 (headbanger_combo) | -0.07 / +0.46 | headbanger_combo, side_to_side_sway, dance3 (rod), dying1 (rod), headbanger_combo (rod), side_to_side_sway (rod) | 0.4 / 1.0 vs 0.4 / 0.6 | - | side_to_side_sway | -0.001 / -0.021 (helpful1) | +0.00 / +0.01 | 3.0 (2.7) | - |
| u100 x1.2 | +0.45 ±0.14 (headbanger_combo) | +2.08 ±0.23 (headbanger_combo) | -0.32 / +0.60 | headbanger_combo, side_to_side_sway, dance2 (rod), dance3 (rod), dying1 (rod), headbanger_combo (rod), side_to_side_sway (rod) | 0.2 / 1.0 vs 0.4 / 0.6 | - | side_to_side_sway | -0.002 / -0.052 (dying1) | +0.03 / +0.05 | 3.3 (2.7) | - |
| u100 x2 | +3.02 ±0.14 (side_to_side_sway) | +5.75 ±0.13 (side_to_side_sway) | -0.20 / +2.35 | dying1, headbanger_combo, neck_recoil, side_to_side_sway, yeah_nod, chicken_peck (rod), dance2 (rod), dance3 (rod), dying1 (rod), oops1 (rod), reprimand2 (rod), side_to_side_sway (rod), yeah_nod (rod) | 1.2 / 4.8 vs 0.4 / 0.6 | dance2, dance3 | dance2, dance3, dying1, helpful1, reprimand2, side_to_side_sway | -0.011 / -0.185 (chicken_peck) | +0.14 / +0.30 | 5.2 (2.7) | - |
| u100 30 Hz | +7.76 ±0.54 (dying1) | +9.92 ±0.03 (dance3) | +2.62 / +5.01 | chicken_peck, curious1, dance2, dance3, dying1, fear1, headbanger_combo, helpful1, lonely1, oops1, reprimand1, side_peekaboo, side_to_side_sway, welcoming2, chicken_peck (rod), dance2 (rod), dance3 (rod), dying1 (rod), headbanger_combo (rod), reprimand2 (rod), side_to_side_sway (rod), understanding2 (rod), yeah_nod (rod) | 11.0 / 4.0 vs 0.4 / 0.6 | curious1, dance2, dance3, fear1, headbanger_combo, helpful1, lonely1, oops1, reprimand1, side_peekaboo | curious1, dance2, dance3, dying1, fear1, headbanger_combo, helpful1, lonely1, oops1, reprimand1, reprimand2, side_peekaboo, side_to_side_sway | +0.019 / -0.024 (reprimand2) | -0.46 / -0.25 | 0.8 (2.7) | sleep +1.23, toc-toc-toc +0.36 |
| u100 60 Hz | +4.61 ±0.51 (dying1) | +5.16 ±0.08 (dance3) | +1.37 / +2.11 | chicken_peck, curious1, dance2, dance3, dying1, fear1, helpful1, lonely1, oops1, reprimand1, side_peekaboo, welcoming2, chicken_peck (rod), dance2 (rod), dance3 (rod), reprimand2 (rod), side_to_side_sway (rod), understanding2 (rod), yeah_nod (rod) | 8.6 / 4.0 vs 0.4 / 0.6 | curious1, dance2, dance3, fear1, helpful1, lonely1, side_peekaboo | curious1, dance2, dance3, dying1, fear1, helpful1, lonely1, reprimand1, reprimand2, side_peekaboo, side_to_side_sway | +0.008 / -0.074 (reprimand2) | -0.24 / -0.10 | 2.1 (2.7) | sleep +0.79, toc-toc-toc +0.33 |
| jit x0.5 | +5.38 ±0.31 (oops1) | +8.44 ±0.27 (dance3) | +1.62 / +3.64 | curious1, dance2, dance3, dying1, headbanger_combo, helpful1, lonely1, oops1, reprimand1, side_peekaboo, welcoming2, chicken_peck (rod), dance2 (rod), dance3 (rod), dying1 (rod), reprimand2 (rod), side_to_side_sway (rod), simple_nod (rod), understanding2 (rod) | 9.4 / 4.8 vs 1.0 / 1.2 | curious1, dance2, dance3, headbanger_combo, helpful1, lonely1, reprimand1, side_peekaboo | curious1, dance2, dance3, dying1, fear1, headbanger_combo, helpful1, lonely1, oops1, reprimand1, reprimand2, side_peekaboo | +0.015 / -0.031 (reprimand1) | -0.41 / -0.14 | 1.0 (2.9) | sleep +0.98, toc-toc-toc +0.35 |
| jit x0.8 | +4.61 ±0.39 (oops1) | +1.74 ±0.24 (dance3) | +0.82 / +0.29 | curious1, dance2, dance3, dying1, helpful1, oops1, reprimand1, side_peekaboo, welcoming2, chicken_peck (rod), dance2 (rod), dance3 (rod), reprimand2 (rod), side_to_side_sway (rod), understanding2 (rod) | 5.6 / 2.8 vs 1.0 / 1.2 | curious1, dance2, dance3, helpful1 | curious1, dance2, dance3, helpful1, reprimand1, reprimand2 | +0.002 / -0.039 (reprimand1) | -0.28 / -0.06 | 2.6 (2.9) | sleep +0.40 |
| jit x0.9 | +2.71 ±0.27 (oops1) | +1.36 ±0.06 (chicken_peck) | +0.33 / +0.18 | curious1, dance2, dying1, headbanger_combo, helpful1, oops1, reprimand1, welcoming2, chicken_peck (rod), dance2 (rod), dance3 (rod), side_to_side_sway (rod), understanding2 (rod) | 4.2 / 2.2 vs 1.0 / 1.2 | curious1, dance2, helpful1 | curious1, dance2, dance3, dying1, helpful1, reprimand2 | +0.003 / -0.021 (cheerful1) | -0.12 / -0.02 | 2.6 (2.9) | - |
| jit x0.95 | +4.10 ±0.35 (oops1) | +0.84 ±0.34 (chicken_peck) | +0.17 / -0.19 | curious1, oops1, reprimand1, welcoming2, chicken_peck (rod), dance3 (rod) | 2.8 / 1.4 vs 1.0 / 1.2 | dance2 | dance2, helpful1, reprimand2 | +0.001 / -0.014 (headbanger_combo) | +0.00 / -0.01 | 3.0 (2.9) | - |
| jit x1.05 | +1.73 ±0.42 (headbanger_combo) | +1.56 ±0.06 (chicken_peck) | -0.14 / +0.27 | headbanger_combo, oops1, reprimand1, chicken_peck (rod), dance2 (rod), side_to_side_sway (rod) | 0.8 / 1.6 vs 1.0 / 1.2 | - | dying1, reprimand2 | +0.000 / -0.021 (neck_recoil) | +0.00 / -0.00 | 2.5 (2.9) | - |
| jit x1.1 | +2.06 ±0.45 (headbanger_combo) | +1.72 ±1.30 (dying1) | -0.33 / +0.32 | headbanger_combo, oops1 | 0.2 / 2.0 vs 1.0 / 1.2 | - | dying1, reprimand2 | +0.000 / -0.039 (neck_recoil) | +0.00 / +0.01 | 2.9 (2.9) | - |
| jit x1.2 | +1.27 ±0.79 (oops1) | +2.76 ±0.57 (headbanger_combo) | -0.30 / +0.84 | side_to_side_sway, dance2 (rod), dance3 (rod), dying1 (rod), headbanger_combo (rod), reprimand1 (rod), side_to_side_sway (rod) | 1.0 / 3.4 vs 1.0 / 1.2 | headbanger_combo | dance2, dying1, headbanger_combo, reprimand2 | -0.001 / -0.049 (neck_recoil) | +0.00 / +0.02 | 2.8 (2.9) | - |
| jit x2 | +1.89 ±0.20 (side_to_side_sway) | +4.35 ±0.36 (side_to_side_sway) | -0.27 / +1.79 | dying1, neck_recoil, side_to_side_sway, yeah_nod, chicken_peck (rod), dance2 (rod), dance3 (rod), dying1 (rod), oops1 (rod), reprimand2 (rod), side_to_side_sway (rod) | 1.4 / 5.0 vs 1.0 / 1.2 | dance2, dance3, dying1 | dance2, dance3, dying1, reprimand2 | -0.011 / -0.137 (dying1) | +0.13 / +0.37 | 4.6 (2.9) | - |
| jit 30 Hz | +4.70 ±0.36 (oops1) | +5.65 ±0.36 (dance3) | +1.32 / +1.96 | curious1, dance2, dance3, dying1, fear1, helpful1, lonely1, oops1, reprimand1, side_peekaboo, welcoming2, chicken_peck (rod), dance2 (rod), dance3 (rod), dying1 (rod), reprimand2 (rod), side_to_side_sway (rod), simple_nod (rod), understanding2 (rod) | 8.2 / 4.4 vs 1.0 / 1.2 | curious1, dance2, dance3, fear1, helpful1, lonely1 | curious1, dance2, dance3, dying1, fear1, helpful1, lonely1, reprimand1, reprimand2, side_peekaboo | +0.006 / -0.036 (reprimand1) | -0.40 / -0.10 | 2.1 (2.9) | sleep +0.71, toc-toc-toc +0.32 |
| jit 50 Hz | +0.78 ±0.44 (headbanger_combo) | +1.54 ±0.08 (chicken_peck) | -0.11 / +0.18 | oops1, reprimand1, chicken_peck (rod) | 0.8 / 2.0 vs 1.0 / 1.2 | - | reprimand2 | +0.000 / -0.007 (neck_recoil) | +0.00 / -0.00 | 2.7 (2.9) | - |
| jit 60 Hz | +1.84 ±0.40 (headbanger_combo) | +2.59 ±0.57 (headbanger_combo) | -0.33 / +0.97 | headbanger_combo, oops1, reprimand1, side_to_side_sway, chicken_peck (rod), dance2 (rod), dance3 (rod), dying1 (rod), headbanger_combo (rod), reprimand1 (rod), side_to_side_sway (rod) | 0.2 / 4.0 vs 1.0 / 1.2 | dying1 | dance2, dying1, headbanger_combo, reprimand2 | -0.002 / -0.051 (neck_recoil) | +0.00 / +0.02 | 2.6 (2.9) | - |
| jit 100 Hz | +2.39 ±0.12 (side_to_side_sway) | +5.00 ±0.27 (side_to_side_sway) | -0.32 / +2.26 | headbanger_combo, neck_recoil, side_to_side_sway, yeah_nod, chicken_peck (rod), dance2 (rod), dance3 (rod), dying1 (rod), oops1 (rod), reprimand2 (rod), side_to_side_sway (rod) | 1.0 / 5.0 vs 1.0 / 1.2 | dance2, dance3, dying1 | dance2, dance3, dying1, reprimand2 | -0.014 / -0.119 (dying1) | +0.16 / +0.33 | 4.8 (2.9) | - |
| alt x0.5 | +5.09 ±0.68 (dying1) | +6.59 ±0.44 (dance3) | +1.50 / +3.44 | chicken_peck, curious1, dance2, dance3, dying1, fear1, headbanger_combo, helpful1, lonely1, reprimand2, side_peekaboo, welcoming2, curious1 (rod), dance2 (rod), dance3 (rod), neck_recoil (rod), reprimand2 (rod), side_to_side_sway (rod), understanding2 (rod) | 7.4 / 4.2 vs 0.2 / 2.0 | curious1, dance2, dance3, helpful1, lonely1 | curious1, dance2, dance3, dying1, fear1, headbanger_combo, helpful1, lonely1, reprimand2 | +0.020 / -0.033 (cheerful1) | -0.28 / -0.10 | 0.6 (2.8) | sleep +1.05, toc-toc-toc +0.34 |
| alt x0.8 | +2.99 ±0.16 (dying1) | +2.52 ±0.16 (dance3) | +0.49 / +1.06 | chicken_peck, curious1, dance2, dance3, dying1, fear1, helpful1, curious1 (rod), dance2 (rod), dance3 (rod), neck_recoil (rod), reprimand2 (rod), side_to_side_sway (rod), understanding2 (rod) | 5.2 / 3.6 vs 0.2 / 2.0 | curious1, dance2, dance3, helpful1 | curious1, dance2, dance3, dying1, fear1, helpful1, reprimand2 | +0.000 / -0.050 (headbanger_combo) | -0.04 / -0.01 | 2.6 (2.8) | sleep +0.47 |
| alt x0.9 | +2.19 ±0.39 (dying1) | +1.00 ±0.09 (neck_recoil) | +0.37 / +0.29 | chicken_peck, curious1, dance2, dance3, dying1, helpful1, reprimand2, welcoming2, dance2 (rod), dance3 (rod), neck_recoil (rod) | 5.0 / 2.2 vs 0.2 / 2.0 | curious1, dance2, helpful1 | curious1, dance2, dance3, dying1, fear1, helpful1, reprimand2 | +0.005 / -0.030 (headbanger_combo) | -0.06 / -0.04 | 2.9 (2.8) | - |
| alt x0.95 | +1.63 ±1.29 (oops1) | +0.49 ±0.29 (reprimand2) | +0.08 / -0.08 | curious1, dance2, dying1, helpful1 | 3.0 / 2.0 vs 0.2 / 2.0 | dance2, helpful1 | dance2, dying1, helpful1, reprimand2 | +0.000 / -0.071 (headbanger_combo) | +0.00 / +0.00 | 3.1 (2.8) | - |
| alt x1.05 | +1.16 ±0.12 (headbanger_combo) | +2.02 ±0.32 (headbanger_combo) | -0.20 / +0.32 | headbanger_combo, reprimand2, welcoming2, dance2 (rod), headbanger_combo (rod), neck_recoil (rod), side_to_side_sway (rod) | 0.2 / 2.4 vs 0.2 / 2.0 | - | dying1 | -0.000 / -0.028 (side_to_side_sway) | +0.00 / -0.00 | 2.8 (2.8) | - |
| alt x1.1 | +0.79 ±0.22 (welcoming2) | +2.63 ±0.42 (headbanger_combo) | -0.21 / -0.20 | headbanger_combo, neck_recoil, side_to_side_sway, welcoming2, headbanger_combo (rod), neck_recoil (rod) | 0.2 / 1.4 vs 0.2 / 2.0 | - | headbanger_combo | -0.000 / -0.038 (neck_recoil) | +0.07 / +0.05 | 3.0 (2.8) | - |
| alt 30 Hz | +4.50 ±0.32 (dying1) | +5.69 ±0.28 (dance3) | +1.55 / +2.92 | chicken_peck, curious1, dance2, dance3, dying1, fear1, headbanger_combo, helpful1, lonely1, oops1, reprimand1, reprimand2, side_peekaboo, welcoming2, curious1 (rod), dance2 (rod), dance3 (rod), neck_recoil (rod), reprimand2 (rod), side_to_side_sway (rod), understanding2 (rod) | 7.6 / 4.0 vs 0.2 / 2.0 | curious1, dance2, dance3, helpful1, lonely1 | curious1, dance2, dance3, dying1, fear1, headbanger_combo, helpful1, lonely1, reprimand1, reprimand2, side_peekaboo | +0.017 / -0.041 (cheerful1) | -0.31 / -0.07 | 1.8 (2.8) | sleep +0.84, toc-toc-toc +0.31 |
| alt 60 Hz | +1.74 ±1.04 (oops1) | +3.36 ±0.38 (headbanger_combo) | -0.19 / +0.56 | headbanger_combo, neck_recoil, side_to_side_sway, welcoming2, dance2 (rod), dance3 (rod), dying1 (rod), headbanger_combo (rod), neck_recoil (rod), side_to_side_sway (rod) | 0.6 / 3.4 vs 0.2 / 2.0 | - | dance2, dying1, headbanger_combo | -0.004 / -0.058 (neck_recoil) | +0.04 / +0.01 | 2.7 (2.8) | - |
| alt 100 Hz | +1.97 ±0.34 (side_to_side_sway) | +6.13 ±0.14 (side_to_side_sway) | -0.30 / +2.61 | dying1, headbanger_combo, neck_recoil, side_to_side_sway, welcoming2, yeah_nod, chicken_peck (rod), dance2 (rod), dance3 (rod), neck_recoil (rod), oops1 (rod), reprimand2 (rod), side_to_side_sway (rod) | 1.2 / 5.2 vs 0.2 / 2.0 | dance2, dance3 | dance2, dance3, dying1, headbanger_combo, reprimand2 | -0.036 / -0.176 (dying1) | +0.59 / +0.43 | 5.3 (2.8) | - |

## Matched runs of each schedule against matched u50, app scoring (unpaired)

| schedule (matched) | worst head loss [mm] ±SE (move) | worst rod loss [mm] ±SE (move) | mean loss near the shell, head / rod [mm] | significant losses (> 0.3 mm and 2 SE) | contacts H / R vs reference | new contact in every realisation | more contacts | d vel corr median / worst | median d max / mean dev [mm] | held ticks % (ref.) | resting moves worse |
|---|---|---|---|---|---|---|---|---|---|---|---|
| u30 | +3.10 ±0.27 (oops1) | +1.72 ±1.89 (reprimand1) | -0.11 / +0.28 | headbanger_combo, oops1, yeah_nod, dance2 (rod), dying1 (rod), side_to_side_sway (rod) | 0.4 / 2.2 vs 0.4 / 1.4 | - | dance2, dying1 | +0.010 / -0.012 (simple_nod) | -0.14 / +0.00 | 2.4 (2.7) | - |
| u60 | +2.07 ±0.66 (oops1) | +0.52 ±0.27 (reprimand2) | +0.18 / +0.21 | dying1, oops1, side_to_side_sway, side_to_side_sway (rod) | 1.2 / 1.8 vs 0.4 / 1.4 | - | dying1, helpful1, reprimand2 | -0.005 / -0.044 (headbanger_combo) | -0.11 / -0.01 | 2.8 (2.7) | - |
| u100 | +2.67 ±0.81 (oops1) | +0.30 ±0.01 (simple_nod) | -0.01 / -0.40 | headbanger_combo, neck_recoil, oops1, simple_nod (rod) | 0.4 / 0.6 vs 0.4 / 1.4 | - | - | -0.022 / -0.160 (neck_recoil) | -0.02 / -0.01 | 2.7 (2.7) | - |
| jit | +0.67 ±0.45 (dying1) | +1.52 ±1.87 (reprimand1) | -0.08 / -0.05 | - | 1.0 / 1.2 vs 0.4 / 1.4 | - | dying1 | +0.000 / -0.049 (dying1) | -0.03 / +0.00 | 2.9 (2.7) | - |
| alt | +1.27 ±0.24 (headbanger_combo) | +3.45 ±1.82 (reprimand1) | -0.03 / -0.01 | headbanger_combo, side_to_side_sway (rod) | 0.2 / 2.0 vs 0.4 / 1.4 | - | dying1, reprimand2 | -0.046 / -0.415 (yeah_nod) | -0.21 / -0.00 | 2.8 (2.7) | - |

## Schedule x given rate against the same schedule at its matched rate, daemon scoring (realisation 0 only: no standard error)

| schedule, given | worst head loss [mm] ±SE (move) | worst rod loss [mm] ±SE (move) | mean loss near the shell, head / rod [mm] | significant losses (> 0.3 mm and 2 SE) | contacts H / R vs reference | new contact in every realisation | more contacts | d vel corr median / worst | median d max / mean dev [mm] | held ticks % (ref.) | resting moves worse |
|---|---|---|---|---|---|---|---|---|---|---|---|
| u30 x0.5 | +4.69 ±0.00 (dying1) | +8.12 ±0.00 (dying1) | +1.73 / +3.06 | curious1, dance2, dance3, dying1, fear1, headbanger_combo, helpful1, lonely1, oops1, reprimand1, side_peekaboo, simple_nod, welcoming2, dance2 (rod), dance3 (rod), dying1 (rod), reprimand2 (rod), side_to_side_sway (rod), simple_nod (rod), understanding2 (rod) | 10.0 / 5.0 vs 0.0 / 3.0 | curious1, dance2, dance3, dying1, fear1, headbanger_combo, helpful1, lonely1, reprimand1, side_peekaboo | curious1, dance2, dance3, dying1, fear1, headbanger_combo, helpful1, lonely1, reprimand1, side_peekaboo | +0.013 / -0.074 (reprimand1) | -0.20 / -0.12 | 0.7 (2.3) | sleep +1.07, toc-toc-toc +0.34 |
| u30 x0.8 | +2.41 ±0.00 (helpful1) | +2.32 ±0.00 (dance2) | +0.79 / -0.60 | curious1, dance2, dance3, dying1, headbanger_combo, helpful1, oops1, reprimand1, side_peekaboo, side_to_side_sway, simple_nod, dance2 (rod), dance3 (rod), reprimand2 (rod), side_to_side_sway (rod), simple_nod (rod), understanding2 (rod) | 6.0 / 4.0 vs 0.0 / 3.0 | curious1, dance2, dance3, dying1, helpful1, reprimand1 | curious1, dance2, dance3, dying1, helpful1, reprimand1 | +0.002 / -0.074 (reprimand1) | -0.01 / -0.04 | 2.3 (2.3) | sleep +0.51 |
| u30 x0.9 | +0.83 ±0.00 (fear1) | +0.95 ±0.00 (side_to_side_sway) | +0.26 / -0.44 | curious1, dance2, dance3, dying1, fear1, headbanger_combo, dance2 (rod), reprimand2 (rod), side_to_side_sway (rod), simple_nod (rod) | 5.0 / 3.0 vs 0.0 / 3.0 | curious1, dance2, dance3, dying1, helpful1 | curious1, dance2, dance3, dying1, helpful1 | +0.001 / -0.012 (oops1) | +0.00 / +0.00 | 2.3 (2.3) | - |
| u30 x0.95 | +0.56 ±0.00 (dying1) | +0.67 ±0.00 (dying1) | +0.15 / -0.91 | curious1, dance2, dance3, dying1, helpful1, oops1, dance3 (rod), dying1 (rod), reprimand2 (rod) | 4.0 / 3.0 vs 0.0 / 3.0 | dance2, dance3, dying1, helpful1 | dance2, dance3, dying1, helpful1 | +0.000 / -0.014 (headbanger_combo) | +0.00 / +0.00 | 2.5 (2.3) | - |
| u30 x1.05 | +0.61 ±0.00 (headbanger_combo) | +1.76 ±0.00 (dance2) | +0.00 / -0.46 | headbanger_combo, reprimand1, dance2 (rod), dying1 (rod) | 0.0 / 3.0 vs 0.0 / 3.0 | dance2, dying1 | dance2, dying1 | +0.000 / -0.046 (fear1) | +0.00 / +0.00 | 2.0 (2.3) | - |
| u30 x1.1 | +1.52 ±0.00 (headbanger_combo) | +0.29 ±0.00 (chicken_peck) | -0.66 / -0.50 | headbanger_combo, neck_recoil, side_to_side_sway | 0.0 / 2.0 vs 0.0 / 3.0 | - | - | -0.004 / -0.037 (oops1) | +0.14 / +0.05 | 1.9 (2.3) | - |
| u30 x1.2 | +1.75 ±0.00 (headbanger_combo) | +0.54 ±0.00 (dying1) | -0.35 / -0.47 | headbanger_combo, reprimand2, dying1 (rod) | 0.0 / 3.0 vs 0.0 / 3.0 | dying1 | dying1 | -0.007 / -0.055 (neck_recoil) | +0.11 / +0.08 | 2.2 (2.3) | - |
| u30 x2 | +1.64 ±0.00 (neck_recoil) | +4.31 ±0.00 (reprimand2) | -1.33 / +1.84 | dying1, neck_recoil, side_to_side_sway, dance2 (rod), dance3 (rod), dying1 (rod), oops1 (rod), reprimand2 (rod), side_to_side_sway (rod) | 1.0 / 5.0 vs 0.0 / 3.0 | dance2, dance3, dying1 | dance2, dance3, dying1 | -0.011 / -0.209 (dying1) | +0.49 / +0.26 | 3.6 (2.3) | - |
| u30 50 Hz | +1.10 ±0.00 (dying1) | +2.91 ±0.00 (dance2) | -1.14 / +1.05 | dying1, headbanger_combo, neck_recoil, side_to_side_sway, dance2 (rod), dance3 (rod), dying1 (rod), headbanger_combo (rod), oops1 (rod), reprimand2 (rod) | 1.0 / 6.0 vs 0.0 / 3.0 | dance2, dance3, dying1 | dance2, dance3, dying1 | -0.009 / -0.136 (neck_recoil) | +0.46 / +0.30 | 2.8 (2.3) | - |
| u30 100 Hz | +3.69 ±0.00 (reprimand2) | +6.23 ±0.00 (side_to_side_sway) | -1.26 / +1.50 | chicken_peck, dance2, dance3, dying1, headbanger_combo, neck_recoil, reprimand2, side_to_side_sway, yeah_nod, chicken_peck (rod), dance2 (rod), dance3 (rod), dying1 (rod), oops1 (rod), reprimand1 (rod), reprimand2 (rod), side_to_side_sway (rod), welcoming2 (rod) | 3.0 / 5.0 vs 0.0 / 3.0 | dance2, dance3, dying1 | dance2, dance3, dying1 | -0.037 / -0.323 (yeah_nod) | +1.02 / +0.92 | 5.9 (2.3) | - |
| u50 x0.5 | +4.78 ±0.00 (dying1) | +7.47 ±0.00 (dance3) | +1.50 / +3.22 | curious1, dance2, dance3, dying1, fear1, helpful1, lonely1, oops1, reprimand1, reprimand2, side_peekaboo, welcoming2, dance2 (rod), dance3 (rod), dying1 (rod), reprimand1 (rod), reprimand2 (rod), side_to_side_sway (rod), simple_nod (rod), understanding2 (rod) | 7.0 / 5.0 vs 0.0 / 1.0 | curious1, dance2, dance3, dying1, fear1, helpful1, lonely1, reprimand2 | curious1, dance2, dance3, dying1, fear1, helpful1, lonely1, reprimand2 | +0.010 / -0.040 (yes1) | -0.11 / -0.07 | 1.1 (2.5) | sleep +1.04, toc-toc-toc +0.36 |
| u50 x0.8 | +2.46 ±0.00 (dying1) | +1.23 ±0.00 (side_to_side_sway) | +0.75 / +0.38 | curious1, dance2, dance3, dying1, fear1, headbanger_combo, helpful1, dance2 (rod), dance3 (rod), dying1 (rod), side_to_side_sway (rod), understanding2 (rod) | 6.0 / 3.0 vs 0.0 / 1.0 | curious1, dance2, dance3, dying1, fear1, helpful1, reprimand2 | curious1, dance2, dance3, dying1, fear1, helpful1, reprimand2 | +0.001 / -0.021 (cheerful1) | -0.02 / -0.02 | 2.6 (2.5) | sleep +0.47 |
| u50 x0.9 | +3.57 ±0.00 (oops1) | +1.75 ±0.00 (reprimand1) | +0.68 / -0.12 | curious1, dance2, dying1, headbanger_combo, helpful1, oops1, reprimand1, welcoming2, dance2 (rod), dance3 (rod), dying1 (rod), reprimand1 (rod), reprimand2 (rod), side_to_side_sway (rod), understanding2 (rod) | 5.0 / 2.0 vs 0.0 / 1.0 | curious1, dance2, dance3, dying1, helpful1, reprimand2 | curious1, dance2, dance3, dying1, helpful1, reprimand2 | +0.001 / -0.023 (reprimand2) | -0.06 / -0.03 | 2.6 (2.5) | - |
| u50 x0.95 | +3.17 ±0.00 (oops1) | +0.31 ±0.00 (dying1) | -0.08 / -0.24 | curious1, dance2, dying1, helpful1, oops1, dying1 (rod) | 3.0 / 2.0 vs 0.0 / 1.0 | dance2, dying1, helpful1, reprimand2 | dance2, dying1, helpful1, reprimand2 | +0.000 / -0.034 (headbanger_combo) | +0.00 / +0.00 | 3.0 (2.5) | - |
| u50 x1.05 | +1.34 ±0.00 (headbanger_combo) | +1.24 ±0.00 (dying1) | +0.08 / +0.34 | headbanger_combo, oops1, reprimand1, dance2 (rod), dying1 (rod), reprimand1 (rod), side_to_side_sway (rod) | 0.0 / 2.0 vs 0.0 / 1.0 | dying1 | dying1 | -0.000 / -0.021 (neck_recoil) | +0.00 / +0.00 | 2.6 (2.5) | - |
| u50 x1.1 | +3.01 ±0.00 (oops1) | +1.43 ±0.00 (dying1) | -0.34 / -0.28 | headbanger_combo, oops1, dying1 (rod) | 0.0 / 2.0 vs 0.0 / 1.0 | dying1 | dying1 | -0.002 / -0.043 (dying1) | +0.00 / +0.03 | 3.1 (2.5) | - |
| u50 x1.2 | +3.91 ±0.00 (side_to_side_sway) | +2.42 ±0.00 (headbanger_combo) | -0.08 / +0.84 | headbanger_combo, reprimand1, side_to_side_sway, dance2 (rod), dying1 (rod), headbanger_combo (rod), reprimand1 (rod), side_to_side_sway (rod) | 0.0 / 3.0 vs 0.0 / 1.0 | dying1, headbanger_combo | dying1, headbanger_combo | -0.003 / -0.046 (neck_recoil) | +0.00 / +0.04 | 2.6 (2.5) | - |
| u50 x2 | +1.79 ±0.00 (side_to_side_sway) | +6.20 ±0.00 (reprimand1) | -0.37 / +2.40 | dance2, dying1, neck_recoil, side_to_side_sway, yeah_nod, chicken_peck (rod), dance2 (rod), dance3 (rod), dying1 (rod), oops1 (rod), reprimand1 (rod), reprimand2 (rod), side_to_side_sway (rod), welcoming2 (rod) | 2.0 / 5.0 vs 0.0 / 1.0 | dance2, dance3, dying1, reprimand2 | dance2, dance3, dying1, reprimand2 | -0.008 / -0.144 (reprimand2) | +0.05 / +0.31 | 4.6 (2.5) | - |
| u50 30 Hz | +4.61 ±0.00 (oops1) | +4.95 ±0.00 (dance3) | +1.48 / +1.86 | curious1, dance2, dance3, dying1, fear1, helpful1, lonely1, oops1, reprimand1, reprimand2, side_peekaboo, welcoming2, dance2 (rod), dance3 (rod), dying1 (rod), reprimand1 (rod), reprimand2 (rod), side_to_side_sway (rod), simple_nod (rod), understanding2 (rod) | 9.0 / 4.0 vs 0.0 / 1.0 | curious1, dance2, dance3, dying1, fear1, helpful1, lonely1, reprimand1, reprimand2, side_peekaboo | curious1, dance2, dance3, dying1, fear1, helpful1, lonely1, reprimand1, reprimand2, side_peekaboo | +0.006 / -0.048 (yes1) | -0.08 / -0.09 | 2.2 (2.5) | sleep +0.84, toc-toc-toc +0.34 |
| u60 x0.5 | +5.22 ±0.00 (dying1) | +7.39 ±0.00 (dance3) | +1.76 / +2.82 | curious1, dance2, dance3, dying1, fear1, headbanger_combo, helpful1, lonely1, oops1, reprimand1, reprimand2, side_peekaboo, welcoming2, dance2 (rod), dance3 (rod), reprimand2 (rod), side_to_side_sway (rod), understanding2 (rod) | 10.0 / 4.0 vs 1.0 / 1.0 | curious1, dance2, dance3, fear1, headbanger_combo, helpful1, lonely1, reprimand1, reprimand2, side_peekaboo | curious1, dance2, dance3, fear1, headbanger_combo, helpful1, lonely1, reprimand1, reprimand2, side_peekaboo | +0.014 / -0.045 (reprimand1) | -0.14 / -0.07 | 1.5 (2.8) | sleep +1.03, toc-toc-toc +0.35 |
| u60 x0.8 | +2.69 ±0.00 (headbanger_combo) | +1.72 ±0.00 (reprimand2) | +0.53 / +0.25 | curious1, dance2, dance3, dying1, fear1, headbanger_combo, helpful1, reprimand2, side_peekaboo, dance2 (rod), dance3 (rod), reprimand2 (rod), side_to_side_sway (rod), understanding2 (rod) | 4.0 / 2.0 vs 1.0 / 1.0 | curious1, dance2, helpful1, reprimand2 | curious1, dance2, helpful1, reprimand2 | +0.000 / -0.050 (reprimand1) | -0.02 / -0.01 | 2.7 (2.8) | sleep +0.47 |
| u60 x0.9 | +2.16 ±0.00 (headbanger_combo) | +1.13 ±0.00 (reprimand2) | -0.05 / -0.28 | curious1, dance2, dying1, headbanger_combo, helpful1, oops1, side_peekaboo, reprimand2 (rod) | 4.0 / 2.0 vs 1.0 / 1.0 | curious1, dance2, helpful1, reprimand2 | curious1, dance2, helpful1, reprimand2 | +0.000 / -0.023 (cheerful1) | +0.00 / +0.00 | 3.4 (2.8) | - |
| u60 x0.95 | +2.45 ±0.00 (oops1) | +1.78 ±0.00 (reprimand1) | -0.01 / -0.40 | curious1, dying1, headbanger_combo, oops1, reprimand1 (rod), reprimand2 (rod) | 1.0 / 2.0 vs 1.0 / 1.0 | reprimand2 | reprimand2 | +0.000 / -0.162 (headbanger_combo) | +0.00 / +0.00 | 2.9 (2.8) | - |
| u60 x1.05 | +2.43 ±0.00 (headbanger_combo) | +0.61 ±0.00 (reprimand1) | -0.57 / -0.17 | headbanger_combo, oops1, dying1 (rod), reprimand1 (rod) | 1.0 / 2.0 vs 1.0 / 1.0 | dying1 | dying1 | -0.001 / -0.024 (neck_recoil) | +0.00 / +0.02 | 2.7 (2.8) | - |
| u60 x1.1 | +3.16 ±0.00 (headbanger_combo) | +1.91 ±0.00 (reprimand2) | -0.36 / +0.19 | headbanger_combo, oops1, dance2 (rod), dying1 (rod), reprimand1 (rod), reprimand2 (rod) | 1.0 / 3.0 vs 1.0 / 1.0 | dying1, reprimand2 | dying1, reprimand2 | -0.003 / -0.036 (neck_recoil) | +0.00 / +0.02 | 2.6 (2.8) | - |
| u60 x1.2 | +2.10 ±0.00 (headbanger_combo) | +1.98 ±0.00 (dying1) | -0.60 / +0.55 | headbanger_combo, oops1, dance2 (rod), dying1 (rod), headbanger_combo (rod), reprimand1 (rod), reprimand2 (rod) | 1.0 / 3.0 vs 1.0 / 1.0 | dying1, reprimand2 | dying1, reprimand2 | -0.004 / -0.044 (neck_recoil) | +0.02 / +0.06 | 2.9 (2.8) | - |
| u60 x2 | +2.19 ±0.00 (headbanger_combo) | +4.47 ±0.00 (reprimand2) | -0.52 / +1.64 | dance2, headbanger_combo, neck_recoil, yeah_nod, chicken_peck (rod), dance2 (rod), dance3 (rod), dying1 (rod), oops1 (rod), reprimand1 (rod), reprimand2 (rod), side_to_side_sway (rod) | 2.0 / 4.0 vs 1.0 / 1.0 | dance2, dance3, reprimand2 | dance2, dance3, reprimand2 | -0.009 / -0.181 (dying1) | +0.11 / +0.41 | 5.2 (2.8) | - |
| u60 50 Hz | +2.40 ±0.00 (headbanger_combo) | +0.78 ±0.00 (dance3) | +0.52 / -0.04 | curious1, dance2, dance3, dying1, fear1, headbanger_combo, helpful1, side_peekaboo, dance2 (rod), dance3 (rod), reprimand2 (rod), side_to_side_sway (rod), understanding2 (rod) | 5.0 / 2.0 vs 1.0 / 1.0 | curious1, dance2, dance3, helpful1, reprimand2 | curious1, dance2, dance3, helpful1, reprimand2 | +0.000 / -0.027 (reprimand1) | -0.03 / -0.03 | 2.6 (2.8) | sleep +0.40 |
| u60 100 Hz | +1.07 ±0.00 (headbanger_combo) | +3.35 ±0.00 (dance2) | -0.40 / +1.58 | dance2, headbanger_combo, neck_recoil, chicken_peck (rod), dance2 (rod), dance3 (rod), dying1 (rod), headbanger_combo (rod), reprimand1 (rod), reprimand2 (rod), side_to_side_sway (rod) | 2.0 / 4.0 vs 1.0 / 1.0 | dance2, dying1, reprimand2 | dance2, dying1, reprimand2 | -0.008 / -0.174 (dying1) | +0.14 / +0.26 | 3.5 (2.8) | - |
| u100 x0.5 | +7.16 ±0.00 (dying1) | +7.16 ±0.00 (dance3) | +1.85 / +3.10 | chicken_peck, curious1, dance2, dance3, dying1, fear1, helpful1, lonely1, oops1, reprimand1, side_peekaboo, welcoming2, chicken_peck (rod), dance2 (rod), dance3 (rod), reprimand2 (rod), side_to_side_sway (rod), understanding2 (rod), yeah_nod (rod) | 8.0 / 4.0 vs 0.0 / 1.0 | curious1, dance2, dance3, dying1, fear1, helpful1, lonely1, side_peekaboo, side_to_side_sway | curious1, dance2, dance3, dying1, fear1, helpful1, lonely1, side_peekaboo, side_to_side_sway | +0.011 / -0.061 (yes1) | -0.21 / -0.09 | 1.6 (2.5) | sleep +1.01, toc-toc-toc +0.37 |
| u100 x0.8 | +3.01 ±0.00 (dying1) | +1.66 ±0.00 (dance3) | +0.72 / +0.61 | curious1, dance2, dance3, dying1, helpful1, oops1, reprimand1, reprimand2, side_peekaboo, welcoming2, dance2 (rod), dance3 (rod), dying1 (rod), reprimand2 (rod), side_to_side_sway (rod), understanding2 (rod), yeah_nod (rod) | 5.0 / 2.0 vs 0.0 / 1.0 | curious1, dance2, dance3, dying1, helpful1, side_to_side_sway | curious1, dance2, dance3, dying1, helpful1, side_to_side_sway | +0.000 / -0.037 (reprimand1) | +0.00 / -0.03 | 3.2 (2.5) | sleep +0.46 |
| u100 x0.9 | +1.58 ±0.00 (dying1) | +0.53 ±0.00 (yeah_nod) | +0.26 / -0.13 | curious1, dance2, dance3, dying1, reprimand2, side_peekaboo, chicken_peck (rod), yeah_nod (rod) | 4.0 / 1.0 vs 0.0 / 1.0 | curious1, dance2, dying1, helpful1 | curious1, dance2, dying1, helpful1 | +0.000 / -0.031 (yeah_nod) | +0.00 / -0.02 | 3.0 (2.5) | - |
| u100 x0.95 | +1.99 ±0.00 (oops1) | +0.91 ±0.00 (headbanger_combo) | +0.10 / +0.16 | curious1, dying1, oops1, side_peekaboo, headbanger_combo (rod) | 1.0 / 2.0 vs 0.0 / 1.0 | dying1, side_to_side_sway | dying1, side_to_side_sway | +0.000 / -0.074 (headbanger_combo) | -0.01 / -0.00 | 3.3 (2.5) | - |
| u100 x1.05 | +1.94 ±0.00 (oops1) | +0.84 ±0.00 (headbanger_combo) | -0.07 / +0.08 | oops1, reprimand2, dying1 (rod), headbanger_combo (rod), yeah_nod (rod) | 0.0 / 0.0 vs 0.0 / 1.0 | - | - | -0.000 / -0.086 (reprimand1) | +0.00 / +0.02 | 3.0 (2.5) | - |
| u100 x1.1 | +2.83 ±0.00 (oops1) | +1.43 ±0.00 (headbanger_combo) | -0.12 / +0.43 | oops1, dance3 (rod), dying1 (rod), headbanger_combo (rod), side_to_side_sway (rod) | 0.0 / 2.0 vs 0.0 / 1.0 | side_to_side_sway | side_to_side_sway | -0.001 / -0.088 (reprimand1) | +0.00 / +0.01 | 3.1 (2.5) | - |
| u100 x1.2 | +0.77 ±0.00 (side_to_side_sway) | +2.13 ±0.00 (headbanger_combo) | -0.20 / +0.57 | oops1, side_to_side_sway, dance3 (rod), dying1 (rod), headbanger_combo (rod), side_to_side_sway (rod) | 0.0 / 1.0 vs 0.0 / 1.0 | side_to_side_sway | side_to_side_sway | -0.003 / -0.086 (reprimand1) | +0.03 / +0.06 | 3.5 (2.5) | - |
| u100 x2 | +2.81 ±0.00 (side_to_side_sway) | +5.40 ±0.00 (side_to_side_sway) | -0.16 / +2.46 | dying1, neck_recoil, side_to_side_sway, yeah_nod, chicken_peck (rod), dance2 (rod), dance3 (rod), dying1 (rod), oops1 (rod), reprimand2 (rod), side_to_side_sway (rod), yeah_nod (rod) | 1.0 / 5.0 vs 0.0 / 1.0 | dance2, dance3, dying1, side_to_side_sway | dance2, dance3, dying1, side_to_side_sway | -0.015 / -0.185 (chicken_peck) | +0.13 / +0.34 | 5.5 (2.5) | - |
| u100 30 Hz | +8.61 ±0.00 (dying1) | +9.82 ±0.00 (dance3) | +2.67 / +5.07 | chicken_peck, curious1, dance2, dance3, dying1, fear1, headbanger_combo, helpful1, lonely1, oops1, reprimand1, side_peekaboo, side_to_side_sway, welcoming2, chicken_peck (rod), dance2 (rod), dance3 (rod), dying1 (rod), headbanger_combo (rod), reprimand2 (rod), side_to_side_sway (rod), understanding2 (rod), yeah_nod (rod) | 11.0 / 4.0 vs 0.0 / 1.0 | curious1, dance2, dance3, dying1, fear1, headbanger_combo, helpful1, lonely1, oops1, reprimand1, side_peekaboo, side_to_side_sway | curious1, dance2, dance3, dying1, fear1, headbanger_combo, helpful1, lonely1, oops1, reprimand1, side_peekaboo, side_to_side_sway | +0.022 / -0.035 (reprimand1) | -0.49 / -0.26 | 0.6 (2.5) | sleep +1.26, toc-toc-toc +0.37 |
| u100 60 Hz | +5.39 ±0.00 (dying1) | +5.12 ±0.00 (dance3) | +1.27 / +2.11 | chicken_peck, curious1, dance2, dance3, dying1, fear1, helpful1, oops1, reprimand1, side_peekaboo, welcoming2, chicken_peck (rod), dance2 (rod), dance3 (rod), reprimand2 (rod), side_to_side_sway (rod), understanding2 (rod), yeah_nod (rod) | 8.0 / 4.0 vs 0.0 / 1.0 | curious1, dance2, dance3, dying1, fear1, helpful1, lonely1, side_peekaboo, side_to_side_sway | curious1, dance2, dance3, dying1, fear1, helpful1, lonely1, side_peekaboo, side_to_side_sway | +0.006 / -0.071 (yes1) | -0.11 / -0.09 | 2.0 (2.5) | sleep +0.80, toc-toc-toc +0.35 |
| jit x0.5 | +5.98 ±0.00 (oops1) | +8.28 ±0.00 (dance3) | +1.71 / +3.62 | chicken_peck, curious1, dance2, dance3, dying1, fear1, headbanger_combo, helpful1, lonely1, oops1, reprimand1, side_peekaboo, welcoming2, chicken_peck (rod), dance2 (rod), dance3 (rod), dying1 (rod), reprimand2 (rod), side_to_side_sway (rod), simple_nod (rod), understanding2 (rod) | 9.0 / 5.0 vs 1.0 / 2.0 | curious1, dance2, dance3, dying1, headbanger_combo, helpful1, lonely1, reprimand1, side_peekaboo | curious1, dance2, dance3, dying1, headbanger_combo, helpful1, lonely1, reprimand1, side_peekaboo | +0.019 / -0.036 (reprimand1) | -0.52 / -0.14 | 0.7 (2.6) | sleep +0.99, toc-toc-toc +0.34 |
| jit x0.8 | +5.17 ±0.00 (oops1) | +1.72 ±0.00 (dance3) | +0.84 / +0.26 | chicken_peck, curious1, dance2, dance3, dying1, headbanger_combo, helpful1, oops1, reprimand1, welcoming2, chicken_peck (rod), dance2 (rod), dance3 (rod), reprimand2 (rod), side_to_side_sway (rod), simple_nod (rod), understanding2 (rod) | 6.0 / 3.0 vs 1.0 / 2.0 | curious1, dance2, dance3, helpful1, reprimand1 | curious1, dance2, dance3, helpful1, reprimand1 | +0.003 / -0.053 (reprimand1) | -0.32 / -0.07 | 2.7 (2.6) | sleep +0.40 |
| jit x0.9 | +3.49 ±0.00 (headbanger_combo) | +1.26 ±0.00 (chicken_peck) | +0.46 / +0.04 | chicken_peck, curious1, dance2, dying1, headbanger_combo, oops1, reprimand1, welcoming2, chicken_peck (rod), dance3 (rod), dying1 (rod), reprimand2 (rod), side_to_side_sway (rod), understanding2 (rod) | 5.0 / 2.0 vs 1.0 / 2.0 | curious1, dance2, dance3, helpful1 | curious1, dance2, dance3, helpful1 | +0.001 / -0.041 (dying1) | -0.11 / -0.04 | 2.6 (2.6) | - |
| jit x0.95 | +4.83 ±0.00 (oops1) | +1.26 ±0.00 (chicken_peck) | +0.37 / +0.06 | chicken_peck, curious1, dance2, dying1, headbanger_combo, oops1, reprimand1, welcoming2, chicken_peck (rod), dance2 (rod), dance3 (rod), reprimand2 (rod), side_to_side_sway (rod) | 3.0 / 2.0 vs 1.0 / 2.0 | dance2, dance3 | dance2, dance3 | +0.001 / -0.033 (reprimand1) | +0.00 / -0.03 | 3.1 (2.6) | - |
| jit x1.05 | +2.89 ±0.00 (headbanger_combo) | +1.46 ±0.00 (chicken_peck) | -0.06 / +0.16 | headbanger_combo, oops1, chicken_peck (rod), dance2 (rod), dance3 (rod), side_to_side_sway (rod) | 1.0 / 1.0 vs 1.0 / 2.0 | - | - | +0.000 / -0.021 (helpful1) | +0.00 / -0.00 | 2.3 (2.6) | - |
| jit x1.1 | +2.31 ±0.00 (oops1) | +1.47 ±0.00 (chicken_peck) | -0.15 / +0.40 | headbanger_combo, oops1, reprimand2, side_to_side_sway, welcoming2, chicken_peck (rod), dying1 (rod), headbanger_combo (rod), side_to_side_sway (rod) | 0.0 / 3.0 vs 1.0 / 2.0 | dying1 | dying1 | -0.000 / -0.042 (neck_recoil) | +0.00 / +0.00 | 2.3 (2.6) | - |
| jit x1.2 | +3.40 ±0.00 (headbanger_combo) | +2.21 ±0.00 (headbanger_combo) | -0.25 / +0.85 | headbanger_combo, oops1, side_to_side_sway, dance2 (rod), dance3 (rod), dying1 (rod), headbanger_combo (rod), reprimand2 (rod), side_to_side_sway (rod) | 1.0 / 4.0 vs 1.0 / 2.0 | dying1, headbanger_combo | dying1, headbanger_combo | -0.003 / -0.050 (neck_recoil) | +0.00 / +0.03 | 2.6 (2.6) | - |
| jit x2 | +3.35 ±0.00 (headbanger_combo) | +5.80 ±0.00 (side_to_side_sway) | -0.22 / +1.57 | dance2, dying1, headbanger_combo, neck_recoil, oops1, side_to_side_sway, welcoming2, yeah_nod, chicken_peck (rod), dance2 (rod), dance3 (rod), dying1 (rod), oops1 (rod), reprimand2 (rod), side_to_side_sway (rod), welcoming2 (rod) | 2.0 / 5.0 vs 1.0 / 2.0 | dance2, dance3, dying1 | dance2, dance3, dying1 | -0.011 / -0.194 (dying1) | +0.06 / +0.33 | 4.9 (2.6) | - |
| jit 30 Hz | +5.37 ±0.00 (oops1) | +5.91 ±0.00 (dance3) | +1.40 / +2.14 | curious1, dance2, dance3, dying1, fear1, helpful1, lonely1, oops1, reprimand1, side_peekaboo, welcoming2, chicken_peck (rod), dance2 (rod), dance3 (rod), dying1 (rod), reprimand2 (rod), side_to_side_sway (rod), simple_nod (rod), understanding2 (rod) | 9.0 / 5.0 vs 1.0 / 2.0 | curious1, dance2, dance3, dying1, fear1, helpful1, lonely1, reprimand1, side_peekaboo | curious1, dance2, dance3, dying1, fear1, helpful1, lonely1, reprimand1, side_peekaboo | +0.009 / -0.041 (reprimand1) | -0.46 / -0.10 | 1.9 (2.6) | sleep +0.72, toc-toc-toc +0.31 |
| jit 50 Hz | +1.69 ±0.00 (headbanger_combo) | +1.45 ±0.00 (chicken_peck) | -0.05 / +0.06 | headbanger_combo, oops1, chicken_peck (rod), reprimand2 (rod), side_to_side_sway (rod) | 1.0 / 2.0 vs 1.0 / 2.0 | - | - | +0.000 / -0.010 (helpful1) | +0.00 / -0.00 | 2.5 (2.6) | - |
| jit 60 Hz | +2.78 ±0.00 (side_to_side_sway) | +2.65 ±0.00 (headbanger_combo) | -0.24 / +1.09 | headbanger_combo, oops1, side_to_side_sway, welcoming2, chicken_peck (rod), dance2 (rod), dance3 (rod), dying1 (rod), headbanger_combo (rod), side_to_side_sway (rod) | 1.0 / 5.0 vs 1.0 / 2.0 | dance2, dying1, headbanger_combo | dance2, dying1, headbanger_combo | -0.003 / -0.054 (dying1) | +0.00 / +0.03 | 2.5 (2.6) | - |
| jit 100 Hz | +2.62 ±0.00 (side_to_side_sway) | +5.36 ±0.00 (side_to_side_sway) | -0.42 / +2.59 | dying1, headbanger_combo, neck_recoil, side_to_side_sway, welcoming2, yeah_nod, chicken_peck (rod), dance2 (rod), dance3 (rod), dying1 (rod), oops1 (rod), reprimand2 (rod), side_to_side_sway (rod) | 1.0 / 5.0 vs 1.0 / 2.0 | dance2, dance3, dying1 | dance2, dance3, dying1 | -0.015 / -0.167 (dying1) | +0.16 / +0.39 | 5.4 (2.6) | - |
| alt x0.5 | +5.97 ±0.00 (oops1) | +7.04 ±0.00 (dance3) | +1.66 / +2.25 | chicken_peck, curious1, dance2, dance3, dying1, fear1, headbanger_combo, helpful1, lonely1, oops1, reprimand2, side_peekaboo, welcoming2, curious1 (rod), dance2 (rod), dance3 (rod), neck_recoil (rod), reprimand2 (rod), side_to_side_sway (rod), understanding2 (rod) | 7.0 / 4.0 vs 0.0 / 3.0 | curious1, dance2, dance3, dying1, headbanger_combo, helpful1, lonely1 | curious1, dance2, dance3, dying1, headbanger_combo, helpful1, lonely1 | +0.030 / -0.075 (cheerful1) | -0.30 / -0.07 | 0.5 (2.7) | sleep +1.07, toc-toc-toc +0.32 |
| alt x0.8 | +3.26 ±0.00 (dying1) | +2.14 ±0.00 (dance3) | +0.75 / -0.05 | chicken_peck, curious1, dance2, dance3, dying1, helpful1, oops1, reprimand1, curious1 (rod), dance2 (rod), dance3 (rod), neck_recoil (rod), reprimand2 (rod), side_to_side_sway (rod), understanding2 (rod) | 5.0 / 3.0 vs 0.0 / 3.0 | curious1, dance2, dance3, dying1, helpful1 | curious1, dance2, dance3, dying1, helpful1 | +0.005 / -0.089 (headbanger_combo) | -0.03 / -0.04 | 2.6 (2.7) | sleep +0.49 |
| alt x0.9 | +3.75 ±0.00 (oops1) | +0.95 ±0.00 (neck_recoil) | +0.37 / -0.02 | chicken_peck, curious1, dance2, dance3, dying1, helpful1, oops1, side_to_side_sway, welcoming2, dance2 (rod), dance3 (rod), neck_recoil (rod), reprimand2 (rod), side_to_side_sway (rod) | 5.0 / 2.0 vs 0.0 / 3.0 | curious1, dance2, dance3, dying1, helpful1 | curious1, dance2, dance3, dying1, helpful1 | +0.007 / -0.114 (headbanger_combo) | -0.00 / -0.03 | 3.0 (2.7) | - |
| alt x0.95 | +2.82 ±0.00 (oops1) | +1.70 ±0.00 (headbanger_combo) | -0.05 / -0.39 | curious1, dance2, dying1, helpful1, oops1, reprimand2, headbanger_combo (rod), reprimand2 (rod) | 3.0 / 2.0 vs 0.0 / 3.0 | dance2, dying1, helpful1 | dance2, dying1, helpful1 | +0.000 / -0.154 (headbanger_combo) | +0.00 / +0.00 | 3.2 (2.7) | - |
| alt x1.05 | +1.58 ±0.00 (oops1) | +2.56 ±0.00 (headbanger_combo) | -0.30 / +0.08 | headbanger_combo, oops1, reprimand2, welcoming2, dance2 (rod), headbanger_combo (rod), neck_recoil (rod), reprimand2 (rod), side_to_side_sway (rod) | 0.0 / 3.0 vs 0.0 / 3.0 | - | - | -0.000 / -0.110 (headbanger_combo) | +0.00 / -0.00 | 2.9 (2.7) | - |
| alt x1.1 | +3.93 ±0.00 (oops1) | +4.08 ±0.00 (headbanger_combo) | -0.10 / -0.24 | dying1, headbanger_combo, neck_recoil, oops1, reprimand2, side_to_side_sway, headbanger_combo (rod), neck_recoil (rod), reprimand2 (rod) | 1.0 / 3.0 vs 0.0 / 3.0 | dying1, headbanger_combo | dying1, headbanger_combo | +0.000 / -0.054 (headbanger_combo) | +0.00 / +0.04 | 2.9 (2.7) | - |
| alt 30 Hz | +6.99 ±0.00 (oops1) | +5.81 ±0.00 (dance3) | +1.74 / +1.85 | chicken_peck, curious1, dance2, dance3, dying1, fear1, headbanger_combo, helpful1, lonely1, oops1, reprimand1, reprimand2, side_peekaboo, welcoming2, curious1 (rod), dance2 (rod), dance3 (rod), neck_recoil (rod), reprimand2 (rod), side_to_side_sway (rod), understanding2 (rod) | 7.0 / 4.0 vs 0.0 / 3.0 | curious1, dance2, dance3, dying1, helpful1, lonely1, reprimand1 | curious1, dance2, dance3, dying1, helpful1, lonely1, reprimand1 | +0.020 / -0.054 (cheerful1) | -0.34 / -0.08 | 1.7 (2.7) | sleep +0.86, toc-toc-toc +0.30 |
| alt 60 Hz | +4.32 ±0.00 (oops1) | +4.26 ±0.00 (headbanger_combo) | -0.03 / +0.36 | dying1, headbanger_combo, neck_recoil, oops1, reprimand2, side_to_side_sway, dance2 (rod), dance3 (rod), headbanger_combo (rod), neck_recoil (rod), side_to_side_sway (rod) | 1.0 / 3.0 vs 0.0 / 3.0 | dying1, headbanger_combo | dying1, headbanger_combo | +0.000 / -0.068 (neck_recoil) | +0.00 / +0.02 | 2.6 (2.7) | - |
| alt 100 Hz | +3.07 ±0.00 (oops1) | +6.34 ±0.00 (side_to_side_sway) | -0.17 / +1.85 | dying1, headbanger_combo, neck_recoil, oops1, side_to_side_sway, welcoming2, yeah_nod, chicken_peck (rod), dance2 (rod), dance3 (rod), headbanger_combo (rod), neck_recoil (rod), oops1 (rod), reprimand2 (rod), side_to_side_sway (rod) | 1.0 / 4.0 vs 0.0 / 3.0 | dance2, dance3, dying1 | dance2, dance3, dying1 | -0.029 / -0.206 (dying1) | +0.32 / +0.37 | 5.5 (2.7) | - |

## Matched runs of each schedule against matched u50, daemon scoring (unpaired)

| schedule (matched) | worst head loss [mm] ±SE (move) | worst rod loss [mm] ±SE (move) | mean loss near the shell, head / rod [mm] | significant losses (> 0.3 mm and 2 SE) | contacts H / R vs reference | new contact in every realisation | more contacts | d vel corr median / worst | median d max / mean dev [mm] | held ticks % (ref.) | resting moves worse |
|---|---|---|---|---|---|---|---|---|---|---|---|
| u30 | +3.41 ±0.00 (oops1) | +6.24 ±0.00 (reprimand1) | +0.17 / +0.75 | headbanger_combo, oops1, reprimand1, reprimand2, yeah_nod, chicken_peck (rod), dance2 (rod), dance3 (rod), dying1 (rod), headbanger_combo (rod), reprimand1 (rod), side_to_side_sway (rod) | 0.0 / 3.0 vs 0.0 / 1.0 | headbanger_combo, reprimand2 | headbanger_combo, reprimand2 | +0.015 / -0.013 (curious1) | -0.24 / +0.01 | 2.3 (2.5) | - |
| u60 | +2.85 ±0.00 (side_to_side_sway) | +3.21 ±0.00 (reprimand1) | +0.27 / +0.10 | dying1, oops1, reprimand1, reprimand2, side_to_side_sway, yes1, dying1 (rod), reprimand1 (rod), simple_nod (rod), understanding2 (rod) | 1.0 / 1.0 vs 0.0 / 1.0 | dying1 | dying1 | -0.004 / -0.066 (dying1) | -0.04 / -0.03 | 2.8 (2.5) | - |
| u100 | +1.62 ±0.00 (oops1) | +5.34 ±0.00 (reprimand1) | +0.13 / -0.37 | headbanger_combo, neck_recoil, oops1, reprimand2, reprimand1 (rod), understanding2 (rod) | 0.0 / 1.0 vs 0.0 / 1.0 | reprimand2 | reprimand2 | -0.016 / -0.157 (neck_recoil) | +0.04 / -0.01 | 2.5 (2.5) | - |
| jit | +2.15 ±0.00 (reprimand1) | +6.87 ±0.00 (reprimand1) | -0.01 / -0.12 | dying1, reprimand1, reprimand2, side_to_side_sway, dying1 (rod), neck_recoil (rod), reprimand1 (rod) | 1.0 / 2.0 vs 0.0 / 1.0 | dying1, reprimand2 | dying1, reprimand2 | -0.002 / -0.031 (cheerful1) | -0.09 / +0.00 | 2.6 (2.5) | - |
| alt | +1.49 ±0.00 (reprimand1) | +7.90 ±0.00 (reprimand1) | +0.02 / +0.00 | headbanger_combo, reprimand1, dying1 (rod), reprimand1 (rod), understanding2 (rod) | 0.0 / 3.0 vs 0.0 / 1.0 | dying1, reprimand2 | dying1, reprimand2 | -0.049 / -0.405 (yeah_nod) | -0.08 / +0.00 | 2.7 (2.5) | - |

## Worst cases by move (app scoring; head / rod in mm; loss ± SE; contact shares H / R)

**jit given 60 Hz**

| move | matched head / rod | given head / rod | loss head / rod | contacts matched -> given |
|---|---|---|---|---|
| headbanger_combo | +3.35 / +2.43 | +1.51 / -0.15 | +1.84 ±0.40 / +2.59 ±0.57 | 0.0/0.0 -> 0.0/0.8 |
| dance2 | +0.17 / +1.54 | +0.40 / -0.09 | -0.23 ±0.05 / +1.63 ±0.19 | 0.0/0.0 -> 0.0/0.6 |
| side_to_side_sway | +15.57 / -0.54 | +14.42 / -1.51 | +1.15 ±0.49 / +0.97 ±0.12 | 0.0/1.0 -> 0.0/1.0 |
| dying1 | -0.73 / +0.45 | +0.04 / -0.65 | -0.77 ±0.40 / +1.11 ±0.19 | 1.0/0.0 -> 0.2/1.0 |
| dance3 | +0.31 / +1.53 | +0.55 / +0.49 | -0.24 ±0.04 / +1.03 ±0.21 | 0.0/0.0 -> 0.0/0.0 |

**jit given 50 Hz**

| move | matched head / rod | given head / rod | loss head / rod | contacts matched -> given |
|---|---|---|---|---|
| chicken_peck | +1.80 / +17.40 | +1.82 / +15.86 | -0.02 ±0.06 / +1.54 ±0.08 | 0.0/0.0 -> 0.0/0.0 |
| headbanger_combo | +3.35 / +2.43 | +2.57 / +1.90 | +0.78 ±0.44 / +0.54 ±0.52 | 0.0/0.0 -> 0.0/0.0 |
| oops1 | +5.55 / +6.49 | +4.93 / +6.49 | +0.62 ±0.04 / -0.00 ±0.00 | 0.0/0.0 -> 0.0/0.0 |
| reprimand1 | +3.24 / +5.89 | +2.82 / +5.75 | +0.42 ±0.14 / +0.14 ±0.10 | 0.0/0.0 -> 0.0/0.0 |
| reprimand2 | +10.40 / -0.23 | +10.56 / -0.62 | -0.16 ±0.20 / +0.39 ±0.43 | 0.0/0.2 -> 0.0/1.0 |

**u60 given 50 Hz**

| move | matched head / rod | given head / rod | loss head / rod | contacts matched -> given |
|---|---|---|---|---|
| headbanger_combo | +2.63 / +2.02 | +0.79 / +5.01 | +1.84 ±0.45 / -2.99 ±0.30 | 0.0/0.0 -> 0.0/0.0 |
| dying1 | -1.05 / +0.34 | -2.28 / +0.69 | +1.23 ±0.15 / -0.35 ±0.11 | 1.0/0.0 -> 1.0/0.0 |
| dance2 | +0.24 / +1.37 | -0.87 / +0.90 | +1.11 ±0.06 / +0.47 ±0.13 | 0.0/0.0 -> 1.0/0.0 |
| curious1 | +0.53 / +0.48 | -0.41 / +0.30 | +0.95 ±0.02 / +0.19 ±0.02 | 0.0/0.0 -> 1.0/0.0 |
| helpful1 | +0.11 / +6.69 | -0.70 / +6.69 | +0.81 ±0.10 / +0.00 ±0.00 | 0.2/0.0 -> 1.0/0.0 |

**jit given x0.9**

| move | matched head / rod | given head / rod | loss head / rod | contacts matched -> given |
|---|---|---|---|---|
| oops1 | +5.55 / +6.49 | +2.84 / +6.49 | +2.71 ±0.27 / +0.00 ±0.00 | 0.0/0.0 -> 0.0/0.0 |
| chicken_peck | +1.80 / +17.40 | +1.50 / +16.03 | +0.30 ±0.05 / +1.36 ±0.06 | 0.0/0.0 -> 0.0/0.0 |
| reprimand1 | +3.24 / +5.89 | +1.95 / +7.19 | +1.29 ±0.24 / -1.30 ±0.82 | 0.0/0.0 -> 0.0/0.0 |
| headbanger_combo | +3.35 / +2.43 | +2.14 / +4.10 | +1.21 ±0.57 / -1.66 ±0.88 | 0.0/0.0 -> 0.0/0.0 |
| dance3 | +0.31 / +1.53 | +0.02 / +0.52 | +0.29 ±0.06 / +1.00 ±0.30 | 0.0/0.0 -> 0.2/0.0 |

**jit given x1.1**

| move | matched head / rod | given head / rod | loss head / rod | contacts matched -> given |
|---|---|---|---|---|
| headbanger_combo | +3.35 / +2.43 | +1.29 / +1.56 | +2.06 ±0.45 / +0.88 ±0.69 | 0.0/0.0 -> 0.0/0.0 |
| oops1 | +5.55 / +6.49 | +3.60 / +6.49 | +1.95 ±0.29 / -0.00 ±0.00 | 0.0/0.0 -> 0.0/0.0 |
| dying1 | -0.73 / +0.45 | +0.10 / -1.27 | -0.83 ±0.45 / +1.72 ±1.30 | 1.0/0.0 -> 0.2/0.6 |
| chicken_peck | +1.80 / +17.40 | +2.35 / +16.77 | -0.55 ±0.22 / +0.63 ±0.38 | 0.0/0.0 -> 0.0/0.0 |
| reprimand1 | +3.24 / +5.89 | +2.76 / +6.03 | +0.48 ±0.27 / -0.13 ±0.46 | 0.0/0.0 -> 0.0/0.0 |

**alt given x0.9**

| move | matched head / rod | given head / rod | loss head / rod | contacts matched -> given |
|---|---|---|---|---|
| dying1 | -0.19 / +0.38 | -2.38 / +0.56 | +2.19 ±0.39 / -0.18 ±0.40 | 0.2/0.2 -> 1.0/0.2 |
| neck_recoil | +17.65 / +5.11 | +17.64 / +4.12 | +0.01 ±0.01 / +1.00 ±0.09 | 0.0/0.0 -> 0.0/0.0 |
| reprimand2 | +10.05 / -0.51 | +9.07 / -0.87 | +0.97 ±0.48 / +0.36 ±0.30 | 0.0/0.8 -> 0.0/1.0 |
| welcoming2 | +2.73 / +12.74 | +1.85 / +12.72 | +0.89 ±0.06 / +0.02 ±0.01 | 0.0/0.0 -> 0.0/0.0 |
| curious1 | +0.55 / +0.71 | -0.22 / +0.42 | +0.77 ±0.03 / +0.29 ±0.02 | 0.0/0.0 -> 1.0/0.0 |

**alt given x1.1**

| move | matched head / rod | given head / rod | loss head / rod | contacts matched -> given |
|---|---|---|---|---|
| headbanger_combo | +1.79 / +3.17 | +1.05 / +0.55 | +0.74 ±0.32 / +2.63 ±0.42 | 0.0/0.0 -> 0.0/0.2 |
| welcoming2 | +2.73 / +12.74 | +1.94 / +12.86 | +0.79 ±0.22 / -0.12 ±0.02 | 0.0/0.0 -> 0.0/0.0 |
| neck_recoil | +17.65 / +5.11 | +17.28 / +4.41 | +0.37 ±0.03 / +0.70 ±0.02 | 0.0/0.0 -> 0.0/0.0 |
| reprimand2 | +10.05 / -0.51 | +9.64 / -0.24 | +0.41 ±0.63 / -0.27 ±0.49 | 0.0/0.8 -> 0.0/0.2 |
| side_to_side_sway | +15.68 / -0.99 | +15.35 / -0.45 | +0.33 ±0.09 / -0.55 ±0.13 | 0.0/1.0 -> 0.0/1.0 |

**u50 given x0.9**

| move | matched head / rod | given head / rod | loss head / rod | contacts matched -> given |
|---|---|---|---|---|
| oops1 | +5.07 / +6.44 | +1.91 / +6.44 | +3.16 ±0.29 / -0.00 ±0.00 | 0.0/0.0 -> 0.0/0.0 |
| dying1 | -0.06 / +0.59 | -1.33 / +0.59 | +1.27 ±0.20 / -0.00 ±0.11 | 0.4/0.0 -> 1.0/0.0 |
| headbanger_combo | +3.06 / +2.11 | +1.85 / +4.57 | +1.21 ±0.31 / -2.46 ±0.89 | 0.0/0.0 -> 0.0/0.0 |
| reprimand1 | +1.35 / +7.41 | +0.43 / +7.30 | +0.92 ±0.16 / +0.11 ±0.54 | 0.0/0.0 -> 0.0/0.0 |
| reprimand2 | +10.12 / -0.04 | +10.20 / -0.90 | -0.08 ±0.23 / +0.86 ±0.21 | 0.0/0.4 -> 0.0/1.0 |

**u50 given x1.1**

| move | matched head / rod | given head / rod | loss head / rod | contacts matched -> given |
|---|---|---|---|---|
| oops1 | +5.07 / +6.44 | +3.02 / +6.44 | +2.05 ±0.50 / -0.00 ±0.00 | 0.0/0.0 -> 0.0/0.0 |
| headbanger_combo | +3.06 / +2.11 | +1.51 / +2.11 | +1.55 ±0.43 / +0.00 ±1.02 | 0.0/0.0 -> 0.0/0.2 |
| dying1 | -0.06 / +0.59 | +0.02 / -0.18 | -0.09 ±0.18 / +0.77 ±0.22 | 0.4/0.0 -> 0.4/0.8 |
| reprimand2 | +10.12 / -0.04 | +10.62 / -0.27 | -0.49 ±0.36 / +0.23 ±0.38 | 0.0/0.4 -> 0.0/0.2 |
| fear1 | +0.32 / +3.69 | +0.55 / +3.62 | -0.23 ±0.04 / +0.08 ±0.01 | 0.0/0.0 -> 0.0/0.0 |

**u30 given 50 Hz**

| move | matched head / rod | given head / rod | loss head / rod | contacts matched -> given |
|---|---|---|---|---|
| headbanger_combo | +1.25 / +3.91 | +2.77 / -0.32 | -1.53 ±0.86 / +4.23 ±1.20 | 0.0/0.0 -> 0.0/0.8 |
| dance2 | +0.24 / +0.38 | +0.52 / -1.82 | -0.28 ±0.14 / +2.20 ±0.22 | 0.0/0.2 -> 0.0/1.0 |
| oops1 | +1.97 / +6.46 | +8.68 / +4.33 | -6.70 ±0.22 / +2.13 ±0.33 | 0.0/0.0 -> 0.0/0.0 |
| dance3 | +0.29 / +0.93 | +0.53 / -1.19 | -0.24 ±0.05 / +2.12 ±0.36 | 0.0/0.0 -> 0.0/1.0 |
| side_to_side_sway | +15.73 / -1.78 | +13.83 / -2.09 | +1.89 ±0.24 / +0.31 ±0.13 | 0.0/1.0 -> 0.0/1.0 |

## Matched u50: request without filter and filtered run (means over realisations, app scoring)

| move | request: contact shares H / R, head / rod [mm] | filtered: head / rod [mm], contact shares H / R |
|---|---|---|
| cheerful1 | 0.0 / 0.0, +30.02 / +6.29 | +30.22 / +6.41, 0.0 / 0.0 |
| chicken_peck | 1.0 / 0.0, -0.79 / +16.58 | +1.72 / +15.87, 0.0 / 0.0 |
| curious1 | 1.0 / 0.0, -0.47 / +0.28 | +0.57 / +0.47, 0.0 / 0.0 |
| dance2 | 1.0 / 1.0, -13.64 / -7.39 | +0.25 / +1.50, 0.0 / 0.0 |
| dance3 | 1.0 / 1.0, -14.90 / -7.96 | +0.36 / +1.31, 0.0 / 0.0 |
| dying1 | 1.0 / 0.0, -54.99 / +3.35 | -0.06 / +0.59, 0.4 / 0.0 |
| fear1 | 1.0 / 0.0, -8.96 / +3.59 | +0.32 / +3.69, 0.0 / 0.0 |
| headbanger_combo | 1.0 / 1.0, -9.26 / -0.46 | +3.06 / +2.11, 0.0 / 0.0 |
| helpful1 | 1.0 / 0.0, -16.61 / +6.70 | +0.29 / +6.70, 0.0 / 0.0 |
| laughing2 | 0.0 / 0.0, +11.48 / +6.76 | +11.47 / +6.76, 0.0 / 0.0 |
| lonely1 | 1.0 / 0.0, -14.88 / +10.43 | +0.30 / +8.26, 0.0 / 0.0 |
| mini-deep-sleep | 1.0 / 0.0, -9.09 / +9.85 | -9.13 / +9.91, 1.0 / 0.0 |
| neck_recoil | 0.0 / 0.0, +17.88 / +4.17 | +17.45 / +3.83, 0.0 / 0.0 |
| no1 | 0.0 / 0.0, +10.59 / +10.64 | +10.59 / +10.64, 0.0 / 0.0 |
| oops1 | 1.0 / 0.0, -5.86 / +6.44 | +5.07 / +6.44, 0.0 / 0.0 |
| reprimand1 | 1.0 / 0.0, -0.90 / +2.75 | +1.35 / +7.41, 0.0 / 0.0 |
| reprimand2 | 0.0 / 1.0, +9.08 / -7.96 | +10.12 / -0.04, 0.0 / 0.4 |
| side_peekaboo | 1.0 / 0.0, -11.47 / +7.11 | +0.66 / +7.12, 0.0 / 0.0 |
| side_to_side_sway | 0.0 / 1.0, +14.85 / -7.31 | +15.45 / -0.68, 0.0 / 1.0 |
| simple_nod | 0.0 / 0.0, +2.68 / +5.81 | +3.00 / +6.25, 0.0 / 0.0 |
| sleep | 1.0 / 0.0, -8.88 / +10.10 | -7.62 / +10.17, 1.0 / 0.0 |
| thoughtful2 | 0.0 / 0.0, +3.88 / +8.66 | +3.88 / +8.66, 0.0 / 0.0 |
| toc-toc-toc | 1.0 / 0.0, -8.97 / +9.84 | -8.62 / +9.91, 1.0 / 0.0 |
| understanding2 | 0.0 / 0.0, +20.70 / +3.72 | +20.70 / +3.88, 0.0 / 0.0 |
| waiting | 1.0 / 0.0, -8.39 / +9.70 | -8.21 / +9.76, 1.0 / 0.0 |
| welcoming2 | 0.0 / 0.0, +0.89 / +12.66 | +1.83 / +12.69, 0.0 / 0.0 |
| yeah_nod | 0.0 / 0.0, +10.89 / +15.37 | +10.28 / +15.23, 0.0 / 0.0 |
| yes1 | 0.0 / 0.0, +27.21 / +13.38 | +27.22 / +13.38, 0.0 / 0.0 |

## Matched jit: request without filter and filtered run (means over realisations, app scoring)

| move | request: contact shares H / R, head / rod [mm] | filtered: head / rod [mm], contact shares H / R |
|---|---|---|
| cheerful1 | 0.0 / 0.0, +30.55 / +6.14 | +30.71 / +6.43, 0.0 / 0.0 |
| chicken_peck | 1.0 / 0.0, -0.86 / +16.58 | +1.80 / +17.40, 0.0 / 0.0 |
| curious1 | 1.0 / 0.0, -0.46 / +0.28 | +0.45 / +0.45, 0.0 / 0.0 |
| dance2 | 1.0 / 1.0, -13.72 / -7.35 | +0.17 / +1.54, 0.0 / 0.0 |
| dance3 | 1.0 / 1.0, -14.90 / -7.95 | +0.31 / +1.53, 0.0 / 0.0 |
| dying1 | 1.0 / 0.0, -55.02 / +3.15 | -0.73 / +0.45, 1.0 / 0.0 |
| fear1 | 1.0 / 0.0, -8.93 / +3.61 | +0.34 / +3.69, 0.0 / 0.0 |
| headbanger_combo | 1.0 / 1.0, -9.00 / -0.51 | +3.35 / +2.43, 0.0 / 0.0 |
| helpful1 | 1.0 / 0.0, -16.62 / +6.69 | +0.11 / +6.69, 0.0 / 0.0 |
| laughing2 | 0.0 / 0.0, +11.53 / +6.75 | +11.52 / +6.75, 0.0 / 0.0 |
| lonely1 | 1.0 / 0.0, -14.88 / +10.43 | +0.29 / +8.26, 0.0 / 0.0 |
| mini-deep-sleep | 1.0 / 0.0, -9.09 / +9.86 | -9.12 / +9.95, 1.0 / 0.0 |
| neck_recoil | 0.0 / 0.0, +17.88 / +4.12 | +17.45 / +3.76, 0.0 / 0.0 |
| no1 | 0.0 / 0.0, +10.56 / +10.64 | +10.56 / +10.64, 0.0 / 0.0 |
| oops1 | 1.0 / 0.0, -5.82 / +6.49 | +5.55 / +6.49, 0.0 / 0.0 |
| reprimand1 | 1.0 / 0.0, -0.86 / +2.59 | +3.24 / +5.89, 0.0 / 0.0 |
| reprimand2 | 0.0 / 1.0, +9.07 / -7.97 | +10.40 / -0.23, 0.0 / 0.2 |
| side_peekaboo | 1.0 / 0.0, -11.46 / +7.10 | +0.62 / +7.12, 0.0 / 0.0 |
| side_to_side_sway | 0.0 / 1.0, +14.85 / -7.32 | +15.57 / -0.54, 0.0 / 1.0 |
| simple_nod | 0.0 / 0.0, +2.65 / +5.79 | +2.89 / +6.14, 0.0 / 0.0 |
| sleep | 1.0 / 0.0, -8.88 / +10.10 | -7.77 / +10.16, 1.0 / 0.0 |
| thoughtful2 | 0.0 / 0.0, +3.89 / +8.66 | +3.89 / +8.66, 0.0 / 0.0 |
| toc-toc-toc | 1.0 / 0.0, -8.97 / +9.84 | -8.61 / +9.92, 1.0 / 0.0 |
| understanding2 | 0.0 / 0.0, +20.71 / +3.83 | +20.71 / +4.06, 0.0 / 0.0 |
| waiting | 1.0 / 0.0, -8.39 / +9.70 | -8.21 / +9.76, 1.0 / 0.0 |
| welcoming2 | 0.0 / 0.0, +0.90 / +12.67 | +2.11 / +12.70, 0.0 / 0.0 |
| yeah_nod | 0.0 / 0.0, +10.88 / +15.30 | +10.24 / +15.18, 0.0 / 0.0 |
| yes1 | 0.0 / 0.0, +27.21 / +13.39 | +27.23 / +13.39, 0.0 / 0.0 |

## Step cost (Mac, single process, nothing else of this experiment running; arm64 Darwin 25.6.0, commit afbe52a)

| schedule | given [Hz] | ticks | Rust cost p50 / p99 / max [us] | Python call p99 [us] | shortest interval [ms] |
|---|---|---|---|---|---|
| u30 | 30 | 6778 | 156 / 612 / 1190 | 613 | 33.3 |
| u50 | 50 | 11311 | 222 / 826 / 1864 | 828 | 20.0 |
| u60 | 60 | 13578 | 239 / 880 / 2106 | 882 | 16.7 |
| u100 | 100 | 22637 | 390 / 1301 / 5512 | 1303 | 10.0 |
| jit | 48.454 | 11052 | 221 / 805 / 7569 | 806 | 19.3 |
| jit | 60 | 11052 | 245 / 878 / 1802 | 880 | 19.3 |
| alt | 50 | 11334 | 219 / 828 / 1739 | 829 | 10.0 |
| u50 | 100 | 11311 | 411 / 1533 / 3076 | 1534 | 20.0 |
| u100 | 50 | 22637 | 199 / 758 / 2684 | 760 | 10.0 |

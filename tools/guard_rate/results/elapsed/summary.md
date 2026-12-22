# Elapsed-time gate (#33)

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

## main: 7 moves

350 pairs (moves x schedules x realisations), machines linux-aarch64, linux-x86_64; each move ran on one machine.

### 1. Contacts

**New: 30** (in the elapsed run, not in its control); **resolved: 52** (in the control, not in the elapsed run). Values: the minimum head-rule or rod value [mm], < 0 a contact.

| schedule | new head | new rod | resolved head | resolved rod | contacts elapsed (head/rod) | contacts control (head/rod) |
|---|---|---|---|---|---|---|
| cold | 0 | 1 | 0 | 3 | 10/10 | 10/12 |
| switch | 0 | 4 | 11 | 3 | 2/8 | 13/7 |
| alt | 2 | 2 | 0 | 3 | 4/9 | 2/10 |
| jit | 0 | 1 | 0 | 2 | 5/8 | 5/9 |
| u30 | 2 | 5 | 0 | 3 | 3/13 | 1/11 |
| u50 | 0 | 2 | 0 | 0 | 2/9 | 2/7 |
| u60 | 1 | 1 | 3 | 1 | 4/9 | 6/9 |
| u100 | 2 | 6 | 0 | 0 | 4/9 | 2/3 |
| stall | 0 | 1 | 10 | 2 | 0/8 | 10/9 |
| burst | 0 | 0 | 5 | 6 | 3/7 | 8/13 |

New contacts:

| move | schedule | realisation | channel | elapsed 400 Hz | control 400 Hz | elapsed 800 Hz | control 800 Hz | 1 nm: elapsed / control in contact (of 4) |
|---|---|---|---|---|---|---|---|---|
| dance2 | u30 | 1 | rod | -0.00 | +0.63 | -0.23 | +0.56 | 4 / 0 |
| dying1 | alt | 2 | head | -1.90 | +0.23 | -1.90 | +0.23 | 4 / 2 |
| dying1 | alt | 3 | head | -0.48 | +0.06 | -0.51 | +0.06 | 4 / 0 |
| dying1 | alt | 3 | rod | -0.38 | +0.64 | -0.89 | +0.52 | 4 / 0 |
| dying1 | u100 | 0 | head | -0.23 | +0.28 | -0.25 | +0.28 | 4 / 0 |
| dying1 | u30 | 0 | head | -0.00 | +0.09 | +0.01 | +0.09 | 4 / 0 |
| dying1 | u30 | 1 | rod | -0.16 | +0.18 | -0.45 | -1.40 | 4 / 0 |
| dying1 | u30 | 4 | head | -0.03 | +0.22 | -0.02 | +0.22 | 4 / 0 |
| helpful1 | u100 | 4 | head | -0.00 | +0.24 | +0.01 | +0.24 | 4 / 0 |
| helpful1 | u60 | 0 | head | -0.08 | +0.23 | -0.08 | +0.24 | 4 / 0 |
| reprimand2 | alt | 1 | rod | -2.06 | +0.09 | -2.36 | +0.09 | 1 / 2 |
| reprimand2 | cold | 1 | rod | -1.12 | +0.03 | -1.12 | -0.01 | 3 / 3 |
| reprimand2 | jit | 1 | rod | -1.48 | +0.02 | -1.53 | +0.01 | 4 / 3 |
| reprimand2 | stall | 3 | rod | -0.57 | +0.01 | -0.59 | +0.01 | 4 / 2 |
| reprimand2 | switch | 1 | rod | -0.83 | +0.10 | -0.85 | +0.10 | 2 / 1 |
| reprimand2 | switch | 2 | rod | -0.25 | +0.00 | -0.31 | +0.00 | 4 / 1 |
| reprimand2 | u100 | 1 | rod | -2.12 | +0.12 | -2.19 | +0.12 | 4 / 2 |
| reprimand2 | u100 | 3 | rod | -0.94 | +0.10 | -0.94 | +0.10 | 4 / 2 |
| reprimand2 | u30 | 0 | rod | -0.32 | +0.00 | -0.40 | +0.00 | 2 / 4 |
| reprimand2 | u30 | 1 | rod | -0.49 | +0.01 | -0.49 | +0.01 | 2 / 2 |
| reprimand2 | u30 | 4 | rod | -0.49 | +0.04 | -0.47 | +0.04 | 3 / 3 |
| reprimand2 | u50 | 0 | rod | -0.03 | +0.06 | -0.04 | +0.06 | 1 / 1 |
| reprimand2 | u50 | 4 | rod | -1.19 | +0.05 | -1.20 | +0.05 | 1 / 1 |
| reprimand2 | u60 | 0 | rod | -0.06 | +0.11 | -0.15 | +0.11 | 4 / 1 |
| side_to_side_sway | switch | 2 | rod | -1.37 | +0.12 | -1.38 | -0.03 | 4 / 0 |
| side_to_side_sway | switch | 3 | rod | -1.46 | +0.04 | -1.48 | -0.09 | 4 / 0 |
| side_to_side_sway | u100 | 1 | rod | -0.58 | +0.06 | -0.81 | -0.01 | 4 / 0 |
| side_to_side_sway | u100 | 2 | rod | -0.50 | +0.14 | -0.68 | -0.07 | 4 / 0 |
| side_to_side_sway | u100 | 3 | rod | -0.66 | +0.11 | -0.75 | -0.07 | 4 / 0 |
| side_to_side_sway | u100 | 4 | rod | -0.73 | +0.04 | -0.74 | -0.04 | 4 / 0 |

Resolved contacts:

| move | schedule | realisation | channel | elapsed 400 Hz | control 400 Hz | elapsed 800 Hz | control 800 Hz |
|---|---|---|---|---|---|---|---|
| dance2 | burst | 0 | head | +0.28 | -1.50 | +0.28 | -1.54 |
| dance2 | burst | 1 | head | +0.23 | -0.27 | +0.23 | -0.29 |
| dance2 | burst | 2 | head | +0.22 | -1.04 | +0.23 | -1.08 |
| dance2 | burst | 3 | head | +0.30 | -0.69 | +0.29 | -0.74 |
| dance2 | burst | 4 | head | +0.26 | -0.77 | +0.25 | -0.83 |
| dance2 | switch | 2 | head | +0.13 | -0.38 | +0.15 | -0.43 |
| dance2 | switch | 3 | head | +0.06 | -0.15 | +0.05 | -0.16 |
| dance2 | switch | 4 | head | +0.11 | -0.44 | +0.05 | -0.45 |
| dance2 | u30 | 4 | rod | +0.34 | -0.15 | +0.27 | -0.17 |
| dying1 | alt | 2 | rod | +0.49 | -5.10 | +0.27 | -7.95 |
| dying1 | burst | 1 | rod | +0.31 | -0.38 | +0.13 | -0.42 |
| dying1 | burst | 2 | rod | +0.23 | -0.18 | +0.18 | -0.26 |
| dying1 | burst | 3 | rod | +0.36 | -0.50 | +0.24 | -0.70 |
| dying1 | cold | 1 | rod | +0.87 | -0.93 | +0.12 | -1.87 |
| dying1 | cold | 4 | rod | +1.93 | -0.29 | +1.93 | -1.09 |
| dying1 | stall | 0 | head | +0.27 | -0.28 | +0.27 | -0.28 |
| dying1 | stall | 1 | head | +0.29 | -0.18 | +0.29 | -0.20 |
| dying1 | stall | 2 | head | +0.12 | -0.30 | -0.08 | -0.29 |
| dying1 | stall | 3 | head | +0.23 | -0.70 | +0.23 | -0.70 |
| dying1 | stall | 4 | head | +0.27 | -0.10 | +0.27 | -0.09 |
| dying1 | switch | 2 | head | +0.19 | -0.30 | +0.28 | -0.28 |
| dying1 | switch | 3 | head | +0.23 | -0.35 | +0.23 | -0.35 |
| dying1 | switch | 4 | head | +0.04 | -0.11 | +0.03 | -0.10 |
| dying1 | switch | 4 | rod | +1.04 | -0.04 | +0.99 | -0.10 |
| dying1 | u30 | 4 | rod | +0.48 | -0.23 | +0.34 | -1.13 |
| dying1 | u60 | 2 | head | +0.08 | -0.49 | +0.09 | -0.58 |
| dying1 | u60 | 3 | head | +0.06 | -0.10 | +0.06 | -0.08 |
| helpful1 | stall | 0 | head | +0.28 | -0.03 | +0.28 | -0.02 |
| helpful1 | stall | 1 | head | +0.26 | -0.05 | +0.26 | -0.03 |
| helpful1 | stall | 2 | head | +0.29 | -0.04 | +0.29 | -0.03 |
| helpful1 | stall | 3 | head | +0.30 | -0.08 | +0.30 | -0.07 |
| helpful1 | stall | 4 | head | +0.30 | -0.07 | +0.30 | -0.07 |
| helpful1 | switch | 0 | head | +0.27 | -0.13 | +0.27 | -0.12 |
| helpful1 | switch | 1 | head | +0.21 | -0.19 | +0.21 | -0.17 |
| helpful1 | switch | 2 | head | +0.25 | -0.18 | +0.26 | -0.23 |
| helpful1 | switch | 3 | head | +0.28 | -0.15 | +0.29 | -0.14 |
| helpful1 | switch | 4 | head | +0.28 | -0.25 | +0.28 | -0.25 |
| helpful1 | u60 | 1 | head | +0.28 | -0.03 | +0.28 | -0.04 |
| reprimand2 | alt | 2 | rod | +0.03 | -0.68 | +0.03 | -0.74 |
| reprimand2 | alt | 4 | rod | +0.08 | -1.03 | +0.08 | -1.07 |
| reprimand2 | burst | 0 | rod | +0.14 | -2.44 | +0.14 | -2.53 |
| reprimand2 | burst | 1 | rod | +0.10 | -4.42 | +0.10 | -4.48 |
| reprimand2 | burst | 2 | rod | +0.03 | -2.91 | +0.03 | -2.98 |
| reprimand2 | cold | 2 | rod | +0.05 | -0.83 | +0.05 | -0.84 |
| reprimand2 | jit | 2 | rod | +0.17 | -0.33 | +0.17 | -0.42 |
| reprimand2 | jit | 3 | rod | +0.19 | -0.51 | +0.19 | -0.54 |
| reprimand2 | stall | 1 | rod | +0.21 | -0.48 | +0.21 | -0.54 |
| reprimand2 | stall | 4 | rod | +0.18 | -1.54 | +0.18 | -1.57 |
| reprimand2 | switch | 0 | rod | +0.12 | -0.06 | +0.12 | -0.07 |
| reprimand2 | switch | 4 | rod | +0.14 | -0.79 | +0.14 | -0.79 |
| reprimand2 | u30 | 3 | rod | +0.16 | -1.37 | +0.03 | -1.40 |
| reprimand2 | u60 | 4 | rod | +0.15 | -0.57 | +0.13 | -0.64 |

### 2. Clearance loss near the shell

Loss = control - elapsed [mm] (> 0: the elapsed run is closer). Near the shell: the control's minimum below 2.0 mm in at least one realisation. Mean over the near moves and their realisations; in brackets the number of moves; worst: the move with the largest mean loss (its SD over realisations).

| schedule | head mean loss | head worst move | rod mean loss | rod worst move |
|---|---|---|---|---|
| cold | -0.162 (5) | helpful1 -0.00 (SD 0.04) | -0.761 (6) | dance2 +0.06 (SD 0.09) |
| switch | +0.050 (5) | headbanger_combo +0.90 (SD 2.34) | +0.211 (6) | side_to_side_sway +0.92 (SD 0.57) |
| alt | +0.165 (4) | dying1 +0.64 (SD 1.19) | -0.095 (6) | side_to_side_sway +0.38 (SD 0.30) |
| jit | -0.069 (4) | dying1 +0.01 (SD 0.83) | +0.119 (6) | side_to_side_sway +0.63 (SD 0.22) |
| u30 | -0.026 (5) | dying1 +0.58 (SD 1.04) | +0.270 (6) | headbanger_combo +1.16 (SD 2.77) |
| u50 | +0.000 (4) | dying1 +0.00 (SD 0.00) | +0.062 (6) | reprimand2 +0.37 (SD 0.52) |
| u60 | +0.206 (5) | headbanger_combo +1.11 (SD 1.54) | -0.260 (6) | dance2 +0.07 (SD 0.28) |
| u100 | -0.110 (5) | dying1 +0.17 (SD 0.31) | +0.330 (6) | reprimand2 +0.85 (SD 0.88) |
| stall | -0.303 (4) | dance2 -0.14 (SD 0.08) | +0.122 (6) | headbanger_combo +0.84 (SD 1.69) |
| burst | -0.441 (5) | dying1 +0.18 (SD 0.12) | -0.610 (6) | curious1 +0.02 (SD 0.07) |

### 3. Output steps against the limits in real speed

Largest step / limit (the larger of 1.2 x the request's speed over 0.5 s and the release speed, times the interval up to 0.1 s). For the control the same real-time limit is shown for information: it limits per call, not per second.

| schedule | elapsed max ratio | control max ratio |
|---|---|---|
| cold | 1.0000 | 1.00 |
| switch | 1.0000 | 1.77 |
| alt | 1.0000 | 3.00 |
| jit | 1.0000 | 1.12 |
| u30 | 1.0000 | 1.00 |
| u50 | 1.0000 | 1.00 |
| u60 | 1.0000 | 1.00 |
| u100 | 1.0000 | 1.00 |
| stall | 1.0000 | 5.46 |
| burst | 1.0000 | 11.14 |

Elapsed runs above the limit: 0

### 4. Motion

Per schedule, over the moves: median and worst mean paired worsening (elapsed - control; velocity correlation: lower is worse, deviation: higher is worse).

| schedule | vel. corr. median | vel. corr. worst | mean deviation median [mm] | worst [mm] |
|---|---|---|---|---|
| cold | +0.0000 | +0.125 | -0.001 | +2.56 |
| switch | -0.0012 | +0.018 | -0.149 | +0.34 |
| alt | -0.0229 | +0.021 | -0.028 | +0.71 |
| jit | +0.0048 | +0.010 | -0.052 | +0.02 |
| u30 | +0.0013 | +0.014 | +0.001 | +0.12 |
| u50 | +0.0000 | +0.007 | -0.000 | +0.18 |
| u60 | -0.0090 | +0.003 | -0.050 | +0.06 |
| u100 | +0.0068 | +0.059 | +0.011 | +2.03 |
| stall | +0.0004 | +0.064 | +0.002 | +0.15 |
| burst | -0.1234 | -0.001 | +0.002 | +0.19 |

Worse beyond the spread: 17
- curious1 u100 vel_corr: worse by 0.011 (paired SE 0.002, control SD 0.004)
- curious1 u100 dev_mean_mm: worse by 0.038 (paired SE 0.005, control SD 0.009)
- dying1 u100 vel_corr: worse by 0.014 (paired SE 0.004, control SD 0.008)
- dying1 u100 dev_mean_mm: worse by 0.495 (paired SE 0.054, control SD 0.071)
- headbanger_combo stall vel_corr: worse by 0.064 (paired SE 0.012, control SD 0.020)
- headbanger_combo u100 vel_corr: worse by 0.059 (paired SE 0.016, control SD 0.032)
- headbanger_combo u100 dev_mean_mm: worse by 2.032 (paired SE 0.340, control SD 0.564)
- helpful1 alt dev_mean_mm: worse by 0.027 (paired SE 0.004, control SD 0.010)
- helpful1 cold dev_mean_mm: worse by 0.012 (paired SE 0.004, control SD 0.009)
- helpful1 stall vel_corr: worse by 0.040 (paired SE 0.008, control SD 0.003)
- helpful1 switch vel_corr: worse by 0.007 (paired SE 0.003, control SD 0.005)
- helpful1 switch dev_mean_mm: worse by 0.026 (paired SE 0.002, control SD 0.007)
- reprimand2 switch vel_corr: worse by 0.018 (paired SE 0.007, control SD 0.013)
- reprimand2 u50 dev_mean_mm: worse by 0.177 (paired SE 0.074, control SD 0.172)
- side_to_side_sway burst dev_mean_mm: worse by 0.079 (paired SE 0.029, control SD 0.031)
- side_to_side_sway jit vel_corr: worse by 0.006 (paired SE 0.002, control SD 0.004)
- side_to_side_sway u30 vel_corr: worse by 0.011 (paired SE 0.001, control SD 0.002)

### 5. Contacts in both runs, deeper in the elapsed one by over 0.3 mm: 31
- dying1 alt #4 head: elapsed -1.46, control -0.05
- dying1 burst #2 head: elapsed -0.72, control -0.40
- dying1 jit #0 head: elapsed -0.65, control -0.00
- dying1 jit #2 head: elapsed -1.65, control -0.88
- dying1 switch #1 head: elapsed -1.51, control -1.02
- dying1 u100 #3 head: elapsed -1.27, control -0.84
- dying1 u30 #2 head: elapsed -2.45, control -0.01
- dying1 u30 #2 rod: elapsed -1.12, control -0.13
- dying1 u30 #3 rod: elapsed -1.53, control -0.53
- dying1 u60 #1 head: elapsed -1.74, control -1.26
- reprimand2 alt #0 rod: elapsed -1.61, control -0.29
- reprimand2 cold #3 rod: elapsed -0.86, control -0.32
- reprimand2 stall #0 rod: elapsed -2.20, control -1.52
- reprimand2 u100 #0 rod: elapsed -0.62, control -0.15
- reprimand2 u100 #4 rod: elapsed -0.63, control -0.03
- reprimand2 u50 #1 rod: elapsed -0.60, control -0.14
- reprimand2 u60 #1 rod: elapsed -0.76, control -0.07
- side_to_side_sway alt #2 rod: elapsed -1.26, control -0.67
- side_to_side_sway alt #3 rod: elapsed -1.28, control -0.56
- side_to_side_sway alt #4 rod: elapsed -1.13, control -0.71
- side_to_side_sway jit #0 rod: elapsed -1.30, control -0.53
- side_to_side_sway jit #1 rod: elapsed -1.15, control -0.83
- side_to_side_sway jit #2 rod: elapsed -1.31, control -0.56
- side_to_side_sway jit #3 rod: elapsed -1.11, control -0.61
- side_to_side_sway jit #4 rod: elapsed -1.13, control -0.31
- side_to_side_sway stall #1 rod: elapsed -0.84, control -0.52
- side_to_side_sway stall #2 rod: elapsed -0.79, control -0.33
- side_to_side_sway stall #3 rod: elapsed -0.73, control -0.36
- side_to_side_sway switch #1 rod: elapsed -1.24, control -0.39
- side_to_side_sway switch #4 rod: elapsed -1.35, control -0.79
- side_to_side_sway u100 #0 rod: elapsed -0.53, control -0.02

Runs with failure flags (budget, error, latch, no output): 0

### Switch against stationary runs

Contacts summed over the realisations (head/rod), per move.

| move | elapsed | control (mean rate) | 50 Hz | 60 Hz | 46 Hz |
|---|---|---|---|---|---|
| curious1 | 0/0 | 0/0 | 0/0 | 0/0 | 0/0 |
| dance2 | 0/0 | 3/0 | 0/0 | 0/0 | 0/0 |
| dying1 | 2/0 | 5/1 | 2/0 | 5/0 | 3/3 |
| headbanger_combo | 0/0 | 0/0 | 0/0 | 0/0 | 0/0 |
| helpful1 | 0/0 | 5/0 | 0/0 | 1/0 | 0/0 |
| reprimand2 | 0/3 | 0/3 | 0/2 | 0/4 | 0/2 |
| side_to_side_sway | 0/5 | 0/3 | 0/5 | 0/5 | 0/5 |
## wide: 28 moves

840 pairs (moves x schedules x realisations), machines linux-aarch64, linux-x86_64; each move ran on one machine.

### 1. Contacts

**New: 24** (in the elapsed run, not in its control); **resolved: 11** (in the control, not in the elapsed run). Values: the minimum head-rule or rod value [mm], < 0 a contact.

| schedule | new head | new rod | resolved head | resolved rod | contacts elapsed (head/rod) | contacts control (head/rod) |
|---|---|---|---|---|---|---|
| u30 | 2 | 5 | 0 | 3 | 3/13 | 1/11 |
| u50 | 0 | 2 | 0 | 0 | 2/9 | 2/7 |
| u60 | 1 | 1 | 3 | 1 | 4/9 | 6/9 |
| u100 | 2 | 6 | 0 | 0 | 4/9 | 2/3 |
| jit | 0 | 1 | 0 | 2 | 5/8 | 5/9 |
| altfull | 3 | 1 | 0 | 2 | 4/9 | 1/10 |

New contacts:

| move | schedule | realisation | channel | elapsed 400 Hz | control 400 Hz | elapsed 800 Hz | control 800 Hz | 1 nm: elapsed / control in contact (of 4) |
|---|---|---|---|---|---|---|---|---|
| dance2 | u30 | 1 | rod | -0.00 | +0.63 | -0.23 | +0.56 | 4 / 0 |
| dying1 | altfull | 0 | head | -0.42 | +0.04 | -0.42 | +0.04 | 4 / 2 |
| dying1 | altfull | 2 | head | -2.42 | +0.11 | -2.49 | +0.10 | 4 / 0 |
| dying1 | altfull | 4 | head | -2.09 | +0.04 | -2.09 | +0.03 | 4 / 0 |
| dying1 | altfull | 4 | rod | -0.68 | +0.37 | -0.87 | +0.33 | 4 / 0 |
| dying1 | u100 | 0 | head | -0.23 | +0.28 | -0.25 | +0.28 | 4 / 0 |
| dying1 | u30 | 0 | head | -0.00 | +0.09 | +0.01 | +0.09 | 4 / 0 |
| dying1 | u30 | 1 | rod | -0.16 | +0.18 | -0.45 | -1.40 | 4 / 0 |
| dying1 | u30 | 4 | head | -0.03 | +0.22 | -0.02 | +0.22 | 4 / 0 |
| helpful1 | u100 | 4 | head | -0.00 | +0.24 | +0.01 | +0.24 | 4 / 0 |
| helpful1 | u60 | 0 | head | -0.08 | +0.23 | -0.08 | +0.24 | 4 / 0 |
| reprimand2 | jit | 1 | rod | -1.48 | +0.02 | -1.53 | +0.01 | 4 / 3 |
| reprimand2 | u100 | 1 | rod | -2.12 | +0.12 | -2.19 | +0.12 | 4 / 2 |
| reprimand2 | u100 | 3 | rod | -0.94 | +0.10 | -0.94 | +0.10 | 4 / 2 |
| reprimand2 | u30 | 0 | rod | -0.32 | +0.00 | -0.40 | +0.00 | 2 / 4 |
| reprimand2 | u30 | 1 | rod | -0.49 | +0.01 | -0.49 | +0.01 | 2 / 2 |
| reprimand2 | u30 | 4 | rod | -0.49 | +0.04 | -0.47 | +0.04 | 3 / 3 |
| reprimand2 | u50 | 0 | rod | -0.03 | +0.06 | -0.04 | +0.06 | 1 / 1 |
| reprimand2 | u50 | 4 | rod | -1.19 | +0.05 | -1.20 | +0.05 | 1 / 1 |
| reprimand2 | u60 | 0 | rod | -0.06 | +0.11 | -0.15 | +0.11 | 4 / 1 |
| side_to_side_sway | u100 | 1 | rod | -0.58 | +0.06 | -0.81 | -0.01 | 4 / 0 |
| side_to_side_sway | u100 | 2 | rod | -0.50 | +0.14 | -0.68 | -0.07 | 4 / 0 |
| side_to_side_sway | u100 | 3 | rod | -0.66 | +0.11 | -0.75 | -0.07 | 4 / 0 |
| side_to_side_sway | u100 | 4 | rod | -0.73 | +0.04 | -0.74 | -0.04 | 4 / 0 |

Resolved contacts:

| move | schedule | realisation | channel | elapsed 400 Hz | control 400 Hz | elapsed 800 Hz | control 800 Hz |
|---|---|---|---|---|---|---|---|
| dance2 | u30 | 4 | rod | +0.34 | -0.15 | +0.27 | -0.17 |
| dying1 | altfull | 0 | rod | +0.37 | -0.44 | +0.25 | -0.85 |
| dying1 | u30 | 4 | rod | +0.48 | -0.23 | +0.34 | -1.13 |
| dying1 | u60 | 2 | head | +0.08 | -0.49 | +0.09 | -0.58 |
| dying1 | u60 | 3 | head | +0.06 | -0.10 | +0.06 | -0.08 |
| helpful1 | u60 | 1 | head | +0.28 | -0.03 | +0.28 | -0.04 |
| reprimand2 | altfull | 3 | rod | +0.17 | -1.86 | +0.17 | -1.87 |
| reprimand2 | jit | 2 | rod | +0.17 | -0.33 | +0.17 | -0.42 |
| reprimand2 | jit | 3 | rod | +0.19 | -0.51 | +0.19 | -0.54 |
| reprimand2 | u30 | 3 | rod | +0.16 | -1.37 | +0.03 | -1.40 |
| reprimand2 | u60 | 4 | rod | +0.15 | -0.57 | +0.13 | -0.64 |

### 2. Clearance loss near the shell

Loss = control - elapsed [mm] (> 0: the elapsed run is closer). Near the shell: the control's minimum below 2.0 mm in at least one realisation. Mean over the near moves and their realisations; in brackets the number of moves; worst: the move with the largest mean loss (its SD over realisations).

| schedule | head mean loss | head worst move | rod mean loss | rod worst move |
|---|---|---|---|---|
| u30 | -0.402 (12) | dying1 +0.58 (SD 1.04) | +0.300 (7) | headbanger_combo +1.16 (SD 2.77) |
| u50 | +0.000 (11) | dying1 +0.00 (SD 0.00) | +0.053 (7) | reprimand2 +0.37 (SD 0.52) |
| u60 | -0.133 (13) | headbanger_combo +1.11 (SD 1.54) | -0.212 (7) | dance3 +0.07 (SD 0.46) |
| u100 | -0.253 (13) | dying1 +0.17 (SD 0.31) | +0.433 (7) | dance3 +1.05 (SD 0.12) |
| jit | +0.100 (11) | reprimand1 +0.98 (SD 1.80) | +0.116 (7) | side_to_side_sway +0.63 (SD 0.22) |
| altfull | -0.064 (12) | dying1 +1.29 (SD 1.05) | +0.271 (6) | dance3 +0.55 (SD 0.30) |

### 3. Output steps against the limits in real speed

Largest step / limit (the larger of 1.2 x the request's speed over 0.5 s and the release speed, times the interval up to 0.1 s). For the control the same real-time limit is shown for information: it limits per call, not per second.

| schedule | elapsed max ratio | control max ratio |
|---|---|---|
| u30 | 1.0000 | 1.00 |
| u50 | 1.0000 | 1.00 |
| u60 | 1.0000 | 1.00 |
| u100 | 1.0000 | 1.00 |
| jit | 1.0000 | 1.12 |
| altfull | 1.0000 | 3.00 |

Elapsed runs above the limit: 0

### 4. Motion

Per schedule, over the moves: median and worst mean paired worsening (elapsed - control; velocity correlation: lower is worse, deviation: higher is worse).

| schedule | vel. corr. median | vel. corr. worst | mean deviation median [mm] | worst [mm] |
|---|---|---|---|---|
| u30 | +0.0000 | +0.025 | +0.000 | +0.12 |
| u50 | +0.0000 | +0.007 | -0.000 | +0.18 |
| u60 | +0.0000 | +0.038 | +0.001 | +1.77 |
| u100 | +0.0000 | +0.087 | +0.003 | +2.03 |
| jit | -0.0000 | +0.010 | -0.008 | +0.03 |
| altfull | -0.0174 | +0.120 | +0.000 | +0.25 |

Worse beyond the spread: 55
- cheerful1 altfull vel_corr: worse by 0.120 (paired SE 0.019, control SD 0.024)
- cheerful1 altfull dev_mean_mm: worse by 0.253 (paired SE 0.037, control SD 0.069)
- chicken_peck u100 dev_mean_mm: worse by 0.731 (paired SE 0.015, control SD 0.047)
- chicken_peck u30 vel_corr: worse by 0.002 (paired SE 0.000, control SD 0.000)
- chicken_peck u60 vel_corr: worse by 0.014 (paired SE 0.000, control SD 0.000)
- chicken_peck u60 dev_mean_mm: worse by 1.771 (paired SE 0.004, control SD 0.009)
- curious1 altfull vel_corr: worse by 0.031 (paired SE 0.002, control SD 0.005)
- curious1 altfull dev_mean_mm: worse by 0.114 (paired SE 0.015, control SD 0.016)
- curious1 u100 vel_corr: worse by 0.011 (paired SE 0.002, control SD 0.004)
- curious1 u100 dev_mean_mm: worse by 0.038 (paired SE 0.005, control SD 0.009)
- dance2 altfull dev_mean_mm: worse by 0.221 (paired SE 0.047, control SD 0.024)
- dance3 jit vel_corr: worse by 0.005 (paired SE 0.001, control SD 0.002)
- dance3 u100 vel_corr: worse by 0.009 (paired SE 0.000, control SD 0.002)
- dance3 u100 dev_mean_mm: worse by 0.199 (paired SE 0.012, control SD 0.004)
- dance3 u60 dev_mean_mm: worse by 0.056 (paired SE 0.021, control SD 0.012)
- dying1 u100 vel_corr: worse by 0.014 (paired SE 0.004, control SD 0.008)
- dying1 u100 dev_mean_mm: worse by 0.495 (paired SE 0.054, control SD 0.071)
- fear1 u100 dev_mean_mm: worse by 0.041 (paired SE 0.006, control SD 0.016)
- fear1 u30 vel_corr: worse by 0.025 (paired SE 0.007, control SD 0.020)
- headbanger_combo u100 vel_corr: worse by 0.059 (paired SE 0.016, control SD 0.032)
- headbanger_combo u100 dev_mean_mm: worse by 2.032 (paired SE 0.340, control SD 0.564)
- laughing2 u100 vel_corr: worse by 0.003 (paired SE 0.001, control SD 0.000)
- laughing2 u100 dev_mean_mm: worse by 0.006 (paired SE 0.001, control SD 0.001)
- laughing2 u60 vel_corr: worse by 0.001 (paired SE 0.000, control SD 0.000)
- laughing2 u60 dev_mean_mm: worse by 0.004 (paired SE 0.000, control SD 0.001)
- lonely1 jit vel_corr: worse by 0.009 (paired SE 0.001, control SD 0.001)
- lonely1 u100 dev_mean_mm: worse by 0.015 (paired SE 0.000, control SD 0.003)
- lonely1 u30 vel_corr: worse by 0.009 (paired SE 0.001, control SD 0.002)
- lonely1 u60 vel_corr: worse by 0.010 (paired SE 0.001, control SD 0.001)
- lonely1 u60 dev_mean_mm: worse by 0.011 (paired SE 0.002, control SD 0.004)
- oops1 u100 vel_corr: worse by 0.087 (paired SE 0.008, control SD 0.014)
- oops1 u100 dev_mean_mm: worse by 0.191 (paired SE 0.039, control SD 0.072)
- oops1 u30 dev_mean_mm: worse by 0.101 (paired SE 0.035, control SD 0.038)
- oops1 u60 vel_corr: worse by 0.038 (paired SE 0.011, control SD 0.022)
- oops1 u60 dev_mean_mm: worse by 0.131 (paired SE 0.020, control SD 0.044)
- reprimand2 u50 dev_mean_mm: worse by 0.177 (paired SE 0.074, control SD 0.172)
- side_peekaboo u100 dev_mean_mm: worse by 0.142 (paired SE 0.004, control SD 0.019)
- side_peekaboo u30 vel_corr: worse by 0.005 (paired SE 0.001, control SD 0.001)
- side_peekaboo u60 dev_mean_mm: worse by 0.048 (paired SE 0.003, control SD 0.004)
- side_to_side_sway jit vel_corr: worse by 0.006 (paired SE 0.002, control SD 0.004)
- side_to_side_sway u30 vel_corr: worse by 0.011 (paired SE 0.001, control SD 0.002)
- simple_nod altfull dev_mean_mm: worse by 0.163 (paired SE 0.004, control SD 0.005)
- simple_nod u100 vel_corr: worse by 0.014 (paired SE 0.000, control SD 0.000)
- simple_nod u100 dev_mean_mm: worse by 0.122 (paired SE 0.002, control SD 0.003)
- simple_nod u60 vel_corr: worse by 0.007 (paired SE 0.000, control SD 0.000)
- simple_nod u60 dev_mean_mm: worse by 0.073 (paired SE 0.002, control SD 0.005)
- understanding2 altfull vel_corr: worse by 0.074 (paired SE 0.020, control SD 0.058)
- understanding2 altfull dev_mean_mm: worse by 0.116 (paired SE 0.012, control SD 0.067)
- understanding2 u100 vel_corr: worse by 0.027 (paired SE 0.002, control SD 0.005)
- understanding2 u100 dev_mean_mm: worse by 0.136 (paired SE 0.006, control SD 0.025)
- waiting altfull dev_mean_mm: worse by 0.001 (paired SE 0.000, control SD 0.000)
- yeah_nod altfull dev_mean_mm: worse by 0.015 (paired SE 0.002, control SD 0.001)
- yeah_nod jit dev_mean_mm: worse by 0.001 (paired SE 0.000, control SD 0.001)
- yeah_nod u60 dev_mean_mm: worse by 0.005 (paired SE 0.002, control SD 0.000)
- yes1 altfull dev_mean_mm: worse by 0.015 (paired SE 0.003, control SD 0.011)

### 5. Contacts in both runs, deeper in the elapsed one by over 0.3 mm: 24
- dying1 altfull #1 head: elapsed -2.58, control -1.35
- dying1 jit #0 head: elapsed -0.65, control -0.00
- dying1 jit #2 head: elapsed -1.65, control -0.88
- dying1 u100 #3 head: elapsed -1.27, control -0.84
- dying1 u30 #2 head: elapsed -2.45, control -0.01
- dying1 u30 #2 rod: elapsed -1.12, control -0.13
- dying1 u30 #3 rod: elapsed -1.53, control -0.53
- dying1 u60 #1 head: elapsed -1.74, control -1.26
- reprimand2 altfull #0 rod: elapsed -0.77, control -0.39
- reprimand2 altfull #2 rod: elapsed -2.03, control -0.31
- reprimand2 u100 #0 rod: elapsed -0.62, control -0.15
- reprimand2 u100 #4 rod: elapsed -0.63, control -0.03
- reprimand2 u50 #1 rod: elapsed -0.60, control -0.14
- reprimand2 u60 #1 rod: elapsed -0.76, control -0.07
- side_to_side_sway altfull #0 rod: elapsed -1.36, control -0.87
- side_to_side_sway altfull #1 rod: elapsed -1.44, control -1.00
- side_to_side_sway altfull #3 rod: elapsed -1.33, control -0.90
- side_to_side_sway altfull #4 rod: elapsed -1.44, control -1.03
- side_to_side_sway jit #0 rod: elapsed -1.30, control -0.53
- side_to_side_sway jit #1 rod: elapsed -1.15, control -0.83
- side_to_side_sway jit #2 rod: elapsed -1.31, control -0.56
- side_to_side_sway jit #3 rod: elapsed -1.11, control -0.61
- side_to_side_sway jit #4 rod: elapsed -1.13, control -0.31
- side_to_side_sway u100 #0 rod: elapsed -0.53, control -0.02

Runs with failure flags (budget, error, latch, no output): 0

## Diagnostic, not the gate: the main test with the elapsed filter on a 100 Hz internal grid (the shipped grid is 50 Hz), 7 moves

350 pairs (moves x schedules x realisations), machines linux-aarch64, linux-x86_64; each move ran on one machine.

### 1. Contacts

**New: 19** (in the elapsed run, not in its control); **resolved: 62** (in the control, not in the elapsed run). Values: the minimum head-rule or rod value [mm], < 0 a contact.

| schedule | new head | new rod | resolved head | resolved rod | contacts elapsed (head/rod) | contacts control (head/rod) |
|---|---|---|---|---|---|---|
| cold | 0 | 1 | 0 | 2 | 10/11 | 10/12 |
| switch | 0 | 3 | 9 | 4 | 4/6 | 13/7 |
| alt | 1 | 0 | 0 | 3 | 3/7 | 2/10 |
| jit | 0 | 0 | 0 | 4 | 5/5 | 5/9 |
| u30 | 6 | 3 | 0 | 5 | 7/9 | 1/11 |
| u50 | 2 | 0 | 0 | 2 | 4/5 | 2/7 |
| u60 | 0 | 0 | 3 | 4 | 3/5 | 6/9 |
| u100 | 0 | 1 | 0 | 2 | 2/2 | 2/3 |
| stall | 0 | 0 | 7 | 4 | 3/5 | 10/9 |
| burst | 2 | 0 | 6 | 7 | 4/6 | 8/13 |

New contacts:

| move | schedule | realisation | channel | elapsed 400 Hz | control 400 Hz | elapsed 800 Hz | control 800 Hz | 1 nm: elapsed / control in contact (of 4) |
|---|---|---|---|---|---|---|---|---|
| dance2 | u30 | 0 | rod | -0.15 | +0.77 | -0.21 | +0.78 | 4 / 0 |
| dance2 | u30 | 2 | rod | -0.03 | +0.34 | -0.12 | +0.13 | 4 / 0 |
| dying1 | alt | 2 | head | -0.12 | +0.23 | -0.08 | +0.23 | 4 / 2 |
| dying1 | burst | 0 | head | -0.07 | +0.25 | -0.12 | +0.25 | 4 / 0 |
| dying1 | burst | 4 | head | -0.38 | +0.28 | -0.45 | +0.28 | 4 / 0 |
| dying1 | cold | 0 | rod | -1.81 | +0.10 | -3.70 | -0.37 | 0 / 0 |
| dying1 | switch | 0 | rod | -0.45 | +0.79 | -0.55 | +0.53 | 4 / 0 |
| dying1 | u30 | 0 | head | -0.43 | +0.09 | -0.67 | +0.09 | 4 / 0 |
| dying1 | u30 | 0 | rod | -0.73 | +0.21 | -0.75 | -0.14 | 4 / 0 |
| dying1 | u50 | 3 | head | -0.13 | +0.19 | -0.23 | -0.07 | 4 / 0 |
| dying1 | u50 | 4 | head | -0.24 | +0.27 | -0.29 | +0.27 | 4 / 0 |
| headbanger_combo | u30 | 0 | head | -0.38 | +1.49 | -0.47 | +1.43 | 4 / 0 |
| headbanger_combo | u30 | 1 | head | -0.39 | +1.53 | -0.46 | +1.43 | 4 / 0 |
| headbanger_combo | u30 | 2 | head | -0.40 | +0.34 | -0.48 | +0.24 | 4 / 0 |
| headbanger_combo | u30 | 3 | head | -0.35 | +1.61 | -0.40 | +1.63 | 4 / 0 |
| headbanger_combo | u30 | 4 | head | -0.35 | +1.25 | -0.35 | +1.33 | 4 / 0 |
| reprimand2 | u100 | 1 | rod | -0.26 | +0.12 | -0.28 | +0.12 | 0 / 2 |
| side_to_side_sway | switch | 2 | rod | -1.21 | +0.12 | -1.27 | -0.03 | 4 / 0 |
| side_to_side_sway | switch | 3 | rod | -1.18 | +0.04 | -1.20 | -0.09 | 4 / 0 |

Resolved contacts:

| move | schedule | realisation | channel | elapsed 400 Hz | control 400 Hz | elapsed 800 Hz | control 800 Hz |
|---|---|---|---|---|---|---|---|
| dance2 | burst | 0 | head | +0.30 | -1.50 | +0.30 | -1.54 |
| dance2 | burst | 1 | head | +0.22 | -0.27 | +0.22 | -0.29 |
| dance2 | burst | 2 | head | +0.29 | -1.04 | +0.26 | -1.08 |
| dance2 | burst | 3 | head | +0.20 | -0.69 | +0.20 | -0.74 |
| dance2 | burst | 4 | head | +0.29 | -0.77 | +0.24 | -0.83 |
| dance2 | switch | 2 | head | +0.17 | -0.38 | +0.12 | -0.43 |
| dance2 | switch | 3 | head | +0.21 | -0.15 | +0.16 | -0.16 |
| dance2 | switch | 4 | head | +0.19 | -0.44 | +0.19 | -0.45 |
| dance2 | u30 | 4 | rod | +0.51 | -0.15 | +0.37 | -0.17 |
| dying1 | alt | 2 | rod | +0.68 | -5.10 | +0.54 | -7.95 |
| dying1 | burst | 1 | head | +0.12 | -0.11 | +0.12 | -0.17 |
| dying1 | burst | 1 | rod | +0.80 | -0.38 | +0.74 | -0.42 |
| dying1 | burst | 2 | rod | +0.54 | -0.18 | +0.40 | -0.26 |
| dying1 | burst | 3 | rod | +0.53 | -0.50 | +0.48 | -0.70 |
| dying1 | cold | 1 | rod | +0.87 | -0.93 | +0.11 | -1.87 |
| dying1 | stall | 0 | head | +0.24 | -0.28 | +0.23 | -0.28 |
| dying1 | stall | 2 | head | +0.24 | -0.30 | +0.24 | -0.29 |
| dying1 | switch | 3 | head | +0.20 | -0.35 | +0.20 | -0.35 |
| dying1 | switch | 4 | rod | +0.44 | -0.04 | +0.28 | -0.10 |
| dying1 | u30 | 2 | rod | +0.70 | -0.13 | +0.53 | -0.16 |
| dying1 | u30 | 3 | rod | +0.11 | -0.53 | +0.01 | -1.81 |
| dying1 | u30 | 4 | rod | +0.66 | -0.23 | +0.45 | -1.13 |
| dying1 | u60 | 2 | head | +0.10 | -0.49 | -0.00 | -0.58 |
| dying1 | u60 | 3 | head | +0.08 | -0.10 | +0.09 | -0.08 |
| helpful1 | stall | 0 | head | +0.28 | -0.03 | +0.28 | -0.02 |
| helpful1 | stall | 1 | head | +0.30 | -0.05 | +0.30 | -0.03 |
| helpful1 | stall | 2 | head | +0.30 | -0.04 | +0.30 | -0.03 |
| helpful1 | stall | 3 | head | +0.17 | -0.08 | +0.17 | -0.07 |
| helpful1 | stall | 4 | head | +0.30 | -0.07 | +0.30 | -0.07 |
| helpful1 | switch | 0 | head | +0.24 | -0.13 | +0.23 | -0.12 |
| helpful1 | switch | 1 | head | +0.29 | -0.19 | +0.30 | -0.17 |
| helpful1 | switch | 2 | head | +0.29 | -0.18 | +0.30 | -0.23 |
| helpful1 | switch | 3 | head | +0.15 | -0.15 | +0.15 | -0.14 |
| helpful1 | switch | 4 | head | +0.29 | -0.25 | +0.30 | -0.25 |
| helpful1 | u60 | 1 | head | +0.27 | -0.03 | +0.27 | -0.04 |
| reprimand2 | alt | 0 | rod | +0.20 | -0.29 | +0.20 | -0.37 |
| reprimand2 | alt | 2 | rod | +0.03 | -0.68 | -0.18 | -0.74 |
| reprimand2 | burst | 0 | rod | +0.16 | -2.44 | +0.16 | -2.53 |
| reprimand2 | burst | 1 | rod | +0.01 | -4.42 | -0.13 | -4.48 |
| reprimand2 | burst | 3 | rod | +0.22 | -2.71 | +0.22 | -2.78 |
| reprimand2 | burst | 4 | rod | +0.16 | -1.87 | +0.16 | -1.92 |
| reprimand2 | cold | 4 | rod | +0.05 | -1.92 | +0.05 | -1.97 |
| reprimand2 | jit | 0 | rod | +0.06 | -0.24 | +0.06 | -0.16 |
| reprimand2 | jit | 2 | rod | +0.20 | -0.33 | +0.20 | -0.42 |
| reprimand2 | jit | 3 | rod | +0.16 | -0.51 | +0.15 | -0.54 |
| reprimand2 | jit | 4 | rod | +0.02 | -0.92 | +0.02 | -0.96 |
| reprimand2 | stall | 0 | rod | +0.13 | -1.52 | +0.13 | -1.56 |
| reprimand2 | stall | 1 | rod | +0.04 | -0.48 | +0.04 | -0.54 |
| reprimand2 | stall | 2 | rod | +0.10 | -1.36 | +0.10 | -1.36 |
| reprimand2 | stall | 4 | rod | +0.07 | -1.54 | +0.07 | -1.57 |
| reprimand2 | switch | 0 | rod | +0.14 | -0.06 | +0.14 | -0.07 |
| reprimand2 | switch | 3 | rod | +0.15 | -1.33 | +0.15 | -1.47 |
| reprimand2 | switch | 4 | rod | +0.18 | -0.79 | +0.18 | -0.79 |
| reprimand2 | u100 | 0 | rod | +0.09 | -0.15 | +0.09 | -0.16 |
| reprimand2 | u100 | 4 | rod | +0.04 | -0.03 | -0.07 | -0.06 |
| reprimand2 | u30 | 2 | rod | +0.05 | -0.94 | +0.05 | -0.97 |
| reprimand2 | u50 | 1 | rod | +0.26 | -0.15 | +0.05 | -0.34 |
| reprimand2 | u50 | 3 | rod | +0.15 | -0.29 | +0.15 | -0.49 |
| reprimand2 | u60 | 1 | rod | +0.29 | -0.07 | +0.28 | -0.30 |
| reprimand2 | u60 | 2 | rod | +0.14 | -1.10 | +0.14 | -1.10 |
| reprimand2 | u60 | 3 | rod | +0.15 | -1.14 | +0.11 | -1.15 |
| reprimand2 | u60 | 4 | rod | +0.19 | -0.57 | +0.19 | -0.64 |

### 2. Clearance loss near the shell

Loss = control - elapsed [mm] (> 0: the elapsed run is closer). Near the shell: the control's minimum below 2.0 mm in at least one realisation. Mean over the near moves and their realisations; in brackets the number of moves; worst: the move with the largest mean loss (its SD over realisations).

| schedule | head mean loss | head worst move | rod mean loss | rod worst move |
|---|---|---|---|---|
| cold | +0.488 (5) | headbanger_combo +1.20 (SD 0.90) | -0.391 (6) | curious1 +0.08 (SD 0.02) |
| switch | +0.229 (5) | headbanger_combo +1.93 (SD 1.16) | +0.300 (6) | side_to_side_sway +0.80 (SD 0.52) |
| alt | -0.008 (4) | curious1 +0.04 (SD 0.00) | +0.029 (6) | headbanger_combo +0.63 (SD 1.09) |
| jit | -0.061 (4) | dying1 +0.01 (SD 0.77) | +0.109 (6) | dance2 +0.99 (SD 0.10) |
| u30 | +0.430 (5) | headbanger_combo +1.62 (SD 0.51) | +0.314 (6) | headbanger_combo +2.42 (SD 2.13) |
| u50 | +0.049 (4) | dying1 +0.14 (SD 0.31) | +0.149 (6) | dance2 +0.53 (SD 0.17) |
| u60 | +0.298 (5) | headbanger_combo +1.89 (SD 1.07) | -0.048 (6) | dance2 +0.42 (SD 0.19) |
| u100 | -0.000 (5) | curious1 +0.00 (SD 0.00) | +0.002 (6) | reprimand2 +0.01 (SD 0.23) |
| stall | -0.211 (4) | curious1 -0.15 (SD 0.04) | +0.177 (6) | headbanger_combo +0.96 (SD 1.29) |
| burst | +0.113 (5) | headbanger_combo +1.38 (SD 0.54) | -0.568 (6) | dance2 +0.46 (SD 0.14) |

### 3. Output steps against the limits in real speed

Largest step / limit (the larger of 1.2 x the request's speed over 0.5 s and the release speed, times the interval up to 0.1 s). For the control the same real-time limit is shown for information: it limits per call, not per second.

| schedule | elapsed max ratio | control max ratio |
|---|---|---|
| cold | 1.0000 | 1.00 |
| switch | 1.0000 | 1.77 |
| alt | 1.0000 | 3.00 |
| jit | 1.0000 | 1.12 |
| u30 | 1.0000 | 1.00 |
| u50 | 1.0000 | 1.00 |
| u60 | 1.0000 | 1.00 |
| u100 | 1.0000 | 1.00 |
| stall | 1.0000 | 5.46 |
| burst | 1.0000 | 11.14 |

Elapsed runs above the limit: 0

### 4. Motion

Per schedule, over the moves: median and worst mean paired worsening (elapsed - control; velocity correlation: lower is worse, deviation: higher is worse).

| schedule | vel. corr. median | vel. corr. worst | mean deviation median [mm] | worst [mm] |
|---|---|---|---|---|
| cold | -0.0043 | +0.012 | -0.177 | -0.00 |
| switch | -0.0009 | +0.027 | -0.289 | +0.29 |
| alt | -0.0163 | -0.002 | -0.229 | +0.04 |
| jit | -0.0007 | +0.030 | -0.418 | +0.02 |
| u30 | +0.0092 | +0.046 | -0.002 | +0.17 |
| u50 | +0.0033 | +0.019 | -0.147 | +0.02 |
| u60 | -0.0033 | +0.008 | -0.175 | -0.00 |
| u100 | +0.0000 | +0.000 | -0.000 | +0.00 |
| stall | +0.0059 | +0.059 | -0.300 | +0.05 |
| burst | -0.1210 | +0.004 | -0.252 | +0.02 |

Worse beyond the spread: 19
- headbanger_combo stall vel_corr: worse by 0.059 (paired SE 0.006, control SD 0.020)
- helpful1 alt dev_mean_mm: worse by 0.044 (paired SE 0.007, control SD 0.010)
- helpful1 stall vel_corr: worse by 0.048 (paired SE 0.007, control SD 0.003)
- helpful1 stall dev_mean_mm: worse by 0.049 (paired SE 0.015, control SD 0.020)
- helpful1 switch vel_corr: worse by 0.027 (paired SE 0.009, control SD 0.005)
- helpful1 switch dev_mean_mm: worse by 0.067 (paired SE 0.019, control SD 0.007)
- helpful1 u30 vel_corr: worse by 0.046 (paired SE 0.009, control SD 0.008)
- helpful1 u30 dev_mean_mm: worse by 0.086 (paired SE 0.026, control SD 0.027)
- reprimand2 jit vel_corr: worse by 0.030 (paired SE 0.011, control SD 0.007)
- reprimand2 stall vel_corr: worse by 0.023 (paired SE 0.008, control SD 0.013)
- reprimand2 switch vel_corr: worse by 0.026 (paired SE 0.008, control SD 0.013)
- reprimand2 u30 vel_corr: worse by 0.036 (paired SE 0.011, control SD 0.013)
- reprimand2 u30 dev_mean_mm: worse by 0.167 (paired SE 0.058, control SD 0.125)
- reprimand2 u50 vel_corr: worse by 0.019 (paired SE 0.005, control SD 0.008)
- side_to_side_sway jit vel_corr: worse by 0.010 (paired SE 0.001, control SD 0.004)
- side_to_side_sway stall vel_corr: worse by 0.006 (paired SE 0.002, control SD 0.004)
- side_to_side_sway switch vel_corr: worse by 0.011 (paired SE 0.001, control SD 0.003)
- side_to_side_sway u30 vel_corr: worse by 0.019 (paired SE 0.001, control SD 0.002)
- side_to_side_sway u50 vel_corr: worse by 0.003 (paired SE 0.001, control SD 0.002)

### 5. Contacts in both runs, deeper in the elapsed one by over 0.3 mm: 33
- dying1 alt #4 head: elapsed -0.68, control -0.05
- dying1 cold #0 head: elapsed -27.49, control -26.29
- dying1 cold #1 head: elapsed -28.60, control -27.32
- dying1 cold #2 head: elapsed -29.78, control -28.17
- dying1 cold #4 head: elapsed -29.70, control -28.63
- dying1 cold #4 rod: elapsed -1.49, control -0.29
- dying1 jit #0 head: elapsed -0.73, control -0.00
- dying1 jit #1 head: elapsed -1.38, control -0.96
- dying1 jit #3 head: elapsed -0.57, control -0.02
- dying1 stall #1 head: elapsed -0.60, control -0.18
- dying1 switch #2 head: elapsed -0.89, control -0.30
- dying1 u30 #2 head: elapsed -1.97, control -0.01
- side_to_side_sway alt #2 rod: elapsed -1.24, control -0.67
- side_to_side_sway alt #3 rod: elapsed -1.17, control -0.56
- side_to_side_sway alt #4 rod: elapsed -1.34, control -0.71
- side_to_side_sway burst #2 rod: elapsed -1.24, control -0.88
- side_to_side_sway burst #4 rod: elapsed -1.26, control -0.95
- side_to_side_sway jit #0 rod: elapsed -1.08, control -0.53
- side_to_side_sway jit #1 rod: elapsed -1.25, control -0.83
- side_to_side_sway jit #2 rod: elapsed -1.12, control -0.56
- side_to_side_sway jit #3 rod: elapsed -1.27, control -0.61
- side_to_side_sway jit #4 rod: elapsed -1.14, control -0.31
- side_to_side_sway stall #0 rod: elapsed -1.05, control -0.49
- side_to_side_sway stall #1 rod: elapsed -1.16, control -0.52
- side_to_side_sway stall #2 rod: elapsed -1.24, control -0.33
- side_to_side_sway stall #3 rod: elapsed -1.15, control -0.36
- side_to_side_sway stall #4 rod: elapsed -1.26, control -0.47
- side_to_side_sway switch #1 rod: elapsed -1.31, control -0.39
- side_to_side_sway switch #4 rod: elapsed -1.20, control -0.79
- side_to_side_sway u50 #0 rod: elapsed -1.06, control -0.74
- side_to_side_sway u50 #2 rod: elapsed -1.24, control -0.65
- side_to_side_sway u50 #3 rod: elapsed -1.15, control -0.59
- side_to_side_sway u50 #4 rod: elapsed -1.26, control -0.58

Runs with failure flags (budget, error, latch, no output): 0

## Step time (Mac, single process; ms per call over the 7 main moves)

today: the build before the change (fixed rate); fixed: this build with a fixed rate (the schedule's, or its time-weighted mean); elapsed: this build, rate_hz None. Load average (1, 5, 15 min) before each: today 2.7, 6.1, 7.8; fixed 2.4, 5.9, 7.7; elapsed 2.4, 5.8, 7.6.

| schedule | today p99 | today max | fixed p99 | fixed max | elapsed p99 | elapsed max |
|---|---|---|---|---|---|---|
| u50 | 0.69 | 1.27 | 0.70 | 1.30 | 0.74 | 1.31 |
| u60 | 0.76 | 1.44 | 0.76 | 1.44 | 0.84 | 1.48 |
| jit | 0.71 | 5.10 | 0.71 | 5.50 | 0.75 | 5.13 |
| alt | 0.72 | 1.18 | 0.71 | 1.19 | 0.75 | 1.66 |
| u100 | 1.13 | 1.96 | 1.12 | 1.98 | 0.88 | 1.63 |

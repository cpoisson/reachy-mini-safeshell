# What a wrong `rate_hz` costs `guard` (#33)

**Question.** `guard(robot, rate_hz)` tells the causal filter v2 how long one call lasts. Apps rarely know their real
loop rate. How much clearance and motion does a wrong rate cost, on uniform and uneven loops, and which way should
`guard` stop asking for it?

**Measured commit:** afbe52a (origin/main after #35: causal `memory_s` 1.0 s, a floor per check). Earlier runs on
9da5bb3 are kept apart in `results/9da5bb3/` as a before/after reference only.

## Conclusion

None of the four options passes its rule as set before the runs. Errors in both directions cost clearance: too low
on the head, too high on the rods. An estimated rate would be wrong at start-up and whenever the loop changes speed,
so the next step is a prototype of option 2 (elapsed time per call). That is a design choice inferred from these
runs, which do not test option 2.

- **A rate given too low is unsafe from 5 to 10 % off.** With the rate 10 % below the real one, the head misses its
  rule in every realisation:
  - on curious1 and dance2, on all six schedules;
  - on helpful1 and dance3, on most of them.

  At 5 % below, head contacts appear in some realisations. The filter keeps the head about 0.3 mm above its rule on
  these moves, so an underestimated speed uses up that margin.
- **A rate given too high costs rod clearance.** Up to 10 % too high adds no contact in every realisation, but it
  does add contacts: on u50, x1.1 takes dying1's rods from 0 to 4 realisations in 5. At 20 % too high, rod contacts become robust on some schedules: dying1 on u50,
  headbanger_combo on jit.
- **Uneven loops at their median rate show no clear loss of clearance.** On the santa-like jitter (46 to 52 Hz) the
  mean losses against uniform 50 Hz are within noise, but dying1 has more head contacts. The alternating 10/30 ms loop keeps clearance, but its velocity correlation
  is lower (median -0.05, worst -0.41 on yeah_nod). Its median interval is 10, 20 or 30 ms depending on how many
  intervals the window holds. A median estimator would read that loop as 33, 50 or 100 Hz.
- **Other matched rates: no consistent new contact, but not shown equivalent to 50 Hz.** Matched 30 and 60 Hz have
  more contacts in all (0.4/2.2 and 1.2/1.8 head/rod, against 0.4/1.4), and some moves lose more than 0.3 mm and
  2 SE.
- **A fixed 50 Hz is unsafe.** A twofold error either way adds robust contacts on dance2, dance3, dying1, helpful1
  and others.
- **santa_factory's 60 Hz at a simulated 46 to 52 Hz makes the rods worse.** That is about 23 % too high. dying1
  gains a rod contact in every realisation, and dance2 and headbanger_combo in some. The mean rod loss near the
  shell is 0.97 mm. 50 Hz on the same loop (about 3 % too high) is better but not clean:
  2.0 rod contacts against 4.0 at 60 Hz and 1.2 matched, with reprimand2 going from 1 realisation in 5 to 5.

How strong this is: the sign and size of the low-rate effect are robust. They hold across 5 realisations, 6
schedules, 3 machines and both scoring variants. The high-rate rod effect is real but smaller and noisier.

### Against the decision rule

| Option | Its trigger | Result |
|---|---|---|
| 1. Measure, then set | ±10 % and uneven loops at their median lose < 0.3 mm, no new contact, motion within noise | **Not met on the low side**: x0.9 gives robust head contacts on every schedule. On the high side, +5 to +10 % adds no robust contact but does add contacts (dying1), so "no new contact" is not met either. |
| 2. Elapsed time per call | uneven loops at their median create contacts or clearly worse motion | **Unclear**: no robust new contact, but alt follows the request less closely (velocity correlation) and both add some contacts (dying1). |
| 3. Fixed 50 Hz filter, guard resamples | matched 30, 60 or 100 Hz worse than matched 50 Hz | **Unclear**: no robust new contact, but more contacts in all at 30 and 60 Hz |
| Plain 50 Hz default | a twofold mismatch is harmless | **Rejected**: x0.5 and x2 both add robust contacts |

**The rule is ill-posed per move.** One move's minimum moves by more than 0.3 mm from noise alone: up to 2.4 mm from
a 1 nm request offset, and up to 7 mm from the call phase. The tables therefore use means over 5 realisations, paired
with the matched run of the same realisation. A loss counts as significant above 0.3 mm and 2 standard errors. A
contact counts as robust when it appears in every realisation of this run and in none of the matched one.

This replaces the original rule, and it is more lenient: "no robust contact" does not mean "no new contact". The
realisations are five fixed phases or seeds, so the standard errors describe the spread; they are not a safety test.

### Schedule x given rate

Change in contacts summed over the 24 moves that do not rest on the shell, head/rod in move-equivalents (each move
counts its share of the 5 realisations in contact), against the same schedule at its matched rate. In brackets: the
moves with a new contact in every realisation. App scoring at 400 Hz. "=" means the column equals another column or
the matched rate.

| schedule (matched Hz) | x0.5 | x0.8 | x0.9 | x0.95 | x1.05 | x1.1 | x1.2 | x2 | 30 Hz | 50 Hz | 60 Hz | 100 Hz |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| u30 (30) | +8.0/+2.6 (7) | +5.2/+2.4 (4) | +5.2/+0.8 (4) | +3.4/+0.2 (1) | -0.2/+1.0 (0) | -0.2/-0.2 (0) | +0.4/+0.6 (0) | +0.6/+3.4 (1) | = | +0.6/+3.6 (1) | = | +2.6/+2.6 (1) |
| u50 (50) | +7.4/+3.4 (6) | +5.2/+1.6 (4) | +4.6/+0.6 (4) | +1.8/+0.0 (0) | +0.0/+0.6 (0) | +0.0/+0.8 (0) | +0.2/+2.2 (1) | +0.8/+3.6 (3) | +8.2/+2.8 (7) | = | = | = |
| u60 (60) | +8.8/+2.4 (8) | +4.2/+0.4 (3) | +3.4/+0.2 (2) | +1.4/+0.0 (1) | -0.6/+0.0 (0) | -0.6/+0.4 (0) | -0.6/+0.0 (0) | +0.0/+3.2 (3) | = | +3.8/+0.2 (3) | = | +0.8/+3.2 (3) |
| u100 (100) | +8.2/+3.4 (7) | +4.6/+1.4 (4) | +3.8/+0.4 (3) | +1.4/+0.8 (0) | +0.0/-0.6 (0) | +0.0/+0.4 (0) | -0.2/+0.4 (0) | +0.8/+4.2 (2) | +10.6/+3.4 (10) | = | +8.2/+3.4 (7) | = |
| jit (48.5 to 48.9) | +8.4/+3.6 (8) | +4.6/+1.6 (4) | +3.2/+1.0 (3) | +1.8/+0.2 (1) | -0.2/+0.4 (0) | -0.8/+0.8 (0) | +0.0/+2.2 (1) | +0.4/+3.8 (3) | +7.2/+3.2 (6) | -0.2/+0.8 (0) | -0.8/+2.8 (1) | +0.0/+3.8 (3) |
| alt (50) | +7.2/+2.2 (5) | +5.0/+1.6 (4) | +4.8/+0.2 (3) | +2.8/+0.0 (2) | +0.0/+0.4 (0) | +0.0/-0.6 (0) | = | = | +7.4/+2.0 (5) | = | +0.4/+1.4 (0) | +1.0/+3.2 (2) |

Worst losses, significant losses and motion changes per cell, with the moves named, are in `results/summary.md`.
Recurring worst cases:
- given too low: dying1, helpful1, dance2, dance3 and curious1 (head), and oops1 (largest head loss, still clear of
  the shell);
- given too high: headbanger_combo and dying1 (rods), and side_to_side_sway (rods, already in contact when matched).

### Other findings

- **Contacts at the right rate under real-time scoring.** A matched 50 Hz run, held and scored at 400 Hz, still
  shows contacts that the 50 Hz reference protocol does not:
  - side_to_side_sway: a rod contact in every realisation;
  - dying1: a head contact in 2 of 5 realisations on u50, and in all 5 on jit.

  Finer scoring lowers minima by up to 0.9 mm (head) and 2.2 mm (rods) against scoring the 50 Hz outputs
  themselves. The criteria were calibrated on 50 Hz data, so the 400 Hz scoring is the stricter reading.
- **The daemon's 50 Hz forwarding does not change the conclusion.** Scored as the daemon forwards targets
  (realisation 0), the same cells show robust contacts. Under-stated rates give head contacts, and jit at 60 Hz
  gives rod contacts on dance2, dying1 and headbanger_combo.
- **Step cost.** On the Mac, single process, p99 is 0.6 ms at 30 Hz, 0.8 ms at 50 Hz, 0.9 ms at 60 Hz and 1.3 ms at
  100 Hz, against periods of 33, 20, 17 and 10 ms. The largest single tick is 7.6 ms (jit). Another user's processes
  kept the load average near 3.
- **No wall-clock dependence.** The causal configuration has no deadline (`deadline_s` None). The per-tick
  600-query budget counts queries, not time, and was hit in 11 runs. Runs are bit-for-bit repeatable on one machine.
- **Before and after #35** (realisation 0, 9da5bb3 against afbe52a): the same picture. Matched dying1 improves:
  - head rule on u50 from -0.23 to above +0.21;
  - on jit from -0.30 to -0.04.

  The sensitivity to the rate is unchanged: x0.9 on u50 still gives head contacts on curious1, dance2, dying1 and
  helpful1.

### What the data contradict in the prior analysis

- **"Too high is more cautious" holds only for the head.** A rate given 10 to 25 % too high removes head contacts
  but adds rod contacts.
- **The 0.3 mm threshold is not above the noise for single moves** (see above).
- **"Rate-limited ticks" cannot be counted.** Filter v2 never sets the `rate_limited` flag; the tables show held
  ticks instead.
- **A median-of-intervals estimator is unstable on alternating intervals.** The analysis proposed it for option 1.
- **The study's `v2_eval.py` contact test is lenient for the head.** It flags `head_slack < -head_target_mm + 0.1`,
  and `head_slack` already subtracts the 0.3 mm head margin, so a contact needs `head_rule` < -2.6 mm. This
  experiment uses the package's reference test (`head_rule < 0`). The 9da5bb3 runs used the lenient test.

## Method

- **Moves (28).** The study's LABELLED and TYPICAL lists; the five fastest library moves by p99 requested speed
  (chicken_peck, neck_recoil, reprimand1, reprimand2, oops1); the retract moves toc-toc-toc and the SDK's
  goto_sleep (`sleep`).
  - waiting, mini-deep-sleep, toc-toc-toc and sleep rest on the shell by design. Their contacts are not counted;
    their losses are listed apart.
  - sweep_tilt_circle, #35's synthetic move, exists only in the study and is not included.
- **Requests.** Emotions are the dataset keyframes, interpolated; dances are `DanceMove.evaluate`. Both are sampled
  at the call times.
- **Schedules.**
  - uniform 30, 50, 60 and 100 Hz;
  - santa-like `jit`: sleep 1/60 s minus compute, plus 2.6 to 5.0 ms of overshoot, giving 46 to 52 Hz;
  - `alt`: 10 and 30 ms alternating.
  - Five realisations each: the call phase for uniform and alt, the random seed for jit.
- **Rates given.**
  - `core`: the matched rate (the median interval) and ±5, 10 and 20 %;
  - `extra`: 30, 50, 60 and 100 Hz, and x0.5 and x2.
- **Filter.** The `SafePoseFilter` settings (causal v2, 600 queries per tick, enforce, no deadline). It is seeded
  with `seed_measured` from the first pose, as `guard` does, then `step` runs once per call.
- **Scoring (`app`).**
  - Each output is held until the next call and resampled at 400 Hz.
  - `predict_move` runs from rest over the whole sequence, on a filter built at 400 Hz. It has no memory cut-off,
    so it does not carry the 0.6 s optimism.
  - The criteria are those of `tests/test_causal_reference.py`: head rule < 0, study rod criterion < 0.
  - Variant `daemon`: the motors see the latest output at the daemon's 50 Hz ticks (`reachy_mini` robot backend,
    `control_loop_frequency = 50.0`).
- **Motion.**
  - velocity correlation of the commanded outputs with the effective request, with the true times;
  - deviation from the equally held request;
  - share of held ticks.

### Validation (results/validate.json)

- The built extension has causal `memory_s` 1.0 s.
- **The study's reference protocol** (50 Hz, unseeded, outputs scored at 50 Hz), for the 39 moves of
  `tests/data/causal_reference.json`: all verdicts agree, within 0.006 mm (head) and 0.004 mm (rods).
  `tests/test_causal_reference.py` passes on all three machines (one test skipped on Linux).
- **Unfiltered requests:** 22 of the 39 are in contact. Filtered, only the three resting moves are.
- **Evaluation rate:** the 400 Hz and 800 Hz scores differ by up to 0.36 mm (absolute), and the losses a wrong rate
  causes by up to 0.23 mm. Two verdicts change between 400 and 800 Hz: headbanger_combo and dying1 on matched
  u30, both close to 0.

### Noise

- **1 nm request offsets:** 160 of 168 cases give identical minima. In the rest, a minimum moves by up to 2.4 mm,
  and 7 cases change a contact verdict.
- **Realisations of the schedule:** the SD is 0.04 mm (median) and 0.65 mm (90th percentile) for the head; the
  largest range is 6–7 mm.

### Machines

The grid was split by move, so every comparison stays on one machine. Each result row records its machine:

| Machine | Moves | Notes |
|---|---|---|
| mac | 5 | |
| linux-aarch64 | 15 | 20 cores |
| linux-x86_64 | 8 | |

Cross-check: the same 210 runs (dying1, helpful1, chicken_peck on jit and u50) on all three machines.
- None is bit-identical to the Mac.
- Two runs differ by more than 0.1 mm: dying1 jit, up to 0.60 mm, which is within the 1 nm noise.
- No contact verdict differs.

On Linux, reachy_mini's `gi` comes from the system Python through a `.pth` file inside the venv. It is needed only
to import the dances library.

## Reproduce

Python 3.12, offline (`HF_HUB_OFFLINE=1`, emotions dataset at the pinned revision cached). From the repository root,
with `pip install -e .` done (`tools/guard_rate/requirements-lock.txt` is the Mac's set):

```sh
python tools/guard_rate/rate_experiment.py validate                               # ~1.5 min
python tools/guard_rate/rate_experiment.py grid --rates core                      # ~17 min on 8 Mac cores
python tools/guard_rate/rate_experiment.py grid --rates extra                     # ~10 min
python tools/guard_rate/rate_experiment.py grid --rates matched --noise nm        # ~2.5 min
python tools/guard_rate/rate_experiment.py grid --moves dying1 helpful1 chicken_peck --schedules jit u50 \
    --out runs_xcheck.mac.jsonl                                                   # cross-machine check
python tools/guard_rate/rate_experiment.py timing                                 # ~1 min, idle machine
gzip -9 tools/guard_rate/results/*.jsonl
python tools/guard_rate/rate_experiment.py report                                 # results/summary.md
```

The split used `--moves ... --machine <label>` per machine. The Mac times above are estimates from its share; the
split run took about 11 minutes of wall time. The grid appends each finished (move, schedule) job and skips those
already written.

## Limitations

- Everything is predicted by the tracking model and the calibrated criteria; nothing ran on the robot.
- `guard` itself (its 0.5 s restart, real timing) is not in the loop: the filter is stepped directly with
  `SafePoseFilter`'s settings.
- Five realisations give coarse standard errors. Moves near the shell flip verdicts under noise, so contact counts
  are shares, not certainties.
- Rate switching (option 1's `set_rate`), option 2 and option 3 were not implemented here; their behaviour is
  inferred from these fixed-rate runs.

## Option 2 prototype: the gate (`elapsed_experiment.py`, `results/elapsed/`)

`guard(robot, rate_hz=None)` runs the causal filter on the time elapsed between calls (`elapsed` in the filter's
settings; the prediction and shaping grid stays 50 Hz). Its gate, fixed before the runs, compares it through `guard`
itself (fake robot, fake clock) with the fixed-rate filter given the correct rate on the same call times, with this
directory's scorer. The detailed tables are in `results/elapsed/summary.md`.

**Result: it fails.** Every output step stays within the limits in real speed, and the fixed-rate path is bit for bit
unchanged. But the elapsed runs make new contacts that the control does not, many of them in all four 1 nm members:
for example side_to_side_sway on the rods at u100 (4 realisations in 5) and dying1's head on the full alternating
loop. The mean rod loss near the shell is 0.33 mm (main) and 0.43 mm (wide) at u100, and 0.30 mm on u30 (wide).
They also resolve many of the control's contacts (52 against 30 new in the main test). On a 100 Hz internal grid (a
diagnostic, `--grid 100`) the new contacts move rather than vanish: headbanger_combo's head at u30 in every
realisation. At uniform 50 Hz the elapsed path matches the fixed filter to round-off.

```sh
python tools/guard_rate/elapsed_experiment.py main         # results/elapsed/main.<machine>.jsonl (7 moves, 10 schedules)
python tools/guard_rate/elapsed_experiment.py wide         # results/elapsed/wide.<machine>.jsonl (28 moves, 6 schedules)
python tools/guard_rate/elapsed_experiment.py main --grid 100   # the diagnostic
python tools/guard_rate/elapsed_experiment.py bitcheck --dump new.npz   # and with SS33_NATIVE=<old build>, --compare
python tools/guard_rate/elapsed_experiment.py timing --label elapsed    # quiet machine; also --label fixed, today
gzip -9 tools/guard_rate/results/elapsed/*.jsonl
python tools/guard_rate/elapsed_report.py                  # results/elapsed/summary.md
```

The grid ran on two Linux machines (aarch64, x86_64), split by move; the timings ran on the Mac.

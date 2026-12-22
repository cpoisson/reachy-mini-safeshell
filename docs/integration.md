# Integrating reachy-mini-safeshell into an app

Start with [installation](../README.md#install). This guide covers how to check, correct and play motion from an app.

## Choose the pattern

| How the app moves the head | Use | Why |
|---|---|---|
| Plays library moves or its own recorded or dataset moves | `protect(move)`, then `play(traj, mini)` or `to_dataset(traj, path)` | Predictive clearance, whole move known: predicts the motors' lag and overshoot, and checks the head and the Stewart rods. The result is cached |
| Builds targets live (tracking, generated motion, teleoperation, sliders) | `guard(robot, rate_hz).set_target(...)` instead of `robot.set_target` | One call per tick. Predictive clearance, live: predicts the measured pose from what was sent, extrapolates the target, checks the head and the rods |
| Ships moves to other people | `check(move)` in tests or CI, `protect` before publishing | `check` returns a verdict and frame ranges, and `safeshell-check` exits 1 on a hit |
| Uses `goto_target` between poses | `check` the end poses; for the motion itself, sample it into a `Trajectory` and `protect` it | `play` and `goto_target` interpolate in the SDK, and that interpolation is not filtered |

A `Trajectory` also has `duration` and `evaluate(t)`, like a reachy_mini `Move`, so a protected copy can
replace the move an app evaluates in its own control loop.

`load(move)` accepts a library name (`emo:NAME`, `dance:NAME` or a bare name), an emotions-dataset JSON file, a
`reachy-collision-trajectory/1` file, a `Trajectory`, or a reachy_mini `Move`.

### The two filters

| Filter | `filter=` | What it checks |
|---|---|---|
| **Predictive clearance** (default) | `"predictive"` | The commanded head poses, plus the head and rod motion predicted by a tracking model of the motors. Needs `pollen-fine` |
| **Target clearance** | `"target"` | The commanded head poses only, on any geometry profile |

Predictive clearance runs in two modes: **whole move known** (`protect`), with look-ahead, and **live** (`guard`,
`SafePoseFilter`, the daemon hook), one tick at a time. The [collision study](https://github.com/cpoisson/reachy_mini_collisions_study)
uses the same names; its older records and the code say v2 ("full" and "causal" modes) and v1, and `filter="v2"` and
`filter="v1"` still work.

## Add it to an existing app

The goal: motions that hit the shell stop hitting it, or hit it less, and nothing else changes.

1. **Find every place the app moves the head**: `set_target`, `goto_target`, `play_move`, recorded moves, dances,
   `Move` objects evaluated in a loop, and joint-space commands. `start_head_tracking`, `enable_wobbling`,
   `goto_sleep` and `wake_up` run in the daemon: an app-side filter never sees them. Leave them on.
2. **Add the dependency** without changing the app's `reachy_mini`. If its version is outside the supported range,
   stop there.
3. **Send the loop's targets through a guard**, where the app calls `set_target`. This covers live motion and the
   recorded moves the loop plays. See [live targets](#live-targets).
4. **Test without the robot**: with a mocked robot, a pose inside the shell comes out changed and an ordinary pose
   comes out the same; antennas and timing are untouched. Run every move the app can play through its loop and `check`
   the poses it sends: none "hits the model", except the retract moves (use `allow_retract=True`). `check` looks at the
   head only; the filter also keeps the rods off the shell, so it may change a move that `check` calls OK.

In Pollen's conversation app and its forks, the loop's only `set_target` is in `moves.py`,
`MovementManager._issue_control_command`: give `guard` the loop's measured rate, not
`CONTROL_LOOP_FREQUENCY_HZ` (the loop can run well below it), and store the returned pose in
`_last_commanded_pose`. Its `stop()` returns to neutral with `goto_target`, which is not filtered.

## Live targets

```python
import reachy_mini_safeshell as safeshell

safe = safeshell.guard(robot, rate_hz=50)   # the measured rate; once, before the loop: loading takes time
...
sent = safe.set_target(head, antennas, body_yaw, tag=move_name)   # instead of robot.set_target, every tick
if sent is not None:
    last_commanded_pose = sent   # (head, body_yaw) as sent
```

* `rate_hz` is the rate the loop really runs at: count its `set_target` calls over a few seconds on the machine that
  runs the app. A wrong value costs clearance: too low for the head, too high for the rods (#33).
* Call it from the loop's thread only. `tag` is the move's name (`None` for breathing and
  live head motion): Pollen's retract moves (`mini-deep-sleep`, `sleep`, `waiting`, `toc-toc-toc`) then rest on the
  shell gently instead of being held at the margin.
* `None` means no head was sent this tick: there was no safe pose. The antennas were sent alone.
* It never raises for SafeShell; errors from the robot do. If SafeShell can't load, it logs one error and passes the targets unfiltered: `safe.active` is False. Check it to fail instead.
* When it has sent no checked pose for 0.5 s (start, a `goto_target`, a latch), it starts again from the measured
  head pose and body yaw; a shorter `goto_target` is not noticed. A hold that lasts over 0.5 s is logged, at most every 5 s.
* `SafePoseFilter(rate_hz=...).step(pose, body_yaw, tag)` is the filter underneath, for other loops: it raises
  `NoSafeOutput` when it has nothing checked to send; `reset(measured_pose, body_yaw)` after unfiltered motion; a
  latch holds until `unlatch(measured_pose, body_yaw)`; `filter="target"` selects Target clearance;
  `protected=True` (or `play(traj, mini, safe_filter=f)`) passes a protected copy's frames without filtering them
  twice; `f.last` holds the tick's class and slack.
* `play` skips the filter only for a protected copy made with the same filter, geometry, settings and versions as
  `safe_filter`, and unchanged since; otherwise it filters every frame and logs why. `step(..., protected=True)` checks
  nothing.

## Verify your setup

```sh
safeshell-check curious1   # OK, exit 0
safeshell-check dying1     # hits the model, exit 1
```

- An import error can mean there is no wheel for your platform. Published wheel targets are Linux x86_64/aarch64, macOS arm64 and Windows x86_64. Building SafeShell from source requires Rust; there is no pure-Python fallback.
- The emotions library is downloaded from Hugging Face the first time you use a library move. Fetch the moves before going offline, or load a local file instead.

## Settings

| Variable | Effect |
|---|---|
| `REACHY_SAFESHELL_CACHE` | Cache directory (default: the platform's user cache, `reachy-mini-safeshell`). Everything in it can be deleted |
| `SAFESHELL_V2_CONFIG` | Another parameter file for Predictive clearance (default: the shipped `reachy_mini_safeshell/data/filter_v2_config.json`) |
| `HF_HUB_OFFLINE=1` | Read the emotions library from the local Hugging Face cache only |

## Limits

* Exit code 3 from `safeshell-check` (`--anchor`, `--wobble`) means the move is safe as the app sends it, but
  not with the worst-case face tracking or speech wobble that the daemon adds. An app cannot fix that. Lower the
  move's amplitude near the shell, or use the daemon hook.
* `protect` keeps the timing. When a move goes too far into the shell, the corrected frames slide along the
  shell or hold; they never speed the move up. A move that starts inside the shell or out of reach starts from the
  closest pose the filter accepts instead. A move named like one of Pollen's retract moves rests on the shell only as
  deep as theirs; deeper, it is filtered like any move. `protect` raises `ValueError` for a non-finite frame and
  `NoSafeCopy`, caching nothing, if its copy would still reach into the model.
* The margins (3 mm on targets, the head and rod rules on the predicted poses, 5 mm for Pollen's coarse
  blocks with Target clearance) and the tracking model come from runs on one robot. See the study for the evidence.
* An app filter only sees the targets your app sends through it. The daemon can add offsets later, and joint-space commands bypass this path entirely.

See the [collision study](https://github.com/cpoisson/reachy_mini_collisions_study) for measurements and the proposed daemon integration.

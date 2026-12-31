# Integrating reachy-mini-safeshell into an app

Start with [installation](../README.md#install). This guide covers how to check, correct and play motion from an app.

## Choose the pattern

| How the app moves the head | Use | Why |
|---|---|---|
| Plays library moves or its own recorded or dataset moves | `adjust(move)`, then `play(traj, mini)` or `to_dataset(traj, path)` | Predictive clearance, whole move known: predicts the motors' lag and overshoot, and checks the head and the Stewart rods. The result is cached |
| Builds targets live (tracking, generated motion, teleoperation, sliders) | `SafeShell(robot).set_target(...)` instead of `robot.set_target` | One call per tick. Predictive clearance, live: predicts the measured pose from what was sent, extrapolates the target, checks the head and the rods |
| Ships moves to other people | `check(move)` in tests or CI, `adjust` before publishing | `check` returns a verdict and frame ranges, and `safeshell-check` exits 1 on a hit |
| Uses `goto_target` between poses | `check` the end poses; for the motion itself, sample it into a `Trajectory` and `adjust` it | `play` and `goto_target` interpolate in the SDK, and that interpolation is not filtered |

A `Trajectory` also has `duration` and `evaluate(t)`, like a reachy_mini `Move`, so an adjusted copy can
replace the move an app evaluates in its own control loop.

`load(move)` accepts a library name (`emo:NAME`, `dance:NAME` or a bare name), an emotions-dataset JSON file, a
`reachy-collision-trajectory/1` file, a `Trajectory`, or a reachy_mini `Move`.

### The two filters

| Filter | `filter=` | What it checks |
|---|---|---|
| **Predictive clearance** (default) | `"predictive"` | The commanded head poses, plus the head and rod motion predicted by a tracking model of the motors. Needs `pollen-fine` |
| **Target clearance** | `"target"` | The commanded head poses only, on any geometry profile |

Predictive clearance runs in two modes: **whole move known** (`adjust`), with look-ahead, and **live** (`SafeShell`,
`SafePoseFilter`, the daemon hook), one tick at a time. The [collision study](https://github.com/cpoisson/reachy_mini_collisions_study)
uses the same names; its older records say v2 ("full" and "causal" modes) and v1, and `filter="v2"` and
`filter="v1"` still work.

## Add it to an existing app

The goal: motions that hit the shell stop hitting it, or hit it less, and nothing else changes.

1. **Find every place the app moves the head**: `set_target`, `goto_target`, `play_move`, recorded moves, dances,
   `Move` objects evaluated in a loop, and joint-space commands. `start_head_tracking`, `enable_wobbling`,
   `goto_sleep` and `wake_up` run in the daemon: an app-side filter never sees them. Leave them on.
2. **Add the dependency** without changing the app's `reachy_mini`. If its version is outside the supported range,
   stop there.
3. **Send the loop's targets through `SafeShell`**, where the app calls `set_target`. This covers live motion and the
   recorded moves the loop plays. See [live targets](#live-targets).
4. **Test without the robot**: with a mocked robot, a pose inside the shell comes out changed and an ordinary pose
   comes out the same; antennas and timing are untouched. Run every move the app can play through its loop and `check`
   the poses it sends: none "hits the model", except moves that rest on the shell slowly (`allow_retract=True` accepts
   those, at any depth; see [slow contact](#slow-contact)). `check` looks at the head only; the filter also keeps the
   rods off the shell, so it may change a move that `check` calls OK.

In Pollen's conversation app and its forks, the loop's only `set_target` is in `moves.py`,
`MovementManager._issue_control_command`: keep `SafeShell`'s default rate (the
loop aims for 60 Hz but can run near 50), and store the returned pose in
`_last_commanded_pose`. Its `stop()` returns to neutral with `goto_target`, which is not filtered.

## Live targets

```python
from reachy_mini_safeshell import SafeShell

safe = SafeShell(robot)   # once, before the loop: loading takes time
...
sent = safe.set_target(head, antennas, body_yaw)   # instead of robot.set_target, every tick
if sent is not None:
    last_commanded_pose = sent   # (head, body_yaw) as sent
```

* `SafeShell` assumes a loop near 50 Hz, the daemon's own rate. If yours runs more than 10 % away from it, one warning
  after 5 s gives the value to pass: `SafeShell(robot, rate_hz=100)`. A wrong value costs some clearance (#33).
* Call it from the loop's thread only.
* Without `body_yaw`, or with `None`, the body stays where it is, as with `robot.set_target`.
* The body yaw returned is the one that the robot takes. As the daemon does, SafeShell keeps the body within 160°, and within 65° of
  the head: a head at 100° with `body_yaw=0` turns the body to 35°. If the head goes past 180° with the body on the same side, it
  stops there: the daemon would turn the body the long way round.
* A move that comes down slowly rests on the shell ([slow contact](#slow-contact)). `SafeShell` restarts from the measured
  head pose, so a move that starts on the shell, like `waiting`, rests there only if the head is already near the
  move's first pose. From anywhere else, the jump to it is a fast approach, and the head is held clear until the move
  rises 6 mm off the shell.
* `None` means no head was sent this tick: there was no safe pose. The antennas were sent alone.
* It never raises for SafeShell; errors from the robot do. If SafeShell can't load, it logs one error and passes the targets unfiltered: `safe.active` is False. Check it to fail instead.
* When it has sent no checked pose for 0.5 s (start, a `goto_target`, a latch), it starts again from the measured
  head pose and body yaw ([when this pose is wrong](#wrong-measured-pose)); a shorter `goto_target` is not noticed. A hold that lasts over 0.5 s is logged, at most every 5 s.
* `safe.status` is `"ok"`, or says why the head has stayed short of its target for 0.5 s:

  | `status` | Meaning | What the app can do |
  |---|---|---|
  | `no_slow_approach` | The target is on the shell, and it did not come there slowly: the head stays clear ([slow contact](#slow-contact)) | Nothing, or go 6 mm away and come back slowly |
  | `depth_limit` | The head rests on the shell as deep as it may, and the target is deeper | Nothing |
  | `request_unsafe` | The head could not rest on the target for another reason: too near the shell or the rods, or out of reach | Send another target |
  | `blocked` | The target is clear, but the filter finds no way to it | Go through another pose, for example neutral |
  | `unknown_prediction` | The tracking model has no solution where the head is, and the way to neutral is not clear | Stop, and free the head by hand |
  | `budget` | The filter ran out of work for this tick | Report it as a bug if it lasts |
  | `latched` | Three failures in a row. `SafeShell` starts again after 0.5 s | Wait |
  | `unknown_pose` | The robot reports a pose that the head cannot have, and its motors give no other: no head is sent ([wrong measured pose](#wrong-measured-pose)) | Restart the daemon |
  | `error` | The filter failed on this target, for example a NaN | Correct the target |
  | `inactive` | SafeShell did not load: the targets pass unfiltered | Stop, or accept it |
* `SafePoseFilter(rate_hz=...).step(pose, body_yaw)` is the filter underneath, for other loops: it raises
  `NoSafeOutput` when it has nothing checked to send; `reset(measured_pose, body_yaw)` after unfiltered motion; a
  latch holds until `unlatch(measured_pose, body_yaw)`; both raise `ValueError` for a pose the head cannot have; `filter="target"` selects Target clearance;
  `adjusted=True` (or `play(traj, mini, safe_filter=f)`) passes an adjusted copy's frames without filtering them
  twice; `f.last` holds the tick's class and slack, and the reason of a hold in `f.last["hold"]`.
* `play` skips the filter only for an adjusted copy made with the same filter, geometry, settings and versions as
  `safe_filter`, and unchanged since; otherwise it filters every frame and logs why. `step(..., adjusted=True)` checks
  nothing.

## Wrong measured pose

The daemon can report a wrong head pose. It computes the pose from the motor angles, and the same angles fit more than one
assembly of the platform. If it takes the wrong one, it can stay there. This was seen on one robot, with daemon 1.16.0: it
reported the head at yaw -179° and z -58 mm, and the head was near neutral.

When `SafeShell` starts or starts again, it checks the reported pose:

* The robot gives the motor angles: `SafeShell` computes the pose from them, and checks that the head can have it. If the reported
  pose is a different one, it does not use it. It starts from the pose of the motors, and `status` stays `"ok"`.
* The robot gives no motor angles: `SafeShell` refuses a pose that the head cannot have: turned more than 80° from the body,
  tilted more than 65°, lower than -65 mm, past the motors' limits, or in another assembly of the platform. Some wrong poses
  cannot be seen without the motors.

If no pose is left, or if the motors give more than one, `SafeShell` sends the antennas only. `status` is `"unknown_pose"`, and it
tries again every 0.5 s.

A wrong pose is logged once. To correct the daemon, put the head near neutral and restart the daemon.

Until then, do not call `goto_target`, or `play` with `goto_start_s` above 0. The daemon starts these motions from the wrong
pose, so the head can jump. SafeShell does not filter them.

## Slow contact

Some moves rest the head on the shell on purpose: Pollen's `waiting`, `mini-deep-sleep` and `toc-toc-toc` lower it
onto the shell and stay there. SafeShell lets any move do this, whatever its name, if it is slow:

* the head comes within 3 mm of the shell;
* once within 6 mm of it, the head never moves toward it faster than 20 mm/s, measured over 60 ms. Coming into those
  6 mm counts.

The head is then followed down gently, at most 20 mm/s toward the shell and 10 mm/s along it, instead of being held
at the margins. When the target leaves, the head lifts off with it. After any faster approach, the head stays clear until the target is
6 mm away again. Waiting does not change this: a target that comes fast and stops on the shell is never followed down. On one
robot, the moves that touched gently closed at 13 to 18 mm/s, the slowest one that hit at 37 to 50 mm/s.

There is no slow contact at the front of the shell (45° on each side): leaning forward or turning the head there, it stays at the
margins. On one robot, it ended 2 to 5 mm closer to the front than the pose sent, so it can still touch there.

Elsewhere, the head goes down to a limit, then holds or slides along the shell. The limit depends on the side of the shell, and it is a gap in
the collision model, not a real depth:

| Side | Limit | Source |
|---|---|---|
| Left, right, and the back right | -6.5 mm | Pollen's resting moves; `waiting` measured on one robot |
| Back | -2.0 mm | Provisional: one reading on one robot |
| Back left | -2.0 mm | No measurement, the careful value |

The exact sectors are in [decision 0004](decisions/0004-slow-contact-depth.md) (proposed). To change the values, see
`slow_depth_mm` in the [parameter file](#settings).

SafeShell judges speed and depth, not force. Whether the daemon or the motors limit a sustained press has not been checked.

* `adjust` judges the whole move: a slow move is followed down on every frame, and any other move is filtered as
  before. Its copy goes no deeper than the move or the limit.
* Live (`SafeShell`, `SafePoseFilter`, the daemon hook), the filter must see the target come slowly through the 6 mm.
  A move that starts on the shell, like `waiting`, rests only if the head is measured within about 1 mm of its first pose when the
  filter starts. `play` with a `safe_filter` has no measured pose: it keeps such a move clear of the shell. `play(adjust(move))`
  plays it as it is.
* `check` with `allow_retract=True` accepts a slow move at any depth: it does not apply the limit.
* Target clearance has no such rule: it keeps its margin on every move.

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
| `SAFESHELL_PREDICTIVE_CONFIG` | Another parameter file for Predictive clearance (default: the shipped `reachy_mini_safeshell/data/predictive_config.json`). The older name `SAFESHELL_V2_CONFIG` still works when this one is not set or is empty |
| `HF_HUB_OFFLINE=1` | Read the emotions library from the local Hugging Face cache only |

## CPU cost

In an app that sends 60 targets a second, `SafeShell` takes about **12 % of one core** of the robot's computer, which has
four (Raspberry Pi CM4), or 3 % of the whole processor.

Measured on 2026-12-24 with 0.1.0a4 on one Reachy Mini Wireless, daemon and camera running, in
[Santa's Toy Factory](https://github.com/cpoisson/reachy-mini-santa-factory), whose settings turn SafeShell on and off:

| CPU, % of one core | SafeShell on (467 s) | off (407 s) | Difference |
|---|---|---|---|
| The app's control loop, mean | 21.0 | 9.1 | 11.9 |
| The app's control loop, median | 19.7 | 8.0 | 11.7 |
| The whole app, mean | 61.4 | 48.9 | 12.5 |

The two periods were normal play, not the same moves. The time of each `set_target` call was measured apart, at 60 Hz on
the same robot while the app ran, with the poses sent nowhere:

| Moves | Calls | Median | 99th percentile | Worst |
|---|---|---|---|---|
| Idle breathing | 1,199 | 2.1 ms | 4.3 ms | 6.3 ms |
| 11 library emotions | 2,683 | 2.3 ms | 5.1 ms | 8.1 ms |
| `dying1`, which goes deep into the shell, five times | 1,695 | 4.3 ms | 14 ms | 21.7 ms |

A call costs more when SafeShell has to correct the move: `dying1` takes 25 % of a core. At 60 Hz a loop has 16.7 ms per
turn: 5 of its 1,695 calls took longer, none of the emotions' did. `adjust` does this work before playback.

Measured on the robot's computer on 2026-12-30, a call took 18 ms at worst with 0.1.0a6, as with 0.1.0a5. The way out of a hold
(#99) was not reached in that measurement.

Measured there again on 2026-12-31, with the head ends of the rods in the model (#117), daemon running and no app: a call took
21.3 ms at worst. This was the only one of 9,260 calls above 20 ms, the time of a turn at 50 Hz. The requests were hard ones, near the
rim or far in the shell; the median was 2.6 to 4.1 ms.

## Limits

* Exit code 3 from `safeshell-check` (`--anchor`, `--wobble`) means the move is safe as the app sends it, but
  not with the worst-case face tracking or speech wobble that the daemon adds. An app cannot fix that. Lower the
  move's amplitude near the shell, or use the daemon hook.
* `adjust` keeps the timing. When a move goes too far into the shell, the corrected frames slide along the
  shell or hold; they never speed the move up. A move that starts inside the shell or out of reach starts from the
  closest pose the filter accepts instead, unless it rests there slowly ([slow contact](#slow-contact)). `adjust`
  raises `ValueError` for a non-finite frame and `NoSafeCopy`, caching nothing, if its copy would still reach into
  the model.
* The margins (3 mm on targets, the head and rod rules on the predicted poses, 5 mm for Pollen's coarse
  blocks with Target clearance) and the tracking model come from runs on one robot. See the study for the evidence.
* An app filter only sees the targets your app sends through it. The daemon can add offsets later, and joint-space commands bypass this path entirely.

See the [collision study](https://github.com/cpoisson/reachy_mini_collisions_study) for measurements and the proposed daemon integration.

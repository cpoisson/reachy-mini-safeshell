# Integrating reachy-mini-safeshell into an app

Start with [installation](../README.md#install). This guide covers how to check, correct and play motion from an app.

## Choose the pattern

| How the app moves the head | Use | Why |
|---|---|---|
| Plays library moves or its own recorded or dataset moves | `protect(move)`, then `play(traj, mini)` or `to_dataset(traj, path)` | Filter v2 sees the whole move, predicts the motors' lag and overshoot, and checks the Stewart rods. The result is cached |
| Builds targets live (tracking, generated motion, teleoperation, sliders) | `SafePoseFilter().step(pose, body_yaw, tag)` before every `set_target` | One call per tick. Filter v2, causal: predicts the measured pose from what was sent, extrapolates the target, checks the head and the rods |
| Ships moves to other people | `check(move)` in tests or CI, `protect` before publishing | `check` returns a verdict and frame ranges, and `safeshell-check` exits 1 on a hit |
| Uses `goto_target` between poses | `check` the end poses; for the motion itself, sample it into a `Trajectory` and `protect` it | `play` and `goto_target` interpolate in the SDK, and that interpolation is not filtered |

A `Trajectory` also has `duration` and `evaluate(t)`, like a reachy_mini `Move`, so a protected copy can
replace the move an app evaluates in its own control loop.

`load(move)` accepts a library name (`emo:NAME`, `dance:NAME` or a bare name), an emotions-dataset JSON file, a
`reachy-collision-trajectory/1` file, a `Trajectory`, or a reachy_mini `Move`.

## Add it to an existing app

The goal: motions that hit the shell stop hitting it, or hit it less, and nothing else changes.

1. **Find every place the app moves the head**: `set_target`, `goto_target`, `play_move`, recorded moves, dances,
   `Move` objects evaluated in a loop, and joint-space commands. `start_head_tracking`, `enable_wobbling`,
   `goto_sleep` and `wake_up` run in the daemon: an app-side filter never sees them. Leave them on.
2. **Add the dependency** without changing the app's `reachy_mini`. If its version is outside the supported range,
   stop there. The app doesn't need the `geometry` extra: the shell model is built once per user (see
   [installation](../README.md#install)).
3. **Filter where the final pose is sent.** Use one `SafePoseFilter(rate_hz=<the loop's rate>)`, from the loop's thread
   only, just before `set_target`. Create it before the loop starts: loading takes time. See [live targets](#live-targets).
4. **Protect the recorded moves and dances the app plays.** The live filter alone also works, but a protected copy
   keeps more of the motion and costs the loop almost nothing.

   ```python
   traj = ss.load(move)         # the app's own Move object, so the copy matches what it plays
   traj.name = name
   safe = ss.protect(traj)      # same duration and evaluate(t)
   use_copy = ss.check(safe).ok  # if False, play the original through the live filter
   ```

   Keep the original's other attributes, such as `sound_path`. The first `protect` of a move can take tens of
   seconds on the robot, then it is cached: prepare the copies in a background thread at startup, and play the
   original through the live filter until its copy is ready.

   Pass `protected=True` to `step` only for frames taken unchanged from such a copy. A blend between two moves is
   a new pose: filter it.
5. **If SafeShell can't start** (`GeometryNotBuilt`, import error), log one clear error and let the app run as it did
   before. Don't swallow it: the app is then unprotected.
6. **Test without the robot**: with a mocked robot, a pose inside the shell comes out changed and an ordinary pose
   comes out the same; antennas and timing are untouched; `check` gives no "hits the model" on the protected copy of
   every move the app can play.

### Apps forked from Pollen's conversation app

- `moves.py`, `MovementManager`: `_issue_control_command` holds the only `set_target` of the loop. Filter there, with
  `rate_hz=CONTROL_LOOP_FREQUENCY_HZ` and the current emotion or dance name as `tag` (`None` for breathing and head
  moves). Reset the filter from `get_current_head_pose()` when the loop starts. Store the filtered pose in
  `_last_commanded_pose`.
- `dance_emotion_moves.py`: use the protected copy in `DanceQueueMove.dance_move` and `EmotionQueueMove.emotion_move`.
  `GestureMove` derives from `EmotionQueueMove`. `rfid_routes.py` reads `sound_path` from the emotion.
- `stop()` returns to neutral with `goto_target`, which is not filtered.

## Live targets

* `SafePoseFilter()` is filter v2 in its causal mode (rim60). `SafePoseFilter(filter="v1", geometry=...)` is the
  targets-only filter on any profile.
* Pass the move's name as `tag` on every tick. Pollen's retract moves (`mini-deep-sleep`, `sleep`, `waiting`,
  `toc-toc-toc`) are then followed down to the shell gently instead of being held at the margin.
* Send the returned pose and body yaw, and store them wherever the app remembers "the last commanded pose". The
  filter resolves the automatic body yaw the same way the daemon's IK does.
* `step` returns an output the filter accepted, or the last one (held). When it has none, it raises
  `NoSafeOutput`: keep the previous command. That happens when the first target is inside the margins or out of
  reach, or after a latch. A target is never passed through unchecked, except in `mode="log"` (it only reports)
  and for `protected=True` targets (below).
* After motion that did not go through the filter (`goto_target`, a joint-space command), call
  `f.reset(measured_head_pose, body_yaw)`: the filter continues from where the head is. Without a measured pose,
  `f.reset()` makes the next target seed, accepted only outside the margins.
* Repeated failures (deadline, error) latch the filter: it holds until `f.unlatch()`, which logs a warning. A
  reset does not clear a latch.
* A protected copy (`protect`) was filtered with the whole move known. Pass its frames with `protected=True`, or
  play it with `play(traj, mini, safe_filter=f)`, which does it: they are not filtered a second time, and the next
  live target continues from the last one.
* `f.last` holds the tick's class (`ordinary`, `shaped`, `projected`, `bisected`, `held`, `allowed`, `fallback`),
  the slack in mm and the flags. Log it while testing.

## Verify your setup

```sh
safeshell-check curious1   # OK, exit 0
safeshell-check dying1     # hits the model, exit 1
```

- `GeometryNotBuilt`: run the [one-time build](../README.md#install) as the user running the app. Expect `"verified": true`. If verification fails, check the SDK version; no coarser model is used as a fallback.
- If CoACD has no wheel for your platform, copy the `geometry/` cache from a machine that built it from the same SDK meshes. On macOS the default cache is `~/Library/Caches/reachy-mini-safeshell`.
- An import error can mean there is no wheel for your platform. Published wheel targets are Linux x86_64/aarch64, macOS arm64 and Windows x86_64. Building SafeShell from source requires Rust; there is no pure-Python fallback.
- The emotions library is downloaded from Hugging Face the first time you use a library move. Fetch the moves before going offline, or load a local file instead.

## Settings

| Variable | Effect |
|---|---|
| `REACHY_SAFESHELL_CACHE` | Cache directory (default: the platform's user cache, `reachy-mini-safeshell`). Everything in it can be deleted |
| `REACHY_SAFESHELL_ALLOW_UNVERIFIED=1` | Use a shell-model build that failed verification. At your own risk |
| `SAFESHELL_V2_CONFIG` | Another filter v2 parameter file (default: the shipped `reachy_mini_safeshell/data/filter_v2_config.json`) |
| `REACHY_SAFESHELL_AUTO_BUILD=1` | Build the shell model on first use when it is missing (needs the `geometry` extra in that environment) |
| `HF_HUB_OFFLINE=1` | Read the emotions library from the local Hugging Face cache only |

## Limits

* Exit code 3 from `safeshell-check` (`--anchor`, `--wobble`) means the move is safe as the app sends it, but
  not with the worst-case face tracking or speech wobble that the daemon adds. An app cannot fix that. Lower the
  move's amplitude near the shell, or use the daemon hook.
* `protect` keeps the timing. When a move goes too far into the shell, the corrected frames slide along the
  shell or hold; they never speed the move up.
* The margins (3 mm on targets for rim60, the head and rod rules on the predicted poses, 5 mm for Pollen's coarse
  blocks with filter v1) and the tracking model come from runs on one robot. See the study for the evidence.
* An app filter only sees the targets your app sends through it. The daemon can add offsets later, and joint-space commands bypass this path entirely.

See the [collision study](https://github.com/cpoisson/reachy_mini_collisions_study) for measurements and the proposed daemon integration.

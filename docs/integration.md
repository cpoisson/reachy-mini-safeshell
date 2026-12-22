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

## Watch it run

`safeshell-monitor` runs on a computer next to the robot. It reads the daemon's state stream and never sends a
command. It shows one status on http://127.0.0.1:8770 and records the run. For the filter's side, start the app
with `SAFESHELL_TRACE=<file>`: every `SafePoseFilter` then writes one JSON line per `step` from a background
thread. The trace file is truncated when the app starts.

```sh
# on the robot, in the app's environment
export SAFESHELL_TRACE=/tmp/safeshell-trace.jsonl

# on the computer: the robot's state, and the trace over ssh
ssh pollen@<robot> tail -n +1 -F /tmp/safeshell-trace.jsonl \
  | safeshell-monitor --url http://<robot>:8000 --trace - --out run1
```

Without `--trace`, the monitor shows the measured view only. Ctrl-C prints the per-move summary and writes it to
the `--out` directory; `safeshell-monitor --summary run1` prints it again.

* Head and rod clearance are computed from the joint encoders on the rim60 shell model, which was calibrated on one
  robot. They are model readings, not contact sensing.
* Status "contact predicted": the head is inside the model (below -2 mm at Pollen's sleep pose or in a retract
  move), or a rod closes on the rim faster than its distance allows. "look": the head is within 3 mm of the shell,
  or a rod's centre line is within 2.5 mm (the shaft radius) of the rim, or the filter holds, latches, raises `NoSafeOutput`, runs
  late or over its tick, or the trace stops. "no data": no fresh robot state.
* The filter's change is computed on the poses the robot reaches (daemon IK, joint limits, FK). A request with no
  IK solution would leave the motors where they were, so a filtered move that goes on there counts as a change. The
  page and the summary also show the change on reachable requests alone.
* Per-move attribution matches the trace and the robot state by wall clock. The clocks of the app and the daemon
  must agree (they do when the app runs on the robot).

## Settings

| Variable | Effect |
|---|---|
| `REACHY_SAFESHELL_CACHE` | Cache directory (default: the platform's user cache, `reachy-mini-safeshell`). Everything in it can be deleted |
| `REACHY_SAFESHELL_ALLOW_UNVERIFIED=1` | Use a shell-model build that failed verification. At your own risk |
| `SAFESHELL_V2_CONFIG` | Another filter v2 parameter file (default: the shipped `reachy_mini_safeshell/data/filter_v2_config.json`) |
| `REACHY_SAFESHELL_AUTO_BUILD=1` | Build the shell model on first use when it is missing (needs the `geometry` extra in that environment) |
| `HF_HUB_OFFLINE=1` | Read the emotions library from the local Hugging Face cache only |
| `SAFESHELL_TRACE` | File for the filter trace: one JSON line per `SafePoseFilter.step` (see [Watch it run](#watch-it-run)) |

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

# Integrating reachy-mini-safeshell into an app

For a developer, or their coding agent, adding the package to a Reachy Mini app. The short version is in the
README, under "Integrate it". This page covers the choices and limits behind it.

## Choose the pattern

| How the app moves the head | Use | Why |
|---|---|---|
| Plays library moves or its own recorded or dataset moves | `protect(move)`, then `play(traj, mini)` or `to_dataset(traj, path)` | Filter v2 sees the whole move, predicts the motors' lag and overshoot, and checks the Stewart rods. The result is cached |
| Builds targets live (tracking, generated motion, teleoperation, sliders) | `SafePoseFilter().step(pose, body_yaw)` before every `set_target` | One call per tick. Filter v1 checks targets only |
| Ships moves to other people | `check(move)` in tests or CI, `protect` before publishing | `check` returns a verdict and frame ranges, and `safeshell-check` exits 1 on a hit |
| Uses `goto_target` between poses | `check` the end poses; for the motion itself, sample it into a `Trajectory` and `protect` it | `play` and `goto_target` interpolate in the SDK, and that interpolation is not filtered |

A `Trajectory` also has `duration` and `evaluate(t)`, like a reachy_mini `Move`, so a protected copy can
replace the move an app evaluates in its own control loop.

`load(move)` accepts a library name (`emo:NAME`, `dance:NAME` or a bare name), an emotions-dataset JSON file, a
`reachy-collision-trajectory/1` file, a `Trajectory`, or a reachy_mini `Move`.

## Live targets

* Seed the filter with the current pose: call `f.reset(head_pose, body_yaw)` when the app starts and after any
  motion that did not go through the filter, such as `goto_target` or a joint-space command.
* Send the returned body yaw too. The filter resolves the automatic body yaw the same way the daemon's IK does.
* `f.last` holds the tick's class (`ordinary`, `releasing`, `projecting`, `penetrating`, `fallback`) and the
  slack in mm. Log it while testing.
* Pass `tag="sleep"` (or the move's name) during retract moves. The filter then lets the head rest gently on the
  shell instead of stopping it short.
* Use the native wheel. The Python fallback has the same behaviour, but a hard tick can take 150 ms.

## Settings

| Variable | Effect |
|---|---|
| `REACHY_SAFESHELL_CACHE` | Cache directory (default: the platform's user cache, `reachy-mini-safeshell`). Everything in it can be deleted |
| `REACHY_SAFESHELL_ALLOW_UNVERIFIED=1` | Use a shell-model build that failed verification. At your own risk |
| `SAFESHELL_V2_CONFIG` | Another filter v2 parameter file (default: the shipped `filter_v2_config.json`) |
| `HF_HUB_OFFLINE=1` | Read the emotions library from the local Hugging Face cache only |

## Limits

* Exit code 3 from `safeshell-check` (`--anchor`, `--wobble`) means the move is safe as the app sends it, but
  not with the worst-case face tracking or speech wobble that the daemon adds. An app cannot fix that. Lower the
  move's amplitude near the shell, or use the daemon hook.
* `protect` keeps the timing. When a move goes too far into the shell, the corrected frames slide along the
  shell or hold; they never speed the move up.
* The margins (3 mm for rim60, 5 mm for Pollen's coarse blocks) and the lag models come from runs on one robot.
  See the study for the evidence.

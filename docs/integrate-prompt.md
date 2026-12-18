# Prompt: make my Reachy Mini app safe for its shell

Copy the block below into your coding agent, from the root of your Reachy Mini app.

```text
Make this Reachy Mini app keep the robot's head off its body shell with reachy-mini-safeshell, while changing
its motion as little as possible. Follow https://github.com/cpoisson/reachy-mini-safeshell (README, "Integrate
it", and docs/integration.md).

1. Find every place the app moves the head: set_target, goto_target, play_move, recorded or dataset moves,
   library emotions and dances, and joint-space commands. List them with file and line before changing anything.
2. Add "reachy-mini-safeshell[geometry,native]" to the app's dependencies, keeping its reachy_mini version.
   If pip cannot resolve it, stop and tell me why. Run `python -m reachy_mini_safeshell.build_geometry` and
   check that it prints "verified": true.
3. For each move the app plays as a whole, play `reachy_mini_safeshell.protect(move)` instead of the original
   (with `play(traj, mini)`, or with the app's own loop over traj.t, traj.head and traj.body_yaw).
4. For live targets, create one `SafePoseFilter()` per robot connection, call `reset(current_pose, body_yaw)` at
   start and after any motion that bypasses it, and send `step(pose, body_yaw)`'s result to set_target.
5. Leave joint-space commands alone, but list them in your report: the filter does not cover them.
6. Verify: run `safeshell-check` on every move the app ships (exit code 0, or explain each hit), run the app's
   tests, and show `SafePoseFilter().backend` (expect "native").
7. Report what you changed, what each check printed, and what you could not verify (for example, nothing was
   run on the robot).

Do not change move timing, amplitude or the app's behaviour beyond these calls. Do not copy or ship any mesh
file.
```

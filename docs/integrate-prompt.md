# Prompt: make my Reachy Mini app safe for its shell

Copy the block below into your coding agent, from the root of your Reachy Mini app. It works for any app. Apps
forked from Pollen's conversation app (`reachy_mini_conversation_app`) get exact integration points.

```text
Make this Reachy Mini app keep the robot's head and Stewart rods off its body shell with reachy-mini-safeshell,
while changing its motion as little as possible. Reference: https://github.com/cpoisson/reachy-mini-safeshell
(README "Integrate it", docs/integration.md).

1. Map before changing anything. List, with file and line, every place the app moves the head: set_target,
   goto_target, play_move, recorded moves (RecordedMoves, RecordedMove), dances (DanceMove), Move objects
   evaluated per tick, head tracking, speech wobble, goto_sleep / wake_up, and joint-space commands. For each
   one, say whether the app computes the pose itself or the daemon does. start_head_tracking,
   enable_wobbling, goto_sleep and wake_up run inside the daemon: an app-side filter never sees them.
2. Add "reachy-mini-safeshell" to the app's dependencies (pip install reachy-mini-safeshell) without changing
   its reachy_mini version: the package needs reachy_mini >=1.15.1,<1.17. If the app's reachy_mini is outside
   that range, or the dependencies do not resolve, stop and tell me why; do not upgrade or downgrade reachy_mini.
   Do not add the [geometry] extra to the app. Build the shell model once on this machine with
   `uvx --from "reachy-mini-safeshell[geometry]>=0.1.0a1" safeshell-build-geometry` and check that
   it prints "verified": true.
3. Live targets: one SafePoseFilter (filter v2, causal), at the single place where the final head pose and
   body yaw are sent (set_target). Create it with rate_hz equal to the loop's frequency, and use it only from
   that loop's thread. Call f.step(pose, body_yaw, tag=<name of the move being played, or None>): retract
   moves (mini-deep-sleep, sleep, waiting, toc-toc-toc) must carry their name, or they are held up at the
   margin instead of resting on the shell. If step raises safeshell.NoSafeOutput, skip set_target for that
   tick (keep the previous command). Call reset(current_head_pose, current_body_yaw) when the loop starts or
   restarts, and after any motion that bypassed it (goto_target, wake_up). Send the filtered pose and body
   yaw, and store the filtered values wherever the app remembers "the last commanded pose".
4. Recorded emotions and dances: replace the move the app evaluates with its protected copy, a Trajectory
   that has the same duration and evaluate(t) as a reachy_mini Move:
       traj = safeshell.load(move); traj.name = name; safe = safeshell.protect(traj)
   Pass the app's own move object, not just its name, so the copy matches what the app plays. Keep the
   original object's other attributes (for example sound_path). protect() is cached on disk, but the first
   call per move can take tens of seconds on the robot. Warm the cache in a background thread at startup,
   and play the original move while its copy is not ready; the live filter still applies. While a protected
   copy plays, pass its targets to the live filter with protected=True (the copy is already filtered; it must
   not be filtered twice); the filter continues from its last pose afterwards. protected=True is not checked:
   use it only for an unmodified copy made with the live filter's filter, geometry and settings.
5. Tests: add a test that runs safeshell.check(...) on every emotion and dance the app can play. Expect
   verdict "OK" or "near the margin" for the protected copies, and print the moves whose original hits the
   model. Skip the test when the emotions library cannot be downloaded.
6. Do not change move timing, amplitude, tracking, wobble or the app's behaviour beyond these calls. Do not
   disable head tracking or wobble. Do not copy or ship any mesh file.
7. Verify and report: the map from step 1, what you changed, what each check printed, the app's tests, and
   `python -c "import reachy_mini_safeshell as s; f = s.SafePoseFilter(); print(f.filter, f.backend)"`
   (expect "v2 native").
   List what stays uncovered (daemon-side tracking and wobble, goto_sleep / wake_up, goto_target
   interpolations) and what you could not verify (for example, nothing was run on the robot).

If this app is a fork of Pollen's conversation app (src/reachy_mini_conversation_app/):
- moves.py, MovementManager: working_loop composes the pose (_get_primary_pose) and sends it in
  _issue_control_command (set_target). Put the SafePoseFilter step just before that set_target call, with
  rate_hz=CONTROL_LOOP_FREQUENCY_HZ (60 Hz) and tag= the name of the current move (the emotion or dance name;
  None for breathing and head moves). Reset it in start() from get_current_head_pose() and the current body
  yaw. Store the filtered values in _last_commanded_pose. While a protected copy plays, mark its targets
  protected=True. This covers emotions, gestures, dances,
  move_head, sweep_look, breathing and the 0.6 s blends between moves.
- dance_emotion_moves.py: swap in the protected copy where DanceQueueMove sets self.dance_move (a DanceMove)
  and where EmotionQueueMove sets self.emotion_move (from emotions_library().get(name)). Keep sound_path for
  emotions, which rfid_routes.py reads. GestureMove derives from EmotionQueueMove, so it is covered too.
- Head tracking (start_head_tracking) and speech wobble (enable_wobbling) are added by the daemon after
  set_target. Leave them on, and report them as uncovered. safeshell.check(move, anchor="face-down-left",
  wobble=True) estimates their worst case for a move.
- Tests: tests/ mocks the robot with MagicMock. List dances with
  reachy_mini_dances_library.collection.dance.AVAILABLE_MOVES and emotions with
  emotions_library().list_moves(). Add a test that a MovementManager with a mocked robot sends filtered
  poses (a pose inside the shell must come out changed).
- If uv.lock pins a reachy_mini outside 1.15.1-1.16.x, stop and report it (step 2): do not re-lock it.
```

# reachy-mini-safeshell

<img src="https://raw.githubusercontent.com/cpoisson/reachy-mini-safeshell/main/docs/assets/reachy-mini-safeshell.png" width="640" alt="Reachy Mini with a turquoise highlight between its tilted head and body shell">

Check a Reachy Mini animation for head-to-shell contact. SafeShell can also correct a recorded move or filter live targets to reduce the risk of head and rod contact, without changing the move’s timing or antenna motion.

## Install

```sh
pip install reachy-mini-safeshell
uvx --from "reachy-mini-safeshell[geometry]>=0.1.0a1" safeshell-build-geometry
```

Requires Python 3.12+ and `reachy_mini` 1.15.1 or 1.16.0. The second command builds the collision model once from the installed SDK meshes and caches it for your user: run it on the machine that runs the app (the robot, for a Reachy Mini Wireless), as the same user. Installing the app doesn't do it. For pre-release builds, see the [TestPyPI instructions](https://github.com/cpoisson/reachy-mini-safeshell/blob/main/docs/publishing.md#run).

## Use in your app

```python
import reachy_mini_safeshell as ss

print(ss.check("dying1").report)       # Check a library move (first run downloads the library).
traj = ss.protect("dying1")           # Correct the move without changing its timing.
ss.to_dataset(traj, "dying1-safe.json")  # Export, or use ss.play(traj, mini).

safe = ss.guard(mini, rate_hz=60)     # Live targets: create once, before the control loop,
sent = safe.set_target(head, antennas, body_yaw, tag=move_name)  # then call instead of mini.set_target.
```

For [live targets](https://github.com/cpoisson/reachy-mini-safeshell/blob/main/docs/integration.md#live-targets), `sent` is the `(head, body_yaw)` sent, or `None` when no safe pose was found. For a recorded move, see the [playback guide](https://github.com/cpoisson/reachy-mini-safeshell/blob/main/docs/integration.md#choose-the-pattern), including how to handle the unfiltered move to the first pose.

### With a coding agent

Paste this from the root of your app:

```text
Add reachy-mini-safeshell to this Reachy Mini app so the robot's head and rods stop hitting its body shell.
Read https://raw.githubusercontent.com/cpoisson/reachy-mini-safeshell/main/README.md, then
https://raw.githubusercontent.com/cpoisson/reachy-mini-safeshell/main/docs/integration.md, and follow them.

Everything else must stay as it is: which moves play and when, their timing, sounds, antennas, face tracking,
speech wobble and the control loop's rate. Do not change the app's reachy_mini version.

Test it without the robot. Then tell me what you changed, which of the app's moves hit the shell before and
after, and which motions SafeShell does not cover. Do not move the robot: I will run that test.
```

## What to expect

SafeShell reduces contact risk; it doesn't cover offsets the daemon adds after your app sends a target. The Python reference filter was tried on one robot; this package's Rust filters have been verified offline.

[App integration guide](https://github.com/cpoisson/reachy-mini-safeshell/blob/main/docs/integration.md) · [Coding-agent prompt](https://github.com/cpoisson/reachy-mini-safeshell/blob/main/docs/integrate-prompt.md) · [Contributing](https://github.com/cpoisson/reachy-mini-safeshell/blob/main/docs/development.md) · [Collision study](https://github.com/cpoisson/reachy_mini_collisions_study)

Community project, not affiliated with or endorsed by Pollen Robotics. Code: [Apache-2.0](https://github.com/cpoisson/reachy-mini-safeshell/blob/main/LICENSE). Pollen's meshes and the locally built shell model are subject to CC BY-NC-SA; neither ships with SafeShell.

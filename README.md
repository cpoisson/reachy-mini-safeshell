# reachy-mini-safeshell

<img src="https://raw.githubusercontent.com/cpoisson/reachy-mini-safeshell/main/docs/assets/reachy-mini-safeshell.png" width="640" alt="Reachy Mini with a turquoise highlight between its tilted head and body shell">

**[See it in 3D](https://cpoisson-reachy-mini-safeshell-explained.static.hf.space/)**: four moves with and without SafeShell, in your browser, no robot needed.

Check a Reachy Mini animation for head-to-shell contact. SafeShell can also correct a recorded move or filter live targets to reduce the risk of head and rod contact, without changing the move’s timing or antenna motion.

## Install

Install from [PyPI](https://pypi.org/project/reachy-mini-safeshell/). The current release is an alpha.

```sh
pip install reachy-mini-safeshell
```

Requires Python 3.11+ and `reachy_mini` 1.15.1 or 1.16.0.

## Use in your app

```python
from reachy_mini_safeshell import SafeShell, adjust, check, play, to_dataset

# Check a library move (first run downloads the library).
print(check("headbanger_combo").report)
traj = adjust("headbanger_combo")  # Correct the move without changing its timing.
to_dataset(traj, "headbanger_combo-safe.json")  # Export, or play(traj, mini).

safe = SafeShell(mini)                # Live targets: create once, before the control loop,
sent = safe.set_target(head, antennas, body_yaw)  # then call instead of mini.set_target.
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

SafeShell reduces contact risk; it doesn't cover offsets the daemon adds after your app sends a target. It was tried on one robot, where slight touches remain on some moves: the margins favour expressive motion.

In an app at 60 Hz, filtering live targets takes about 12 % of one of the robot's four processor cores ([measurements](https://github.com/cpoisson/reachy-mini-safeshell/blob/main/docs/integration.md#cpu-cost)).

A move may rest its head on the shell if it gets there slowly: once within 6 mm of the shell, the head never moves toward it faster than 20 mm/s. Pollen's `waiting` and `mini-deep-sleep` do that. A faster move is kept clear. There is no slow contact at the front of the shell. SafeShell judges speed, not force: it stops a slow move at a depth limit, but does not know how hard the head presses on the shell. See [slow contact](https://github.com/cpoisson/reachy-mini-safeshell/blob/main/docs/integration.md#slow-contact).

[App integration guide](https://github.com/cpoisson/reachy-mini-safeshell/blob/main/docs/integration.md) · [Coding-agent prompt](https://github.com/cpoisson/reachy-mini-safeshell/blob/main/docs/integrate-prompt.md) · [Contributing](https://github.com/cpoisson/reachy-mini-safeshell/blob/main/docs/development.md) · [Collision study](https://github.com/cpoisson/reachy_mini_collisions_study)

Community project, not affiliated with or endorsed by Pollen Robotics. Code: [Apache-2.0](https://github.com/cpoisson/reachy-mini-safeshell/blob/main/LICENSE). SafeShell reads Pollen's meshes from the installed `reachy_mini` and ships none.

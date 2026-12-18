# reachy-mini-safeshell

<img src="docs/assets/reachy-mini-safeshell.png" width="640" alt="Reachy Mini with a turquoise highlight between its tilted head and body shell">

Check a Reachy Mini animation for head-to-shell contact. SafeShell can also correct a recorded move or filter live targets to reduce the risk of head and rod contact, without changing the move’s timing or antenna motion.

## Install

```sh
pip install reachy-mini-safeshell
uvx --from 'reachy-mini-safeshell[geometry]>=0.1.0a1' safeshell-build-geometry
```

Requires Python 3.12+ and `reachy_mini` 1.15.1 or 1.16.0. The second command builds the collision model once from the installed SDK meshes and caches it for your user. For pre-release builds, see the [TestPyPI instructions](docs/publishing.md#run).

## Use in your app

```python
import reachy_mini_safeshell as ss

print(ss.check("dying1").report)       # Inspect a library move offline.
traj = ss.protect("dying1")           # Correct the move without changing its timing.
ss.to_dataset(traj, "dying1-safe.json")  # Export, or use ss.play(traj, mini).
```

For **live targets**, use [`SafePoseFilter.step()` before `set_target()`](docs/integration.md#live-targets). For a recorded move, see the [playback guide](docs/integration.md#choose-the-pattern), including how to handle the unfiltered move to the first pose.

SafeShell reduces contact risk; it doesn't cover offsets the daemon adds after your app sends a target. The Python reference filter was tried on one robot; this package's Rust filters have been verified offline.

[App integration guide](docs/integration.md) · [Coding-agent prompt](docs/integrate-prompt.md) · [Contributing](docs/development.md) · [Collision study](https://github.com/cpoisson/reachy_mini_collisions_study)

Community project, not affiliated with or endorsed by Pollen Robotics. Code: [Apache-2.0](LICENSE). Pollen's meshes and the locally built shell model are subject to CC BY-NC-SA; neither ships with SafeShell.

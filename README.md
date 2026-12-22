# reachy-mini-safeshell

![Reachy Mini with a turquoise highlight along the gap between its tilted head and body shell](docs/assets/reachy-mini-safeshell.png)

**Community project, not affiliated with or endorsed by Pollen Robotics.**

Keeps Reachy Mini's head and Stewart rods from hitting or scraping its body shell, while every animation keeps its
amplitude and speed. You can check a move while you design it, fix it before you publish it, or filter live
targets while the robot plays them. The package changes the motion as little as possible: it predicts where the
motors will actually go, lag included, and corrects only the frames that come too close.

This README is for four readers. Each section says who it is for.

* **App developers** deciding whether to use it: [What you get](#what-you-get) and [What it costs](#what-it-costs).
* **Coding agents** integrating it into a Reachy Mini app: [Integrate it](#integrate-it). It gives the steps, the
  commands to verify each one, and the failures to expect. The ready-made prompt for "fix my app" is
  [docs/integrate-prompt.md](https://github.com/cpoisson/reachy-mini-safeshell/blob/main/docs/integrate-prompt.md).
* **Pollen and daemon maintainers**: [In the daemon](#in-the-daemon).
* **Contributors**: [Contribute](#contribute).

## What you get

**Safe** means no strong impact and no scraping against the shell. A gentle touch is allowed, because Pollen's
retract poses (sleep, `waiting`) rest on the shell by design. **Expressive** means the robot keeps the amplitude
and speed it is capable of. Moves keep their timing and their antennas; only the frames that come too close are
changed.

| Moment | Use | What it does |
|---|---|---|
| Designing | `check(move)`, `safeshell-check` | Says whether a move is OK, near the margin or hits the model, and where and when. |
| Publishing | `protect(move)`, `to_dataset(traj)` | Writes a corrected copy of a library move, a dataset file or your own trajectory (filter v2, the whole move known). |
| Playing | `SafePoseFilter`, `play(traj, mini)` | Filters live head targets one tick at a time, before `set_target` (filter v2, causal). |
| In the daemon | `reachy_mini_safeshell.daemon_hook` | Filters every app's final head pose just before IK. Needs a daemon patch that Pollen has not merged. |

Filter v2 predicts the measured head pose from the targets already sent (a coupled tracking model of the head on
its six servos), keeps the predicted head off the shell with a margin that grows with its approach speed, per
region, and keeps each Stewart rod off the rim with its own speed rule. Everything runs in Rust; the Python
package is a thin layer over it, and the Rust crate (`crates/safeshell`) is usable without Python.

**What has run where.**

| | Status |
|---|---|
| Filter v2 in Python (the study's reference) with the coupled tracking model: protected moves played on the robot | Validated by the operator on the robot: 4 moves, light touches accepted |
| This package's Rust filter v2, full mode (`protect`) | Offline only: parity with the Python reference on 45 moves (same verdicts on all) |
| This package's Rust filter v2, causal mode: the app filter (`SafePoseFilter`) and the daemon hook's filter | Offline only |
| The daemon hook in the daemon, on the robot | Never run |

**What it does not guarantee.**

* It lowers the risk of contact but does not rule it out. The margins come from a small set of runs labelled on
  one robot with one shell, a Reachy Mini Wireless. The Lite is assumed to have the same geometry, because
  `reachy_mini` ships one model for both.
* Inside an app, it protects the targets your app sends. Face tracking and speech wobble are added later, in the
  daemon. `check(..., anchor=..., wobble=True)` simulates them, but only the daemon hook can act on them.
* Commands sent in joint space (`set_head_joints`, `goto_joint_positions`) bypass IK, and with it the daemon hook.
* It is verified for `reachy_mini` 1.15.1 and 1.16.0, which have identical geometry and kinematics. The
  dependency bound (`<1.17`) moves only after a new release has been checked.

**What Pollen provides, and what this package adds.**

| Pollen Robotics (`reachy_mini`, its libraries and its daemon) | This package |
|---|---|
| SDK, daemon, IK/FK (including the Rust kinematics crate, called directly), face tracking, speech wobble | A shell model (convex pieces near the rim), built once on your machine from Pollen's meshes |
| The meshes, URDF and kinematics data, under their licences, installed with `reachy_mini` | `check`, `protect`, `SafePoseFilter`, `play`, `to_dataset` |
| The emotions and dances libraries | Filter v2: the tracking model, the head and rod rules, in Rust |
| A collision check that is off by default, and a yaw clamp | A daemon adapter with a proposed hook |

No Pollen mesh ships with this package. The shell model is built in your user cache from the meshes of your
installed `reachy_mini`, and it stays under Pollen's licence.

## What it costs

One package with a compiled extension. Wheels: Linux x86_64 and aarch64 (the Wireless), macOS arm64, Windows
x86_64, for CPython 3.12 and newer. Elsewhere pip builds it from source, which needs a Rust toolchain; there is no
pure-Python fallback, and an import on an unsupported platform fails with this list.

* **Install:** numpy and platformdirs, plus `reachy_mini`, which your app already has. Building the shell model
  once takes 5 to 10 s on a Mac, in a throw-away tool environment (its CoACD and trimesh never enter your app).
* **`SafePoseFilter` (causal), cost per tick** on the labelled and typical moves (8,807 ticks), p50 / p99 / max:
  0.18 / 0.81 / 1.9 ms on an Apple-silicon Mac; 2.0 / 8.1 / 20.7 ms on the robot's CM4
  ([docs/cm4_bench_0.1.0a1.txt](https://github.com/cpoisson/reachy-mini-safeshell/blob/main/docs/cm4_bench_0.1.0a1.txt):
  standalone `safeshell-bench`, single process, with the daemon running at about 63 % CPU and a load average of 7),
  about 10–11 times the Mac. The held and bisected ticks, the ones near contact, reach 17–19 ms. Inline enforce in
  the daemon on the CM4 is not recommended at 50 Hz: use the pipelined mode
  ([issue #6](https://github.com/cpoisson/reachy-mini-safeshell/issues/6)).
* **`protect` (full mode):** about 1 s for `dying1` (5.7 s long) on a Mac. The result is cached on disk.

## Integrate it

These steps are written for a coding agent working in a Reachy Mini app. Run every check, and stop on the first
check that does not give the expected output. Each step is detailed in
[docs/integration.md](https://github.com/cpoisson/reachy-mini-safeshell/blob/main/docs/integration.md).

**1. Install, then build the shell model once per machine.**

```sh
pip install reachy-mini-safeshell
uvx --from "reachy-mini-safeshell[geometry]>=0.1.0a1" safeshell-build-geometry
```

Expected output of the build: a JSON block with `"verified": true`, then the cache path, and exit code 0. Without
it, every call that needs the shell model raises `GeometryNotBuilt` with this command; nothing falls back silently
to a coarser model. On macOS x86_64 (no CoACD wheel), copy the cache's `geometry/` directory from another machine
into the user cache (`~/Library/Caches/reachy-mini-safeshell`, or `REACHY_SAFESHELL_CACHE`).

**2. Pick the pattern that matches how the app moves the head.**

```python
import reachy_mini_safeshell as safeshell

# a) Check a move offline: library name, dataset file, Trajectory or reachy_mini Move
v = safeshell.check("dying1")
print(v.verdict, v.min_clearance_mm)          # "hits the model" ... ; v.ok is False ; print(v.report) for details

# b) A known move: play the protected copy instead of the original
traj = safeshell.protect("dying1")            # cached; traj.meta says the filter, geometry and frames changed
safeshell.play(traj, mini)                    # goto the first frame, then set_target at the move's timestamps

# c) Live targets (tracking, generated motion, teleoperation): one call per tick, before set_target
f = safeshell.SafePoseFilter()
try:
    pose, body_yaw = f.step(head_pose, body_yaw, tag=move_name)  # the move's name: retract moves rest gently
    mini.set_target(head=pose, body_yaw=body_yaw)
except safeshell.NoSafeOutput:
    pass                                      # nothing checked to send this tick: keep the previous command
```

A protected copy is not filtered twice: when it matches the live filter and is unchanged, `play(traj, mini,
safe_filter=f)` passes its frames as already protected, and the filter continues from the last one.

**3. Verify.**

```sh
safeshell-check curious1      # last line "Verdict: OK (plain move)", exit code 0
safeshell-check dying1        # last line "Verdict: hits the model (plain move)", exit code 1
python -c "import reachy_mini_safeshell as s; t = s.protect('dying1'); print(t.meta['filter'], t.meta['geometry'], s.check(t).plain_verdict != 'hits the model')"
# v2 rim60 True
```

**4. Failure modes.**

| Symptom | Cause | Fix |
|---|---|---|
| `GeometryNotBuilt: the rim60 geometry is not built on this machine` | Shell model not built for this user | Run the build command of step 1 |
| The build prints `"verified": false`, exit code 1 | The meshes differ from the reference (another `reachy_mini` version) | Open an issue. `REACHY_SAFESHELL_ALLOW_UNVERIFIED=1` uses the build at your own risk |
| `ImportError: ... cannot be loaded on this platform` | No wheel for the platform | Use a listed platform, or build from source with a Rust toolchain |
| `NoSafeOutput` on the first ticks | The first target is inside the margins or out of reach: there is nothing checked to send | Keep the previous command; start from a pose clear of the shell, or `f.reset(measured_pose, body_yaw)` |
| pip cannot resolve `reachy_mini` | The app pins `reachy_mini` ≥ 1.17 | Wait for a checked release; do not force the bound |
| `check`/`protect` fail to find a move with no network | The emotions library is fetched from Hugging Face the first time | Fetch it once online; then `HF_HUB_OFFLINE=1` works |
| `safeshell-check` exit code 2 or 3 | 2: unreadable input or no shell model. 3: only the simulated tracking or wobble hits | Fix the input; for 3, see "Limits" in docs/integration.md |

## In the daemon

For Pollen and daemon maintainers: an adapter for a pose-filter hook placed just before IK, after face tracking
and speech offsets. With it, every app is protected without changing its code. The hook is about 85 lines in
three files of Pollen's daemon and is off by default. It is not in Pollen's daemon today: the proposed patches are
in [upstream/](https://github.com/cpoisson/reachy-mini-safeshell/tree/main/upstream). It has never run on the
robot.

```sh
reachy-mini-daemon --pose-filter reachy_mini_safeshell.daemon_hook:make_filter_v2_causal --pose-filter-mode log
```

* **Modes.** `off` (default) never loads the filter. `log` calls it and discards its output. `enforce` sends its
  output to IK.
* **Enforce.** The output is one the filter accepted, or the last one, held. When there is none (the first
  request inside the margins or out of reach, or a latch), the hook raises and the daemon keeps its previous
  joints, as it does when IK fails. A request is never passed through unchecked in enforce mode.
* **Gaps.** After a pause in the calls (a joint-space command), the filter carries on from its last output, or
  reseeds from a measured pose when the hook is given one. Repeated failures latch it until an explicit, logged
  `unlatch()`.
* **Pipelined (opt-in, `SAFESHELL_PIPELINE=1`).** The filter runs on a worker thread, one tick behind. The
  control loop only pays for the hand-over, and every command reaches IK 20 ms later. A late result holds the
  last accepted output.

Settings, semantics and measurements: [docs/daemon-hook.md](https://github.com/cpoisson/reachy-mini-safeshell/blob/main/docs/daemon-hook.md).

## Contribute

```sh
uv venv -p 3.12 && source .venv/bin/activate
uv pip install maturin && maturin develop --release -E dev    # the Rust extension and the package, editable
safeshell-build-geometry
HF_HUB_OFFLINE=1 python -m pytest -q                            # fetch the emotions library once online first
cargo test -p safeshell --release                               # with the fixtures of docs/development.md
```

The layout, the tests and the release steps are in
[docs/development.md](https://github.com/cpoisson/reachy-mini-safeshell/blob/main/docs/development.md). The
evidence (measurements on the robot, methods tried, filter design, the Python reference filter and the parity
reports) lives in the study repository,
[cpoisson/reachy_mini_collisions_study](https://github.com/cpoisson/reachy_mini_collisions_study), which is
private for now. Issues and PRs follow [AGENTS.md](https://github.com/cpoisson/reachy-mini-safeshell/blob/main/AGENTS.md).

## Licence

The code is under Apache-2.0. The shell model built in your cache derives from Pollen Robotics' Reachy Mini
design files, which Pollen publishes under CC BY-NC-SA. That model stays under Pollen's terms and is never
distributed. Pollen Robotics and Reachy Mini are Pollen's names. This is an independent community project, not
affiliated with or endorsed by Pollen Robotics.

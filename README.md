# reachy-mini-safeshell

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
and speed it is capable of. Slow approaches to the shell remain possible, and so do fast moves that are already
safe. Moves keep their timing and their antennas. Only the frames that come too close are changed. These two
goals come from the study's
[vision](https://github.com/cpoisson/reachy_mini_collisions_study/blob/main/docs/vision.md) (the study repository
is private for now).

| Moment | Use | What it does |
|---|---|---|
| Designing | `check(move)`, `safeshell-check` | Says whether a move is OK, near the margin or hits the model, and where and when. |
| Publishing | `protect(move)`, `to_dataset(traj)` | Writes a corrected copy of a library move, a dataset file or your own trajectory. |
| Playing | `SafePoseFilter`, `play(traj, mini)` | Filters live head targets one tick at a time, before `set_target`. |
| In the daemon | `reachy_mini_safeshell.daemon_hook` | Filters every app's final head pose just before IK. Needs a daemon patch that Pollen has not merged. |

**What it does not guarantee.**

* It lowers the risk of contact but does not rule it out. The margins come from a small set of runs labelled on
  one robot with one shell, a Reachy Mini Wireless. The Lite is assumed to have the same geometry, because
  `reachy_mini` ships one model for both.
* Inside an app, it protects the targets your app sends. Face tracking, speech wobble and motor lag are added
  later, in the daemon. `check(..., anchor=..., wobble=True)` simulates them, but only the daemon hook can act
  on them.
* `SafePoseFilter` is filter v1: it checks targets only. `protect` uses filter v2, which also predicts the
  motors' overshoot and lag and keeps the Stewart rods off the rim.
* Commands sent in joint space (`set_head_joints`, `goto_joint_positions`) bypass IK, and with it the daemon hook.
* It is verified for `reachy_mini` 1.15.1 and 1.16.0, which have identical geometry and kinematics. The
  dependency bound (`<1.17`) moves only after a new release has been checked.

**What Pollen provides, and what this package adds.**

| Pollen Robotics (`reachy_mini`, its libraries and its daemon) | This package |
|---|---|
| SDK, daemon, IK/FK (including the Rust kinematics crate), face tracking, speech wobble | A shell model (60 convex pieces near the rim), built on your machine from Pollen's meshes |
| The meshes, under CC BY-NC-SA, installed with `reachy_mini` | `check`, `protect`, `SafePoseFilter`, `play`, `to_dataset` |
| The emotions and dances libraries | Filter v2: a lag model of the motors and checks on the Stewart rods |
| A collision check that is off by default, and a yaw clamp | An optional Rust extension, and a daemon adapter with a proposed hook |

No Pollen mesh ships with this package. The shell model is built in your user cache from the meshes of your
installed `reachy_mini`, and it stays under Pollen's licence.

## What it costs

| Platform | Native wheel (`[native]`) | coal (`[coal]`, optional) | Shell model build |
|---|---|---|---|
| Linux aarch64 (Wireless) and x86_64 | yes | yes | yes |
| macOS arm64 | yes | yes | yes |
| Windows x86_64 | yes | no | yes |
| macOS x86_64 | not built | yes | no CoACD wheel: copy a built cache, or use the coarse fallback |

Distances come from the native wheel where a caller can use it, then from coal when it is installed, then from
a pure-NumPy GJK/EPA (about 10× slower than coal per query). coal is an extra, not a default dependency: its
dependencies need numpy < 2.4, and pip would downgrade a newer numpy to install it. Python 3.12 and 3.13 are
tested in CI, with and without coal. Windows on arm64 is not supported, because `reachy_mini` does not install
there.

**Which filter runs where.** The study's latest filter v2 (study PR #45) is in Python only. The native port
still has the earlier version until study issue #44, so the two differ:

| Call | Filter | Backend |
|---|---|---|
| `check(move)` | None: the clearance of the commanded poses | Python; scans use the native wheel when installed, witness points coal or NumPy |
| `protect(move)` | Filter v2, latest: coupled tracking model, head margin by approach speed per region, per-rod rules (rod 5 its own), smoothing of the shaping | Python; its distance queries use the native wheel when it is installed |
| `SafePoseFilter` | Filter v1: commanded targets only | Native wheel, else Python |
| `daemon_hook.make_filter_v2_causal` | Filter v2, causal, earlier version: per-motor lag models, a static margin per region | Native only |

* **Install:** numpy and scipy, plus `reachy_mini`, which your app already has. Only numpy >= 1.26 and scipy >= 1.11
  are required, so pip leaves newer versions in place. Install `[native]`; add `[coal]` only where no native wheel exists. Building the
  shell model once takes 5 to 10 s on a Mac; not yet timed on the robot.
* **`protect`, on an Apple-silicon Mac:** about 5 s for `dying1` (5.7 s long) with the native wheel. With
  neither the native wheel nor coal it takes about 130 s. The result is cached on disk, so the next call is
  instant.
* **`SafePoseFilter`, per tick on an M2 Pro:** about 27 µs median with the native wheel. In Python with coal, about
  0.3 ms median but up to 150 ms on a hard tick (slower with pure NumPy), which can miss 50 Hz ticks. Use the native wheel for live
  targets.

## Integrate it

These steps are written for a coding agent working in a Reachy Mini app. Run every check, and stop on the first
check that does not give the expected output. Each step is detailed in
[docs/integration.md](https://github.com/cpoisson/reachy-mini-safeshell/blob/main/docs/integration.md).

**1. Install, then build the shell model.**

```sh
pip install "reachy-mini-safeshell[geometry,native]"     # macOS x86_64: "reachy-mini-safeshell[coal]"
python -m reachy_mini_safeshell.build_geometry           # once per machine and reachy_mini version
```

Expected output: a JSON block with `"verified": true`, then the cache path, and exit code 0. On macOS x86_64,
where neither `geometry` nor `native` has wheels, copy the cache's `geometry/` directory from
another machine into the user cache directory (`~/Library/Caches/reachy-mini-safeshell` on macOS) or the one
set by `REACHY_SAFESHELL_CACHE`. Adding the package to an existing
environment, such as the robot's apps venv, without upgrading anything is covered in
[docs/e2e-checklist.md](https://github.com/cpoisson/reachy-mini-safeshell/blob/main/docs/e2e-checklist.md).

**2. Pick the pattern that matches how the app moves the head.**

```python
import reachy_mini_safeshell as safeshell

# a) Check a move offline: library name, dataset file, Trajectory or reachy_mini Move
v = safeshell.check("dying1")
print(v.verdict, v.min_clearance_mm)          # "hits the model" -42.8 ; v.ok is False ; print(v.report) for details

# b) A known move: play the protected copy instead of the original
traj = safeshell.protect("dying1")            # cached; traj.meta says the filter, geometry and frames changed
safeshell.play(traj, mini)                    # goto the first frame, then set_target at the move's timestamps
# ...or swap it for the Move your app evaluates per tick: a Trajectory has duration and evaluate(t)

# c) Live targets (tracking, generated motion, teleoperation): one call per tick, before set_target
f = safeshell.SafePoseFilter()
pose, body_yaw = f.step(head_pose, body_yaw)  # tag="sleep" etc. lets retract moves rest on the shell
mini.set_target(head=pose, body_yaw=body_yaw)
```

**3. Verify.**

```sh
safeshell-check curious1      # last line "Verdict: OK (plain move)", exit code 0
safeshell-check dying1        # last line "Verdict: hits the model (plain move)", exit code 1
python -c "import reachy_mini_safeshell as s; t = s.protect('dying1'); print(t.meta['filter'], t.meta['geometry'], s.check(t).plain_verdict != 'hits the model')"
# v2 rim60 True
python -c "import reachy_mini_safeshell as s; print(s.SafePoseFilter().backend)"
# native   (or "python (coal)" / "python (numpy)" without the native wheel)
```

**4. Failure modes.**

| Symptom | Cause | Fix |
|---|---|---|
| `RuntimeWarning: ... Falling back to geometry='pollen-coarse'`, and `meta['geometry'] == 'pollen-coarse'` | Shell model not built, and the `geometry` extra is missing | Install `[geometry]` and run `build_geometry` |
| `build_geometry` prints `"verified": false`, exit code 1 | The meshes differ from the reference (another `reachy_mini` version) | Open an issue. `REACHY_SAFESHELL_ALLOW_UNVERIFIED=1` uses the build at your own risk |
| `SafePoseFilter().backend` starts with `python` | No native wheel | Install `[native]`; where it has no wheel, add `[coal]` and use `protect` offline |
| pip cannot resolve `reachy_mini` | The app pins `reachy_mini` ≥ 1.17 | Wait for a checked release; do not force the bound |
| `check`/`protect` fail to find a move with no network | The emotions library is fetched from Hugging Face the first time | Fetch it once online; then `HF_HUB_OFFLINE=1` works |
| `safeshell-check` exit code 2 or 3 | 2: unreadable input. 3: only the simulated tracking or wobble hits | Fix the input; for 3, see "Limits" in docs/integration.md |

## In the daemon

For Pollen and daemon maintainers: an adapter for a pose-filter hook placed just before IK, after face tracking
and speech offsets. With it, every app is protected without changing its code. The hook is about 85 lines in
three files of Pollen's daemon and is off by default. It is not in Pollen's daemon today: the proposed patches are
in [upstream/](https://github.com/cpoisson/reachy-mini-safeshell/tree/main/upstream).

```sh
reachy-mini-daemon --pose-filter reachy_mini_safeshell.daemon_hook:make_filter_v2_causal --pose-filter-mode log
```

* **Modes.** `off` (default) never loads the filter. `log` calls it and discards its output. `enforce` sends its
  output to IK.
* **Fail-safe.** A filter that fails to load stops the daemon from starting, so the daemon never runs without a
  filter it was asked to use. In `enforce`, the request is never passed through unchecked: on an error, or with
  no accepted output to hold, the hook raises and the daemon keeps its previous joints, as it does when IK fails.
* **Cost on the CM4, measured with the daemon running:** p99 of 6.1–6.8 ms per tick inline, for a 20 ms control
  loop.
* **Pipelined (opt-in, `SAFESHELL_PIPELINE=1`).** The filter runs on a worker thread, one tick behind. The
  control loop only pays for the hand-over, and every command reaches IK 20 ms later. A late result holds the
  last accepted output.

Settings, semantics and measurements: [docs/daemon-hook.md](https://github.com/cpoisson/reachy-mini-safeshell/blob/main/docs/daemon-hook.md).

## Contribute

```sh
uv venv -p 3.12 && source .venv/bin/activate
uv pip install -e ".[dev]"
(cd native && maturin develop --release)       # optional: the Rust extension (needs a Rust toolchain)
python -m reachy_mini_safeshell.build_geometry
HF_HUB_OFFLINE=1 python -m pytest -q             # fetch the emotions library once online first
```

The layout, how the code maps to the study, and the release steps are in
[docs/development.md](https://github.com/cpoisson/reachy-mini-safeshell/blob/main/docs/development.md). The
evidence (measurements on the robot, methods tried, filter design) lives in the study repository,
[cpoisson/reachy_mini_collisions_study](https://github.com/cpoisson/reachy_mini_collisions_study), which is
private for now. Issues and PRs follow [AGENTS.md](https://github.com/cpoisson/reachy-mini-safeshell/blob/main/AGENTS.md).

## Licence

The code is under Apache-2.0. The shell model built in your cache derives from Pollen Robotics' Reachy Mini
design files, which Pollen publishes under CC BY-NC-SA. That model stays under Pollen's terms and is never
distributed. Pollen Robotics and Reachy Mini are Pollen's names. This is an independent community project, not
affiliated with or endorsed by Pollen Robotics.

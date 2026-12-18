# safeshell (Rust crate)

**Community project, not affiliated with or endorsed by Pollen Robotics.**

The Rust core of [reachy-mini-safeshell](https://github.com/cpoisson/reachy-mini-safeshell): keeps Reachy Mini's
head and Stewart rods off its body shell. Usable from Rust with no Python code; the Python package
(`reachy_mini_safeshell`, PyPI `reachy-mini-safeshell`) is a thin layer over it (`crates/safeshell-py`).

| Module | What it does |
|---|---|
| `assets` | Reads Pollen's data from an installed `reachy_mini` package (STL meshes, URDF, kinematics data) and builds the geometry profiles (`rim60`, `pollen-coarse`), the rim band of the shell opening and the rod geometry |
| `core` | Signed head/shell clearance (parry3d GJK/EPA) with exact per-piece lower bounds (the cascade) |
| `tracking` | The tracking model: the coupled 9-parameter model of the head on its six servos (or the per-motor lag model) |
| `config` | Filter v2's parameters: the shared parameter file and the tracking model, shipped in `data/` |
| `v2` | Filter v2: full mode (`FilterV2::run`, a known move) and causal mode (`FilterV2::step`, bounded work, fail-safe, deadline, latch) |
| `filter` | Filter v1 (targets only, any profile) |
| `check` | The move checker's geometry and its proposed fix |
| `hook` | The daemon hook's per-call logic, unpipelined or pipelined on a worker thread |

```rust
use safeshell::{assets::Assets, config::V2Config, v2::FilterV2};
let assets = Assets::new("/path/to/site-packages/reachy_mini")?;
let profile = assets.rim60("/path/to/rim60-pieces")?;       // built once by safeshell-build-geometry
let mut f = FilterV2::build(&assets, &profile, V2Config::from_env()?.causal())?;
let out = f.step(&request, body_yaw, now, Some("move name"));
```

Pollen's kinematics crate (`reachy_mini_rust_kinematics`) is a dependency; it depends on PyO3, so building this
crate needs a Python interpreter even though it calls no Python code.

**What has run where.**

| | Status |
|---|---|
| Filter v2 in Python (the study's reference) with the coupled tracking model: protected moves played on the robot | Validated by the operator on the robot: 4 moves, light touches accepted |
| This crate's filter v2, full mode | Offline only: parity with the Python reference on 45 moves (same verdicts on all) |
| This crate's filter v2, causal mode (the app filter and the daemon hook's filter) | Offline only |
| The daemon hook in the daemon, on the robot | Never run |

Tests: `cargo test -p safeshell --release`, with `SAFESHELL_TEST_REACHY_MINI` (a `reachy_mini` package
directory) and `SAFESHELL_TEST_RIM60` (built rim60 pieces); see the repository's `docs/development.md`.

Apache-2.0. Pollen's meshes and data are read from the installed `reachy_mini` and stay under Pollen's licences.

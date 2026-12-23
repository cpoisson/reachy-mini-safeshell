# safeshell (Rust crate)

**Community project, not affiliated with or endorsed by Pollen Robotics.**

The Rust core of [reachy-mini-safeshell](https://github.com/cpoisson/reachy-mini-safeshell): keeps Reachy Mini's
head and Stewart rods off its body shell. Usable from Rust with no Python code; the Python package
(`reachy_mini_safeshell`, PyPI `reachy-mini-safeshell`) is a thin layer over it (`crates/safeshell-py`).

| Module | What it does |
|---|---|
| `assets` | Reads Pollen's data from an installed `reachy_mini` package (STL meshes, URDF, kinematics data) and builds the geometry profiles (`pollen-fine`, `pollen-coarse`), the rim band of the shell opening and the rod geometry |
| `core` | Signed head/shell clearance (parry3d GJK/EPA) with exact per-piece lower bounds (the cascade) |
| `tracking` | The tracking model: the coupled 9-parameter model of the head on its six servos (or the per-motor lag model) |
| `config` | Predictive clearance's parameters: the shared parameter file and the tracking model, shipped in `data/` |
| `predictive` | Predictive clearance: whole move known (`PredictiveFilter::run`) and live (`PredictiveFilter::step`, bounded work, fail-safe, deadline, latch) |
| `target` | Target clearance (commanded poses only, any profile; `TargetFilter`) |
| `check` | The move checker's geometry and its proposed fix |
| `hook` | The daemon hook's per-call logic, unpipelined or pipelined on a worker thread |

```rust
use safeshell::{assets::Assets, config::PredictiveConfig, predictive::PredictiveFilter};
let assets = Assets::new("/path/to/site-packages/reachy_mini")?;
let profile = assets.pollen_fine()?;       // the meshes shipped with reachy_mini
let mut f = PredictiveFilter::build(&assets, &profile, PredictiveConfig::from_env()?.causal())?;
let out = f.step(&request, body_yaw, now, Some("move name"));
```

Pollen's kinematics crate (`reachy_mini_rust_kinematics`) is a dependency; it depends on PyO3, so building this
crate needs a Python interpreter even though it calls no Python code.

The Rust filters have been tested offline. The [collision study](https://github.com/cpoisson/reachy_mini_collisions_study) (not public yet) has the Python reference's robot trials, Python/Rust parity results and proposed daemon integration.

Tests: `cargo test -p safeshell --release`, with `SAFESHELL_TEST_REACHY_MINI` (a `reachy_mini` package
directory); see the repository's `docs/development.md`.

Apache-2.0. Pollen's meshes and data are read from the installed `reachy_mini` and stay under Pollen's licences.

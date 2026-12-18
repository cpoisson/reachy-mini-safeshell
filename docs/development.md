# Development

For contributors. The README's "Contribute" section has the setup commands.

## Layout

| Path | What it is |
|---|---|
| `reachy_mini_safeshell/__init__.py` | The public API: `check`, `protect`, `SafePoseFilter`, `play`, `to_dataset`, `load`, `Trajectory`, `Verdict`, `Envelope` |
| `reachy_mini_safeshell/{check,build_geometry,bench,daemon_hook}.py` | Public entry points (`python -m ...`) and the daemon adapter |
| `reachy_mini_safeshell/_core/` | The implementation: geometry, filters v1 and v2, kinematics, moves, the native bridge (`_native.py`). Internal |
| `reachy_mini_safeshell/_core/filter_v2_config.json`, `_core/data/` | Filter v2 parameters (shared with the Rust port), the lag models and the build reference |
| `native/` | `reachy-mini-safeshell-native` (Rust, maturin, import `reachy_mini_safeshell_native`) and its parity tests |
| `tests/` | Tests of the library. `tests/data/played_2026-12-16/` holds the targets of 13 moves recorded on the robot |
| `upstream/` | The proposed daemon hook for Pollen's `reachy_mini` (see daemon-hook.md) |
| `.github/` | `tests.yml` (lint, pytest with and without native), `wheels.yml` (wheels, smoke tests, publishing) |

## Tests

```sh
ruff check .
HF_HUB_OFFLINE=1 python -m pytest -q        # about 1-2 min; the native tests skip without the extension
python .github/scripts/smoke.py --expect-native --expect-geometry rim60   # from outside the checkout, on an installed wheel
```

The tests read the emotions library from the Hugging Face cache at a pinned revision. Fetch it once online with
`python -c "from reachy_mini_safeshell._core.moves import emotions_dir; emotions_dir()"`. Two tests compare
against the study's reference shell pieces. They run when `REACHY_SAFESHELL_REFERENCE_GEOMETRY` points to the
study's `geometry/` directory and are skipped otherwise. Two more need `placo`.

## Native extension

```sh
cd native && maturin develop --release      # into the active environment, about 1 min
maturin build --release --out ../dist       # an abi3 wheel (Python >= 3.12)
```

The crate calls Pollen's `reachy_mini_rust_kinematics` (git tag v1.0.3). `native/.cargo/config.toml` sets the
macOS link flags that crate needs. The Python side always works without the extension; `_native.py` raises
ImportError and the callers fall back.

## Relation to the study

The code comes from `cpoisson/reachy_mini_collisions_study` (private for now), which keeps the evidence: robot
runs, evaluations, parity reports, benches, the live UI and the design documents. Docstrings that cite
`docs/...`, `tools/...` or `results/...` refer to that repository. A sync from the study maps:

| Study | Here |
|---|---|
| `reachy_collision/<module>.py` | `reachy_mini_safeshell/_core/<module>.py` |
| `reachy_collision_native` (import, crate) | `reachy_mini_safeshell_native` |
| `results/overshoot_model*.json` | `reachy_mini_safeshell/_core/data/` (config references `data/...`) |
| `native/glue.py` | `reachy_mini_safeshell/_core/_native.py` |
| `results/tracking_model.json` (coupled model, #42) | `reachy_mini_safeshell/_core/data/tracking_model.json` |
| `tools/tracking_model.py` (`simulate`, for a test) | `tests/_tracking_sim.py` |
| `data/played_2026-12-16/*.json` | `tests/data/played_2026-12-16/` |
| `geometry/` (reference pieces) | not shipped: `REACHY_SAFESHELL_REFERENCE_GEOMETRY` |
| `upstream/daemon_pose_filter_hook.patch` | `upstream/daemon_pose_filter_hook_v1.16.0.patch` |

Added here, not in the study: `Trajectory.duration` and `Trajectory.evaluate(t)` (the reachy_mini `Move`
interface), and the callable `reachy_mini_safeshell.check` module. Last synced with the study's `main` at
a3e2639 (PR #45).

The native filter v2 still runs the #30 version (per-motor lag models, static regional head bias) until study
#44 ports #42. Its parity tests compare it with the Python filter configured the same way
(`native_equivalent()` in `native/tests/test_v2_native.py`).

Left in the study: the root scripts, `tools/`, `demo/` (live UI), `safety/`, `presentation/`, `results/`, logs,
the native benches and parity scripts, and the tests that need them.

## Releases

Update `CHANGELOG.md` and the versions in `pyproject.toml`, `native/pyproject.toml`, `native/Cargo.toml`,
`reachy_mini_safeshell/_core/__init__.py` and the `native` extra. Then run `wheels.yml` manually (see publishing.md).

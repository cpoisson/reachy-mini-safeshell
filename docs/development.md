# Development

For contributors. Create and activate a Python 3.11+ virtual environment, with a Rust toolchain installed. The commands below build the extension and run the test suites.

## Layout

| Path | What it is |
|---|---|
| `crates/safeshell/` | The product: the Rust library (geometry, kinematics, tracking model, Predictive and Target clearance, checker, daemon-hook logic), usable without Python. `data/` holds the shipped parameter file and tracking model |
| `crates/safeshell-py/` | The PyO3 bindings: the extension module `reachy_mini_safeshell._native` (abi3, Python >= 3.11) |
| `reachy_mini_safeshell/` | The thin Python layer: the public API (`check`, `adjust`, `SafeShell`, `SafePoseFilter`, `play`, `to_dataset`, `load`, `Trajectory`, `Envelope`), the CLIs, the daemon adapter, move loading, the cache. `data/` holds copies of the crate's data files (a test keeps them identical) |
| `tests/` | Python tests of the bindings and the API. `tests/data/played_2026-12-16/` holds the targets of 13 moves recorded on the robot, `tests/cases/` the starts of the faults found in the live filter |
| `crates/safeshell/tests/` | Rust tests; `data/golden_predictive.json` holds the reference's golden vectors |
| `.github/` | `tests.yml` (lint, cargo test, pytest), `wheels.yml` (wheels, sdist, smoke tests, app end-to-end test, publishing) |

## Tests

Run these before pushing: on a pull request, CI only runs them once more on Linux with Python 3.12, and only when it is
not a draft. Python 3.11, 3.12 and 3.13 are tested by hand (`tests.yml`), and all platforms with `wheels.yml`, before a release.

```sh
uvx ruff@0.11.6 check .
python -m pip install -e ".[dev]"           # builds the extension into the active venv
export SAFESHELL_TEST_REACHY_MINI="$(python -c 'from reachy_mini_safeshell._core._cache import reachy_mini_dir; print(reachy_mini_dir())')"
cargo test -p safeshell --release           # Rust: unit tests, and the robot-geometry tests
HF_HUB_OFFLINE=1 python -m pytest -q        # Python: bindings and API
```

The smoke test checks an installed wheel, not the editable install above. In another virtual environment with the
wheel installed, run it from outside the checkout:
`python /path/to/checkout/.github/scripts/smoke.py`.

The app end-to-end test, `.github/scripts/app_e2e.py`, runs the same way. It starts Pollen's daemon in mockup-sim mode
on a free localhost port, under its own robot name and a temporary home, and refuses to send a target to any other
daemon. A small app then plays `adjust("dying1")`, sends live targets through `SafeShell` at 50 Hz (some well inside the
shell), calls `goto_target`, and sends live targets again. The test checks the targets the daemon received and the
poses it reports as measured: the head stays clear (`check`), the rods stay off the rim band, the unsafe inputs were
changed and ordinary ones passed. The mockup applies each target at its next tick, so its measured poses prove the
plumbing, not the motors' tracking. `wheels.yml` runs it on Linux x86_64 and aarch64 with reachy_mini 1.15.1 and 1.16.0.

The Rust tests that need the robot's geometry read Pollen's data from an installed `reachy_mini`
(`SAFESHELL_TEST_REACHY_MINI`, set above). Without it they return early; with `SAFESHELL_TEST_REQUIRE_ASSETS=1` (CI)
they fail instead. Run `cargo test -p safeshell`, not
`--workspace`: the bindings crate turns on PyO3's `extension-module`, which a test binary cannot link.

`tests/test_escape.py` searches for poses that the live filter cannot leave: it starts the filter on random poses, with a fixed
seed, and asks for neutral. Before a release, or after a change to the live filter, run a larger search by hand (10 minutes on
a laptop): `python tests/test_escape.py 20000`. When a fault is found, on the robot or by the search, add its start as a JSON file
in `tests/cases/`: one test replays each file. `tests/test_slow_contact.py` does the same for slow presses on the shell
(`python tests/test_slow_contact.py 10000`).

The Python tests read the emotions library from the Hugging Face cache at a pinned revision. Fetch it once online
with `python -c "from reachy_mini_safeshell._core.moves import emotions_dir; emotions_dir()"`.

Pollen's `reachy_mini_rust_kinematics` (git tag v1.0.3) depends on PyO3, so building the crate needs a Python
interpreter (`PYO3_PYTHON`) even for `cargo test`. `.cargo/config.toml` sets the macOS link flags that crate needs.

## Parity with the study

The [collision study](https://github.com/cpoisson/reachy_mini_collisions_study) owns the Python reference, parity runs, benchmarks and proposed Pollen integration. SafeShell keeps the golden vectors used by its tests (`crates/safeshell/tests/data/golden_predictive.json`). `tests/data/causal_reference.json` holds the reference's verdicts on what the live filter sends; after a change to that filter, write it again with the study's `experiments/10_parity_safeshell/causal_check.py --golden`.

## Relation to the study

| Study | Here |
|---|---|
| `reachy_collision/filter_v2.py`, `filter.py` (Python reference) | `crates/safeshell/src/predictive.rs`, `target.rs` |
| `native/src/` (the earlier Rust port) | `crates/safeshell/src/` |
| `reachy_collision/filter_v2_config.json` | `crates/safeshell/data/predictive_config.json` (`track_model` refers to the shipped file name) |
| `results/tracking_model.json` (coupled model, #42) | `crates/safeshell/data/tracking_model.json` |
| `reachy_collision/rod_lip.py`, `rods.py`, `geometry.py` | `crates/safeshell/src/assets.rs` |
| `reachy_collision/check.py` (geometry part) | `crates/safeshell/src/check.rs`; the report stays in `_core/check.py` |
| `data/played_2026-12-16/*.json` | `tests/data/played_2026-12-16/` |
| `geometry/` (reference pieces) | not shipped: `REACHY_SAFESHELL_REFERENCE_GEOMETRY` |

Last synced with the study's `main` at a3e2639 (PR #45; study issues #41 and #44 ported here).

## Third-party licences

The wheel and the sdist ship `THIRD_PARTY_LICENSES.md` (`license-files`), the licences of the crates the extension
links statically. Regenerate it after a change of Cargo.lock: `tools/licenses/generate.sh` (cargo-about,
`about.toml`).

## Releases

Set the version in `pyproject.toml`, `Cargo.toml` (workspace) and `reachy_mini_safeshell/_core/__init__.py`,
update `CHANGELOG.md`, merge, tag `v<version>` on `main`, then run `wheels.yml` on the tag (see publishing.md).

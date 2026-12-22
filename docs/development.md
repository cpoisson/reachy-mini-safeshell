# Development

For contributors. Create and activate a Python 3.12+ virtual environment, with a Rust toolchain installed. The commands below build the extension and run the test suites.

## Layout

| Path | What it is |
|---|---|
| `crates/safeshell/` | The product: the Rust library (geometry, kinematics, tracking model, filters v1 and v2, checker, daemon-hook logic), usable without Python. `data/` holds the shipped parameter file and tracking model |
| `crates/safeshell-py/` | The PyO3 bindings: the extension module `reachy_mini_safeshell._native` (abi3, Python >= 3.12) |
| `reachy_mini_safeshell/` | The thin Python layer: the public API (`check`, `protect`, `guard`, `SafePoseFilter`, `play`, `to_dataset`, `load`, `Trajectory`, `Envelope`), the CLIs, the daemon adapter, move loading, the cache. `data/` holds copies of the crate's data files (a test keeps them identical) and the geometry build's reference |
| `reachy_mini_safeshell/_core/build_geometry.py` | The one-time geometry build (CoACD, trimesh; the `geometry` extra), a setup tool, not runtime (docs/decisions/0001-rust-first.md) |
| `tests/` | Python tests of the bindings and the API. `tests/data/played_2026-12-16/` holds the targets of 13 moves recorded on the robot |
| `crates/safeshell/tests/` | Rust tests; `data/golden_v2.json` holds the reference's golden vectors |
| `.github/` | `tests.yml` (lint, cargo test, pytest), `wheels.yml` (wheels, sdist, smoke tests, publishing) |

## Tests

```sh
uvx ruff@0.11.6 check .
python -m pip install -e ".[dev]"           # builds the extension into the active venv
safeshell-build-geometry                    # one-time setup for geometry tests
export SAFESHELL_TEST_REACHY_MINI="$(python -c 'from reachy_mini_safeshell._core._cache import reachy_mini_dir; print(reachy_mini_dir())')"
export SAFESHELL_TEST_RIM60="$(python -c 'from reachy_mini_safeshell._core.build_geometry import rim60_pieces_dir; print(rim60_pieces_dir())')"
cargo test -p safeshell --release           # Rust: unit tests, and the robot-geometry tests
HF_HUB_OFFLINE=1 python -m pytest -q        # Python: bindings and API
```

The smoke test checks an installed wheel, not the editable install above. In another virtual environment with the
wheel installed and the shell model built, run it from outside the checkout:
`python /path/to/checkout/.github/scripts/smoke.py --expect-geometry rim60`.

The Rust tests that need the robot's geometry read Pollen's data from an installed `reachy_mini`
(`SAFESHELL_TEST_REACHY_MINI`) and a built rim60 (`SAFESHELL_TEST_RIM60`), as set above.
Without them they return early; with `SAFESHELL_TEST_REQUIRE_ASSETS=1` (CI) they fail instead. Pointing
`SAFESHELL_TEST_RIM60` to the study's reference pieces with `SAFESHELL_TEST_STRICT=1` compares the predictions
with the golden vectors at 0.05 mm instead of the build tolerance (0.5 mm). Run `cargo test -p safeshell`, not
`--workspace`: the bindings crate turns on PyO3's `extension-module`, which a test binary cannot link.

The Python tests read the emotions library from the Hugging Face cache at a pinned revision. Fetch it once online
with `python -c "from reachy_mini_safeshell._core.moves import emotions_dir; emotions_dir()"`. Two tests compare
against the study's reference shell pieces: they run when `REACHY_SAFESHELL_REFERENCE_GEOMETRY` points to the
study's `geometry/` directory.

Pollen's `reachy_mini_rust_kinematics` (git tag v1.0.3) depends on PyO3, so building the crate needs a Python
interpreter (`PYO3_PYTHON`) even for `cargo test`. `.cargo/config.toml` sets the macOS link flags that crate needs.

## Parity with the study

The [collision study](https://github.com/cpoisson/reachy_mini_collisions_study) owns the Python reference, parity runs, benchmarks and proposed Pollen integration. SafeShell keeps the golden vectors used by its tests (`crates/safeshell/tests/data/golden_v2.json`).

## Relation to the study

| Study | Here |
|---|---|
| `reachy_collision/filter_v2.py`, `filter.py` (Python reference) | `crates/safeshell/src/v2.rs`, `filter.rs` |
| `native/src/` (the earlier Rust port) | `crates/safeshell/src/` |
| `reachy_collision/filter_v2_config.json` | `crates/safeshell/data/filter_v2_config.json` (`track_model` refers to the shipped file name) |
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

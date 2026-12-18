# native/: reachy-mini-safeshell-native

The optional Rust extension of reachy-mini-safeshell (import name `reachy_mini_safeshell_native`), built with
maturin and PyO3. It holds the head/shell clearance (parry3d GJK/EPA), filter v1 (`Filter`) and filter v2
(`FilterV2`, full and causal modes) and calls Pollen's IK/FK crate (`reachy_mini_rust_kinematics`) directly.
It carries no geometry: `reachy_mini_safeshell._core._native` builds the objects from the Python geometry
profiles, the kinematics data of the installed `reachy_mini` and `filter_v2_config.json`.

```sh
pip install maturin
cd native && maturin develop --release     # into the active virtual environment
python -m pytest native/tests              # parity with the Python filters (from the repository root)
```

`.cargo/config.toml` sets the macOS link flags the kinematics crate needs. The parity reports, benches and
evaluation scripts of the port are in the study repository (`native/`).

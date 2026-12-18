# Changelog

## 0.1.0 (unreleased)

First release of the package from its own repository. The code comes from the study repository
(cpoisson/reachy_mini_collisions_study), whose own pre-release history stays there.

- One public module, `reachy_mini_safeshell`: `check`, `protect`, `SafePoseFilter`, `play`, `to_dataset`, `load`,
  and the `check`, `build_geometry` and `bench` entry points (`safeshell-check`, `safeshell-build-geometry`,
  `safeshell-bench`). The implementation moved to `reachy_mini_safeshell._core`.
- Daemon adapter `reachy_mini_safeshell.daemon_hook` (`make_filter_v2_causal`, `make_filter`) and the proposed
  hook for `reachy_mini` 1.15.1 and 1.16.0 in `upstream/`.
- Optional native extension `reachy-mini-safeshell-native`, now imported as `reachy_mini_safeshell_native`.
- The shell model is built locally from the installed `reachy_mini` meshes; no mesh ships in the distributions.
- Filter v2 synced with the study's main at a3e2639: coupled tracking model, head margin from the approach speed
  per region, rod 5's own rule, shaping smoothing. Python only: the native causal filter (daemon hook) keeps the
  per-motor lag models and the static regional margin until the native port catches up.
- coal-library is optional (`[coal]` extra), no longer a default dependency: its dependencies need numpy < 2.4.
  Distances come from the native wheel where a caller can use it, then coal, then the pure-NumPy GJK/EPA.
  `check()` scans use the native wheel when it is installed.
- `Trajectory.duration` and `Trajectory.evaluate(t)`, so a protected copy replaces a reachy_mini `Move`.
- `safeshell.check` stays callable after `import reachy_mini_safeshell.check`.
- The filter v2 lag models are referenced as `data/...` in `filter_v2_config.json`. `results/...` references still
  resolve to the shipped copies.

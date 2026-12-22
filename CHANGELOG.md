# Changelog

## 0.1.0a1 (unreleased)

The first publish, a pre-release. Rust-first (#3): the runtime is Rust only, in one distribution.

- One distribution, `reachy-mini-safeshell`, with the Rust extension (`reachy_mini_safeshell._native`, abi3 wheels
  for Linux x86_64/aarch64, macOS arm64, Windows x86_64). The `reachy-mini-safeshell-native` distribution and the
  `[native]` and `[coal]` extras are gone; numpy is the only scientific dependency (scipy and coal are no longer
  needed). An unsupported platform fails at import with the list of wheels.
- The Rust crate `safeshell` (crates/safeshell) is the product, usable without Python: geometry (STL meshes,
  hulls, the rim band, the rod geometry read from the installed reachy_mini), filters v1 and v2, the checker, the
  daemon-hook logic. The Python filters, GJK/EPA fallbacks and lag models are removed from the package; the Python
  reference filter lives in the study.
- Filter v2 in Rust is the study's latest (#41, #44): the coupled 9-parameter tracking model, the per-region head
  approach-speed rule, rod 5's own rule, shape_smooth_ticks, everything read from the shared parameter file
  (shipped with the crate and the package). Saturating the targets at the joint limits before the tracking model is
  ported but off by default (`saturate_targets`): see decision 0001.
- `SafePoseFilter` is filter v2 in its causal mode (rim60); `filter="v1"` keeps the targets-only filter. Pass the
  move's name as `tag` so that retract moves rest on the shell. It raises `NoSafeOutput` when it has nothing
  checked to send; `reset(measured_pose)` continues from a measured pose; `unlatch()` is explicit and logged;
  `protected=True` targets (a protected copy) are not filtered twice, and `play(..., safe_filter=f)` does it.
- Enforce semantics (app filter and daemon hook): a seed inside the margins after the projections is never
  accepted; after a gap in the calls the filter carries on from its last output, or reseeds from a measured pose,
  never silently from the request; a latch is cleared only by `unlatch()`; filter v1's seed out of reach gives no
  output. The pipelined daemon-hook mode runs on a Rust worker thread.
- A missing rim60 shell model raises `GeometryNotBuilt` with the build command
  (`uvx --from "reachy-mini-safeshell[geometry]>=0.1.0a1" safeshell-build-geometry`); there is no
  silent fallback to Pollen's coarse blocks (`REACHY_SAFESHELL_AUTO_BUILD=1` builds on first use).
- `Envelope` keeps the head-shell queries; its `rods=True` option (rod capsules against the shell) is removed.
- `safeshell-bench --full` times the full mode.
- The wheel and the sdist ship `THIRD_PARTY_LICENSES.md`, the licences of the statically linked crates (Pollen's
  kinematics crate, parry3d, nalgebra, PyO3, ...).
- The gate rejects a NaN slack or floor; a NaN term of a candidate counts as -inf.
- `safeshell-monitor` (#25): watch a robot run from a computer. It reads the daemon's state stream, never sends a
  command, and computes the head and rod clearance of the measured pose on the rim60 model. A local page shows one
  status with its reasons, and the run is recorded with a per-move summary (`--summary DIR`). `SAFESHELL_TRACE=<file>`
  makes `SafePoseFilter` write one JSON line per step from a background thread, with no file I/O in the control loop.
  The monitor reads the trace from a file or stdin and shows the filter's change on reachable poses, its classes,
  late ticks and step time.
- Publishing: one trusted publisher; publish only from a `v*` tag on `main`; the publish action is pinned.

## Bootstrap (not published)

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

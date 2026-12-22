# Changelog

## 0.1.0a1 (unreleased)

The first publish, a pre-release. Rust-first (#3): the runtime is Rust only, in one distribution.

- `protect` no longer returns a copy marked protected that still reaches into the model (#21). A first frame the
  filter cannot accept (inside the shell or the margins, past a joint limit, out of reach) is replaced by the closest
  accepted pose toward it, with both filters; live Target clearance does the same for a seed inside its margin. A move
  named like a retract move but deeper than Pollen's is filtered like any move. A non-finite frame raises
  `ValueError`, and `check` calls it a hit. A copy that would still hit raises the new `NoSafeCopy` and is not
  cached; copies cached before this change are made again. Library moves whose copies change: `understanding1`
  (first frame out of reach, both filters), and with Target clearance `wake-mini-up` (first frame inside the shell;
  its copy no longer hits) and `grid_snap` (first frame inside the margin, `pollen-fine`).

- The filters are named by what they do, as in the study (#26): Predictive clearance (`filter="predictive"`, the
  default) and Target clearance (`filter="target"`); daemon factories `make_predictive_filter` and
  `make_target_filter`. The `v2`/`v1` spellings and the earlier factory names stay accepted; `meta["filter"]` and
  `SafePoseFilter.filter` hold the new name. Filter behaviour is unchanged.

- `play` trusts a protected copy only when it matches `safe_filter` (filter, geometry and build, settings, package
  version) and is unchanged since `protect`; otherwise it filters every frame and warns (#14).

- The live filter (`SafePoseFilter`, `guard`, the daemon hook) keeps its margins better (#20): its tracking model looks
  1 s back instead of 0.6 s (`memory_s`), and a rod inside its margin no longer lets the head into its own. Found by
  judging what it sends with the study's Python reference; the verdicts are pinned in `tests/data/causal_reference.json`.

- One distribution, `reachy-mini-safeshell`, with the Rust extension (`reachy_mini_safeshell._native`, abi3 wheels
  for Linux x86_64/aarch64, macOS arm64, Windows x86_64). The `reachy-mini-safeshell-native` distribution and the
  `[native]` and `[coal]` extras are gone; numpy is the only scientific dependency (scipy and coal are no longer
  needed). An unsupported platform fails at import with the list of wheels.
- The Rust crate `safeshell` (crates/safeshell) is the product, usable without Python: geometry (STL meshes,
  hulls, the rim band, the rod geometry read from the installed reachy_mini), both filters, the checker, the
  daemon-hook logic. The Python filters, GJK/EPA fallbacks and lag models are removed from the package; the Python
  reference filter lives in the study.
- Predictive clearance in Rust is the study's latest (#41, #44): the coupled 9-parameter tracking model, the per-region head
  approach-speed rule, rod 5's own rule, shape_smooth_ticks, everything read from the shared parameter file
  (shipped with the crate and the package). Saturating the targets at the joint limits before the tracking model is
  ported but off by default (`saturate_targets`): see decision 0001.
- `SafePoseFilter` is Predictive clearance, live; `filter="target"` selects Target clearance. Pass the
  move's name as `tag` so that retract moves rest on the shell. It raises `NoSafeOutput` when it has nothing
  checked to send; `reset(measured_pose)` continues from a measured pose; `unlatch()` is explicit and logged;
  `protected=True` targets (a protected copy) are not filtered twice, and `play(..., safe_filter=f)` does it.
- `guard(robot, rate_hz).set_target(head, antennas, body_yaw, tag)` sends live targets through the filter (#29): it
  never raises for SafeShell, runs unfiltered with one error when SafeShell can't load (`active` is False), restarts
  from the measured pose after 0.5 s without a checked pose (start, `goto_target`, latch), sends the antennas alone
  when there is no safe pose, and logs holds over 0.5 s at most every 5 s. It returns the pose sent, or `None`.
- Enforce semantics (app filter and daemon hook): a seed inside the margins after the projections is never
  accepted; after a gap in the calls the filter carries on from its last output, or reseeds from a measured pose,
  never silently from the request; a latch is cleared only by `unlatch()`; Target clearance's seed out of reach gives no
  output. The pipelined daemon-hook mode runs on a Rust worker thread.
- The shell shape is Pollen's fine collision meshes, shipped with `reachy_mini` (#32): nothing to build. The rim60
  shape, `safeshell-build-geometry`, `GeometryNotBuilt` and the `geometry` extra of the TestPyPI build are removed.
- `Envelope` keeps the head-shell queries; its `rods=True` option (rod capsules against the shell) is removed.
- `safeshell-bench --full` times Predictive clearance with the whole move known.
- The wheel and the sdist ship `THIRD_PARTY_LICENSES.md`, the licences of the statically linked crates (Pollen's
  kinematics crate, parry3d, nalgebra, PyO3, ...).
- The gate rejects a NaN slack or floor; a NaN term of a candidate counts as -inf.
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

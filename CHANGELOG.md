# Changelog

## 0.1.0a7 (2026-12-31)

A pre-release that keeps the top ends of the rods off the shell, live and with `adjust`. You do not need to change your app.

**What changes for your app**

- SafeShell now keeps the top ends of the rods off the shell: the studs screwed to the head, and the sockets around them (#117).
  The head goes back less when it is low: 4.3 mm less in the posture where the robot hit.
- With `adjust`, 17 of the 107 library moves change by more than 0.1 mm. Copies in the cache are made again. Files that you wrote
  with `to_dataset` are not: write them again.
  - `dance3`, `reprimand2`, `go_away1`, `boredom2`, `chin_lead`, `calming1` and `dying1` change the most, by 15 to 47 mm in places.
    They were already corrected a lot, and take another way there.
  - `headbanger_combo` and `exhausted1` change by up to 8 mm, `disgusted1` by 5 mm, `jackson_square` by 3 mm.
  - `sad1`, `reprimand3`, `wake-mini-up`, `furious1`, `grid_snap` and `downcast1` change by 2.3 mm or less.
- Live, 20 moves change by more than 0.1 mm. The largest changes are in `headbanger_combo` (28 mm), `dying1` (23 mm), `go_away1`
  (11 mm), `reprimand2` (7 mm), `jackson_square` (6 mm) and `dance3` (5 mm).
- `headbanger_combo` is less fluid, mostly with `adjust`: the rod ends pass the back rim there at 200 mm/s, 3 mm from it.
- The first `SafeShell` or `SafePoseFilter` of a process takes about 0.15 s to create. The next ones take about 3 ms, about 95 ms
  before, on one laptop (#113).

**Fixed**

- On one robot, the two rod ends at the back hit the back rim hard when the head went down fast, low, back and leaning forward
  (#117). SafeShell did not know these parts: they are outside the shape of the head, and thicker than the rods. Their shape now
  comes from Pollen's meshes. They keep 2.3 mm from their surface at rest, and more at speed. They do not rest on the shell in a
  slow contact either.

**Tested, and known limits**

- The owner tried this code on one Reachy Mini Wireless on 2026-12-31. He lowered the head slowly, then fast, from postures around the
  one that hit, and felt no hit. In the recorded posture, held still, the measured gap in the model goes from -1.1 mm to +0.6 mm. The
  numbers on the library moves come from simulation.
- With the head leaned far back and moving fast, the rod ends can still graze the rim, by about 0.5 mm in the model. This was
  seen on one robot.
- On the robot's computer, 1 call of 9,260 took more than 20 ms: 21.3 ms. The requests were hard ones.
- In rare cases, the head stays held although its target is clear: 35 of 25,000 difficult starts in simulation, 28 before. `status`
  is then `"blocked"` or `"unknown_prediction"`. Another target, or a new `SafeShell`, can free it.
- The other limits of 0.1.0a6 below still apply.

## 0.1.0a6 (2026-12-30)

A pre-release that corrects live motion: the head no longer jumps when its target is still, it almost never stays held when its
target is clear, and the body yaw is the one that the robot takes. You do not need to change your app.

**What changes for your app**

- `set_target` returns the body yaw that the robot takes (#41). As the daemon does, SafeShell keeps the body within 160°, and
  within 65° of the head. For example, a head at 100° with `body_yaw=0` turns the body to 35°. Before, it returned the yaw
  that you asked. `SafePoseFilter.step` does the same.
- Without `body_yaw`, or with `None`, the body keeps the yaw that you asked last, also when a limit has changed it (#41).
- A head that turns past 180° from the front, with the body on the same side, stops at 179.5° (#41). It comes back when its
  target does. Before, the daemon turned the body the long way round.
- `adjust` gives the same copies of the 107 library moves as 0.1.0a5. A move of your own changes only if it goes past the limits
  above. The margins and the depth limits do not change.
- Live, 30 of the 107 library moves change a little (#105), 10 of them by more than 1.5 mm or 1.5° at one tick at least. The mean
  distance to their targets is the same. Resting moves that start on the shell rest as before.

**Fixed**

The numbers come from simulation.

- The head no longer jumps when its target is still (#105). When a target came back out of the shell, or just after a jump of the
  target, a correction could send the head to the other side of the target, by up to 19 mm in one tick. It also occurred at
  the end of `waiting`, when the app asked for the pose already held: 13 mm, now 1.5 mm. A step away from the target, or to its
  side, now has a limit.
- `SafeShell` starts again from the right pose at a strong tilt (#104). Near the motors' limits, two poses of the head can fit
  the same motor angles, and a restart could take the wrong one: the head could jump by up to 7.5 mm and 17°. The filter no longer
  sends a pose near the point where the two meet, or past it. For a target there, the head stops 1 to 6 mm short in the
  cases tested.
- The head almost never stays held when its target is clear (#99). After 0.2 s, it goes slowly toward neutral until it finds a
  way. No step brings the head or a rod nearer to the shell than it was, or than 3 mm, with a tolerance of 0.05 mm. Of 7,808
  slow presses, 1 stays held (11 before). Of 25,000 random starts, 28 stay held (268 before).
- SafeShell checks the head against the body yaw that the robot takes (#41). Before, it could check it against another one: up to
  125° away, with an app that looks to the side and behind.

**Tested, and known limits**

- The owner tried this code on one Reachy Mini Wireless on 2026-12-30, from a live demo: a slow press to the rim, then
  the center; `waiting`, then the center; body and head turned together; free play. No jump at rest and no stuck head were seen.
  The filter ran on another computer, not on the robot's own.
- The speed was measured on the robot's computer: 18 ms at worst for a step of 20 ms, as with 0.1.0a5. The new way out of a
  hold (#99) was not reached in that measurement.
- A very light touch can remain at the front of the shell.
- The head can move fast toward a target that has just jumped: up to about 11 mm or 11° in one step.
- In rare cases, the head still stays held although its target is clear, most often with a rod near the rim. `status` is then
  `"blocked"` or `"unknown_prediction"`. Another target, or a new `SafeShell`, can free it.
- With a still target that the filter refuses, the head can move slowly back and forth.
- A hold is not always logged, and `"request_unsafe"` also means "out of reach" (#109).
- `goto_target`, and `play` with `goto_start_s` above 0 (the default), start in the daemon from the pose that it reports. If this
  pose is wrong, the head can jump, and SafeShell does not see it. If SafeShell logs a wrong pose, put the head near neutral and
  restart the daemon first.

## 0.1.0a5 (2026-12-29)

A pre-release. `guard` is now `SafeShell`, live and adjusted moves keep larger margins, and several causes of a head that jumps or
stays held are fixed. Python 3.11 is supported.

**What to change in your app**

- Use `SafeShell(mini)` in place of `guard(mini)` (#86). `guard` still works, with a `DeprecationWarning`.
- Remove `tag` from your calls to `set_target`: the argument is gone, and passing it raises `TypeError` (#86). It had no
  effect. `SafePoseFilter.step` still accepts it, and ignores it.
- Pass `body_yaw=0.0` if you want the body to face the front (#85). Without `body_yaw`, or with `None`, `set_target` now keeps
  the body where it is, as the SDK does. Before, leaving it out turned the body to the front.
- If you call `SafePoseFilter.reset` or `unlatch` with a measured pose, handle `ValueError`: they raise it for a pose that
  the head cannot have (#101). `SafeShell` does this check for you.
- If a move must rest on the shell (`waiting`, `mini-deep-sleep`, `toc-toc-toc`, `wake-mini-up`), play its adjusted copy:
  `play(adjust("waiting"), mini)` (#92). Through `SafeShell`, these moves now rest only if the head is measured near their first
  pose, within about 1 mm, when `SafeShell` starts or starts again. If not, the head stays clear of the shell.
- Look again at your moves with `adjust`: the larger margins change some of them. Copies in the cache are made again. Files
  that you wrote with `to_dataset` are not: write them again.

**Changed**

- Larger margins, live and in `adjust` (#98): 4 mm at the front of the shell, 2.5 mm at 45° on each side of it, and 2 mm for
  each rod (`head_static_mm`, `rod_static_mm`). On the robot, the cheek touched the shell when the head turned, and the rods
  touched the back rim. With `adjust`, 44 of the 107 library moves change by more than 0.5 mm or 0.5°. `go_away1` and
  `calming1` lose the most range. The resting moves do not change.
- Live, only a slow approach may touch the shell (#92). After a fast approach, the head stays clear until the target has gone
  6 mm away, however long the target waits. Before, the head went down to it after 2 s. The setting `slow_rearm_s` is gone; a
  parameter file that has it still loads.
- No slow contact at the front of the shell, live and in `adjust` (#92): when the head leans forward or turns there, it keeps the
  normal margins. The new setting `slow_none_deg` gives the range. The resting moves rest on the sides, so they do not change.
- A slow contact stops at a depth limit for each side of the shell, live and in `adjust` (#92). The new setting is
  `slow_depth_mm`. The limit at the back comes from one reading on one robot.
- Live, when the tracking model has no solution for a pose, `SafePoseFilter.last` gives NaN for the predicted distances and
  the slack, with the new flag `unknown_prediction` (#95). Before, it gave −∞ without a flag.

**Added**

- `SafeShell.status` says why the head stays short of its target (#92, #95, #101): `"ok"`, or `"no_slow_approach"`,
  `"depth_limit"`, `"request_unsafe"`, `"blocked"`, `"unknown_prediction"`, `"budget"`, `"latched"`, `"unknown_pose"`,
  `"error"` or `"inactive"`. The integration guide says what each one means and what the app can do. `SafePoseFilter` gives
  the reason of a hold in `last["hold"]`.
- Python 3.11 (#90). The wheel (`abi3-py311`) works on Python 3.11 and newer.

**Fixed**

- `SafeShell` no longer starts from a wrong head pose (#101). The daemon can report one, because the same motor angles fit more
  than one assembly of the platform. On one robot with daemon 1.16.0, it reported yaw -179° and z -58 mm for a head near
  neutral, and the first pose sent would have been a jump down into the shell. `SafeShell` now compares the reported pose with
  the motors, and starts from the pose of the motors if they do not match. If it finds no pose, it sends no head, and
  `status` is `"unknown_pose"`. The daemon hook does not use a pose that the head cannot have.
- The head no longer jumps for one tick while the body is turned (#88). For a request beyond the joint limits, the filter
  could send a pose turned by up to 170°. `adjust` had the same fault: its copies of `go_away1` and `reprimand2` change.
- Live, three causes of a head held for good are fixed:
  - On a strong tilt where the tracking model has no solution, the filter refused every step (#95). It now moves the head
    slowly toward neutral, and checks the joint limits, the head and the rods at each step.
  - Near the rods, with a clear target, the head now leaves slowly after 0.2 s (#49). `last["cls"]` is then `"leaving"`.
  - Inside a margin, a rounding error could refuse every step out (#49, #95).
- `set_target` with `body_yaw=None` sends the head. Before, it sent the antennas only (#85).

**Tested, and known limits**

- The code was tried on one robot, a Reachy Mini Wireless. With the new margins, the head turned to 45° with 0.3 to 1 mm
  left, measured. The counts on library moves and the searches for held heads come from simulation.
- A very light touch can remain at the front of the shell.
- Live, the head can still stay held near the rods although its target is clear (#99). It is rare: 11 of 7,808 slow presses in
  simulation. `status` is then `"blocked"`. Another target, or a new `SafeShell`, can free the head.
- `goto_target`, and `play` with `goto_start_s` above 0 (the default), start in the daemon from the pose that it reports. If this pose is
  wrong, the head can jump, and SafeShell does not see it. If SafeShell logs a wrong pose, put the head near neutral and
  restart the daemon first.

## 0.1.0a4 (2026-12-24)

A pre-release. The filters have their public names in the code, and one bug is fixed. The filters' settings and results
do not change. Copies made by `adjust` with an older version are made again.

**Changed**

- The code uses the filters' names, Predictive clearance and Target clearance, instead of v2 and v1 (#65). The public
  `filter=` names (`"predictive"`, `"target"`) do not change.
  - The setting `SAFESHELL_V2_CONFIG` is now `SAFESHELL_PREDICTIVE_CONFIG`. The older name is still read when the new
    one is not set or is empty.
  - The shipped parameter file `data/filter_v2_config.json` is now `data/predictive_config.json`.
  - Daemon hook: `DaemonPoseFilterV2` is now `DaemonPredictiveFilter` and `DaemonPoseFilter` is now
    `DaemonTargetFilter`. The older names stay as aliases, as do `make_filter_v2_causal`, `make_filter` and the
    `FACTORIES` keys `"v2-causal"` and `"v1"`.
  - The extension module `reachy_mini_safeshell._native` (internal): `FilterV2`, `Filter` and `HookV2` are now
    `PredictiveFilter`, `TargetFilter` and `PredictiveHook`, with no aliases.
  - Rust crate `safeshell`: the modules `v2` and `filter` are now `predictive` and `target`; `FilterV2`, `TickV2`,
    `config::V2Config` and `hook::HookV2` are now `PredictiveFilter`, `PredictiveTick`, `config::PredictiveConfig`
    and `hook::PredictiveHook`; `Filter`, `Config` and `TickOut` are now `TargetFilter`, `TargetConfig` and
    `TargetTick`. No aliases.

**Fixed**

- With the shipped settings, Predictive clearance always uses the built-in tracking model. Before, a file named
  `tracking_model.json` in the current directory replaced it, and `adjust` could reuse a copy made with the other
  model (#70).

## 0.1.0a3 (2026-12-23)

The first release on PyPI, a pre-release. SafeShell keeps Reachy Mini's head and Stewart rods off its body shell:
`check` a move, `adjust` it, or send live targets through `guard`. Tried on one robot, where slight touches remain on
some moves.

If you tried 0.1.0a2 from TestPyPI, change `protect` to `adjust`.

**Changed**

- `protect` is now `adjust` (#53): `safeshell.adjust(move)`, with no alias for the old name. It returns the same
  copy. The copy's `meta["protected"]` is now `meta["adjusted"]`, `SafePoseFilter.step(..., protected=True)` is
  `step(..., adjusted=True)`, and `SafePoseFilter.last` says `"adjusted"` where it said `"protected"`. Copies cached
  by 0.1.0a2 are made again, and a copy that only has `meta["protected"]` is filtered like any other move.
  `check`, `guard`, `play`, `SafePoseFilter`, `NoSafeCopy` and `NoSafeOutput` keep their names.
- A move may rest on the shell if it is slow, whatever its name (#44). The list of names let down to the shell
  (`KNOWN_SAFE_RETRACT`: `waiting`, `mini-deep-sleep`, `toc-toc-toc`, `sleep`) is gone. `tag` is still
  accepted, and ignored.
  - Slow: the head comes within 3 mm of the shell and, once within 6 mm, never closes by more than 20 mm/s over
    60 ms (`slow_mm_s`, `slow_band_mm`, `slow_window_s`). It is then followed down at 20 mm/s at most toward the
    shell, 10 mm/s along it while it is not lifting off. SafeShell does not limit how hard a slow move presses on the
    shell.
  - `adjust` judges the whole move: `waiting`, `mini-deep-sleep` and `toc-toc-toc` give the copies their names
    gave, under any name; `wake-mini-up` now rests on the shell too; Pollen's `goto_sleep` motion (27 mm/s) and
    every other library move are filtered as before. A slow move's copy is never deeper than the move.
  - Live, a fast approach keeps the margins until the head is 6 mm off the shell again, or its target has been slow
    for 2 s (`slow_rearm_s`): `waiting` right after another move settles within 4 s, and so does the end of
    `goto_sleep`. The speed needs 60 ms of targets or a measured pose: `guard` rests `waiting` on the shell when the head starts near its first pose, and
    `play` starts it at the margins and lets it settle.
  - `check(allow_retract=True)` accepts a slow move at any depth. Target clearance lets no move down any more.
  - A parameter file or Target clearance configuration with `allow_tags` is still read; the names are ignored.

**Fixed**

- Live, the head no longer freezes and then catches up when a correction asks for a pose out of its reach, and
  corrections no longer tip it to the other side of neutral, unless the head is low (#50): on `headbanger_combo`, 75
  held ticks become 0 and the largest shift goes from 36 to 18 mm. A slight stutter remains (#52). `adjust` is
  unchanged.

## 0.1.0a2 (2026-12-23, TestPyPI only)

The first release on PyPI, a pre-release. SafeShell keeps Reachy Mini's head and Stewart rods off its body shell:
`check` a move, `protect` it, or send live targets through `guard`. Tried on one robot, where slight touches remain on
some moves.

Since 0.1.0a1:

**Added**

- `guard(robot).set_target(head, antennas, body_yaw, tag)` sends live targets through the filter (#29). It
  never raises for SafeShell, runs unfiltered with one error when SafeShell can't load (`active` is False), restarts
  from the measured pose after 0.5 s without a checked pose (start, `goto_target`, latch), sends the antennas alone
  when there is no safe pose, and logs holds over 0.5 s at most every 5 s. It returns the pose sent, or `None`.
  It assumes a loop near 50 Hz, the daemon's own rate, and warns once with the `rate_hz` to pass when the loop runs
  more than 10 % away from it (#33).

**Changed**

- The shell shape is Pollen's fine collision meshes, shipped with `reachy_mini` (#32): nothing to build.
- The filters are named by what they do (#26): Predictive clearance (`filter="predictive"`, the default) and Target
  clearance (`filter="target"`), with the daemon factories `make_predictive_filter` and `make_target_filter`. `"v2"`,
  `"v1"` and the earlier factory names are still accepted, but `meta["filter"]` and `SafePoseFilter.filter` hold the
  new names: code that compares them with `"v2"` must change.

**Fixed**

- `protect` no longer returns a copy marked protected that still reaches into the model (#21).
  - A first frame the filter cannot accept (inside the shell or the margins, past a joint limit, out of reach) is
    replaced by the closest accepted pose toward it. Live Target clearance does the same for a start inside its margin.
  - A copy that would still hit raises the new `NoSafeCopy`; a non-finite frame raises `ValueError`, and `check`
    calls it a hit.
  - A move named like a retract move but deeper than Pollen's is filtered like any other.
  - Cached copies are made again. Of the 107 library moves, `understanding1` changes, and with Target clearance
    `wake-mini-up` and `grid_snap`.
- The live filter (`SafePoseFilter`, `guard`, the daemon hook) keeps its margins better (#20): its tracking model looks
  1 s back instead of 0.6 s (`memory_s`), and a rod inside its margin no longer lets the head into its own.
- `play` trusts a protected copy only when it matches `safe_filter` (filter, geometry and build, settings, package
  version) and is unchanged since `protect`; otherwise it filters every frame and warns (#14).

**Removed**

- The rim60 shape, `safeshell-build-geometry`, `GeometryNotBuilt` and the `geometry` extra (#32).

## 0.1.0a1 (2026-12-18, TestPyPI only)

The first build, a pre-release. Rust-first (#3): the runtime is Rust only, in one distribution.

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

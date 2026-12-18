# The daemon hook

For Pollen and daemon maintainers. `reachy_mini_safeshell.daemon_hook` adapts safeshell to a pose-filter hook in
the reachy_mini daemon. The hook sits just before IK, after face tracking and speech wobble have been added, so
the filter sees the pose the motors will be asked to reach. Every pose-space command goes through it, from every
app.

## The hook (not in Pollen's daemon)

`upstream/daemon_pose_filter_hook_v1.16.0.patch` and `..._v1.15.1.patch` hold the same change, adapted to each
tag. Each applies with `git apply` to Pollen's `reachy_mini` tag (checked with `git apply --check`). It adds
about 85 lines in three files, removes nothing, and is off by default:

* `abstract.py`: a `PoseFilter` type, `(head_pose, body_yaw, monotonic_time) -> (head_pose, body_yaw)`, a
  `load_pose_filter("module:factory", mode)` loader, `Backend.set_pose_filter`, and three lines before the IK
  call.
* `daemon.py` and `app/main.py`: `--pose-filter module:factory` and `--pose-filter-mode off|log|enforce`. The
  filter is installed again after a daemon restart.

```sh
git apply daemon_pose_filter_hook_v1.16.0.patch && pip install -e .     # in a reachy_mini v1.16.0 checkout
pip install "reachy-mini-safeshell[geometry,native]" && python -m reachy_mini_safeshell.build_geometry
reachy-mini-daemon --pose-filter reachy_mini_safeshell.daemon_hook:make_filter_v2_causal --pose-filter-mode log
```

## Modes and fail-safe semantics

* `off` (default): the filter is not loaded or called.
* `log`: the filter runs and its output is discarded. Its errors are logged, and the motors receive the request.
* `enforce`: the filter's output goes to IK. If the filter raises, the daemon keeps its previous joints, as it
  does when IK fails.
* A filter that fails to load stops the daemon from starting (state `error`). The daemon never runs without a
  filter it was asked to use. An unknown geometry profile counts as a load failure.
* In `enforce`, the request never passes through unchecked. A failure with an accepted output holds that output.
  A failure without one (a failed or unreachable seed, or a deadline overrun just after a reseed) raises.
* After a gap of more than 100 ms between calls (a joint-space command stopped IK), the filter reseeds from the
  request.

## Factories and settings

| Factory | Filter | Needs |
|---|---|---|
| `make_filter_v2_causal` | Filter v2, causal: lag-model prediction from the outputs already sent, the request extrapolated, rim60 with regional margins, rod checks, a query cap. It is the native port's version: per-motor lag models and a static margin per region, not yet the study's coupled tracking model and speed rule (study #44) | Native wheel, rim60 built |
| `make_filter` | Filter v1: targets only, IK with automatic body yaw, joint limits, clearance, projection | Native wheel |

Environment variables, read once when the backend starts: `SAFESHELL_PIPELINE` (1: pipelined),
`SAFESHELL_MAX_QUERIES` (GJK calls per tick: 600 for v2, 256 for v1), `SAFESHELL_DEADLINE_MS` (off by default),
`SAFESHELL_EXTRAPOLATE` (`velocity`, `accel` or `hold`), `SAFESHELL_V2_CONFIG`, `SAFESHELL_SUMMARY_S` (period of
the INFO summary line, 5 s by default). For v1 only: `SAFESHELL_PROFILE` (`pollen-coarse` or `rim60`) and
`SAFESHELL_MARGIN_MM`.

## Cost and pipelining

On the CM4, with the daemon running, the v2 causal filter costs a p99 of 6.1–6.8 ms per tick inline, in a
20 ms control loop that also does motor I/O.

Pipelined (`SAFESHELL_PIPELINE=1`, opt-in), the filter runs on a worker thread, one tick behind the control loop:

* each call returns the output the worker computed for the previous request and hands over the new one. The
  control loop pays only for the hand-over, and the filter has the whole 20 ms period;
* every command reaches IK one tick (20 ms) later. The lag model is time-invariant, so the predicted poses shift
  in time without changing;
* enforce semantics are unchanged: only accepted outputs are returned, in order. A result that is not ready is
  not waited for: the last output is held (`late` in the records and in the summary line). Every gate check
  already covers a held output;
* the native step releases the GIL.

In Pollen's mockup simulation on a Mac, pipelined calls cost 22–33 µs median on the control loop, with no late
tick in 2,134 calls. The robot was not used for that run.

## Not covered

* Joint-space paths (`set_head_joints`, `goto_joint_positions`, the torque-on pin, raw writes) skip IK and the
  hook. Covering them needs a second gate at the motor write.
* The hook does not know which move is playing, so retract moves (sleep, wake-up) are slowed near the shell
  instead of being allowed to rest on it.
* The filter is seeded from the first request, not from the measured pose.

Measurements and the rest of the analysis: `docs/daemon_integration.md` and `docs/filter_v2.md` in the study
repository (private for now).

# The daemon hook

For Pollen and daemon maintainers. `reachy_mini_safeshell.daemon_hook` adapts safeshell to a pose-filter hook in
the reachy_mini daemon. The hook sits just before IK, after face tracking and speech wobble have been added, so
the filter sees the pose the motors will be asked to reach. Every pose-space command goes through it, from every
app. **It has never run in the daemon on the robot**: everything below is tested offline.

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
pip install reachy-mini-safeshell
uvx --from "reachy-mini-safeshell[geometry]>=0.1.0a1" safeshell-build-geometry   # as the daemon's user
reachy-mini-daemon --pose-filter reachy_mini_safeshell.daemon_hook:make_filter_v2_causal --pose-filter-mode log
```

## Modes and fail-safe semantics

* `off` (default): the filter is not loaded or called.
* `log`: the filter runs and its output is discarded. Its errors are logged, and the motors receive the request.
* `enforce`: the filter's output goes to IK. If the filter raises, the daemon keeps its previous joints, as it
  does when IK fails.
* A filter that fails to load stops the daemon from starting (state `error`). The daemon never runs without a
  filter it was asked to use. A missing shell model counts as a load failure.
* In `enforce`, every output is one the filter accepted, or the last accepted one, held (a deadline overrun, the
  query budget, a late pipelined result). The call raises when there is none to hold: the first request inside
  the margins after the seed's projections, or out of reach, or the filter latched after a reset. A request is
  never passed through unchecked in `enforce`.
* **Gaps.** A call more than 100 ms after the previous one (IK was not run meanwhile, e.g. a joint-space command)
  does not reset the filter. When the hook is given the measured head pose (`measured=`, `measured_body_yaw=`),
  the filter reseeds from it. Without one, a filter that has an accepted output carries on from it: the motors
  held the last joints, so its tracking history stays valid, and its rate limit restarts from that output (the
  jump between the requests before and after the gap does not widen it). A filter with no output seeds from the
  request, accepted only outside the margins.
* **Latch.** `latch_after` (3) failures in a row latch the filter: it holds its last output until
  `unlatch()`, an explicit call that logs a warning. A gap or a reset never clears a latch.

## Factories and settings

| Factory | Filter | Needs |
|---|---|---|
| `make_filter_v2_causal` | Filter v2, causal: the coupled tracking model predicts the measured pose from the outputs already sent, the request is extrapolated, the head rule (per region, from the approach speed) on rim60 and the rod rules (per rod), a query cap. Rust (`safeshell::hook`), with the pipelined mode | rim60 built |
| `make_filter` | Filter v1: targets only, IK with automatic body yaw, joint limits, clearance, projection | a geometry profile |

Environment variables, read once when the backend starts: `SAFESHELL_PIPELINE` (1: pipelined),
`SAFESHELL_MAX_QUERIES` (GJK calls per tick: 600 for v2, 256 for v1), `SAFESHELL_DEADLINE_MS` (off by default),
`SAFESHELL_EXTRAPOLATE` (`velocity`, `accel` or `hold`), `SAFESHELL_V2_CONFIG`, `SAFESHELL_SUMMARY_S` (period of
the INFO summary line, 5 s by default). For v1 only: `SAFESHELL_PROFILE` (`pollen-coarse` or `rim60`) and
`SAFESHELL_MARGIN_MM`.

## Cost and pipelining

On an Apple-silicon Mac, the causal step costs p50 0.18 ms, p99 0.81 ms, max 1.9 ms (`safeshell-bench`, labelled
and typical moves). On the CM4 (`docs/cm4_bench_0.1.0a1.txt`, version 0.1.0a1): standalone `safeshell-bench`,
single process, with the daemon running at about 63 % CPU and a load average of 7 (not an idle machine), causal
p50 2.0 ms, p99 8.1 ms, max 20.7 ms on the labelled and typical moves (8,807 ticks; library 1.9 / 8.2 / 19.9 ms).
The held and bisected ticks, the near-contact ones, reach 17–19 ms, close to and above the 20 ms period.

**Inline enforce on the CM4 is not recommended.** Use the pipelined mode (`SAFESHELL_PIPELINE=1`), which gives the
filter the whole tick period; bounding the inline cost is tracked in issue #6.

Pipelined (`SAFESHELL_PIPELINE=1`, opt-in), the filter runs on a Rust worker thread, one tick behind the control
loop:

* each call returns the output the worker computed for the previous request and hands over the new one. The
  control loop pays only for the hand-over, and the filter has the whole 20 ms period;
* every command reaches IK one tick (20 ms) later. The tracking model is time-invariant, so the predicted poses
  shift in time without changing;
* enforce semantics are unchanged: only accepted outputs are returned, in order. A result that is not ready is
  not waited for: the last output is held (`late` in the records and in the summary line). Every gate check
  already covers a held output;
* the call releases the GIL.

## Not covered

* Joint-space paths (`set_head_joints`, `goto_joint_positions`, the torque-on pin, raw writes) skip IK and the
  hook. Covering them needs a second gate at the motor write.
* The hook does not know which move is playing, so retract moves (sleep, wake-up) are slowed near the shell
  instead of being allowed to rest on it.
* The proposed hook passes no measured pose: after a gap the filter carries on from its last output.

Measurements and the rest of the analysis: `docs/daemon_integration.md` and `docs/filter_v2.md` in the study
repository (private for now).

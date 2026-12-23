# How SafeShell works

This page is for contributors. It tells you how the parts of the code work together and what occurs on each call.
The [README](../README.md) tells you what SafeShell does for an app. [development.md](development.md) tells you how to
build and test it.

## The problem

Reachy Mini has a Stewart platform. Six motors move six rods. The rods hold the head above the body shell. An app
sends head poses with `mini.set_target(head=...)`. Some poses push the head or a rod into the shell. Some fast moves
between two poses also do this.

SafeShell gets the poses that the app wants to send. It returns poses near to them that keep the head and the rods
off the shell. It does not change the timing or the antennas.

All the calculations use one value: the signed distance between two convex shapes, in millimetres. A positive value
means that the shapes are separate. A negative value means that they overlap.

## The large diagram

```
 app code                        Python layer (reachy_mini_safeshell/)        Rust (crates/)
 ─────────                       ────────────────────────────────────        ───────────────────────────
 ss.check(move)          ──▶  api.check ─▶ _core/check.py (report)  ──▶  safeshell::check::Checker
 ss.adjust(move)         ──▶  api.adjust (load, cache, verify)      ──▶  safeshell::v2::FilterV2::run   (full mode)
 ss.guard(mini)          ──▶  api.guard ─▶ api.SafePoseFilter       ──▶  safeshell::v2::FilterV2::step  (causal mode)
 daemon --pose-filter    ──▶  _core/daemon_hook.py                  ──▶  safeshell::hook::HookV2 ─▶ FilterV2::step
                                         │                                     │
                                         └── through the PyO3 extension ───────┘
                                             reachy_mini_safeshell._native (crates/safeshell-py)
```

The code has three layers. Each layer has a different task ([decision 0001](decisions/0001-rust-first.md)):

| Layer | Path | Does | Does not |
|---|---|---|---|
| Rust library | `crates/safeshell/` | All the geometry, the kinematics, the tracking model, the filters, the checker and the daemon-hook logic | Use Python |
| Bindings | `crates/safeshell-py/` | Changes numpy arrays and JSON to Rust types and back, as `reachy_mini_safeshell._native` | Calculate |
| Python layer | `reachy_mini_safeshell/` | The public API, the move loaders, the disk cache, the reports, the logs and the daemon adapter | Collision calculations. There is no Python fallback |

The package does not contain the robot data (meshes, URDF, kinematics). At run time, the Rust code finds the
installed `reachy_mini` package and reads the Pollen files from it (`_cache.reachy_mini_dir()` → `assets::Assets`).

## Layer 1: the collision model

### Frames

Read `reachy_mini_safeshell/_core/frames.py` first. All the other files use its conventions.

- **world**: the SDK frame. A head pose is the 4×4 matrix that you give to `set_target`.
- **body**: the world frame, turned by the body yaw. The shell turns with the body. Thus the head/shell clearance
  is a function of the head pose in this frame only: `T_body = Rz(-body_yaw) · T_world`.
- **shell** (the `body_down_3dprint` link): the frame of the shell pieces.

Lengths are in metres and angles are in radians, unless the name ends in `_mm` or `_deg`. In Rust, a pose is an
`M4`: a row-major `[[f64; 4]; 4]` (`geom.rs`).

### Geometry: `assets.rs`, `core.rs`

`assets::Assets` reads the Pollen STL meshes and the URDF. From them, it makes a **profile**: one convex hull for the
head and a list of convex shell pieces. The default profile is `pollen-fine`. It uses the Pollen fine collision
blocks for the shell and the exact hull of the visual head parts ([decision 0002](decisions/0002-pollen-fine-meshes.md)).

`Assets` also makes two items for the rods:

- the **rim band** (`lip_table`): the edge of the shell opening, as rows of points;
- the rod geometry: the positions of the ball joints of each rod.

`core::Core` does the basic calculation. You give it a head pose in the body frame. It gives the signed distance to
the shell, the nearest piece, the witness points and the contact normal. It uses the parry3d GJK algorithm for the
distance and the EPA algorithm for the depth of an overlap.

The live filter has a time limit. Thus `Core` also has a fast **stage 1**: a lower bound per piece, from bounding
spheres. When the bound shows that a piece is far, the exact calculation is not necessary. The code calls this
two-stage method the **cascade**. One exact GJK/EPA call is one "query". The budget (`max_queries`) counts queries.

In Python, `Envelope` (`_core/envelope.py`) gives the same calculation, if you need clearances only.

### Kinematics: `filter.rs::Kin`, `v2.rs::FastIk`

A head pose is only useful if the robot can get to it. Also, the positions of the rods are a function of the joint
angles. SafeShell calls the Pollen IK/FK crate (`reachy_mini_rust_kinematics`), which the daemon also uses. It also
makes sure that the joints stay in their limits (`assets::JOINT_LIMITS`). `v2.rs` adds a faster analytic IK and a
Newton FK for the inner loops.

### The tracking model: `tracking.rs`

The robot does not get to a target immediately. The motors have a delay, and they can go past the target. Thus a
target with a good clearance can touch the shell during the motion to it.

The tracking model predicts the **measured** joint positions from the history of the joint targets. The model in
`data/tracking_model.json` is a linear model: one rigid head on six servos, with a dead time. The collision study
fitted it on the robot. Because the model is linear, a prediction is a sum of step responses, which the code
calculates before it starts (`Tracking::predict`).

## Layer 2: the two filters

The two filters get a sequence of requested poses. For each pose, they decide what to send. The two filters use the
same procedure:

1. Make a candidate pose.
2. Test the candidate with a **gate**.
3. Send the first candidate that the gate accepts.
4. If the gate accepts no candidate, send the last accepted output again (**hold**).

The difference between the two filters is the test in the gate.

### Target clearance (`filter.rs`, "v1")

This is the simpler filter. Its gate tests the **commanded** pose only:

- The head must be at a minimum of `margin_mm` from the shell.
- The joints must be in their limits.
- The straight segment from the last output to the candidate must also be clear.

`Filter::search` tries these candidates, in this sequence:

1. the request;
2. a projection of the request out of the margin, along the contact normal;
3. a bisection between the last output and the request;
4. a step toward the request, with a rate limit;
5. an "escape": a straight motion out from the shell.

This filter can use all the geometry profiles. The proposed fix of `check` and `adjust(filter="target")` use it.

### Predictive clearance (`v2.rs`, "v2", the default)

`adjust` and `guard` use this filter by default. Its gate tests the motion that the robot **really** does, not only
the target. The gate has three terms:

1. **Target term**: the commanded head must be at a minimum of `head_target_mm` (3 mm) from the shell.
2. **Predicted head term**: the tracking model predicts the measured pose for the next `horizon_s` (0.14 s). It also
   predicts some ticks after that, and the pose at rest. Each predicted head pose must keep a minimum clearance. This
   minimum increases with the **approach speed** toward the shell. It also changes with the position of the nearest
   head point around the body axis: each 45° sector has its own values (`HeadRule`, from `head_static_mm`,
   `head_tau_s` and `head_cap_mm`). A fast approach needs more clearance.
3. **Predicted rod term**: each of the six rods has a similar rule, against the rim band (`RodLip`,
   `rod_requirement`).

The **slack** of a candidate is the smallest of the three terms (`gate_slack`). The gate accepts a slack of 0 or
more. If the last output was already in the margins, the gate also accepts a slack that is not worse than before
(`Floor`). Thus the filter can always move the head out. An unknown prediction has a slack of −∞. The gate never
accepts it.

The same core has two modes.

**Full mode** (`FilterV2::run`, for `adjust`): the filter knows the full move. First, it **shapes** the move with
look-ahead. It finds the ticks where the target or the predicted poses fail, and adds corrections before these ticks.
It smooths the corrections (`smooth_envelope`). It does these steps three times. Then it applies the gate to each
tick of the shaped move.

**Causal mode** (`FilterV2::step`, for `guard`, `SafePoseFilter` and the daemon hook): the filter gets one call for
each control tick. It does not know the future. Read `step_inner` from top to bottom to see a full tick:

1. **Steady shortcut**: if the request is the same as on the last tick and no correction waits, return the last
   output. This step does no calculation.
2. **Effective request** (`effective`): change the request to the body frame. Limit it to the poses that the IK can
   get to and to the yaw limits.
3. **Slow-contact decision** (`slow_tick`, see "Slow contact" below).
4. **Shaping** (`shape_causal`): extrapolate the request over the horizon, because the future is not known. Keep the
   corrections for each future tick. This step can use 40 % of the query budget (`shape_share`).
5. **Gate** (`tick`): apply the rate limit to the shaped target and test it one time. If it fails, move it along the
   constraint with the lowest slack: the target, the worst predicted head pose or the worst rod pose. If this fails,
   do a bisection between the last output and the target. If this also fails, hold.
6. **Records**: add the accepted joints to the tracking history and record the tick.

The class of the output tells you which step gave it: `ordinary`, `shaped`, `projected`, `bisected`, `held`,
`allowed` (slow contact) or `fallback` (a failure).

### Fail-safe procedure

The live filter must never send a pose that it did not test. `FilterV2::step` and `Filter::step` do these steps
around the tick:

- They save the state. They run `step_inner` in `catch_unwind`. They monitor the **budget** (`max_queries`,
  default 600) and the optional **deadline**.
- If an error, a panic or a deadline overrun occurs, they restore the state. In enforce mode, they **hold** the last
  accepted output. In log mode, they send the request without change.
- After `latch_after` failures in sequence, the filter **latches**. It holds until the caller calls `unlatch`.
- If the filter has no accepted output yet, the output is NaN with the flag `no_safe_output`. This occurs when the
  first request is in the margins or out of reach. Python changes this flag to the `NoSafeOutput` exception. The
  caller then keeps its last command.

### Slow contact

Some moves put the head on the shell intentionally, for example the Pollen moves `waiting` and `mini-deep-sleep`.
SafeShell limits the speed, not the force ([decision 0003](decisions/0003-speed-not-force.md)).

The rule is as follows. The request must come to 3 mm or less from the shell. When the request is 6 mm or less from
the shell, it must never close at more than 20 mm/s. If the request obeys the rule, the filter uses the
**gentle-approach rule** (`g6`). It lets the head go down to the shell slowly and does not keep it at the margins.
These ticks have the flag `allowed`.

Full mode applies the rule one time, to the full move (`slow_contact`). Causal mode applies it on each tick, from
the recent gaps of the request (`slow_tick`). In causal mode, a fast approach locks the margins until the request
goes out of the 6 mm band.

### Parameters: `config.rs`, `data/`

All the parameters that you can tune for Predictive clearance are in `data/filter_v2_config.json`. Its `_doc` field
gives the meaning of each key. The tracking model is in `data/tracking_model.json`.

The crate contains the two files (`include_str!`), and the Python package contains copies of them. A test makes sure
that the copies are the same. To use different values without a rebuild, set `SAFESHELL_V2_CONFIG` to an edited
copy. The values that you do not tune (number of iterations, budget, slow-contact constants) are in
`V2Config::default`.

## Layer 3: the entry points

### `check` (`api.check` → `_core/check.py` → `check.rs`)

`check` loads the move. The Rust `Checker` calculates the clearance of each commanded frame. Then Python writes a
report: the frame ranges with risk, the minimum clearance and a verdict (`OK`, `near the margin` or `hits the
model`). The margin is 2 mm on `pollen-fine`.

Two options add simulated conditions:

- `anchor` adds a face-tracking offset;
- `wobble` adds the worst-case speech wobble.

The daemon adds these offsets after the app sends its target, so the app cannot see them. `check` tests the targets
only. It does not use the tracking model. `safeshell-check` is the CLI of the same module.

### `adjust` (`api.adjust`)

`adjust` makes a corrected copy of a recorded move. It does not use the robot. The steps are:

1. `load` changes the input to a `Trajectory` (`_core/moves.py`: times, world head poses, body yaw, antennas). The
   input can be a library name, a dataset file, a `Trajectory` or an SDK `Move`.
2. `adjust` calculates a cache key. The key is a hash of the move content, the filter and its parameters, the
   geometry, the package version and the `reachy_mini` version. If the user cache directory (`_core/_cache.py`)
   contains a `.npz` file with this key, `adjust` returns it.
3. If not, `adjust` runs `FilterV2::run` on the full move. For Target clearance, it runs `Filter::run_move`.
4. The checker tests the result again. If the copy still goes into the model, `adjust` raises `NoSafeCopy`.
5. `adjust` writes `meta` into the copy: the filter, the geometry hash, the versions and a hash of the data to send.
   Then it saves the copy.

`play` sends a trajectory: one `goto_target`, then one `set_target` for each frame. You can give it a
`SafePoseFilter`. Then `play` sends an adjusted copy without a second filter only if two conditions are true: the
`meta` agrees with the filter settings, and the content hash is correct (`_why_not_adjusted`). If not, `play` filters
each frame and writes a warning.

### `guard` and `SafePoseFilter` (`api.py`)

`SafePoseFilter` is a thin wrapper around `_native.FilterV2` in causal mode. `step(head, body_yaw)` returns the pose
to send, or raises `NoSafeOutput`.

Apps use `guard(mini)`. It wraps `mini.set_target` and adds these rules:

- SafeShell never causes an exception. If the filter cannot load, `guard` writes one log message and sends the
  targets without a filter.
- If no tested output occurs for 0.5 s, `guard` starts the filter again from the **measured** head pose. This occurs
  on the first call, after a `goto_target` or after a latch. Thus the filter starts from the real position of the
  head, not from the request.
- If no safe pose is available, `guard` sends the antennas only.
- `guard` measures the loop rate. If the rate is more than 10 % different from `rate_hz`, it writes one warning.

### The daemon hook (`daemon_hook.py` → `hook.rs`)

The app sees only its own targets. The daemon adds face tracking and speech wobble after the app. The hook puts the
filter in the daemon, immediately before the IK, so that the filter sees the final pose. The hook needs a
`--pose-filter` option. The Pollen daemon does not have this option yet. The collision study proposes it.

`hook::HookV2` monitors the gaps between calls. After a gap (the daemon did not run the IK), it starts the filter
again. It can also run **pipelined**: the filter runs on a worker thread, one tick after the control loop. If a tick
is slow, the hook holds the last output and does not delay the loop. The Python side reads the `SAFESHELL_*`
settings and writes the log summaries only.

## A live tick, from start to end

```
app loop (50 Hz)
  guard.set_target(head, antennas, body_yaw)
    ├─ more than 0.5 s since the last tested output? → reset from mini.get_current_head_pose()
    └─ SafePoseFilter.step(head, body_yaw)
         └─ _native.FilterV2.step(...)                     (crates/safeshell-py/src/lib.rs)
              └─ FilterV2::step                            (v2.rs: save state, budget, catch_unwind)
                   └─ step_inner
                        effective request (IK reach, limits)
                        slow_tick → gentle approach (g6) or margins
                        shape_causal (extrapolation, corrections before the ticks)
                        tick: rate limit → gate test
                              (target clearance; tracking model → predicted head and rods)
                              → move along the worst constraint → bisection → hold
              ← (pose, body_yaw, class, slack, flags)
  mini.set_target(head=safe_pose, antennas, body_yaw)   or antennas only, if no pose is safe
```

## Where to start

Read the files in this sequence:

1. `reachy_mini_safeshell/_core/api.py`: all the public API in one file.
2. `reachy_mini_safeshell/_core/frames.py`: the frame conventions.
3. `crates/safeshell/src/lib.rs`, then `core.rs` (`Core::clearance`): the basic calculation.
4. `crates/safeshell/src/v2.rs`: the module comment, then `FilterV2::step` and `step_inner` near the end of the file,
   then `tick` and `evaluate`. On the first read, do not read the cascade functions. They make the queries faster,
   but they never change a result.
5. `crates/safeshell/data/filter_v2_config.json`: the meaning of each parameter.

The tests have the same structure:

- `crates/safeshell/tests/` compares the Rust filters with golden vectors from the Python reference of the study
  (`filter_v2.rs`, `filter_v1.rs`). It also tests the tracking model and the hook.
- `tests/` tests the bindings and the Python API. It includes the verdicts on 13 moves that were recorded on the
  robot.

## Terms

| Term | Meaning |
|---|---|
| clearance, gap | The signed distance between the head and the shell (or a rod and the rim), in mm. A negative value is the depth of the overlap |
| margin | The minimum clearance that a filter keeps above zero (`head_target_mm`, `margin_mm`) |
| slack | The clearance minus the clearance that the gate requires. The gate accepts 0 or more |
| gate | The test that a candidate pose must pass |
| tracking model | The model that predicts the measured joints from the targets (delay, overshoot) |
| approach speed | The speed at which a predicted clearance decreases, in mm/s |
| shaping | Corrections that the filter applies before a tick, so that the gate must stop the head less frequently |
| cascade, stage 1 | Fast lower bounds. When a piece is far, they make the exact GJK/EPA query unnecessary |
| full mode, causal mode | The filter knows the full move (`adjust`), or gets one tick at a time (`guard`, daemon) |
| hold, latch | Send the last accepted output again. A latch holds after many failures, until a call to `unlatch` |
| rim band, lip | The edge of the shell opening. The rods must stay off it |
| v1, v2 | The old names of Target clearance and Predictive clearance. The code and the study still use them |

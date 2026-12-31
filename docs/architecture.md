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

## Overview

```mermaid
flowchart LR
  subgraph app["Your code"]
    check["check(move)"]
    adjust["adjust(move)"]
    live["SafeShell(mini)"]
    daemon["daemon hook"]
  end
  subgraph py["Python layer"]
    report["_core/check.py"]
    api["api.adjust"]
    spf["api.SafePoseFilter"]
    dh["_core/daemon_hook.py"]
  end
  subgraph rust["Rust library"]
    checker["check::Checker"]
    run["PredictiveFilter::run<br>(full mode)"]
    step["PredictiveFilter::step<br>(causal mode)"]
    hook["hook::PredictiveHook"]
  end
  check --> report --> checker
  adjust --> api --> run
  live --> spf --> step
  daemon --> dh --> hook --> step
```

The diagram shows the default filter, Predictive clearance. Each arrow from Python to Rust goes through the bindings,
`reachy_mini_safeshell._native`.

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
- the rod geometry: the positions of the ball joints of each rod, and the shape of its **head end** (`RodEnds`): the stud
  screwed to the head and the socket around it.

`core::Core` does the basic calculation. You give it a head pose in the body frame. It gives the signed distance to
the shell, the nearest piece, the witness points and the contact normal. It uses the parry3d GJK algorithm for the
distance and the EPA algorithm for the depth of an overlap.

The live filter has a time limit. Thus `Core` also has a fast **stage 1**: a lower bound per piece, from bounding
spheres. When the bound shows that a piece is far, the exact calculation is not necessary. The code calls this
two-stage method the **cascade**. One exact GJK/EPA call is one "query". The budget (`max_queries`) counts queries.

In Python, `Envelope` (`_core/envelope.py`) gives the same calculation, if you need clearances only. The section
"Collision method" below gives the details of these calculations.

### Kinematics: `target.rs::Kin`, `predictive.rs::FastIk`

A head pose is only useful if the robot can get to it. Also, the positions of the rods are a function of the joint
angles. SafeShell calls the Pollen IK/FK crate (`reachy_mini_rust_kinematics`), which the daemon also uses. It also
makes sure that the joints stay in their limits (`assets::JOINT_LIMITS`). `predictive.rs` adds a faster analytic IK and a
Newton FK for the inner loops.

### The tracking model: `tracking.rs`

The robot does not get to a target immediately. The motors have a delay, and they can go past the target. Thus a
target with a good clearance can touch the shell during the motion to it.

The tracking model predicts the **measured** joint positions from the history of the joint targets. The model in
`data/tracking_model.json` is a linear model: one rigid head on six servos, with a dead time. The collision study
fitted it on the robot. Because the model is linear, a prediction is a sum of step responses, which the code
calculates before it starts (`Tracking::predict`).

## Collision method

This section tells you how SafeShell calculates a clearance. The filters, the checker and `adjust` all use these
calculations.

### The shapes

SafeShell uses convex shapes only. For two convex shapes, the distance algorithms are fast and they give the exact
result. The model has four parts:

| Part | Shape | Source |
|---|---|---|
| Head | One convex hull of the visual head parts (`assets::HEAD_PARTS`, approximately 2,200 vertices) | The Pollen visual STL meshes |
| Shell | Seven convex blocks (`front_0..2`, `back_0..3`) | The Pollen "fine" collision meshes |
| Rim band | A grid of points on the edge of the shell opening | Calculated from the Pollen visual shell mesh |
| Rods | Six centre lines, and at the head end of each one a ball (radius 4 mm) and a disc (radius 6 mm, 3 mm thick) | The Pollen URDF, and the meshes of the stud and of the rod |

The head hull fills the hollows of the real head. Thus it is never smaller than the real head, and the clearance is
never too large on the head side. The shell blocks are different: they are approximately 1 mm inside the real
opening, and up to 5 mm at some positions. Thus the calculated clearances are a little lower than the real ones. The
margins compensate for this ([decision 0002](decisions/0002-pollen-fine-meshes.md)).

`assets::Profile::build` reads the STL files, puts the vertices in the correct frame and calculates each convex hull
one time. The `pollen-coarse` profile uses the Pollen coarse meshes. The checker can use it, but it does not see some
contacts that the visual mesh shows.

### Head to shell: the signed distance

For each pose, `core::Core` does these steps:

1. Change the SDK head pose to the shell frame: turn it by the body yaw, add the head z offset (0.177 m), then apply
   the inverse of the shell placement (`head_in_shell`).
2. For each shell block, calculate the signed distance between the head hull and the block. If the two shapes are
   separate, the GJK algorithm gives the distance. If they overlap, the EPA algorithm gives the depth of the overlap,
   as a negative value. The code uses the parry3d function `contact_support_map_support_map` for the two cases.
3. Keep the minimum over the blocks.

The result (`Contact`) also gives:

- the **witness points**: the nearest point on the head and the nearest point on the shell;
- the **normal**: the direction that increases the clearance if you move the head along it;
- the shell block that gives the minimum.

The filters use the normal and the witness points. The normal tells them where to push the head out (projection). The
azimuth of the head witness around the body axis selects the region of the speed rule (see below).

### Head to shell: how the code makes the query fast

GJK and EPA need a **support function**: the point of the shape that is the farthest in a given direction. For a hull
with many vertices, a scan of all the vertices is slow. `core::Hull` climbs from vertex to vertex along the edges of
the hull, until no neighbour is farther. On a convex shape, this climb always finds the correct vertex. The climb
starts from the last result, and from a table of start points for large hulls. Thus it usually needs only a few steps.

Most shell blocks are far from the head. The code finds the minimum without a GJK call on these blocks. It uses
**lower bounds**: values that the real distance can never be less than.

- **Bounding spheres**: the distance between the two spheres is a lower bound.
- **Separating axis**: along a direction, the gap between the two shapes is a lower bound. The code tries the last
  GJK normal of the block, and the line between the two sphere centres.

The code examines the blocks nearest first. It stops when the lower bound of the next block is not less than the best
distance found. Thus the result is the same as the result of a GJK call on all the blocks.

In causal mode, the **cascade** goes one step further. Frequently the filter only needs to know if the clearance is
more than a value, not the exact clearance. If a lower bound already shows this, the filter does not do a GJK call.
For the speed rule, a table (`NeedMap`) gives the maximum requirement for each block, so that the bound also works
for the speed rule.

### Rods to rim

The shaft of a rod is not a mesh. It is a straight segment between two ball centres:

- the lower ball, on the motor horn. Its position comes from the motor angle and the URDF joint frames
  (`assets::rod_geometry`);
- the upper ball, on the head. Its position comes from the head pose.

The **rim band** (`assets::lip_table`) is a grid of points. The code cuts the visual shell mesh with a vertical plane
at each degree of azimuth (360 cuts). In each cut, it finds the innermost wall point at each depth from 0 to 25 mm
below the top of the rim (26 rows).

The rod test (`predictive::RodLip`) calculates, for each rod, the distance from the rod centre line to the nearest
band point. It examines only the band points within 8° of the azimuth of the rod. Bounding spheres and capsules
remove the far point groups, with the same result as a full scan. The gate compares this centre-line distance with
the requirement of the rod. The reported rod clearance subtracts an effective radius of 4.4 mm for the rod and the
rim.

**The head ends** (#117). At its top, a rod is not a thin shaft. A stud with a ball is screwed to the head, and the socket of the
rod turns on it. These metal parts come out 10 to 15 mm below the head hull, and up to 6 mm from the centre line. Thus neither
the head hull nor the centre line contains them. On the robot, the two ends at the back hit the back rim during a fast descent.
`RodLip::one_end` calculates the distance from their surface to the rim band, 12° on each side of the ball:

- the ball: a sphere around the ball centre;
- the socket: a flat disc around the same centre, as square to the stud as the direction of the rod permits. A real socket can turn
  a little on its ball. The margin covers this.

The sizes come from the vertices of the Pollen meshes (`Assets::rod_geometry`), not from a fit.

Each rod thus has two **parts** (`RodV`), each with its own distance and approach speed. To have one rule for both, the distance of an
end is the distance from its surface plus the radius of the shaft (2.5 mm), as for a centre line. An end also keeps
`rod_static_mm + rod_margin_mm` (2.3 mm) from its **surface**, at rest too. For a shaft, these 2.3 mm start at the centre line. The
shaft can therefore rest against the rim, and an end cannot. The reported rod clearance is the smaller of the two parts; for an
end, it is the distance from the surface.

The rim band has only the inner side of the wall, from 1 mm below its top. The stem of the stud and the neck under the head are not in
the model. In 88,286 random poses that pass the rules at rest, the ends had 1.15 mm or more to the full meshes, and less than
2 mm in 76 poses.

Only Predictive clearance tests the rods. Target clearance and the checker test the head only.

### Between two ticks

A pose can be clear at tick k and at tick k+1, but the head can touch the shell between them. Thus the gate also
tests the straight motion from the last output to the candidate (`segment_ok`, `segment_lb`):

1. Calculate the maximum displacement of a head point: `dl + r · da`. `dl` is the translation, `da` is the rotation
   angle and `r` is the largest distance from the head origin to a head point.
2. The clearance cannot decrease faster than the head points move. Thus `(clearance at start + clearance at end −
   displacement) / 2` is a lower bound for all the motion. If this bound is sufficient, the motion is clear.
3. If not, test poses along the motion. Predictive clearance uses steps of 0.5 mm (maximum 32 poses). Target
   clearance uses steps of 0.25 mm or less, near its floor (maximum 64 poses).

### Over time: predicted poses and approach speed

The calculations above are for one pose. Predictive clearance applies them to the poses that the tracking model
predicts for the next 0.14 s, then to some later poses and to the pose at rest.

For the head, the clearance that the gate requires increases with the **approach speed**. The approach speed is the
largest closing speed of the predicted minimum clearance in the last 0.1 s. The code counts it only when the head is
less than 15 mm from the shell. The requirement is:

```
required clearance = static(region) + min(cap(region), tau(region) × max(v − 25 mm/s, 0)) + 0.3 mm
```

The region is the 45° sector around the body axis that contains the head witness point. Within 7.5° of a sector
border, the values change linearly to the values of the next sector. The values of each region are in `data/predictive_config.json`. The collision study calibrated them on the robot. Each rod has a similar rule,
with its own values.

The static values at the front (0° and ±45°) and for the rods come from later tests on one robot (#98). There, the head turned 7 to 11°
too far and sat 3 to 4 mm lower than the pose sent, and the prediction was about 3 mm too optimistic. The larger margin covers
this error. A better prediction would let the margin be smaller.

For the head ends of the rods, the prediction was 0.5 mm too optimistic (median), and 2.7 mm for the worst 5 %, on the frames near the
rim of 13 runs recorded on one robot. The 2.3 mm cover most of this at rest and at low speed. The speed rule covers the rest.

### What the model does not see

- The shell blocks are a little inside the real opening (see "The shapes").
- The model uses positions, not forces. It cannot tell a light contact from a strong one
  ([decision 0003](decisions/0003-speed-not-force.md)).
- The checker and Target clearance test the commanded poses only. They do not use the tracking model.
- An app sees only its own targets. The daemon adds face tracking and speech wobble after it. Only the daemon hook
  sees the final pose.
- The live filter tests the predicted motion at the tick rate (50 Hz). Tested at 400 Hz, some moves come a little
  nearer than the rules permit. These are predictions, not contacts seen on the robot. Issue #37 tracks this.

## Layer 2: the two filters

The two filters get a sequence of requested poses. For each pose, they decide what to send. The two filters use the
same procedure:

1. Make a candidate pose.
2. Test the candidate with a **gate**.
3. Send the first candidate that the gate accepts.
4. If the gate accepts no candidate, send the last accepted output again (**hold**).

The difference between the two filters is the test in the gate.

### Target clearance (`target.rs`)

This is the simpler filter. Its gate tests the **commanded** pose only:

- The head must be at a minimum of `margin_mm` from the shell.
- The joints must be in their limits.
- The straight segment from the last output to the candidate must also be clear.

`TargetFilter::search` tries these candidates, in this sequence. Some steps apply only in some conditions, for
example when the request is in the margin or when the filter releases a correction:

1. a release: the last correction, made smaller at the release rate;
2. the request;
3. a projection of the request out of the margin, along the contact normal, then a bisection toward it;
4. a bisection between the last output and the request;
5. a step toward the request, with a rate limit;
6. an "escape": a straight motion out from the shell.

This filter can use all the geometry profiles. The proposed fix of `check` and `adjust(filter="target")` use it.

### Predictive clearance (`predictive.rs`, the default)

`adjust` and `SafeShell` use this filter by default. Its gate tests the motion that the robot **really** does, not only
the target. The gate has three terms:

1. **Target term**: the commanded head must be at a minimum of `head_target_mm` (3 mm) from the shell.
2. **Predicted head term**: the tracking model predicts the measured pose for the next `horizon_s` (0.14 s). It also
   predicts some ticks after that, and the pose at rest. Each predicted head pose must keep a minimum clearance. This
   minimum increases with the **approach speed** toward the shell. It also changes with the position of the nearest
   head point around the body axis: each 45° sector has its own values (`HeadRule`, from `head_static_mm`,
   `head_tau_s` and `head_cap_mm`). A fast approach needs more clearance.
3. **Predicted rod term**: each of the six rods has a similar rule for its centre line and for its head end, against the rim band
   (`RodLip`, `rod_requirement`).

The **slack** of a candidate is the smallest of the three terms (`gate_slack`). The gate accepts a slack of 0 or
more. If the last output was already in the margins, the gate also accepts a slack that is not worse than before
(`Floor`).

**Two assemblies.** Near the motors' limits, two poses of the head can fit the same motor angles. In causal mode, the gate refuses
a pose near the point where the two meet, or past it (`Kin::side`: 1 at neutral, 0 at this point, `SIDE_MIN` is 0.02). Thus a
start from the motor angles finds the pose that was sent (#104). If the last output is already nearer to this point, or past it, a
step must not go farther. Then the head leaves by the usual steps toward its request. Only an adjusted copy can bring the head
there, because the filter does not check these copies. Full mode does not have this test.

**Unknown prediction.** For some poses with a strong tilt, the tracking model gives joints that the platform cannot have. The
prediction then has no solution. It is not clear, and it is not a depth: its terms and its slack are NaN, and the output
has the flag `unknown_prediction`. The gate never accepts such a candidate and never uses it as a floor.

In full mode, the gate uses one floor for the three terms. In causal mode, each term has its own floor. Thus, in
causal mode, a rod that is already in its margin cannot let the head go into the head margin.

The same core has two modes.

**Full mode** (`PredictiveFilter::run`, for `adjust`): the filter knows the full move. First, it **shapes** the move with
look-ahead. It finds the ticks where the target or the predicted poses fail, and adds corrections before these ticks.
It smooths the corrections (`smooth_envelope`). It does these steps three times. Then it applies the gate to each
tick of the shaped move.

**Causal mode** (`PredictiveFilter::step`, for `SafeShell`, `SafePoseFilter` and the daemon hook): the filter gets one call for
each control tick. It does not know the future. Read `step_inner` from top to bottom to see a full tick:

1. **Steady shortcut**: if the request is the same as on the last tick and no correction waits, return the last
   output. This step does no calculation.
2. **Effective request** (`effective`): change the request to the body frame. Limit it to the poses that the IK can
   get to and to the yaw limits.
   **Body yaw** (`Kin::limit_turn`, `keep_turn`): the daemon keeps the body within ±160°, and within 65° of the head. The filter
   applies the same limits first, checks the head against this body, and returns this body yaw. Thus the daemon has nothing to
   change, with automatic body yaw on or off (#41). There are two special conditions:
   - The daemon (1.15.1 and 1.16.0) reads the yaw of the head between -180° and 180°. If the head goes past 180° with the body on the
     same side, the daemon turns the body the long way round, by up to 270°. The filter stops the head at 179.5°.
   - The daemon limits the body to the yaw of the pose sent, not of the request. A correction can change this yaw by a few
     degrees. The filter uses the difference of the last tick. After a jump of the target, the body can thus be up to 3° away
     from the body in the check, for some ticks.
3. **Slow-contact decision** (`slow_tick`, see "Slow contact" below).
4. **Shaping** (`shape_causal`): extrapolate the request over the horizon, because the future is not known. Keep the
   corrections for each future tick. This step can use 40 % of the query budget (`shape_share`).
5. **Gate** (`tick`): apply the rate limit to the shaped target and test it one time. If it fails, move it along the
   constraint with the lowest slack: the target, the worst predicted head pose or the worst rod pose. If this fails,
   do a bisection between the last output and the target. If this also fails, hold.
   **Detour** (`Caps::detour`): the rate limit comes from the fastest step of the request in the last 0.5 s, so that the head can
   catch up. After a jump of the request, it is high for 0.5 s, and a correction that changed sides could use it. Thus the way
   through a step to the request can be longer than the direct way by a small quantity only. Straight away from the request, the
   head goes at the release speed, or at 1.2 times the speed of the request. A jump of one tick does not count as a speed (#105).
   **Way out** (`way_out`, `leave_step`): the search is local, so the head can stay held although the request is clear. After 0.2 s of
   hold, the filter moves the head slowly toward neutral, if the head can rest on the request and the straight way from neutral to
   the request is clear. Thus it cannot move a rod through the rim. Each step is on all axes, or on some of them to go round
   what stops the head (`WAY_OUT_AXES`). The filter tests the commanded pose of each step: the joints must be in their limits, and
   the head gap and the rod distance must not decrease. Above 3 mm, they can decrease to 3 mm. The tolerance is 0.05 mm for the
   full motion, not for each step. A predicted distance inside its margin must not decrease either: the tolerance is 0.05 mm for the head
   and 0.3 mm for the rods, because the distance to the rim has small bumps. The way out ends when the straight way to the request is
   clear and the gate accepts a step on it. It occurs one time for each request: thus the head cannot come and go between a hold
   and neutral. To limit the time of a tick, a tick tries only two of the sets of axes.
   **Unknown prediction** (`hold_unknown`): a slow contact makes no prediction, and a measured pose can be anywhere. Thus
   the last output can have an unknown prediction. Then the gate cannot accept a candidate, and a hold is not checked
   either. If the prediction is known for the robot at rest on this pose, the filter holds: the motion that caused the unknown
   state ends. If not, the filter moves the head toward neutral on all axes, as in the way out, until the prediction
   is known. It tests the commanded pose only, as there is no prediction. If a step fails, the filter holds.
6. **Records**: add the accepted joints to the tracking history and record the tick.

The class of the output tells you which step gave it: `ordinary`, `shaped`, `projected`, `bisected`, `held`,
`allowed` (slow contact), `leaving` (the way out of a hold or of an unknown prediction) or `fallback` (a failure).

When the head stays in place for 0.5 s and is not at the request, `hold` gives the reason (`why_held`). The filter calculates if
the head could rest on the request. If not, the reason is `request_unsafe`. If yes, it is `blocked`: the search is local, and it
found no way. Two reasons come from slow contact: `no_slow_approach` (the request is on the shell and did not come there slowly)
and `depth_limit` (the head is at the limit and the request is deeper).

### Fail-safe procedure

The live filter must never send a pose that it did not test. `PredictiveFilter::step` and `TargetFilter::step` do these steps
around the tick:

- They save the state. They run `step_inner` in `catch_unwind`. They monitor the **budget** (`max_queries`)
  and the optional **deadline**. The budget is 600 queries for Predictive clearance. For Target clearance, the Rust
  default is 256; `SafePoseFilter` sets it to 600.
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
the recent gaps of the request (`slow_tick`). In causal mode, the filter must see the request come through the band slowly. A
fast approach locks the margins until the request goes out of the 6 mm band, however long it stays there. The margins also apply
to a request that is in the band at the first tick. If the filter starts from a measured pose, the speed counts from there.

**Rod ends** (`end_room`). The head can rest on the shell, the head end of a rod cannot: it is metal on plastic. A slow contact makes
no prediction, so `g6` tests the commanded pose. It refuses a step that brings an end nearer to the rim than its margin at rest, or
nearer than it is if it is already in this margin (#117).

**Front** (`at_front`). There is no slow contact when the nearest contact of the request is at the front (`slow_none_deg`). The
margins apply until the request goes out of the band. In full mode, one such frame is sufficient to apply the margins to the full move.
`g6` also refuses a step that brings the nearest contact of the head there, if the head is less than 3 mm from the shell.

**Depth limit** ([decision 0004](decisions/0004-slow-contact-depth.md), proposed). A slow contact cannot go deeper than
`slow_depth_mm`, which has a value for each 45° sector, as the head rule (`DepthRule`). The test uses the contact with each
shell block, at its own azimuth.

1. If the request is deeper, `depth_goal` moves it to the nearest pose at the limit. The head goes there.
2. `g6` refuses each step that goes beyond the limit. It then tries the same step moved to the limit. Thus the head slides
   along the shell.
3. If the goal is higher than the head, `g6` can also lift the head vertically. In this case only, a contact can be beyond the
   limit of a new sector, if it does not become deeper. If not, the limit could hold the head on the shell for good.

### Parameters: `config.rs`, `data/`

All the parameters that you can tune for Predictive clearance are in `data/predictive_config.json`. Its `_doc` field
gives the meaning of each key. The tracking model is in `data/tracking_model.json`.

The crate contains the two files (`include_str!`), and the Python package contains copies of them. A test makes sure
that the copies are the same. To use different values without a rebuild, set `SAFESHELL_PREDICTIVE_CONFIG` to an edited
copy. The old name `SAFESHELL_V2_CONFIG` also works. The values that you do not tune (number of iterations, budget,
slow-contact constants) are in `PredictiveConfig::default`.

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
3. If not, `adjust` runs `PredictiveFilter::run` on the full move. For Target clearance, it runs `TargetFilter::run_move`.
4. The checker tests the result again. If the copy still goes into the model, `adjust` raises `NoSafeCopy`. For a
   slow contact, the copy can go as deep as the move itself, plus 0.1 mm, but not deeper.
5. `adjust` writes `meta` into the copy: the filter, the geometry hash, the versions and a hash of the data to send.
   Then it saves the copy.

`play` sends a trajectory: one `goto_target`, then one `set_target` for each frame. You can give it a
`SafePoseFilter`. Then `play` sends an adjusted copy without a second filter only if two conditions are true: the
`meta` agrees with the filter settings, and the content hash is correct (`_why_not_adjusted`). If not, `play` filters
each frame and writes a warning.

### `SafeShell` and `SafePoseFilter` (`api.py`)

`SafePoseFilter` is a thin wrapper around `_native.PredictiveFilter` in causal mode. `step(head, body_yaw)` returns the pose
to send, or raises `NoSafeOutput`.

Apps use `SafeShell(mini)`. It wraps `mini.set_target` and adds these rules:

- It never causes an exception. If the filter cannot load, `SafeShell` writes one log message and sends the
  targets without a filter.
- If no tested output occurs for 0.5 s, `SafeShell` starts the filter again from the **measured** head pose. This occurs
  on the first call, after a `goto_target` or after a latch. Thus the filter starts from the real position of the
  head, not from the request.
- The daemon can report a wrong pose, because the same motor angles fit more than one assembly of the platform. Thus
  `SafeShell` solves the motor angles again (`measured.rs`) and uses the result if the reported pose is different. One solve from
  neutral is not sufficient: it finds a wrong assembly for some large turns. Thus the solver goes from neutral to the measured
  angles in steps, and starts again at yaw 0° and ±60°. The rods fit in each assembly, so the error on the rods cannot find a
  wrong one. A solution is accepted only if the head can have it: the yaw, the tilt, the height, the motors' limits, and the
  sign of the determinant of the six rod lines, which must be the same as at neutral. If there are two different solutions, the
  pose is unknown.
- If no safe pose is available, `SafeShell` sends the antennas only.
- If `body_yaw` is `None`, the body stays at the yaw asked last, or at the measured yaw after a restart.
- `SafeShell` measures the loop rate. If the rate is more than 10 % different from `rate_hz`, it writes one warning.

### The daemon hook (`daemon_hook.py` → `hook.rs`)

The app sees only its own targets. The daemon adds face tracking and speech wobble after the app. The hook puts the
filter in the daemon, immediately before the IK, so that the filter sees the final pose. The hook needs a
`--pose-filter` option. The Pollen daemon does not have this option yet. The collision study proposes it.

`hook::PredictiveHook` monitors the gaps between calls. A gap is a time of more than 0.1 s with no call: the daemon
did not run the IK. After a gap, if the daemon gives the measured head pose, the hook starts the filter again from
this pose. It does not use a pose that the head cannot have. Without a pose, the filter continues from its last accepted output, because the motors kept the last joints. It
only starts the history of the requests again. It can also run **pipelined**: the filter runs on a worker thread, one tick after the control loop. If a tick
is slow, the hook holds the last output and does not delay the loop. The Python side reads the `SAFESHELL_*`
settings and writes the log summaries only.

## A live tick, from start to end

```mermaid
sequenceDiagram
  participant App as App loop (50 Hz)
  participant G as SafeShell
  participant S as SafePoseFilter
  participant P as PredictiveFilter
  participant M as mini
  App->>G: set_target(head, antennas, body_yaw)
  opt more than 0.5 s since the last tested output
    G->>M: get_current_head_pose()
    G->>S: reset from the measured pose
  end
  G->>S: step(head, body_yaw)
  S->>P: step
  Note over P: The steps below
  P-->>S: pose, body_yaw, class, slack, flags
  S-->>G: safe pose, or none
  alt safe pose
    G->>M: set_target(safe head, antennas, body_yaw)
  else no safe pose
    G->>M: set_target(antennas only)
  end
```

`PredictiveFilter::step` (`predictive.rs`) does these steps:

1. Save the state and set the budget.
2. Calculate the effective request (IK reach, joint limits).
3. `slow_tick`: select the gentle-approach rule or the margins.
4. `shape_causal`: extrapolate the request and apply corrections early.
5. Apply the rate limit.
6. Do the gate test: the target clearance, then the predicted head and rods.
7. If the test fails, move along the worst constraint, then do a bisection, then hold.

## Where to start

Read the files in this sequence:

1. `reachy_mini_safeshell/_core/api.py`: all the public API in one file.
2. `reachy_mini_safeshell/_core/frames.py`: the frame conventions.
3. `crates/safeshell/src/lib.rs`, then `core.rs` (`Core::clearance`): the basic calculation.
4. `crates/safeshell/src/predictive.rs`: the module comment, then `PredictiveFilter::step` and `step_inner` near the end of the file,
   then `tick` and `evaluate`. On the first read, do not read the cascade functions. They make the queries faster,
   but they never change a result.
5. `crates/safeshell/data/predictive_config.json`: the meaning of each parameter.

The tests have the same structure:

- `crates/safeshell/tests/` compares the Rust filters with golden vectors from the Python reference of the study
  (`predictive.rs`, `target.rs`). It also tests the tracking model and the hook.
- `tests/` tests the bindings and the Python API. It includes the verdicts on 13 moves that were recorded on the
  robot.

## Terms

| Term | Meaning |
|---|---|
| clearance, gap | The signed distance between the head and the shell (or a rod and the rim), in mm. A negative value is the depth of the overlap |
| margin | The minimum clearance that a filter keeps above zero (`head_target_mm`, `margin_mm`) |
| slack | The clearance minus the clearance that the gate requires. The gate accepts 0 or more |
| witness points | The nearest point on the head and the nearest point on the shell, for a clearance |
| normal | The direction that increases the clearance if the head moves along it |
| GJK, EPA | The algorithms that give the distance between two convex shapes (GJK) and the depth of an overlap (EPA) |
| support function | The point of a shape that is the farthest in a given direction. GJK and EPA use it |
| separating axis | A direction along which the gap between two shapes gives a lower bound of their distance |
| gate | The test that a candidate pose must pass |
| tracking model | The model that predicts the measured joints from the targets (delay, overshoot) |
| approach speed | The speed at which a predicted clearance decreases, in mm/s |
| shaping | Corrections that the filter applies before a tick, so that the gate must stop the head less frequently |
| cascade, stage 1 | Fast lower bounds. When a piece is far, they make the exact GJK/EPA query unnecessary |
| full mode, causal mode | The filter knows the full move (`adjust`), or gets one tick at a time (`SafeShell`, daemon) |
| hold, latch | Send the last accepted output again. A latch holds after many failures, until a call to `unlatch` |
| rim band, lip | The edge of the shell opening. The rods must stay off it |
| v1, v2 | The old names of Target clearance and Predictive clearance. The collision study still uses them |

---
type: decision
status: accepted
date: 2026-12-22
issue: "#32"
---

# 0002 Pollen's fine collision meshes, no geometry build

## Context

SafeShell built its own shell shape (rim60) on each machine: a command to run once, six more packages, and an app
that ran unprotected until someone ran it. An app installed from the robot's dashboard never got it.

`reachy_mini` ships two sets of convex collision meshes, coarse and fine.

## Decision

Every filter and check uses the fine shell blocks with the exact hull of the visual head (`pollen-fine`). rim60, its
build command and the `geometry` extra are removed. The filter's margins do not change.

## Evidence

- **On the robot**, the owner saw the same behaviour overall with both shapes, through the same live filter
  ([study #67](https://github.com/cpoisson/reachy_mini_collisions_study/issues/67) (not public yet)). Not recorded move by move.
- **Offline**, 107 library moves through the live filter: no head contact left on the poses sent, with either shape.
  The fine meshes change the motion by 1.51 mm on average, rim60 by 1.31 mm.
- **Coarse was rejected**: it misses contacts that the visual mesh shows (`helpful1`, `enthusiastic2`, `relief2`).
- The Rust predictions on the fine meshes match the study's Python, which measures them with another library.

## Consequences

- An app is protected as soon as SafeShell is installed.
- The fine blocks sit about 1 mm inside the real opening, up to 5 mm in places, so clearances read lower. `check`
  uses a 2 mm margin (3 mm with rim60), which flags as many library moves (26); two moves that rim60 read as clear by less than 1 mm now read as hits
  (`sad1`, `no_excited1`).
- The margins were calibrated with rim60. Slight touches remain on the robot, with both shapes, and are accepted to
  keep the moves expressive (#31).

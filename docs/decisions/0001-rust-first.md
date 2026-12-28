---
type: decision
status: accepted
date: 2026-12-18
issue: "#3"
---

# 0001 Rust-first: one native package, filter v2 in Rust, no Python filter

## Context

safeshell sits low in the stack: in an app's control loop and in the daemon before IK. The bootstrap shipped two
distributions (a pure-Python package with a Python filter and GJK/EPA fallbacks, and an optional native wheel),
and the two filters had drifted: the study's latest filter v2 (coupled tracking model, head speed rule) was Python
only. The owner decided (issue #3) that the runtime is Rust only, in one distribution.

## Decision

1. **Crate layout: two crates in one workspace.** `crates/safeshell` is the library, with no PyO3 code: geometry,
   kinematics calls, tracking model, filters, checker, daemon-hook logic. `crates/safeshell-py` holds the
   bindings only and builds the extension `reachy_mini_safeshell._native`. Two crates rather than one with a
   `python` feature: a Rust user (a daemon, or a crate linked next to Pollen's kinematics crate) depends on a crate
   whose public API has no PyO3 types, cfg attributes or optional code paths, and the bindings cannot leak into the
   library. The cost is one more `Cargo.toml`.
2. **One distribution**, `reachy-mini-safeshell`, built by maturin: abi3 wheels (Python >= 3.12) for Linux x86_64
   and aarch64, macOS arm64, Windows x86_64, plus an sdist. The `-native` distribution and the `[native]` and
   `[coal]` extras are gone (no published release used them).
3. **No Python implementation of the filter, the GJK/EPA or the tracking model in this repository.** The Python
   layer converts arguments, loads moves, formats reports and logs. The study keeps the Python filter as the
   reference; parity is checked there (`tools/parity_safeshell.py`), and this repository pins its golden vectors.
4. *(Superseded by [0002](0002-pollen-fine-meshes.md): there is no geometry build any more.)* **The geometry build stays a Python setup tool** behind the `geometry` extra, run once per machine (`uvx ...
   safeshell-build-geometry`), never in an app's dependencies. It needs CoACD (the convex decomposition, C++ with
   Python bindings, no maintained Rust binding) and trimesh's mesh repair, capping and plane slicing. A Rust path
   would mean binding CoACD's C++ and rewriting the repair: a large change for a step that runs once, whose
   result is already verified against the study's reference (probe clearances, 0.5 mm) rather than reproduced bit
   for bit. Everything after the build (reading the STL pieces and Pollen's meshes, convex hulls, the head hull,
   the rim band, the rod geometry, the kinematics data) is Rust, so the runtime needs neither coal, trimesh nor
   numpy-based geometry.
5. **The data ship twice and are checked identical**: in the crate (`include_str!`, `config::SHIPPED_*`) for Rust
   users, and as package data for Python users who want to read or copy the parameter file.

## Consequences

* A platform without a wheel needs a Rust toolchain; the import fails with the list of supported platforms.
* Pollen's kinematics crate depends on PyO3, so building the Rust crate needs a Python interpreter even for a
  pure-Rust user. Asking Pollen to make PyO3 optional in that crate would remove it.
* The full mode keeps the reference's arithmetic (same contacts, same order); the causal mode uses exact two-stage
  queries (cascades) that change cost only.
* Targets can be saturated at the joint limits before the tracking model (`saturate_targets`, as the model was
  fitted). It is off by default: the reference filter, validated on the robot, does not saturate, and with it on
  the full mode's output of dance2 reads a predicted head contact (-0.12 mm) the reference's does not.

## Note (2026-12-28)

The wheels now support Python 3.11 (abi3, Python >= 3.11), because `reachy_mini` supports it and nothing in the code needs 3.12 (#90).

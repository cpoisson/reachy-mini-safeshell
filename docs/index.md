---
okf_version: "0.2"
---

# reachy-mini-safeshell docs

- [Quickstart](../README.md): install SafeShell and check or correct an animation.
- [Integration](integration.md): choosing a pattern, live targets, settings and limits, for app developers and their agents.
- [Integration prompt](integrate-prompt.md): the ready-made "make my app safe" prompt for a coding agent.
- [Collision study](https://github.com/cpoisson/reachy_mini_collisions_study): Python reference, validation, benchmarks and proposed integration in Pollen's daemon.
- [Architecture](architecture.md): how the code works, layer by layer, and where to start to read it.
- [Development](development.md): layout (Rust crates, Python layer), tests, parity with the study, releases.
- [Publishing](publishing.md): the trusted publisher to register and how to run a release (tag on main).
- [Decision 0001](decisions/0001-rust-first.md): Rust-first, one native package, no Python filter; crate layout.
- [Decision 0002](decisions/0002-pollen-fine-meshes.md): Pollen's fine collision meshes instead of a shape built on each machine.
- [Decision 0003](decisions/0003-speed-not-force.md): SafeShell limits speed; a strong static press belongs to motor control.
- [Decision 0004](decisions/0004-slow-contact-depth.md) (proposed): only a slow approach may touch the shell, down to a limit for each side.
- [Log](log.md): dated changes to the docs.

No specification yet; they go in `specs/`.

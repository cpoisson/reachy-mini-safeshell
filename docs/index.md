---
okf_version: "0.2"
---

# reachy-mini-safeshell docs

- [README](../README.md): what the package does and guarantees, its cost, how to integrate it, the daemon hook.
- [Integration](integration.md): choosing a pattern, live targets, settings and limits, for app developers and their agents.
- [Integration prompt](integrate-prompt.md): the ready-made "make my app safe" prompt for a coding agent.
- [Daemon hook](daemon-hook.md): the proposed hook in Pollen's daemon, modes, fail-safe semantics, pipelining and cost.
- [End-to-end checklist](e2e-checklist.md): prerequisites, installing from PyPI into the robot's apps venv without upgrading it, and the test on the robot.
- [Development](development.md): layout (Rust crates, Python layer), tests, parity with the study, releases.
- [Publishing](publishing.md): the trusted publisher to register and how to run a release (tag on main).
- [Decision 0001](decisions/0001-rust-first.md): Rust-first, one native package, no Python filter; crate layout and the geometry build.
- [Log](log.md): dated changes to the docs.

No specification yet; they go in `specs/`.

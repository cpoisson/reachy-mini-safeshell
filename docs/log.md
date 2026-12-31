# Log

## 2026-12-31

- Release 0.1.0a7: version, CHANGELOG, commands in publishing.md (#119).
- The rod test knows the head ends of the rods (studs and sockets): architecture.md, CHANGELOG; the time of a
  call on the robot: integration.md (#117).

## 2026-12-30

- Add test budgets and limit worker processes in the manual live-filter searches (#113).
- Reuse the prepared geometry when Python creates a Predictive filter: CHANGELOG (#113).
- Release 0.1.0a6: version, CHANGELOG, commands in publishing.md; integration.md: the time of a call with this version (#111).

## 2026-12-29

- The live filter stays on one assembly of the platform: architecture.md, CHANGELOG (#104).
- The live filter limits a step that does not go toward the request: architecture.md, CHANGELOG (#105).
- The live filter applies the daemon's limits on the body yaw: architecture.md, integration.md, CHANGELOG (#41).
- One way out of a hold: architecture.md, CHANGELOG (#99).
- Release 0.1.0a5: version, CHANGELOG, commands in publishing.md; README: no slow contact at the front (#94).
- The daemon can report a wrong head pose, and SafeShell checks it against the motors: integration.md, architecture.md,
  CHANGELOG (#101).
- Larger margins at the front of the shell and for the rods, from the robot: architecture.md, CHANGELOG (#98). Decision 0004
  accepted.
- Decision 0004 (proposed): a slow contact has a depth limit, and there is no contact by waiting. Note in decision 0003;
  architecture.md, integration.md, README (#92).

## 2026-12-28

- architecture.md: unknown predictions, how the head leaves them, and the reason of a hold; integration.md: `status`;
  development.md: the escape search and the stored cases (#95).
- architecture.md: the way out of a hold, and its class `leaving` (#49).
- Python 3.11 is supported: README, development.md, note in decision 0001, CHANGELOG (#90).
- CHANGELOG: the forward kinematics of a clamped request starts in the body frame (#88).
- `guard` is now `SafeShell`, and no `body_yaw` keeps the body where it is: README, integration.md, architecture.md,
  development.md (#86, #85).

## 2026-12-24

- README: the install command no longer has `--pre` (#82).
- integration.md, README: the CPU cost of `guard`, measured on the robot in a real app (#78).
- architecture.md: the diagrams are drawn with Mermaid (#76).
- Release 0.1.0a4: version, CHANGELOG, commands in publishing.md (#74).

## 2026-12-23

- The shipped settings no longer read `tracking_model.json` from the current directory (CHANGELOG) (#70).
- README: use `headbanger_combo` in the quickstart and link to the public PyPI release (#63).
- The collision study is public: its links lose their note. The README links the 3D demo (#67).
- Code, data files and settings named after the filters: Predictive clearance and Target clearance replace v2 and v1; `SAFESHELL_PREDICTIVE_CONFIG`, `predictive_config.json` (development.md, integration.md) (#65).
- architecture.md: how the code works, with the collision method, in Simplified Technical English (ASD-STE100) where possible (#66).
- Links to the collision study say it is not public yet; this repository is (#57).
- publishing.md: install the TestPyPI build in two steps, so that no dependency comes from TestPyPI (#4).
- `protect` is now `adjust` (README, integration.md, development.md); version 0.1.0a3, publishing.md (#53).
- development.md: CI runs one Linux job per ready pull request; all platforms by hand, before a release (#54).
- README and integration.md: a slow move rests on the shell whatever its name; what counts as slow; SafeShell does
  not limit how hard it presses; `tag` is not used; `allow_retract` accepts slow contact (#44).
- Decision 0003: SafeShell limits speed, motor control limits force (#44).

## 2026-12-22

- development.md: the app end-to-end test against Pollen's mockup-sim daemon, `.github/scripts/app_e2e.py` (#4).
- integration.md: how `protect` starts a move it cannot start from, retract names, `NoSafeCopy` (#21).
- `guard` defaults to 50 Hz and warns when the loop runs elsewhere: README and integration.md (#33).
- publishing.md for 0.1.0a2 (#4).
- The filters are named as in the study, Predictive clearance (whole move known, live) and Target clearance; defined in integration.md (#26).
- development.md: the live filter's reference verdicts, `tests/data/causal_reference.json` (#20).
- integration.md: when a protected copy is trusted (#14).
- Decision 0002: Pollen's fine meshes everywhere, the rim60 build removed; installation is one `pip install` (#32).
- `guard` uses Pollen's fine collision meshes, shipped with reachy_mini: nothing to build. Offline, no head contact left on the 107 library moves; motion changed 1.51 mm on average against 1.31 mm with rim60. Not yet tried on the robot (#29).
- `guard` in the README and the integration guide replaces the steps that wrapped `SafePoseFilter` by hand (#29).
- A short coding-agent prompt in the README; what the long one explained is now in the integration guide (#24).
- README links, image and build command work on PyPI and Windows; the test steps in development.md run in order on a fresh venv (#1).

## 2026-12-18

- Shortened the README to an app quickstart, narrowed the illustration and moved research, operator validation and daemon-integration material to the collision study (#1).

- CI builds and installs the package from the sdist (`smoke-sdist`), required by both publish jobs (#13).

- Added a README illustration highlighting the gap between Reachy Mini’s head and shell (#1).

- CM4 bench of 0.1.0a1 (`cm4_bench_0.1.0a1.txt`) quoted in the README and daemon-hook.md, with its conditions:
  inline enforce on the CM4 not recommended, pipelined instead (#6). The TestPyPI install command in publishing.md
  and e2e-checklist.md; the geometry build names the pre-release instead of `--prerelease=allow` (#3).

- Rust-first (#3): decision 0001; README and the crate README with "what has run where"; integration.md and the
  prompt for SafePoseFilter as filter v2 causal (the move name as `tag`, `NoSafeOutput`, protected copies, one
  install line, no re-lock of reachy_mini); daemon-hook.md (gaps, measured reseeds, latch, never run on the
  robot); e2e-checklist.md and publishing.md for one project and the 0.1.0a1 pre-release from a tag on main;
  development.md for the crates and parity from the study.

- coal made optional (`[coal]` extra): README cost table and install lines, e2e-checklist.md install without the
  coal workaround (#1).

- Synced filter v2 with the study (PR #45): README "Which filter runs where", the native/Python difference in
  daemon-hook.md and development.md; integrate-prompt.md checked against Pollen's conversation app (v1.3.1),
  with its integration points; new e2e-checklist.md for the final test on the robot (study #48) (#1).

- Bootstrapped the package repository from the study (#1): README for app developers, their coding agents,
  daemon maintainers and contributors, the integration guide and prompt, the daemon hook, development and
  publishing notes, and this OKF v0.2 bundle.

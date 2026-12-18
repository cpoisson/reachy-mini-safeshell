# End-to-end test on the robot

For the owner, before and during the final test (study issue #48). An app forked from Pollen's conversation
app is integrated with [integrate-prompt.md](integrate-prompt.md), then plays risky moves on a Reachy Mini
Wireless (Linux aarch64, Python 3.12, apps venv `/venvs/apps_venv`, `reachy_mini` 1.15.1 daemon). The package is
installed from PyPI, as any user would install it. Commands are run on the robot unless stated otherwise.

## Prerequisites

1. **Final code merged** on `main`, with the versions set (`docs/development.md`, "Releases").
2. **Trusted publisher registered** on test.pypi.org and pypi.org for `reachy-mini-safeshell` (one project), and
   the GitHub environments `testpypi` and `pypi` created ([publishing.md](publishing.md)).
3. **TestPyPI dry run.** Tag `v0.1.0a1` on `main` and run `wheels.yml` on the tag with `publish-testpypi`.
   Expected: every job is green, and the project on test.pypi.org shows 0.1.0a1 with an aarch64 manylinux wheel.
4. **Smoke install on the robot, from TestPyPI, in a throwaway venv** (the apps venv is not touched):

   ```sh
   python3.12 -m venv /tmp/safeshell-smoke && . /tmp/safeshell-smoke/bin/activate
   pip install --index-url https://pypi.org/simple/ --extra-index-url https://test.pypi.org/simple/ \
       "reachy-mini-safeshell[geometry]==0.1.0a1" "reachy_mini==1.15.1"
   safeshell-build-geometry                            # "verified": true, exit code 0 (not yet timed on the CM4)
   safeshell-check dying1; echo $?                     # "Verdict: hits the model (plain move)", then 1
   python -c "import reachy_mini_safeshell as s; f = s.SafePoseFilter(); print(f.filter, f.backend)"   # v2 native
   safeshell-bench                                     # causal cost on the CM4 (docs/cm4_bench_0.1.0a1.txt: 2.0 / 8.1 / 20.7 ms)
   deactivate
   ```

   PyPI is the main index (the dependencies), TestPyPI the extra one. Pin the version: `--extra-index-url` lets
   pip take a same-named package from either index. Run it as the
   user the apps run as. The shell model is stored in that user's cache (`~/.cache/reachy-mini-safeshell`),
   so the apps venv reuses it and needs no `[geometry]` extra (the throw-away venv stands in for the `uvx`
   command of the README here, because the package comes from TestPyPI). Delete `/tmp/safeshell-smoke`
   afterwards.
5. **PyPI publish.** Set the repository variable `PYPI_PUBLISH_ENABLED=true` and run `wheels.yml` with
   `publish-pypi`.
6. **App integrated**, on the development machine, with the prompt. Its tests pass, including the new
   `check()` test, and the agent's report lists what stays uncovered.

## Install into the apps venv, without upgrading what is there

```sh
P=/venvs/apps_venv/bin
$P/pip list --format=freeze > ~/apps_venv_before.txt          # snapshot, and the rollback reference
$P/pip install -c ~/apps_venv_before.txt reachy-mini-safeshell
$P/pip list --format=freeze | diff ~/apps_venv_before.txt -     # only ">" lines (additions)
```

`-c` pins every package already in the venv to its current version. pip installs the package and only the
dependencies that are missing, and it refuses rather than changing anything already there. numpy is left alone.
The `[geometry]` extra does not go into the apps venv.

```sh
$P/python -c "import reachy_mini_safeshell as s; f = s.SafePoseFilter(); print(s.__version__, f.filter, f.backend)"
# 0.1.0a1 v2 native
$P/python -c "import reachy_mini_safeshell as s; t = s.protect('dying1'); print(t.meta['filter'], t.meta['geometry'])"
# v2 rim60               (GeometryNotBuilt: the shell model is not in this user's cache, see step 4)
```

To roll back, uninstall the package and the `>` lines of the diff.

## The test

Restart the app after the install. For each move, play it with the app (ask for it, or trigger the tool) and
note what you see and hear. Risky moves from the study (`dying1`, `dance2`, `dance3`, `side_peekaboo`,
`fear1`, `lonely1`, `helpful1`, `headbanger_combo`, `side_to_side_sway`) and a few typical ones (`curious1`,
`yes1`, `welcoming2`) for expressiveness.

| Check | Expected |
|---|---|
| Risky moves | No knock, no scraping. A light touch at the bottom of a move is acceptable |
| Typical moves | Same amplitude and speed as without the package: no visible slowing or clipping |
| Live motion (`move_head`, `sweep_look`, idle breathing) | Smooth; no stalls or jerks at 60 Hz |
| While speaking with face tracking on | Note any contact. Tracking and wobble are added by the daemon, after the app's filter, so they are not covered (expected gap) |
| Sleep and wake-up | Unchanged: they run in the daemon |
| App log | No safeshell warning; if the agent logs `SafePoseFilter.last`, classes other than `ordinary` and `allowed` only near the shell; no `NoSafeOutput` after the first ticks |
| Sleep-family moves played by the app (`waiting`, tagged) | Reach their end pose, resting gently on the shell; not held up at the margin |
| CPU | The app keeps its loop rate (`top`: no core pinned at 100 % by the app) |

Write the results in study issue #48: each move with its outcome, what stays uncovered, and the installed
versions (`pip list | grep -i -E "safeshell|numpy|reachy"`). What this test covers for the first time: the Rust
filter v2 (the app filter, causal) on the robot; until then it has run offline only.

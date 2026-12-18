# End-to-end test on the robot

For the owner, before and during the final test (study issue #48). An app forked from Pollen's conversation
app is integrated with [integrate-prompt.md](integrate-prompt.md), then plays risky moves on a Reachy Mini
Wireless (Linux aarch64, Python 3.12, apps venv `/venvs/apps_venv`, `reachy_mini` 1.15.1 daemon). The package is
installed from PyPI, as any user would install it. Commands are run on the robot unless stated otherwise.

## Prerequisites

1. **Final code merged** on `main`, with the versions set (`docs/development.md`, "Releases").
2. **Trusted publishers registered** on test.pypi.org and pypi.org for `reachy-mini-safeshell` and
   `reachy-mini-safeshell-native`, and the GitHub environments `testpypi` and `pypi` created
   ([publishing.md](publishing.md)).
3. **TestPyPI dry run.** Run `wheels.yml` with `publish-testpypi`. Expected: every job is green, and both
   projects on test.pypi.org show the version, with an aarch64 manylinux wheel for the native one.
4. **Smoke install on the robot, from TestPyPI, in a throwaway venv** (the apps venv is not touched):

   ```sh
   python3.12 -m venv /tmp/safeshell-smoke && . /tmp/safeshell-smoke/bin/activate
   pip install --index-url https://test.pypi.org/simple/ --extra-index-url https://pypi.org/simple/ \
       "reachy-mini-safeshell[native,geometry]==0.1.0" "reachy_mini==1.15.1"
   python -m reachy_mini_safeshell.build_geometry     # "verified": true, exit code 0 (not yet timed on the CM4)
   safeshell-check dying1; echo $?                     # "Verdict: hits the model (plain move)", then 1
   python -c "import reachy_mini_safeshell as s; print(s.SafePoseFilter().backend)"   # native
   deactivate
   ```

   Pin the version: `--extra-index-url` lets pip take a same-named package from either index. Run it as the
   user the apps run as. The shell model is stored in that user's cache (`~/.cache/reachy-mini-safeshell`),
   so the apps venv reuses it and needs no `[geometry]` extra. Delete `/tmp/safeshell-smoke` afterwards.
5. **PyPI publish.** Set the repository variable `PYPI_PUBLISH_ENABLED=true` and run `wheels.yml` with
   `publish-pypi`.
6. **App integrated**, on the development machine, with the prompt. Its tests pass, including the new
   `check()` test, and the agent's report lists what stays uncovered.

## Install into the apps venv, without upgrading what is there

```sh
P=/venvs/apps_venv/bin
$P/pip list --format=freeze > ~/apps_venv_before.txt          # snapshot, and the rollback reference
$P/pip install -c ~/apps_venv_before.txt "reachy-mini-safeshell[native]==0.1.0"
```

`-c` pins every package already in the venv to its current version. pip then installs only the two
packages and the dependencies that are missing (often `scipy`, `coal-library` and its `cmeel-*`/`eigenpy`
packages). It refuses rather than upgrading or downgrading anything.

**If pip stops with `ResolutionImpossible` because of numpy** (for example: "cmeel-boost ... depends on
numpy<2.4", when the venv has numpy 2.4 or later), skip `coal-library`. The native wheel computes the
distances for the filters, and the rest falls back to pure NumPy:

```sh
$P/pip install -c ~/apps_venv_before.txt --no-deps "reachy-mini-safeshell==0.1.0" "reachy-mini-safeshell-native==0.1.0"
$P/pip check                     # lists the requirements still missing
$P/pip install -c ~/apps_venv_before.txt "scipy>=1.11"   # each one listed (scipy, typically), never coal-library
```

Then check that nothing already present changed:

```sh
$P/pip list --format=freeze | diff ~/apps_venv_before.txt -     # only ">" lines (additions)
$P/python -c "import reachy_mini_safeshell as s; from reachy_mini_safeshell._core._coal import BACKEND; print(s.__version__, s.SafePoseFilter().backend, BACKEND)"
# 0.1.0 native coal      (or "numpy" in place of "coal" when coal-library was skipped)
$P/python -c "import reachy_mini_safeshell as s; t = s.protect('dying1'); print(t.meta['filter'], t.meta['geometry'])"
# v2 rim60               ("pollen-coarse" means the shell model is not in this user's cache: see step 4)
```

To roll back, uninstall the two packages and the `>` lines of the diff.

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
| App log | No safeshell warning; if the agent logs `SafePoseFilter.last`, classes other than `ordinary` only near the shell |
| CPU | The app keeps its loop rate (`top`: no core pinned at 100 % by the app) |

Write the results in study issue #48: each move with its outcome, what stays uncovered, and the installed
versions (`pip list | grep -i -E "safeshell|coal|numpy|reachy"`).

# Publishing

One distribution, `reachy-mini-safeshell` (abi3 wheels with the Rust extension, and an sdist), published by
`.github/workflows/wheels.yml` through PyPI trusted publishing (OIDC, no token). The first PyPI
release is the pre-release **0.1.0a3**; 0.1.0a1 and 0.1.0a2 went to TestPyPI only. Publishing runs only on a manual run of the
workflow on a version tag (`v*`) whose commit is on `main`; pushes and pull requests never publish.

## Register the trusted publisher first

On test.pypi.org and on pypi.org, add a pending trusted publisher for the one project:

| Field | TestPyPI | PyPI |
|---|---|---|
| PyPI project name | `reachy-mini-safeshell` | same |
| Owner | `cpoisson` | `cpoisson` |
| Repository name | `reachy-mini-safeshell` | `reachy-mini-safeshell` |
| Workflow name | `wheels.yml` | `wheels.yml` |
| Environment name | `testpypi` | `pypi` |

Create the matching GitHub environments (`testpypi`, `pypi`) in the repository settings. Required reviewers on
`pypi` are recommended. The `reachy-mini-safeshell-native` project of the bootstrap is no longer used: do not
register it.

## Run

1. Set the version in `pyproject.toml`, `Cargo.toml` (workspace) and `reachy_mini_safeshell/_core/__init__.py`,
   update `CHANGELOG.md`, merge to `main`.
2. Tag the merge commit (`git tag v0.1.0a4 && git push origin v0.1.0a4`).
3. **TestPyPI:** Actions → wheels → Run workflow, on the tag, with `publish-testpypi` ticked.
4. **PyPI:** off by default. It runs only with `publish-pypi` ticked and the repository variable
   `PYPI_PUBLISH_ENABLED` set to `true`.

The publish jobs check that the run is on a `v*` tag whose commit is on `main` and that the tag matches the
package version, and run only after every build, smoke and app end-to-end job has passed, including `smoke-sdist`, which compiles and installs the
package from the sdist (a PyPI version cannot be replaced). The publishing action is pinned to a
commit.

Install the dry run in two steps: the package alone from TestPyPI, then its dependencies from PyPI. Do not give pip both
indexes at once: TestPyPI holds unrelated packages under known names (a broken `fastapi` 1.0), and pip takes the highest
version.

```sh
pip install --no-deps --index-url https://test.pypi.org/simple/ "reachy-mini-safeshell==0.1.0a4"
pip install "reachy-mini-safeshell==0.1.0a4"
```

While only pre-releases exist, `pip install reachy-mini-safeshell` installs the pre-release (pip takes a
pre-release when it is the only version).

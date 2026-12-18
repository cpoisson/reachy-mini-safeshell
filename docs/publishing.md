# Publishing

Both distributions, `reachy-mini-safeshell` and `reachy-mini-safeshell-native`, are published by
`.github/workflows/wheels.yml` through PyPI trusted publishing (OIDC, no token), only on a manual run.

## Register the trusted publishers first

On test.pypi.org (and later on pypi.org), add a pending trusted publisher for **each** of the two projects:

| Field | TestPyPI | PyPI |
|---|---|---|
| PyPI project name | `reachy-mini-safeshell`, then `reachy-mini-safeshell-native` | same |
| Owner | `cpoisson` | `cpoisson` |
| Repository name | `reachy-mini-safeshell` | `reachy-mini-safeshell` |
| Workflow name | `wheels.yml` | `wheels.yml` |
| Environment name | `testpypi` | `pypi` |

Create the matching GitHub environments (`testpypi`, `pypi`) in the repository settings. Required reviewers on
`pypi` are recommended.

## Run

* **TestPyPI:** Actions → wheels → Run workflow, with `publish-testpypi` ticked. The job runs after every build
  and smoke job has passed.
* **PyPI:** off by default. It runs only with `publish-pypi` ticked and the repository variable
  `PYPI_PUBLISH_ENABLED` set to `true`.

Pushes and pull requests never publish.

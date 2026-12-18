"""User cache directory (platformdirs) for built geometry and protected trajectories, and the installed reachy_mini.

``REACHY_SAFESHELL_CACHE`` overrides the location. Everything in it can be deleted; it is rebuilt on demand.
"""

from __future__ import annotations

import os
from functools import lru_cache
from pathlib import Path

APP = "reachy-mini-safeshell"


def cache_dir() -> Path:
    d = os.environ.get("REACHY_SAFESHELL_CACHE")
    if not d:
        from platformdirs import user_cache_dir

        d = user_cache_dir(APP, appauthor=False)
    p = Path(d)
    p.mkdir(parents=True, exist_ok=True)
    return p


@lru_cache(maxsize=1)
def reachy_mini_dir() -> Path:
    """The installed ``reachy_mini`` package directory (found without importing the SDK)."""
    import importlib.util

    spec = importlib.util.find_spec("reachy_mini")
    if spec is None or not spec.submodule_search_locations:
        raise ImportError("reachy_mini is not installed: pip install reachy-mini-safeshell installs it")
    return Path(list(spec.submodule_search_locations)[0])


def reachy_mini_assets() -> Path:
    """``descriptions/reachy_mini/urdf/assets`` of the installed reachy_mini package."""
    return reachy_mini_dir() / "descriptions" / "reachy_mini" / "urdf" / "assets"

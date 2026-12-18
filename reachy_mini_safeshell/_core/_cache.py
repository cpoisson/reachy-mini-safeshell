"""User cache directory (platformdirs) for built geometry and protected trajectories.

``REACHY_SAFESHELL_CACHE`` overrides the location. Everything in it can be deleted; it is rebuilt on demand.
"""

from __future__ import annotations

import os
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


def reachy_mini_assets() -> Path:
    """``descriptions/reachy_mini/urdf/assets`` of the installed reachy_mini package."""
    import reachy_mini

    return Path(reachy_mini.__file__).parent / "descriptions" / "reachy_mini" / "urdf" / "assets"

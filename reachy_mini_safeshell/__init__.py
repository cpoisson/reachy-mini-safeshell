"""reachy-mini-safeshell: head/shell collision protection for Reachy Mini apps.

Community project, not affiliated with or endorsed by Pollen Robotics.

    import reachy_mini_safeshell as safeshell

    traj = safeshell.protect("dying1")        # filtered library move, cached on disk
    print(safeshell.check("curious1"))        # OK / near the margin / hits the model
    f = safeshell.SafePoseFilter()            # per-tick filter for live targets
    safeshell.play(traj, mini)                # set_target loop through the reachy_mini SDK

Public modules: this one, ``check``, ``build_geometry``, ``bench`` and ``monitor`` (``python -m`` entry points) and
``daemon_hook`` (the reachy_mini daemon adapter). ``reachy_mini_safeshell._core`` is the implementation and may
change without notice.
"""

from ._core import Envelope, Trajectory, __version__, available_profiles  # noqa: F401
from ._core.api import NoSafeOutput, SafePoseFilter, Verdict, check, load, play, protect, to_dataset  # noqa: F401
from ._core.build_geometry import GeometryNotBuilt  # noqa: F401

__all__ = ["Envelope", "GeometryNotBuilt", "NoSafeOutput", "SafePoseFilter", "Trajectory", "Verdict", "__version__",
           "available_profiles", "check", "load", "play", "protect", "to_dataset"]

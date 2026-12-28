"""reachy-mini-safeshell: head/shell collision protection for Reachy Mini apps.

Community project, not affiliated with or endorsed by Pollen Robotics.

    import reachy_mini_safeshell as safeshell

    traj = safeshell.adjust("dying1")        # filtered library move, cached on disk
    print(safeshell.check("curious1"))        # OK / near the margin / hits the model
    safe = safeshell.SafeShell(mini)          # live targets: safe.set_target(head, antennas, body_yaw)
    safeshell.play(traj, mini)                # set_target loop through the reachy_mini SDK

Public modules: this one, ``check`` and ``bench`` (``python -m`` entry points) and
``daemon_hook`` (the reachy_mini daemon adapter). ``reachy_mini_safeshell._core`` is the implementation and may
change without notice.
"""

from ._core import Envelope, Trajectory, __version__, available_profiles  # noqa: F401
from ._core.api import (NoSafeCopy, NoSafeOutput, SafePoseFilter, SafeShell, Verdict, check, guard, load, play,  # noqa: F401
                       adjust, to_dataset)

__all__ = ["Envelope", "NoSafeCopy", "NoSafeOutput", "SafePoseFilter", "SafeShell", "Trajectory", "Verdict", "__version__",
           "available_profiles", "check", "guard", "load", "play", "adjust", "to_dataset"]

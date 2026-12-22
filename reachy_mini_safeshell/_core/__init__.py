"""Head/shell collision protection for Reachy Mini apps (community project, not affiliated with or endorsed
by Pollen Robotics). User-facing import: ``import reachy_mini_safeshell``.

    import reachy_mini_safeshell as safeshell

    traj = safeshell.protect("dying1")        # filtered library move (cached on disk)
    verdict = safeshell.check("curious1")     # OK / near the margin / hits the model (reachy_mini_safeshell._core.api.check)
    f = safeshell.SafePoseFilter()            # per-tick filter for live targets
    pose, body_yaw = f.step(head_pose, body_yaw)
    safeshell.play(traj, mini)                # set_target loop through the reachy_mini SDK

Everything runs in the Rust extension ``reachy_mini_safeshell._native`` (crate ``safeshell``); this package is the
thin Python layer. Lower level: ``Envelope`` (signed head/shell clearance), geometry profiles, frames. Internal: this
package may change without notice. Paths in docstrings such as ``docs/...``, ``tools/...`` and ``results/...`` refer
to the study repository (cpoisson/reachy_mini_collisions_study), where the evidence lives.
"""

__version__ = "0.1.0a1"

# ``check`` (the function) is exported by reachy_mini_safeshell; here ``reachy_mini_safeshell._core.check`` stays the checker module
from . import _ext  # noqa: E402,F401 - a clear ImportError on an unsupported platform
from .api import NoSafeCopy, NoSafeOutput, SafePoseFilter, Verdict, load, play, protect, to_dataset  # noqa: E402
from .envelope import Contact, Envelope  # noqa: E402
from .frames import body_to_world, pose_from_xyzrpy, world_to_body, xyzrpy_from_pose  # noqa: E402
from .geometry import GeometryProfile, available_profiles, get_profile, load_manifest, register_profile  # noqa: E402
from .moves import Trajectory  # noqa: E402

__all__ = ["Contact", "Envelope", "GeometryProfile", "NoSafeCopy", "NoSafeOutput", "SafePoseFilter", "Trajectory", "Verdict", "available_profiles",
           "body_to_world", "get_profile", "load", "load_manifest", "play", "pose_from_xyzrpy", "protect",
           "register_profile", "to_dataset", "world_to_body", "xyzrpy_from_pose"]

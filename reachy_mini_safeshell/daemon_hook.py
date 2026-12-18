"""reachy_mini daemon adapter: safeshell as the daemon's pose filter, just before IK.

Needs a daemon with the ``--pose-filter`` hook (``upstream/daemon_pose_filter_hook_v1.16.0.patch`` in the source
repository; not in Pollen's daemon today)::

    reachy-mini-daemon --pose-filter reachy_mini_safeshell.daemon_hook:make_filter_v2_causal --pose-filter-mode log
    reachy-mini-daemon --pose-filter reachy_mini_safeshell.daemon_hook:make_filter --pose-filter-mode enforce

``make_filter_v2_causal`` (filter v2, causal: lag-model prediction, rods, rim60) and ``make_filter`` (filter v1,
targets only) need the native wheel (``reachy-mini-safeshell[native]``). Settings come from ``SAFESHELL_*``
environment variables; see ``docs/daemon-hook.md``.
"""

from ._core.daemon_hook import (  # noqa: F401
    FACTORIES,
    DaemonPoseFilter,
    DaemonPoseFilterV2,
    HookTick,
    make_filter,
    make_filter_v2_causal,
)

__all__ = ["FACTORIES", "DaemonPoseFilter", "DaemonPoseFilterV2", "HookTick", "make_filter", "make_filter_v2_causal"]

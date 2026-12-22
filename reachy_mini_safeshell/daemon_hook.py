"""reachy_mini daemon adapter: safeshell as the daemon's pose filter, just before IK.

Needs a daemon with the proposed ``--pose-filter`` hook (not in Pollen's daemon)::

    reachy-mini-daemon --pose-filter reachy_mini_safeshell.daemon_hook:make_filter_v2_causal --pose-filter-mode log
    reachy-mini-daemon --pose-filter reachy_mini_safeshell.daemon_hook:make_filter --pose-filter-mode enforce

``make_filter_v2_causal`` (filter v2, causal: tracking-model prediction, rods, rim60) and ``make_filter`` (filter v1,
targets only). For patches and ``SAFESHELL_*`` settings, see the collision study:
https://github.com/cpoisson/reachy_mini_collisions_study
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

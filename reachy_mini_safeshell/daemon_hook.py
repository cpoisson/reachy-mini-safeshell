"""reachy_mini daemon adapter: safeshell as the daemon's pose filter, just before IK.

Needs a daemon with the proposed ``--pose-filter`` hook (not in Pollen's daemon)::

    reachy-mini-daemon --pose-filter reachy_mini_safeshell.daemon_hook:make_predictive_filter --pose-filter-mode log
    reachy-mini-daemon --pose-filter reachy_mini_safeshell.daemon_hook:make_target_filter --pose-filter-mode enforce

``make_predictive_filter`` (Predictive clearance, live: predicted head and rod motion) and ``make_target_filter``
(Target clearance: commanded poses only); ``make_filter_v2_causal`` and ``make_filter`` are their older names, as
``DaemonPoseFilterV2`` and ``DaemonPoseFilter`` are for ``DaemonPredictiveFilter`` and ``DaemonTargetFilter``. For
patches and ``SAFESHELL_*`` settings, see the collision study:
https://github.com/cpoisson/reachy_mini_collisions_study
"""

from ._core.daemon_hook import (  # noqa: F401
    FACTORIES,
    DaemonPoseFilter,
    DaemonPoseFilterV2,
    DaemonPredictiveFilter,
    DaemonTargetFilter,
    HookTick,
    make_filter,
    make_filter_v2_causal,
    make_predictive_filter,
    make_target_filter,
)

__all__ = ["FACTORIES", "DaemonPoseFilter", "DaemonPoseFilterV2", "DaemonPredictiveFilter", "DaemonTargetFilter",
           "HookTick", "make_filter", "make_filter_v2_causal", "make_predictive_filter", "make_target_filter"]

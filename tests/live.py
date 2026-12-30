"""Shared by the tests of the live filter."""

import numpy as np

NUMBERS = ("target_head_mm", "target_rod_mm", "pred_head_slack_mm", "pred_rod_mm", "slack_mm")


def reported(last):
    """The tick's report: a number that is not finite comes with a flag that says why, and only then (#95)."""
    flags = set(last["flags"])
    assert np.isfinite([last[k] for k in NUMBERS]).all() or {"unknown_prediction", "allowed", "no_safe_output"} & flags, last
    assert "unknown_prediction" not in flags or np.isnan(last["slack_mm"]), last
    return last


def search_args(description, minimum_trials=1):
    """Keep the manual searches within an explicit worker budget."""
    import argparse

    parser = argparse.ArgumentParser(description=description)
    parser.add_argument("trials", type=int, nargs="?", default=1000)
    parser.add_argument("--jobs", type=int, default=2, help="worker processes (default: 2)")
    args = parser.parse_args()
    if args.trials < minimum_trials:
        parser.error(f"trials must be at least {minimum_trials}")
    if args.jobs < 1:
        parser.error("--jobs must be positive")
    return args.trials, args.jobs

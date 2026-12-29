"""What SafePoseFilter sends for the study's 39 library moves, against the verdicts of the study's Python reference
(tests/data/causal_reference.json, #20). The replay is measured here with the package's own prediction, which the
reference confirms within 0.01 mm on these moves."""

import json
import os
import sys

import numpy as np
import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
os.environ.setdefault("HF_HUB_OFFLINE", "1")

import reachy_mini_safeshell as safeshell  # noqa: E402
from live import reported  # noqa: E402

with open(os.path.join(ROOT, "tests", "data", "causal_reference.json")) as fh:
    REFERENCE = json.load(fh)["moves"]
RETRACT = {"waiting", "mini-deep-sleep", "toc-toc-toc"}  # they rest on the shell: slow contacts (#44)
# #44: the reference let only the moves named above rest; these also rest now. wake-mini-up is a slow contact;
# grid_snap starts 0.1 mm from the shell, still, for 0.44 s: live, that start rests (its fast moves come later)
RESTING_NOW = {"wake-mini-up", "grid_snap"}
# moving the targets by 1 nm changes a move's minimum by up to 0.13 mm
TOL_MM = 0.2


def test_the_reference_finds_contacts_only_on_the_retract_moves():
    assert len(REFERENCE) == 39
    assert {n for n, r in REFERENCE.items() if r["head_contact"] or r["rod_contact"]} == RETRACT


@pytest.mark.parametrize("name", sorted(REFERENCE))
def test_replay_keeps_the_references_verdict(name):
    try:
        move = safeshell.load(name)
    except Exception:  # noqa: BLE001
        pytest.skip("emotions dataset not available")
    f = safeshell.SafePoseFilter()
    if name in RETRACT | RESTING_NOW:  # they start on the shell: only a head measured there rests (#92)
        f.reset(move.head[0], float(move.body_yaw[0]))
    body = []
    for head, yaw in zip(move.head, move.body_yaw):
        f.step(head, float(yaw))
        body.append(reported(f.last)["body_pose"])
    p = f._f.predict_move(np.asarray(body, float))
    assert np.isfinite(p["head_rule"]).all() and np.isfinite(p["rod_c"]).all()  # no pose without a prediction
    # the study's rod contact criterion: closer than min(8, 0.1 (v - 20)) mm at approach speed v [mm/s]
    got = {"head_rule": np.min(p["head_rule"]),
           "rod": np.min(p["rod_c"] - np.clip(0.1 * (np.asarray(p["rod_v"]) - 20.0), 0.0, 8.0))}
    want = dict(REFERENCE[name])
    if name in RESTING_NOW:
        want["head_contact"], want["head_rule"] = True, -np.inf
    assert (got["head_rule"] < 0, got["rod"] < 0) == (want["head_contact"], want["rod_contact"]), got
    for k, v in got.items():
        assert v >= min(want[k], 0.3) - TOL_MM, (k, v, want[k])

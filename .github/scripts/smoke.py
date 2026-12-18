"""Smoke test of an installed reachy-mini-safeshell (CI and local): protect, check, one SafePoseFilter tick.

    python smoke.py [--expect-native] [--expect-geometry rim60|pollen-coarse]

Run it from a directory outside the repository so the installed package is imported.
"""

import argparse
import sys
import time
import warnings

import numpy as np

ap = argparse.ArgumentParser()
ap.add_argument("--expect-native", action="store_true")
ap.add_argument("--expect-geometry", choices=["rim60", "pollen-coarse"])
a = ap.parse_args()

import reachy_mini_safeshell as safeshell  # noqa: E402
from reachy_mini_safeshell._core._coal import BACKEND  # noqa: E402

print("version", safeshell.__version__, "module", safeshell.__file__, "distance backend", BACKEND)
assert "site-packages" in safeshell.__file__ or "dist-packages" in safeshell.__file__, "not the installed package"

with warnings.catch_warnings(record=True) as w:
    warnings.simplefilter("always")
    t = time.time()
    traj = safeshell.protect("dying1")
    print(f"protect('dying1'): {len(traj)} frames, {traj.meta['frames_modified']} modified, filter "
          f"{traj.meta['filter']}, geometry {traj.meta['geometry']}, {time.time() - t:.1f} s")
    for x in w:
        if not issubclass(x.category, ResourceWarning):
            print("warning:", x.message)
assert len(traj) > 100 and traj.meta["frames_modified"] > 0
if a.expect_geometry:
    assert traj.meta["geometry"] == a.expect_geometry, traj.meta
again = safeshell.protect("dying1")
assert again.meta.get("cached") and np.allclose(again.head, traj.head)

v = safeshell.check("curious1")
print(f"check('curious1'): {v.verdict}, min clearance {v.min_clearance_mm:.1f} mm ({v.geometry})")
assert v.ok and v.verdict == "OK"
hit = safeshell.check("dying1")
print(f"check('dying1'): {hit.verdict}")
assert hit.verdict == "hits the model"
# the protected move no longer hits the model
assert safeshell.check(traj).plain_verdict != "hits the model"

f = safeshell.SafePoseFilter()
pose, body_yaw = f.step(np.eye(4), 0.0)
print(f"SafePoseFilter: backend {f.backend}, one tick -> {f.last}")
assert np.allclose(pose, np.eye(4), atol=1e-9) and abs(body_yaw) < 1e-9
if a.expect_native:
    assert f.backend == "native", f.backend

# filter v2: the shipped parameter file and lag models (package data, no results/ outside the repository)
from reachy_mini_safeshell._core.filter_v2 import load_params, load_track_model  # noqa: E402

params = load_params()
for key in ("track_model", "track_model_rods"):
    assert "joints" in load_track_model(params[key]), key
if a.expect_native and a.expect_geometry == "rim60":
    from reachy_mini_safeshell._core._native import build_v2

    f2 = build_v2(causal=True)
    pose2, by2, cls2, _, _ = f2.step(np.eye(4), 0.0, 0.0, None)
    print(f"native filter v2 (causal): one tick -> {cls2}")
    assert np.allclose(pose2, np.eye(4), atol=1e-6) and abs(by2) < 1e-6

d = safeshell.to_dataset(traj)
assert len(d["set_target_data"]) == len(traj)
print("smoke OK")
sys.exit(0)

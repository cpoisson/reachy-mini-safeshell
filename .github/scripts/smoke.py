"""Smoke test of an installed reachy-mini-safeshell (CI and local): protect, check, SafePoseFilter, the Rust data.

    python smoke.py [--expect-geometry rim60]

Run it from a directory outside the repository so the installed package is imported.
"""

import argparse
import sys
import time

import numpy as np

ap = argparse.ArgumentParser()
ap.add_argument("--expect-geometry", choices=["rim60"])
a = ap.parse_args()

import reachy_mini_safeshell as safeshell  # noqa: E402
from reachy_mini_safeshell._core._ext import native  # noqa: E402

print("version", safeshell.__version__, "module", safeshell.__file__, "extension", native.__file__)
assert "site-packages" in safeshell.__file__ or "dist-packages" in safeshell.__file__, "not the installed package"

t = time.time()
traj = safeshell.protect("dying1")
print(f"protect('dying1'): {len(traj)} frames, {traj.meta['frames_modified']} modified, filter "
      f"{traj.meta['filter']}, geometry {traj.meta['geometry']}, {time.time() - t:.1f} s")
assert len(traj) > 100 and traj.meta["frames_modified"] > 0 and traj.meta["filter"] == "v2"
if a.expect_geometry:
    assert traj.meta["geometry"] == a.expect_geometry, traj.meta
again = safeshell.protect("dying1")
assert again.meta.get("cached") and np.allclose(again.head, traj.head)

v = safeshell.check("curious1")
print(f"check('curious1'): {v.verdict}, min clearance {v.min_clearance_mm:.1f} mm ({v.geometry})")
assert v.ok and v.verdict == "OK"
assert safeshell.check("dying1").verdict == "hits the model"
assert safeshell.check(traj).plain_verdict != "hits the model"  # the protected move no longer hits the model

f = safeshell.SafePoseFilter()
pose, body_yaw = f.step(np.eye(4), 0.0)
print(f"SafePoseFilter: filter {f.filter}, backend {f.backend}, one tick -> {f.last['cls']}")
assert f.filter == "v2" and np.allclose(pose, np.eye(4), atol=1e-6) and abs(body_yaw) < 1e-9

import json  # noqa: E402

assert "coupled" in json.loads(native.shipped_tracking_model())
native.check_config()
d = safeshell.to_dataset(traj)
assert len(d["set_target_data"]) == len(traj)
print("smoke OK")
sys.exit(0)

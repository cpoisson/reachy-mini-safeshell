"""The live filter must come back to neutral from any pose it can be in, or say why not (#95).

Random starts with a fixed seed, and the stored cases of ``tests/cases/``: one JSON file for each fault found, with the pose
where the filter starts (``start``, or neutral), the presses that follow (``press``: pose, seconds to go there, seconds there)
and the head gap to keep meanwhile (``keeps``). To add one, copy a file.

A larger search, by hand: ``python tests/test_escape.py 5000`` prints the counts and every start that stays held.
"""

import collections
import json
import logging
import os
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path[:0] = [os.path.dirname(os.path.dirname(os.path.abspath(__file__))), os.path.dirname(os.path.abspath(__file__))]
os.environ.setdefault("HF_HUB_OFFLINE", "1")

import reachy_mini_safeshell as safeshell  # noqa: E402
from live import reported, search_args  # noqa: E402
from reachy_mini_safeshell._core._cache import reachy_mini_dir  # noqa: E402
from reachy_mini_safeshell._core._ext import native  # noqa: E402
from reachy_mini_safeshell._core.frames import body_to_world, pose_delta, pose_from_xyzrpy, world_to_body  # noqa: E402
from reachy_mini_safeshell._core.geometry import get_profile  # noqa: E402

CLEAR, TOL = 3.0, 0.055  # mm: the target margin, floor_tol_mm and the rounding
ROD = 0.3  # mm: the rods' margin, which the ordinary gate keeps on the predicted poses, not on the commanded one
KINDS = ("tilt", "joint limit", "head near the shell", "rods near the rim")


class Judge:
    """Distances and predictions computed apart from the filter under test: the exact search, not the live cascades."""

    def __init__(self):
        geometry = get_profile("pollen-fine").native()
        self.f, self.g = native.PredictiveFilter(geometry, str(reachy_mini_dir())), geometry.copy()

    def head(self, t):
        return self.g.distance_body(np.ascontiguousarray(t))

    def rods(self, t):
        c = self.f.rod_centres(np.ascontiguousarray(t), None)
        return float("nan") if c is None else min(c)

    def predicted(self, t):
        """Whether the tracking model has a solution for the robot at rest on this pose."""
        p = self.f.predict_move(np.repeat(np.ascontiguousarray(t)[None], 2, 0))
        return bool(np.isfinite(p["head_slack"][1]) and np.isfinite(p["rod_slack"][1]))


_judge = None


def judge():
    global _judge
    _judge = _judge or Judge()
    return _judge


def pose(x):
    return pose_from_xyzrpy(*np.asarray(x[:3], float) / 1e3, *np.radians(x[3:]))


def scaled_to(x, far):
    """x scaled to the point where ``far(pose)`` becomes true (12 halvings), or None."""
    if not far(pose(x)):
        return None
    lo, hi = 0.0, 1.0
    for _ in range(12):
        mid = 0.5 * (lo + hi)
        lo, hi = (lo, mid) if far(pose(x * mid)) else (mid, hi)
    return x * lo


def start(i):
    """Start i: (kind, pose from the body [mm, degrees], body yaw [rad])."""
    r, kind = np.random.default_rng([95, i]), KINDS[i % len(KINDS)]
    f = judge()
    while True:
        x = r.uniform([-12, -12, -15, -45, -45, -30], [12, 12, 12, 45, 45, 30])
        if kind == "tilt":
            pass
        elif kind == "joint limit":
            x = scaled_to(3 * x, lambda t: not reachable(t))
            x = None if x is None else x * r.uniform(0.97, 1.0)
        elif kind == "head near the shell":
            gap = r.uniform(-6, 3)
            x = scaled_to(1.5 * x, lambda t: not reachable(t) or f.head(t) < gap)
        else:
            x = r.uniform([-45, -45, -20, -20, -20, -30], [45, 45, 15, 20, 20, 30])
            near = r.uniform(-1, 3)
            x = scaled_to(x, lambda t: not reachable(t) or f.rods(t) < near)
        if x is None or not reachable(pose(x)) or (np.abs(x[3:]) > (45, 45, 60)).any():
            continue
        if f.f.measured_pose(np.ascontiguousarray(pose(x)), 0.0) is None:
            continue  # past the point where two assemblies meet: the filter refuses to start there (#104)
        head, rods = f.head(pose(x)), f.rods(pose(x))
        if head < -6 or rods < -1 or kind == KINDS[2] and head > 3.1 or kind == KINDS[3] and rods > 3.1:
            continue
        return kind, x, np.radians(r.choice([0, 0, 45, -45, 100, -100]))


_ik = None


def reachable(t):
    global _ik
    if _ik is None:
        _ik = native.TargetFilter(get_profile("pollen-fine").native(), str(reachy_mini_dir()), json.dumps({}))
    _, clamped, ok = _ik.reachable_request(np.ascontiguousarray(t), 0.0)
    return ok and not clamped


def escape(f, sent, yaw, seconds=12.0, still=True):
    """Ask for neutral from ``sent``, checking every tick; what happened. ``still``: the request was not moving before."""
    j, goal = judge(), body_to_world(np.eye(4), yaw)
    before = world_to_body(sent, yaw)
    at = (j.head(before), j.rods(before))
    unknown = "unknown_prediction" in f.last["flags"] if f.last else not j.predicted(before)
    was_leaving = False
    since, (mm, rad) = None, pose_delta(before, np.eye(4))
    out = dict(start=at, ticks=None, classes=collections.Counter(), cost=0.0, left=0,
               low=dict(head=0.0, rods=0.0, leaving_head=0.0, leaving_rods=0.0))
    for k in range(int(seconds * 50)):
        p, y = f.step(goal, yaw)
        last, now = f.last, world_to_body(p, y)
        reported(last)
        step = pose_delta(before, now)
        step = step[0] * 1e3, np.degrees(step[1])
        leaving = last["cls"] == "leaving"
        assert not leaving or max(step) < 1.0 + 1e-6, step  # 50 mm/s, 50 deg/s
        # the release speed, 25 mm/s and 30 deg/s, once the jump of the request is over (0.5 s)
        assert not (still or k > 30) or step[0] < 0.5 + 1e-6 and step[1] < 0.6 + 1e-6, step
        if max(step) > 0:
            head, rods = j.head(now), j.rods(now)
            low = dict(head=min(at[0], CLEAR) - head, rods=min(at[1], ROD) - rods)
            if leaving:  # judged on the commanded pose, from where this began
                out["left"] += unknown
                since = since if was_leaving else (j.head(before), j.rods(before))
                low.update(leaving_head=min(since[0], CLEAR) - head, leaving_rods=min(since[1], CLEAR) - rods)
            for name, v in low.items():
                out["low"][name] = max(out["low"][name], v)
        was_leaving = leaving
        before, unknown = now, "unknown_prediction" in last["flags"]
        out["classes"][last["cls"]] += 1
        out["cost"] = max(out["cost"], last["cost_s"])
        if np.allclose(now, np.eye(4), atol=1e-4):
            out["ticks"] = k + 1
            out["late"] = (k + 1) / 50 - max(mm * 1e3 / 25, np.degrees(rad) / 30)
            break
    return dict(out, hold=last["hold"], end=before, last=last)


def verify(o):
    """Back at neutral in time, or held with a true reason; never nearer to the shell than allowed."""
    if o["ticks"]:
        assert o["late"] < 10.0, o  # over the time of the way at the release speed; 8.7 s is the longest of 25,000
    else:
        # neutral is safe: the reason can only be the way to it, and the prediction where the head is
        assert o["hold"] == ("blocked" if judge().predicted(o["end"]) else "unknown_prediction"), o
    low = o["low"]
    assert max(low["head"], low["leaving_head"], low["leaving_rods"]) <= TOL, o
    # the ordinary gate judges the rods on the predicted poses: the commanded ones go lower
    assert low["rods"] <= ROD + TOL, o


def seeded(i):
    kind, x, yaw = start(i)
    f = safeshell.SafePoseFilter()
    f.reset(body_to_world(pose(x), yaw), yaw)
    return dict(escape(f, body_to_world(pose(x), yaw), yaw), kind=kind, x=x.round(2).tolist(), yaw=round(float(np.degrees(yaw))))


def press(f, x, yaw, ramp, hold, keeps=-np.inf):
    """Lower the request from neutral to x [mm, degrees] in ``ramp`` seconds, then keep it there; the last pose sent.
    ``keeps``: the head gap [mm] that must stay."""
    for k in range(int((ramp + hold) * 50)):
        p, _ = f.step(body_to_world(pose(np.asarray(x) * min(1.0, (k + 1) / 50 / ramp)), yaw), yaw)
        assert reported(f.last)["target_head_mm"] >= keeps, k
    return p


def driven(i):
    """A slow press toward the shell or the rim, a hold, then a jump of the request to neutral."""
    r = np.random.default_rng([49, i])
    if i % 5 == 4:  # toward the rim, for the rods
        x = np.r_[r.uniform(-45, 45, 2), r.uniform(-20, 15), r.uniform(-20, 20, 2), r.uniform(-30, 30)]
    else:
        x = np.r_[r.uniform(-10, 10, 3) * (i % 3 == 0), r.choice([-1, 1]) * r.uniform(25, 42), r.uniform(-42, 42),
                  r.uniform(-30, 30) * (i % 4 == 0)]
    yaw = np.radians(r.choice([0, 0, 45, -100]))
    f = safeshell.SafePoseFilter()
    f.reset(body_to_world(np.eye(4), yaw), yaw)
    p = press(f, x, yaw, r.uniform(3, 10), r.uniform(2, 10))
    return dict(escape(f, p, yaw, still=False), kind="driven", x=x.round(2).tolist(), yaw=round(float(np.degrees(yaw))))


def test_from_any_start():
    left = 0
    for i in range(48):
        verify(o := seeded(i))
        left += o["left"]
    assert left  # some of them have an unknown prediction


def test_after_a_slow_press():
    for i in range(12):
        verify(driven(i))


CASES = sorted((Path(__file__).parent / "cases").glob("*.json"))


@pytest.mark.parametrize("path", CASES, ids=lambda p: p.stem)
def test_stored_case(path):
    case = json.loads(path.read_text())
    yaw = np.radians(case.get("body_yaw", 0.0))
    f = safeshell.SafePoseFilter()
    sent = body_to_world(pose(case.get("start", [0.0] * 6)), yaw)
    f.reset(sent, yaw)
    for x, ramp, hold in case.get("press", []):
        sent = press(f, x, yaw, ramp, hold, case.get("keeps", -np.inf))
    o = escape(f, sent, yaw, still="press" not in case)
    verify(o)
    assert (o["hold"] or "neutral") == case["ends"], o


def main(n, jobs):
    import time
    from multiprocessing import Pool

    logging.disable(logging.ERROR)
    t0 = time.time()
    with Pool(jobs) as p:
        rows = p.map(seeded, range(n), chunksize=8) + p.map(driven, range(n // 4), chunksize=4)
    bad = []
    for o in rows:
        try:
            verify(o)
        except AssertionError:
            bad.append(o)
    for kind in (*KINDS, "driven"):
        a = [o for o in rows if o["kind"] == kind]
        back = [o["ticks"] / 50 for o in a if o["ticks"]]
        low = {k: round(max(o["low"][k] for o in a), 3) for k in a[0]["low"]}
        print(f"{kind}: {len(a)} starts, {len(back)} back in {np.median(back):.1f} s (median), {max(back):.1f} s (longest); "
              f"held {dict(collections.Counter(o['hold'] for o in a if not o['ticks']))}; {sum(o['left'] > 0 for o in a)} left an "
              f"unknown prediction; lowest below the limit [mm] {low}; most over the time of the way "
              f"{max(o['late'] for o in a if o['ticks']):.1f} s")
    for o in rows:
        if not o["ticks"] or any(o is b for b in bad):
            print("FAIL" if any(o is b for b in bad) else "held", {k: o[k] for k in ("kind", "x", "yaw", "start", "hold", "low")},
                  {k: round(v, 3) for k, v in o["last"].items() if k.endswith("_mm")})
    print(f"{len(bad)} fail, {time.time() - t0:.0f} s")


if __name__ == "__main__":
    main(*search_args("Search for poses the live filter cannot leave.", minimum_trials=4))

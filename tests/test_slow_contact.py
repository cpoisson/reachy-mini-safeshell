"""#92: only a slow approach may touch the shell, and only down to a limit for each side of it."""

import json
import os
import sys

import numpy as np
import pytest

sys.path[:0] = [os.path.dirname(os.path.dirname(os.path.abspath(__file__))), os.path.dirname(os.path.abspath(__file__))]
os.environ.setdefault("HF_HUB_OFFLINE", "1")

import reachy_mini_safeshell as safeshell  # noqa: E402
from live import reported, search_args  # noqa: E402
from reachy_mini_safeshell._core.frames import body_to_world, pose_delta, pose_from_xyzrpy  # noqa: E402
from reachy_mini_safeshell._core.geometry import get_profile  # noqa: E402

DATA = json.load(open(os.path.join(os.path.dirname(safeshell.__file__), "data", "predictive_config.json")))
LEVELS, FRONT = {int(k): v for k, v in DATA["slow_depth_mm"].items()}, DATA["slow_none_deg"]
STILL = 1500  # ticks: 30 s
_g = None


def contacts(t):
    """(gap [mm], azimuth [deg], piece) of the head and each piece of the shell: the exact search, not the live one."""
    global _g
    _g = _g or get_profile("pollen-fine").native().copy()
    c = _g.contacts_body(np.ascontiguousarray(t), 100.0)
    return [(d, float(np.degrees(np.arctan2(w[1], w[0]))) % 360, piece) for d, w, _, _, piece in c]


def gap(t):
    return contacts(t)[0][0]


def level(azimuth):
    """The limit at an azimuth: each region's value, blended over 7.5 degrees on each side of a border."""
    at = [(c + e, LEVELS[c % 360]) for c in range(-45, 406, 45) for e in (-15, 15)]
    return float(np.interp(azimuth, *zip(*at)))


def at_front(t):
    """Whether the nearest contact is at the front, where there is no slow contact."""
    return FRONT[0] <= (contacts(t)[0][1] + 180) % 360 - 180 <= FRONT[1]


def pose(x):
    return pose_from_xyzrpy(*np.asarray(x[:3], float) / 1e3, *np.radians(x[3:]))


def run(f, path, yaw=0.0):
    """The reports of the ticks of a path of requests [mm, degrees, from the body]."""
    out = []
    for x in path:
        f.step(body_to_world(pose(x), yaw), yaw)
        out.append(reported(dict(f.last)))
    return out


def started(yaw=0.0):
    f = safeshell.SafePoseFilter()
    f.reset(body_to_world(np.eye(4), yaw), yaw)
    return f


def line(a, b, ticks):
    a, b = np.asarray(a, float), np.asarray(b, float)
    return [a + (b - a) * k / ticks for k in range(1, ticks + 1)]


ZERO = np.zeros(6)


@pytest.mark.parametrize("goal, yaw", [
    ((0, 0, 0, 0, -40, 0), 0.0), ((0, 0, -20, -3, -40, 0), 0.0),  # the back, a little and far beyond the shell
    ((0, 0, 0, 0, 40, 0), 0.7), ((0, 0, -10, 40, 0, 0), 0.0), ((0, 0, -10, -40, 0, 0), -1.7), ((0, 0, 0, 40, 40, 0), 0.0),
])
def test_no_contact_by_waiting(goal, yaw):
    f = started(yaw)
    out = run(f, line(ZERO, goal, 20) + [np.asarray(goal, float)] * STILL, yaw)
    assert gap(pose(goal)) < -1
    assert not any("allowed" in o["flags"] for o in out)
    assert min(o["target_head_mm"] for o in out) >= 3.0 - 1e-6 and out[-1]["hold"] == "no_slow_approach"
    # it stays near the shell without leaving the 6 mm: a slow way back down is still not a slow approach
    near = np.asarray(goal, float) * next(s for s in np.linspace(1, 0, 201) if gap(pose(np.asarray(goal) * s)) > 4)
    out = run(f, line(goal, near, 100) + line(near, goal, 400), yaw)
    assert not any("allowed" in o["flags"] for o in out)
    # it leaves them and comes back slowly: contact, but not at the front
    out = run(f, line(goal, ZERO, 50) + line(ZERO, goal, 600) + [np.asarray(goal, float)] * 150, yaw)
    if at_front(pose(goal)):  # a side can touch on the way, and the head leaves it again
        assert out[-1]["target_head_mm"] >= 3.0 - 1e-6 and out[-1]["hold"] == "no_slow_approach"
    else:
        assert "allowed" in out[-1]["flags"] and out[-1]["target_head_mm"] < 0


def slow_press(i):
    """A slow path from neutral to a random pose beyond the shell, then sideways, then back; None if it is not."""
    r = np.random.default_rng([92, i])
    x = r.uniform([-8, -8, -35, -42, -42, -25], [8, 8, 5, 42, 42, 25])
    if i % 4 == 0:  # look up: the back of the shell
        x = np.array([0, 0, r.uniform(-20, 0), r.uniform(-5, 5), -r.uniform(30, 42), 0])
    y = x * r.uniform(0.8, 1.1, 6) + np.r_[np.zeros(3), r.uniform(-12, 12, 3)]
    gaps = np.array([gap(pose(x * s)) for s in np.linspace(0, 1, 41)])
    if gaps.min() > -1:
        return None
    n = int(50 * max(2.0, -np.diff(gaps).min() * 40 / 12))  # 12 mm/s at most toward the shell
    return line(ZERO, x, n) + [x] * 50 + line(x, y, 250) + [y] * 50 + line(y, ZERO, n) + [ZERO] * 150


def press(i):
    """The slow press i: the lowest distance above the limit and below a rise, and the reasons of the holds."""
    path = slow_press(i)
    if path is None:
        return None
    before, was, low, rising, holds, used = np.eye(4), {}, 9.0, 9.0, set(), False
    for k, o in enumerate(run(started(), path)):
        t, slow = o["body_pose"], "allowed" in o["flags"]
        now = {p: (d, d - level(a)) for d, a, p in contacts(t)}
        used |= slow
        # at the front, only a head on its way out of the shell
        assert gap(t) > 2.9 or not at_front(t) or gap(t) >= gap(before) - 1e-9, (i, k, gap(t))
        mm, rad = pose_delta(before, t)
        # no jump: 25 mm/s and 30 deg/s, or 1.2 times the speed of the request; toward the shell, 20 mm/s within 5 mm
        assert not slow or mm < 1.2e-3 and np.degrees(rad) < 1.2, (i, k, mm, rad)
        gaps = [min(d for d, _ in w.values()) for w in (was, now)] if was else [0, 0]
        assert not slow or gaps[1] > 5 or gaps[0] - gaps[1] < 20 / 50 + 0.05, (i, k, gaps)
        for p, (d, above) in now.items():
            if above < -2e-3:  # beyond the limit of the region it came to, while the head lifts: never deeper
                rising = min(rising, above)
                assert d >= was[p][0] - 1e-9, (i, k, p, d, above)
            else:
                low = min(low, above)
        before, was = t, now
        holds.add(o["hold"])
    # it comes back; the margins alone can hold it, with a true reason (#95), but never on the shell
    back = np.allclose(before, np.eye(4), atol=1e-4)
    assert back or o["hold"] == "blocked" and gap(before) >= 3 - 1e-6, (i, o["cls"], o["hold"], gap(before))
    return dict(i=i, low=low, rising=rising, holds=holds, back=back, used=used)


def test_a_slow_press_stops_at_the_limit_and_comes_back():
    done = [o for i in range(20) if (o := press(i))]
    assert sum(o["used"] for o in done) > 10 and sum("depth_limit" in o["holds"] for o in done) > 5
    assert all(o["back"] for o in done)
    assert min(o["low"] for o in done) < 0.05  # the limit is reached


def main(n, jobs):
    from multiprocessing import Pool

    bad = []
    with Pool(jobs) as p:
        jobs = [(i, p.apply_async(press, (i,))) for i in range(n)]
        done = []
        for i, j in jobs:
            try:
                if o := j.get():
                    done.append(o)
            except AssertionError as e:
                bad.append((i, str(e)[:200]))
    print(f"{len(done)} slow presses, {sum(o['used'] for o in done)} in slow contact, {sum(not o['back'] for o in done)} held at the "
          f"margins for good, {sum('depth_limit' in o['holds'] for o in done)} stopped at the limit, {len(bad)} fail; "
          f"beyond the limit on the way out: {sum(o['rising'] < 0 for o in done)}, by {-min([0, *(o['rising'] for o in done)]):.2f} mm "
          "at most")
    print(*bad[:20], sep="\n")


if __name__ == "__main__":
    main(*search_args("Search for faults during slow contact."))

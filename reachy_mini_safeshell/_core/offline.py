"""Offline driver: run the reference filter over a trajectory and compute the motion-impact metrics."""

from __future__ import annotations

import math
from dataclasses import replace

import numpy as np

from .filter import CLASSES, FilterConfig, SafetyFilter
from .frames import interpolate, pose_delta, so3_log, world_to_body
from .moves import Trajectory


def run(traj: Trajectory, config: FilterConfig, envelope=None, kinematics=None, tag: str | None = None):
    """Filter a trajectory tick by tick. Returns (filter, list of TickResult).

    """
    dt = np.diff(traj.t)
    rate = 1.0 / float(np.median(dt)) if len(dt) else config.rate_hz
    f = SafetyFilter(envelope, replace(config, rate_hz=rate), kinematics)
    ok = ~traj.missing if traj.missing is not None else np.ones(len(traj), bool)
    first = int(np.argmax(ok))
    T0, b0 = traj.head[first], float(traj.body_yaw[first])
    # seed on the first request: a move starts where the robot is; inside the margin, the slack may then
    # only increase (no snap)
    f.reset(f.reachable_request(T0, b0)[0], b0)
    out = []
    for k in range(len(traj)):
        if not ok[k]:
            out.append(None)  # missing data: no request this tick
            continue
        out.append(f.step(traj.head[k], float(traj.body_yaw[k]), tag or traj.name))
    return f, out


def _dev(Ta, Tb, by):
    A, B = world_to_body(Ta, by), world_to_body(Tb, by)
    return float(np.linalg.norm(A[:3, 3] - B[:3, 3]) * 1e3), math.degrees(float(np.linalg.norm(so3_log(A[:3, :3] @ B[:3, :3].T))))


def metrics(f: SafetyFilter, traj: Trajectory, res: list, seg_samples: int = 4) -> dict:
    env = f.env
    idx = [k for k, r in enumerate(res) if r is not None]
    R = [res[k] for k in idx]
    n = len(R)
    dev = np.array([_dev(r.pose, r.request_reachable, r.body_yaw_resolved) for r in R])
    mod = np.array([r.modified for r in R])
    cls = [r.cls for r in R]
    slack = np.array([r.slack_mm for r in R])
    clear = np.array([r.clearance_mm for r in R])
    req = np.array([r.request_clearance_mm for r in R])
    # independent segment check: sample the pose-space segment between consecutive outputs (body frame)
    seg_min = math.inf
    steps_mm, steps_deg = [], []
    for a, b in zip(R[:-1], R[1:]):
        Ta = world_to_body(a.pose, a.body_yaw_resolved)
        Tb = world_to_body(b.pose, b.body_yaw_resolved)
        dl, da = pose_delta(a.pose, b.pose)
        steps_mm.append(dl * 1e3)
        steps_deg.append(math.degrees(da))
        if dl < 1e-9 and da < 1e-9 and abs(a.body_yaw_resolved - b.body_yaw_resolved) < 1e-12:
            continue
        for u in np.linspace(0, 1, seg_samples + 2)[1:-1]:
            seg_min = min(seg_min, env.clearance_body(interpolate(Ta, Tb, float(u)), witness=False))
    seg_min = min(seg_min, float(clear.min()))
    # release time: from the first safe request after a modified stretch to the first unmodified tick
    rel_times, k = [], 0
    t = traj.t[idx]
    while k < n:
        if mod[k] and R[k].request_slack_mm < 0:
            j = k
            while j < n and R[j].request_slack_mm < 0:
                j += 1
            e = j
            while e < n and mod[e] and R[e].request_slack_mm >= 0:
                e += 1
            if j < n and e < n:
                rel_times.append(float(t[e] - t[j]))
            k = max(e, k + 1)
        else:
            k += 1
    # output speed against the request: file-level ratio (output max step / max(request max step, release
    # floor)), and the worst per-tick excess over max(request step, release floor)
    dtk = 1.0 / f.cfg.rate_hz
    floor = (f.cfg.release_mm_s * dtk, f.cfg.release_deg_s * dtk)
    ratio, excess = [0.0, 0.0], [0.0, 0.0]
    req_max = [1e-12, 1e-12]
    for k0, k1 in zip(idx[:-1], idx[1:]):
        rl, ra = pose_delta(traj.head[k0], traj.head[k1])
        req_max = [max(req_max[0], rl * 1e3), max(req_max[1], math.degrees(ra))]
    for (k0, a), (k1, b) in zip(zip(idx[:-1], R[:-1]), zip(idx[1:], R[1:])):
        ol, oa = pose_delta(a.pose, b.pose)
        rl, ra = pose_delta(traj.head[k0], traj.head[k1])
        excess = [max(excess[0], ol * 1e3 - max(rl * 1e3, floor[0])),
                  max(excess[1], math.degrees(oa) - max(math.degrees(ra), floor[1]))]
        ratio = [max(ratio[0], ol * 1e3 / max(req_max[0], floor[0])),
                 max(ratio[1], math.degrees(oa) / max(req_max[1], floor[1]))]
    cost = {c: [r.cost_s * 1e6 for r in R if r.cls == c] for c in CLASSES}
    return dict(
        name=traj.name, source=traj.source, ticks=n, missing=int(len(res) - n), rate_hz=round(f.cfg.rate_hz, 2),
        modified=int(mod.sum()), modified_share=float(mod.mean()) if n else 0.0,
        limit_clamped=int(sum(r.limit_clamped for r in R)),
        rate_limited=int(sum(r.rate_limited for r in R)),
        modified_safe_request=int(sum(r.modified and r.request_slack_mm >= 0 for r in R)), unreachable=int(sum(r.unreachable for r in R)),
        classes={c: cls.count(c) for c in CLASSES},
        dev_mm=dict(mean=float(dev[:, 0].mean()), p99=float(np.percentile(dev[:, 0], 99)), max=float(dev[:, 0].max())),
        dev_deg=dict(mean=float(dev[:, 1].mean()), p99=float(np.percentile(dev[:, 1], 99)), max=float(dev[:, 1].max())),
        request_below_margin=int(sum(r.request_slack_mm < 0 for r in R)),
        min_request_clearance_mm=float(np.nanmin(req)), min_clearance_mm=float(clear.min()),
        min_slack_mm=float(slack.min()), min_segment_clearance_mm=float(seg_min),
        max_release_s=float(max(rel_times)) if rel_times else 0.0,
        max_step_mm=float(max(steps_mm)) if steps_mm else 0.0, max_step_deg=float(max(steps_deg)) if steps_deg else 0.0,
        speed_ratio=dict(translation=ratio[0], rotation=ratio[1]),
        speed_excess=dict(mm=excess[0], deg=excess[1]),
        rate_limit_mm=f.cfg.max_speed_mm_s / f.cfg.rate_hz, rate_limit_deg=f.cfg.max_speed_deg_s / f.cfg.rate_hz,
        cost_us={c: v for c, v in cost.items() if v}, rejections=dict(f.rejections),
        failures=f.failures, latched=f.latched,
    )

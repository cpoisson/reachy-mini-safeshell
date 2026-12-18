"""Reference head/shell safety filter (Python prototype, ticket B2a).

Per tick, for a requested world head pose and body yaw:

0. Replace the request by what the robot would execute without the filter: out of the joint limits, the
   pose the motors reach (FK of the saturated joints); with no IK solution, the previous request (the
   daemon keeps its last joints). Both cases are counted separately; this effective request is the
   reference for the deviation metrics.
1. Resolve the body yaw as the daemon's IK would (automatic body yaw) and compute the request's
   clearance and safety slack ``s = clearance - margin(region)``.
2. Build candidates in order, stopping at the first one that passes the acceptance gate:

   * the request (or, while releasing, the request plus the previous deviation shrunk by the release
     rate, so the output rejoins the request without a jump);
   * if the request is unsafe: a projection of the request (gradient steps on the clearance, using the
     EPA/GJK normal and witness point), then the largest accepted step from the last output toward it
     (bisection);
   * if the request is safe: the largest accepted step from the last output toward it (bisection);
   * slide: a rate-limited step from the last output toward the request, projected back out (gets around
     a shell piece when the straight path is blocked);
   * escape: the last output translated straight out (sum of the active piece normals) at the release
     rate; it frees an output stuck on the boundary or inside the margin;
   * hold: the last validated output.

   Every candidate is rate-limited from the last output: per tick, the output may not move (translation,
   rotation, body yaw) more than the request moved at this tick, except for a release floor of 25 mm/s and
   30 deg/s that shrinks to a fifth at the margin. Correcting, holding or releasing therefore never speeds
   the head up. Its body yaw is then resolved again by the IK before the gate.
3. The single acceptance gate: finite IK joints within the joint limits, finite FK round trip, slack
   ``s >= floor`` and a segment check from the last output. ``floor`` is 0 from a safe state; from inside
   the margin it is the current slack (s must not decrease), so the filter never snaps outward.
   The segment check uses a displacement bound: clearance is 1-Lipschitz in the displacement of any head
   point, so a segment of displacement D between slacks s_a and s_b is safe when (s_a + s_b - D) / 2 >= floor.
   Otherwise it is subdivided (bounded number of samples) and the same bound is applied to each piece.

Enforcement: in ``enforce`` mode an exception or a deadline overrun returns the last validated output,
counts the failure and latches after ``latch_after`` consecutive failures (``unlatch`` to recover). In
``log`` mode the request is passed through unchanged and the enforce decision is only logged; errors
fail open.

Known-safe poses: an ``allowlist`` hook ``f(TickContext) -> bool`` lets a caller mark a request as
known-safe (for example Pollen's retract poses, which the coarse meshes read as penetrating). Allowed
ticks skip the slack and segment conditions but keep the kinematic checks and the rate limits.

Approximation: the segment is the straight line in pose space (linear translation, geodesic rotation),
not the motors' joint-space path. Over one tick the two are close (see docs/filter_b2a.md).
"""

from __future__ import annotations

import math
import time
from collections import Counter
from dataclasses import dataclass
from typing import Callable

import numpy as np

from .envelope import Contact, Envelope
from .frames import body_to_world, interpolate, pose_delta, so3_exp, so3_log, world_to_body
from .kinematics import Kinematics

KNOWN_SAFE_RETRACT = ("mini-deep-sleep", "sleep", "waiting", "toc-toc-toc")
CLASSES = ("ordinary", "releasing", "projecting", "penetrating", "fallback")


@dataclass
class FilterConfig:
    margin_mm: float = 5.0
    # optional margin map: f(T_body, contact) -> margin [mm]; overrides margin_mm when given
    margin_map: Callable[[np.ndarray, Contact], float] | None = None
    rate_hz: float = 50.0
    max_speed_mm_s: float = 500.0  # output translation rate limit
    max_speed_deg_s: float = 750.0  # output rotation rate limit
    max_body_yaw_deg_s: float = 600.0  # output body yaw rate limit
    # release floor: the output may move this fast toward its target even when the request is slower
    # (releasing, projecting, holding, escaping); it is also the deviation shrink rate while releasing
    release_mm_s: float = 25.0
    release_deg_s: float = 30.0
    release_min_scale: float = 0.2  # floor factor at (or inside) the margin
    release_slack_ref_mm: float = 5.0  # full floor from this slack on, linear below
    grad_iters: int = 5
    pinch_mm: float = 2.0  # pieces within this distance of the minimum are used together by the projection
    grad_overshoot_mm: float = 1.0  # projection target: slack +1 mm, so the next segment check has room
    bisect_iters: int = 6
    seg_step_mm: float = 0.25  # head-point displacement per segment sample (when subdivision is needed)
    seg_max_samples: int = 64
    seg_tol_mm: float = 0.5  # inside the margin only: allowed dip of the bound between samples
    fk_tol_mm: float = 5.0
    limit_tol_rad: float = 1e-3
    mode: str = "enforce"  # or "log"
    deadline_s: float | None = None
    latch_after: int = 3
    allowlist: Callable[["TickContext"], bool] | None = None


@dataclass
class TickContext:
    pose: np.ndarray
    body_yaw: float
    tag: str | None
    contact: Contact
    slack_mm: float


@dataclass
class TickResult:
    pose: np.ndarray  # world head pose to send
    body_yaw: float  # body yaw to send with it
    body_yaw_resolved: float  # body yaw the IK will use
    joints: np.ndarray
    slack_mm: float
    clearance_mm: float
    request_clearance_mm: float
    request_slack_mm: float
    cls: str
    modified: bool
    allowed: bool = False
    error: str | None = None
    cost_s: float = 0.0
    seg_lb_mm: float = math.inf
    limit_clamped: bool = False  # request out of joint limits, replaced by the pose the motors would reach
    request_reachable: np.ndarray | None = None  # effective request (reference for the deviation metrics)
    request_body_yaw: float = math.nan  # body yaw of the effective request
    unreachable: bool = False  # IK has no solution: the daemon keeps its last joints, so the last request is reused
    rate_limited: bool = False  # the accepted candidate was shortened by the output rate limits


@dataclass
class _State:
    pose: np.ndarray
    body_yaw: float
    by_res: float
    T_body: np.ndarray
    slack: float
    clearance: float
    joints: np.ndarray


class SafetyFilter:
    def __init__(self, envelope: Envelope | None = None, config: FilterConfig | None = None,
                 kinematics: Kinematics | None = None):
        self.env = envelope or Envelope()
        self.cfg = config or FilterConfig()
        self.kin = kinematics or Kinematics(automatic_body_yaw=True)
        self.head_r_mm = self.env.profile.head_radius_m() * 1e3
        self.state: _State | None = None
        self.dev_t = np.zeros(3)  # last output minus request, body frame [m]
        self.dev_w = np.zeros(3)  # rotation vector of R_out @ R_req^T [rad]
        self.failures = 0
        self.consecutive_failures = 0
        self.latched = False
        self.log: list[dict] = []
        self.rejections: Counter = Counter()
        self._last_request = None
        self._last_raw = None  # previous raw request (pose, body yaw), for the request speed
        self._req_step = (0.0, 0.0, 0.0)  # request step at this tick: translation [mm], rotation [deg], body yaw [deg]
        self._memo = None  # gate rejections by reason

    # ------------------------------------------------------------------ helpers
    def margin(self, T_body: np.ndarray, c: Contact) -> float:
        return self.cfg.margin_map(T_body, c) if self.cfg.margin_map else self.cfg.margin_mm

    def _eval(self, pose: np.ndarray, body_yaw: float):
        key = (pose.tobytes(), float(body_yaw))
        if self._memo is not None and self._memo[0] == key:
            return self._memo[1]
        r = self._eval_uncached(pose, body_yaw)
        self._memo = (key, r)
        return r

    def _eval_uncached(self, pose: np.ndarray, body_yaw: float):
        j = self.kin.ik(pose, body_yaw)
        by = float(j[0]) if np.isfinite(j[0]) else body_yaw
        Tb = world_to_body(pose, by)
        c = self.env.clearance_body(Tb)
        return j, by, Tb, c, c.signed_mm - self.margin(Tb, c)

    def _seed_state(self, pose, body_yaw) -> _State:
        j, by, Tb, c, s = self._eval(pose, body_yaw)
        return _State(np.array(pose, float), float(body_yaw), by, Tb, s, c.signed_mm, j)

    def reset(self, pose: np.ndarray, body_yaw: float = 0.0) -> None:
        """Seed from the measured (or current commanded) state."""
        self.state = self._seed_state(pose, body_yaw)
        self.dev_t[:] = 0.0
        self.dev_w[:] = 0.0
        self.consecutive_failures = 0
        self._last_raw = None

    def unlatch(self, pose: np.ndarray, body_yaw: float = 0.0) -> None:
        self.latched = False
        self.reset(pose, body_yaw)

    def release_scale(self, slack: float) -> float:
        """Release speed factor: 1 far from the shell, down to release_min_scale at (or inside) the margin."""
        cfg = self.cfg
        u = min(max(slack, 0.0) / cfg.release_slack_ref_mm, 1.0)
        return cfg.release_min_scale + (1.0 - cfg.release_min_scale) * u

    def speed_limits(self, allowed=False):
        """Per-tick output step limits (translation [mm], rotation [deg], body yaw [deg]).

        The output may never move faster than the request at this tick, except for a small release floor
        (release_mm_s / release_deg_s, scaled down near the shell), so correcting, holding or releasing never
        speeds the head up. Inside the margin only the floor applies (gradual exit). The absolute caps
        max_speed_* bound everything."""
        prev, cfg = self.state, self.cfg
        dt = 1.0 / cfg.rate_hz
        k = self.release_scale(prev.slack)
        floor = (cfg.release_mm_s * dt * k, cfg.release_deg_s * dt * k, cfg.release_deg_s * dt * k)
        req = self._req_step if (prev.slack >= 0 or allowed) else (0.0, 0.0, 0.0)
        caps = (cfg.max_speed_mm_s * dt, cfg.max_speed_deg_s * dt, cfg.max_body_yaw_deg_s * dt)
        return tuple(min(max(r, f), c) for r, f, c in zip(req, floor, caps))

    def _rate_limit(self, pose, body_yaw, allowed=False):
        prev = self.state
        lim_mm, lim_deg, lim_by = self.speed_limits(allowed)
        d_lin, d_ang = pose_delta(prev.pose, pose)
        d_lin, d_ang, d_by = d_lin * 1e3, math.degrees(d_ang), math.degrees(abs(body_yaw - prev.body_yaw))
        a = 1.0
        for d, lim in ((d_lin, lim_mm), (d_ang, lim_deg), (d_by, lim_by)):
            if d > lim:
                a = min(a, lim / d)
        if a >= 1.0:
            return pose, body_yaw, False
        a *= 1.0 - 1e-9  # stay strictly within the limit after interpolation round-off
        return interpolate(prev.pose, pose, a), prev.body_yaw + a * (body_yaw - prev.body_yaw), True

    def _segment_lb(self, Ta, sa, Tb, sb, floor) -> float:
        """Lower bound of the slack on the pose-space segment Ta -> Tb (displacement bound + subdivision)."""
        d_lin, d_ang = pose_delta(Ta, Tb)
        D = d_lin * 1e3 + self.head_r_mm * d_ang
        lb = 0.5 * (sa + sb - D)
        if lb >= floor or D <= 1e-9:
            return lb
        # From inside the margin (floor < 0) the slack can only be required not to decrease at the samples:
        # a Lipschitz bound cannot certify a strictly non-decreasing path, so the bound between samples is
        # allowed to dip by seg_tol_mm below the floor.
        tol = self.cfg.seg_tol_mm if floor < 0 else 0.0
        # sample spacing: seg_step_mm, finer when an end point sits close to the floor (the bound needs the
        # spacing to stay below the sum of neighbouring slacks)
        h = max(min(self.cfg.seg_step_mm, min(sa, sb) - floor + tol), 0.02)
        n = min(self.cfg.seg_max_samples, max(2, math.ceil(D / h)))
        s_prev, lb = sa, math.inf
        for k in range(1, n + 1):
            if k < n:
                Tk = interpolate(Ta, Tb, k / n)
                ck = self.env.clearance_body(Tk)
                sk = ck.signed_mm - self.margin(Tk, ck)
                if sk < floor:
                    return sk
            else:
                sk = sb
            lb = min(lb, 0.5 * (s_prev + sk - D / n))
            if lb < floor - tol:
                return lb
            s_prev = sk
        return max(lb, floor) if lb >= floor - tol else lb

    def _gate(self, pose, body_yaw, floor, allowed):
        """Single acceptance gate. Returns (ok, evaluated candidate, segment lower bound)."""
        rej = self.rejections
        if not np.all(np.isfinite(pose)) or not math.isfinite(body_yaw):
            rej["non-finite"] += 1
            return False, None, -math.inf
        j, by, Tb, c, s = self._eval(pose, body_yaw)
        if not self.kin.within_limits(j, self.cfg.limit_tol_rad):
            rej["joint limits"] += 1
            return False, None, -math.inf
        if self.kin.fk_check(j, pose) * 1e3 > self.cfg.fk_tol_mm:
            rej["fk"] += 1
            return False, None, -math.inf
        cand = _State(np.array(pose, float), float(body_yaw), by, Tb, s, c.signed_mm, j)
        if allowed:
            return True, cand, math.inf
        if s < floor:
            rej["slack"] += 1
            return False, cand, -math.inf
        lb = self._segment_lb(self.state.T_body, self.state.slack, Tb, s, floor)
        if lb < floor:
            rej["segment"] += 1
        return lb >= floor, cand, lb

    def _project(self, Tb_req, c, iters):
        """Gradient steps on the clearance in the body frame (metric: 1 mm ~ 1 deg).

        Uses every shell piece within ``pinch_mm`` of the minimum: when the head is pinched between two
        pieces, the single-piece gradient pushes it into the other one. The step direction is the sum of
        the per-piece gradients, scaled so that the linearised slack of every active piece reaches
        +grad_overshoot_mm; if a piece would decrease along it, the deepest piece's gradient is used."""
        T = Tb_req.copy()
        k = math.pi / 180.0
        target = self.cfg.grad_overshoot_mm
        for it in range(iters):
            cs = self.env.contacts_body(T, self.cfg.pinch_mm) if (it or self.cfg.pinch_mm > 0) else [c]
            m = [cc.signed_mm - self.margin(T, cc) for cc in cs]
            if min(m) >= 0:
                break
            G = []
            for cc in cs:
                r = (cc.witness_head - T[:3, 3]) * 1e3  # mm, from the head origin
                G.append(np.r_[cc.normal, np.cross(r, cc.normal) * k])  # d(clearance)/d(t [mm], w [deg])
            G = np.array(G)
            g = G.sum(0)
            proj = G @ g
            need = target - np.array(m)
            if len(G) > 1 and np.all(proj[need > 0] > 1e-9):
                step_len = float(np.max(need[need > 0] / proj[need > 0]))
                d = step_len * g
            else:
                d = need[0] / float(G[0] @ G[0]) * G[0]
            T = T.copy()
            T[:3, 3] += d[:3] * 1e-3
            T[:3, :3] = so3_exp(d[3:] * k) @ T[:3, :3]
        return T

    def _escape(self, prev, floor):
        cs = self.env.contacts_body(prev.T_body, self.cfg.pinch_mm)
        N = np.array([c.normal for c in cs])
        # candidate directions: the sum of the normals, each normal, and straight up (out of the shell ring);
        # keep the one with the best worst-piece gain (clearance gained per mm, linearised)
        D = [N.sum(0), *N, np.array([0.0, 0.0, 1.0])]
        D = [d / np.linalg.norm(d) for d in D if np.linalg.norm(d) > 1e-9]
        gains = [float(np.min(N @ d)) for d in D]
        n, gain = D[int(np.argmax(gains))], max(gains)
        if gain <= 0:
            return None
        need = max(floor, 0.0) + self.cfg.grad_overshoot_mm - prev.slack
        step = min(max(need, 0.0) / max(gain, 1e-3), self.speed_limits()[0])
        if step <= 1e-6:
            return None
        T = prev.T_body.copy()
        T[:3, 3] += n * step * 1e-3
        return T

    # ------------------------------------------------------------------ main entry
    def step(self, pose: np.ndarray, body_yaw: float = 0.0, tag: str | None = None) -> TickResult:
        t0 = time.perf_counter()
        pose = np.array(pose, dtype=float)
        if np.all(np.isfinite(pose)):  # recorded poses are rounded: project the rotation back onto SO(3)
            U, _, Vt = np.linalg.svd(pose[:3, :3])
            pose[:3, :3] = U @ Vt
        if self.state is None:
            self.reset(self.reachable_request(pose, body_yaw)[0], body_yaw)
        if self.latched and self.cfg.mode == "enforce":
            return self._hold_result(pose, body_yaw, "latched", t0)
        if self._last_raw is not None and np.all(np.isfinite(pose)):
            d_lin, d_ang = pose_delta(self._last_raw[0], pose)
            self._req_step = (d_lin * 1e3, math.degrees(d_ang), math.degrees(abs(float(body_yaw) - self._last_raw[1])))
        else:
            self._req_step = (0.0, 0.0, 0.0)
        if np.all(np.isfinite(pose)):
            self._last_raw = (pose.copy(), float(body_yaw))
        saved = (self.state, self.dev_t.copy(), self.dev_w.copy())
        try:
            res = self._step(pose, float(body_yaw), tag)
            res.cost_s = time.perf_counter() - t0
            if self.cfg.deadline_s is not None and res.cost_s > self.cfg.deadline_s:
                raise TimeoutError(f"deadline overrun {res.cost_s*1e3:.2f} ms")
            self.consecutive_failures = 0
        except Exception as e:  # noqa: BLE001 - fail-safe by design
            self.state, self.dev_t, self.dev_w = saved
            self.failures += 1
            self.consecutive_failures += 1
            if self.consecutive_failures >= self.cfg.latch_after:
                self.latched = True
            if self.cfg.mode == "log":  # fail open
                return TickResult(pose, body_yaw, body_yaw, np.full(7, np.nan), math.nan, math.nan, math.nan, math.nan,
                                  "fallback", False, error=repr(e), cost_s=time.perf_counter() - t0)
            return self._hold_result(pose, body_yaw, repr(e), t0)
        if self.cfg.mode == "log":
            self.log.append(dict(cls=res.cls, modified=res.modified, slack=res.slack_mm, req_slack=res.request_slack_mm))
            return TickResult(pose, body_yaw, res.body_yaw_resolved, res.joints, res.request_slack_mm,
                              res.request_clearance_mm, res.request_clearance_mm, res.request_slack_mm, res.cls, False,
                              res.allowed, None, res.cost_s)
        return res

    def _hold_result(self, pose, body_yaw, err, t0):
        st = self.state
        return TickResult(st.pose.copy(), st.body_yaw, st.by_res, st.joints, st.slack, st.clearance, math.nan, math.nan,
                          "fallback", True, error=err, cost_s=time.perf_counter() - t0)

    def reachable_request(self, pose, body_yaw):
        """The pose the robot reaches for a request: the daemon sends out-of-range joints and the motors
        saturate them, so an out-of-limit request is replaced by the FK of its clamped joints.
        Returns (pose, clamped, reachable)."""
        j = self.kin.ik(pose, body_yaw)
        if not np.all(np.isfinite(j)):
            return pose, False, False
        if self.kin.within_limits(j):
            return pose, False, True
        F = self.kin.fk(self.kin.clamp(j), pose)
        return (F, True, True) if np.all(np.isfinite(F)) else (pose, False, True)

    def _effective_request(self, pose, body_yaw):
        """Request as the robot would execute it without the filter: joint-saturated when out of limits;
        when the IK has no solution the daemon keeps its previous joints, so the previous request is reused."""
        pose, clamped, reachable = self.reachable_request(pose, body_yaw)
        unreachable = not reachable
        if unreachable and self._last_request is not None:
            pose, body_yaw = self._last_request
        elif not unreachable:
            self._last_request = (pose, body_yaw)
        return pose, body_yaw, clamped, unreachable

    def _step(self, pose, body_yaw, tag) -> TickResult:
        cfg, prev = self.cfg, self.state
        pose, body_yaw, clamped, unreachable = self._effective_request(pose, body_yaw)
        j_r, by_r, Tb_r, c_r, s_r = self._eval(pose, body_yaw)
        allowed = bool(cfg.allowlist and cfg.allowlist(TickContext(pose, body_yaw, tag, c_r, s_r)))
        floor = 0.0 if prev.slack >= 0 else prev.slack
        releasing = bool(np.any(self.dev_t) or np.any(self.dev_w))

        def try_(T_world, by):
            T_rl, by_rl, limited = self._rate_limit(T_world, by, allowed)
            ok, cand, lb = self._gate(T_rl, by_rl, floor, allowed)
            return (cand, lb, limited) if ok else None

        def bisect_toward(T_world, by):
            lo, best = 0.0, None
            hi = 1.0
            for _ in range(cfg.bisect_iters):
                mid = 0.5 * (lo + hi)
                T_m = interpolate(prev.pose, T_world, mid)
                r = try_(T_m, prev.body_yaw + mid * (by - prev.body_yaw))
                if r:
                    lo, best = mid, r
                else:
                    hi = mid
            return best

        cls, acc = None, None
        if releasing and s_r >= 0:
            # request plus the shrunk deviation
            dt = 1.0 / cfg.rate_hz
            nt, nw = np.linalg.norm(self.dev_t), np.linalg.norm(self.dev_w)
            ft = max(0.0, nt - cfg.release_mm_s * dt * 1e-3) / nt if nt > 0 else 0.0
            fw = max(0.0, nw - math.radians(cfg.release_deg_s) * dt) / nw if nw > 0 else 0.0
            Tb = Tb_r.copy()
            Tb[:3, 3] += self.dev_t * ft
            Tb[:3, :3] = so3_exp(self.dev_w * fw) @ Tb[:3, :3]
            acc = try_(body_to_world(Tb, by_r), body_yaw)
            cls = "releasing" if acc else None
        if acc is None and (s_r >= 0 or allowed) and not releasing:
            acc = try_(pose, body_yaw)
            cls = "ordinary" if acc else None
        if acc is None and s_r < 0 and not allowed:
            Tp = self._project(Tb_r, c_r, cfg.grad_iters)
            Tw = body_to_world(Tp, by_r)
            acc = try_(Tw, body_yaw) or bisect_toward(Tw, body_yaw)
            cls = "projecting" if acc else None
        if acc is None and (s_r >= 0 or allowed):
            acc = bisect_toward(pose, body_yaw)
            cls = ("releasing" if releasing else "projecting") if acc else None
        if acc is None and not allowed:
            # slide: step from the last output toward the request (rate-limited), then project that step
            # back out. Gets around a shell piece when the straight path to the request is blocked.
            T_step, _, _ = self._rate_limit(pose, body_yaw)
            Tb_step = world_to_body(T_step, prev.by_res)
            c_step = self.env.clearance_body(Tb_step)
            if c_step.signed_mm - self.margin(Tb_step, c_step) < max(floor, 0.0) + cfg.grad_overshoot_mm:
                T_step = body_to_world(self._project(Tb_step, c_step, cfg.grad_iters), prev.by_res)
            acc = try_(T_step, body_yaw)
            cls = ("releasing" if releasing and s_r >= 0 else "projecting") if acc else None
        if acc is None and not allowed:
            # escape: translate the last output straight out (best of the active piece normals, their sum, or up) at the release
            # rate. Pure translation keeps the segment bound tight, so this also frees an output that sits
            # on the boundary with no room for the segment check.
            Te = self._escape(prev, floor)
            if Te is not None:
                acc = try_(body_to_world(Te, prev.by_res), prev.body_yaw)
                cls = "projecting" if acc else None
        if acc is None:
            cand, lb, limited = prev, math.inf, False
            cls = "fallback"
        else:
            cand, lb, limited = acc
        if cls != "fallback" and c_r.signed_mm < 0 and not allowed:
            cls = "penetrating"
        # deviation from the request, body frame of the request
        Tb_o = world_to_body(cand.pose, by_r)
        self.dev_t = Tb_o[:3, 3] - Tb_r[:3, 3]
        self.dev_w = so3_log(Tb_o[:3, :3] @ Tb_r[:3, :3].T)
        if np.linalg.norm(self.dev_t) < 1e-7 and np.linalg.norm(self.dev_w) < 1e-7:
            self.dev_t[:] = 0.0
            self.dev_w[:] = 0.0
        modified = bool(np.any(self.dev_t) or np.any(self.dev_w) or abs(cand.body_yaw - body_yaw) > 1e-9)
        self.state = cand
        return TickResult(cand.pose, cand.body_yaw, cand.by_res, cand.joints, cand.slack, cand.clearance,
                          c_r.signed_mm, s_r, cls, modified, allowed, None, 0.0, lb, clamped, pose, body_yaw, unreachable,
                          limited)


def move_allowlist(names=KNOWN_SAFE_RETRACT) -> Callable[[TickContext], bool]:
    """Allowlist hook that trusts every request tagged with one of ``names`` (the move name)."""
    names = set(names)
    return lambda ctx: ctx.tag in names

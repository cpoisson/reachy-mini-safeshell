"""Filter v2: head/shell + Stewart rods, on the PREDICTED measured pose, with a short preview of the request.

Python, run offline on a whole library move (the live UI precomputes it at startup). See docs/filter_v2.md.

Per tick k (50 Hz), with the request known ``preview_s`` ahead:

1. **Effective request**, as in v1: joint-saturated when out of the joint limits. When the IK has no
   solution, the last reachable head pose is kept in the body frame while the body yaw follows the request
   (no jump when the request becomes reachable again). Everything below is in the rotating body frame.
2. **Shaping (look-ahead).** First, per request frame, the smallest weighted correction of the six head axes
   (x, y, z, roll, pitch, yaw; metric ``weights`` per mm and per degree) that keeps the target at
   ``head_target_mm``. Then, ``shape_rounds`` times, the shaped sequence is run through the tracking model
   (``predict_move``) and every frame whose predicted measured pose is below the margins (regional head
   margin, rod lip) gets the correction of that predicted pose, applied ``lead`` ticks earlier. The weights
   keep y and head yaw (expressive) and prefer z, roll, pitch; an axis that would move further from neutral
   costs ``exaggerate_weight`` times more (reduce, never exaggerate). Corrections are spread by a taper over
   ``preview_s`` ahead and ``release_s`` behind (per axis, the largest weighted correction), so the output
   starts to deviate before the request becomes unsafe and rejoins it smoothly; the head part is then smoothed
   over ``shape_smooth_ticks`` (no tick-to-tick chatter, #30). Online this needs the request ``preview_s`` ahead.
3. **Gate.** The shaped candidate, rate-limited from the last output (at most ``speed_factor`` x the move's
   own peak steps, body frame and world frame, with a release floor), is accepted if: IK and joint limits;
   head target clearance >= ``head_target_mm`` with a displacement-bound segment check from the last
   output; and the **predicted measured poses** (``track_model``: the coupled model of
   results/tracking_model.json, #42, fed with the outputs already sent, the candidate, then the candidate held)
   at every tick of the next ``horizon_s``, then every ``tail_step_s`` up to ``tail_s`` (a held output keeps
   moving the measured pose past the horizon) and at steady state keep, per region, the head clearance >=
   ``head_static_mm`` + min(``head_cap_mm``, ``head_tau_s`` x (v - ``head_vfloor_mm_s``)) + ``head_margin_mm``,
   v the head's predicted approach speed (at rest for the steady state). The rods (``track_model_rods``):
   each rod's centre-line distance to the rim band must stay above ``rod_tau_s`` x its approach speed
   (capped at ``rod_cap_mm``) + ``rod_margin_mm``.
   Checking the candidate held makes holding the last output (nearly) always acceptable. Otherwise: the
   candidate projected onto the gate's own constraint (slide along the boundary), then bisection from the
   last output, then hold. From inside the margins the slack may not decrease.
4. **Retract poses** (``allow_tags``: Pollen's mini-deep-sleep, sleep, waiting, toc-toc-toc): never held up.
   The request is followed with the gentle-approach rule (G6) instead of the margins: below ``g6_ref_mm`` of
   clearance the approach speed is at most ``g6_rate_per_s`` x the clearance still to go to the request's
   own clearance (never below ``g6_creep_mm_s``), and inside ``g6_band_mm`` the tangential speed of the
   closest head point is at most ``g6_tangential_mm_s``.

Geometry: rim60 + exact head hull for the head (native parry queries when ``reachy_mini_safeshell_native`` is
importable, else coal), and the cheap rim-lip rod test (``reachy_mini_safeshell._core.rod_lip``, centre-line distances
with the speed criterion recalibrated on the robot retest, tools/rod_recalibrate.py).
"""

from __future__ import annotations

import importlib
import json
import math
import time
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from .filter import KNOWN_SAFE_RETRACT
from .frames import body_to_world, interpolate, pose_delta, pose_from_xyzrpy, world_to_body, xyzrpy_from_pose
from .kinematics import Kinematics
from .rod_lip import LipRadii, RodLip

PKG = Path(__file__).resolve().parent
# the lag models fitted in the study (results/overshoot_model*.json there), shipped as package data
MODEL_PATH = PKG / "data/overshoot_model.json"
ROD_MODEL_PATH = PKG / "data/overshoot_model_rods.json"
# Tunable parameters (head rule per region, rod rule per rod, lag models, release floor), shared with the
# native port (``_native.build_v2``). SAFESHELL_V2_CONFIG points to another file of the same form.
CONFIG_PATH = Path(__file__).with_name("filter_v2_config.json")
# per-region head parameters: {azimuth [deg, body frame, 0 = front, 90 = left]: value}, 45-degree sectors
HEAD_REGIONAL = ("head_bias_mm", "head_static_mm", "head_tau_s", "head_cap_mm")


def load_params(path=None) -> dict:
    """Tunable parameters from the shared JSON file (``_doc`` keys dropped, head bias keys as floats)."""
    import os

    path = Path(path or os.environ.get("SAFESHELL_V2_CONFIG") or CONFIG_PATH)
    d = {k: v for k, v in json.loads(path.read_text()).items() if not k.startswith("_")}
    for key in HEAD_REGIONAL:
        if isinstance(d.get(key), dict):
            d[key] = {float(k): float(v) for k, v in d[key].items()}
    for k, v in d.items():
        if isinstance(v, list):
            d[k] = tuple(v)
    return d


def load_track_model(ref) -> dict:
    """A lag model: a path (absolute, or relative to this package directory, e.g. ``data/overshoot_model.json``)
    or an inline dict. A study-style ``results/<name>`` reference resolves to the shipped copy ``data/<name>``."""
    if isinstance(ref, dict):
        return ref
    p = Path(ref)
    if not p.is_absolute():
        p = PKG / "data" / p.name if p.parts[:1] == ("results",) else PKG / p
    return json.loads(p.read_text())


# the defaults of V2Config (so FilterV2(), filter_move() and the native build_v2()): SAFESHELL_V2_CONFIG when set
# (read once, at import), else the bundled file; an explicit V2Config(...) or V2Config.from_file(path) wins
_P = load_params()
# Calibrated rod contact criterion on predicted poses (tools/rod_recalibrate.py): contact when c < tau * v.
# Second calibration (after the retest of the first one, tools/rod_recalibrate.py): contact when
# c < min(ROD_CONTACT_CAP_MM, ROD_CONTACT_TAU_S * (v - ROD_CONTACT_VCAP_MM_S)), v the approach speed.
ROD_CONTACT_STATIC_MM = 0.0
ROD_CONTACT_VCAP_MM_S = 20.0
ROD_CONTACT_TAU_S = 0.1
ROD_CONTACT_CAP_MM = 8.0
ROD_SPEED_BAND_MM = 12.0  # approach speeds are only counted with the rod this close to the rim band
SCALE = np.array([1e3, 1e3, 1e3, 180 / math.pi, 180 / math.pi, 180 / math.pi])  # axes -> mm, deg
JOINTS = ("body_yaw", "stewart_1", "stewart_2", "stewart_3", "stewart_4", "stewart_5", "stewart_6")

# Bias of the predicted head clearance per shell region (azimuth of the head witness point in the body frame,
# 0 = front, 90 = left), from the operator's labelled v1 runs (docs/filter_v2.md): the predicted minimum
# of runs that touched there. Interpolated linearly in azimuth.
BLEND_DEG = 7.5
HEAD_BIAS_MM = dict(_P["head_bias_mm"])  # defaults (filter_v2_config.json): 0 2.6, 45 4.9, 90 3, 135 6.7, 180/225 5.6, 270/315 3


@dataclass
class V2Config:
    rate_hz: float = 50.0
    head_target_mm: float = _P["head_target_mm"]  # margin on targets (the commanded pose)
    # Predicted poses (#42): per region, need clearance >= head_static_mm + min(head_cap_mm, head_tau_s * (v -
    # head_vfloor_mm_s)) + head_margin_mm, v the head's approach speed toward the shell (largest closing speed of
    # the predicted minimum clearance over head_window_s, within head_speed_band_mm of the shell). Calibrated on
    # the labelled runs (tools/head_rule_calibrate.py): every head contact violates it, no no-hit does.
    head_static_mm: dict = field(default_factory=lambda: dict(_P["head_static_mm"]))
    head_tau_s: dict = field(default_factory=lambda: dict(_P["head_tau_s"]))
    head_cap_mm: dict = field(default_factory=lambda: dict(_P["head_cap_mm"]))
    head_vfloor_mm_s: float = _P["head_vfloor_mm_s"]
    head_margin_mm: float = _P["head_margin_mm"]
    head_window_s: float = _P["head_window_s"]
    head_speed_band_mm: float = _P["head_speed_band_mm"]
    # the static regional bias of #30 (need >= head_target_mm + bias): the native port's head rule until it takes
    # the speed rule (Python ignores it)
    head_bias_mm: dict = field(default_factory=lambda: dict(_P["head_bias_mm"]))
    # Rods (tools/rod_recalibrate.py, docs/stewart_rods.md): on the pose predicted with the refitted model, a rod
    # touches when its centre-line distance to the rim band c < rod_static_mm + rod_tau_s * v, v being its
    # approach speed toward the lip over the last rod_window_s. The labelled hits all approach at >= 118 mm/s
    # (measured), the closest no-hits at <= 29 mm/s: the criterion is a velocity damper, as G6 for the head.
    # Per rod (rods 1..6, or one scalar for all), from filter_v2_config.json.
    rod_static_mm: float | tuple = _P["rod_static_mm"]
    rod_vcap_mm_s: float | tuple = _P["rod_vcap_mm_s"]  # approach speed allowed near the lip (no-hits: <= 29 mm/s)
    rod_tau_s: float | tuple = _P["rod_tau_s"]  # requirement grows by 1.5 mm per 10 mm/s above the cap ...
    rod_window_s: float = _P["rod_window_s"]
    rod_cap_mm: float | tuple = _P["rod_cap_mm"]  # ... up to 8 mm: a fast rod stays out of an 8 mm band at the lip
    rod_margin_mm: float | tuple = _P["rod_margin_mm"]
    rods: bool = True
    predict: bool = True
    horizon_s: float = _P["horizon_s"]
    tail_s: float = _P.get("tail_s", 0.0)  # head channel: predicted poses past the horizon, up to tail_s ...
    tail_step_s: float = _P.get("tail_step_s", 0.06)  # ... every tail_step_s (0: none)
    preview_s: float = _P["preview_s"]
    release_s: float = _P["release_s"]
    weights: tuple = (1.0, 4.0, 1.0, 1.0, 1.0, 10.0)  # x y z [1/mm^2], roll pitch yaw [1/deg^2]
    exaggerate_weight: float = 10.0
    proj_iters: int = 8
    overshoot_mm: float = 0.3
    speed_factor: float = _P["speed_factor"]  # output step <= this x the move's peak step (plan check: 1.25)
    release_mm_s: float = _P["release_mm_s"]
    release_deg_s: float = _P["release_deg_s"]
    bisect_iters: int = 6
    seg_step_mm: float = 0.5
    seg_max_samples: int = 32
    allow_tags: tuple = KNOWN_SAFE_RETRACT
    g6_ref_mm: float = 5.0
    g6_rate_per_s: float = 4.0
    g6_creep_mm_s: float = 3.0
    g6_band_mm: float = 2.0
    g6_tangential_mm_s: float = 10.0
    floor_tol_mm: float = 0.05
    library_caps: tuple = (1.578940 * 1.1, 34.906585 * 1.1)  # m/s, rad/s (demo/play_filtered.py)
    shape_rounds: int = 3
    # Head corrections of the shaping: the tapered envelope is widened by this many ticks on each side and
    # averaged over the same window (a smooth upper bound of its magnitude, per axis and sign), so successive
    # corrections of different sizes no longer make the plan chatter tick to tick (side_peekaboo, #30). Rod
    # corrections are not smoothed. 0: off (the native port does not have it yet: Python only).
    shape_smooth_ticks: int = _P.get("shape_smooth_ticks", 0)
    limit_tol_rad: float = 1e-3
    track_model: str | dict = _P["track_model"]  # head channel tracking model (path or inline)
    track_model_rods: str | dict = _P["track_model_rods"]  # rod channel tracking model

    @classmethod
    def from_file(cls, path=None, **overrides):
        """Config from a parameter file of the form of filter_v2_config.json (then ``overrides``)."""
        d = load_params(path)
        d.update(overrides)
        return cls(**d)

    def rod_param(self, name) -> np.ndarray:
        """A per-rod parameter as a (6,) array."""
        return np.broadcast_to(np.asarray(getattr(self, name), float), (6,)).copy()


# ------------------------------------------------------------------------------------------ tracking model
def step_response(d, w, z, tau):
    """Unit step response of a dead time ``d`` then a second-order lag (w, z) at times ``tau`` [s]."""
    t = np.maximum(np.asarray(tau, float) - d, 0.0)
    if abs(z - 1.0) < 1e-6:
        g = 1 - np.exp(-w * t) * (1 + w * t)
    elif z < 1:
        wd = w * math.sqrt(1 - z * z)
        g = 1 - np.exp(-z * w * t) * (np.cos(wd * t) + z / math.sqrt(1 - z * z) * np.sin(wd * t))
    else:
        r = math.sqrt(z * z - 1)
        s1, s2 = -w * (z - r), -w * (z + r)
        g = 1 - (s2 * np.exp(s1 * t) - s1 * np.exp(s2 * t)) / (s2 - s1)
    return np.where(np.asarray(tau) > d, g, 0.0)


def coupled_step_response(A, B, d, dt, n):
    """G (6, 6, n): Stewart joint i at k * dt after a unit step of target j at 0, held, for the coupled model
    q'' = A (u(t - d) - q) - B q' (tools/tracking_model.py), from rest."""
    from scipy.linalg import expm

    A, B = np.asarray(A, float), np.asarray(B, float)
    d = float(np.max(d))
    Ac = np.zeros((12, 12))
    Ac[:6, 6:] = np.eye(6)
    Ac[6:, :6], Ac[6:, 6:] = -A, -B
    aug = np.zeros((18, 18))
    aug[:12, :12] = Ac
    aug[6:12, 12:] = A
    G = np.zeros((6, 6, n))
    k0 = int(math.floor(d / dt)) + 1  # first tick after the dead time
    if k0 >= n:
        return G
    x = expm(aug * (k0 * dt - d))[:12, 12:]  # state response (12, 6) at tick k0
    E = expm(aug * dt)
    Phi, Gam = E[:12, :12], E[:12, 12:]
    for k in range(k0, n):
        G[:, :, k] = x[:6]
        x = Phi @ x + Gam
    return G


class Tracking:
    """Measured Stewart joints predicted from the joint targets sent: the coupled model of
    results/tracking_model.json (one rigid head on six servos, #42), or a per-motor lag model
    (results/overshoot_model*.json, the form of #30)."""

    def __init__(self, path=MODEL_PATH, dt=0.02, memory_s=0.6, horizon_ticks=7, tail_ticks=()):
        doc = load_track_model(path)
        self.joints = {j: dict(doc["joints"][j]) for j in JOINTS}
        self.coupled = "coupled" in doc
        static = doc["coupled"]["static"] if self.coupled else doc["static"]
        self.K = np.asarray(static["K"], float)
        self.b = np.asarray(static["b"], float)
        self.dt = dt
        self.M = int(round(memory_s / dt))
        self.H = horizon_ticks
        self.tail = tuple(int(j) for j in tail_ticks if j > horizon_ticks)  # sparse ticks past the horizon
        n = self.M + max((self.H,) + self.tail) + 1
        if self.coupled:
            c = doc["coupled"]
            self._ABd = (c["A"], c["B"], c["d"])
            self.G = coupled_step_response(*self._ABd, dt, n)  # (6, 6, M+H+1)
        else:
            self.G = np.array([step_response(**doc["joints"][j], tau=np.arange(n) * dt) for j in JOINTS[1:]])

    def static(self, y):
        return y + y @ self.K.T + self.b

    def _row(self, dq, cols):
        """Sum over the past steps dq (M, 6) of their responses at the step ages ``cols`` (M,)."""
        if self.coupled:
            return np.einsum("ijm,mj->i", self.G[:, :, cols], dq)
        return np.sum(dq * self.G[:, cols].T, axis=0)

    def lagged(self, Q):
        """Lagged joints (before the static offset) of a whole command sequence Q (n, 6) sent from rest on Q[0]."""
        n = len(Q)
        dQ = np.diff(Q, axis=0, prepend=Q[:1])
        if self.coupled:
            G = coupled_step_response(*self._ABd, self.dt, n)
            return Q[0] + np.column_stack([sum(np.convolve(dQ[:, j], G[i, j])[:n] for j in range(6)) for i in range(6)])
        g = np.array([step_response(**self.joints[j], tau=np.arange(n) * self.dt) for j in JOINTS[1:]])
        return Q[0] + np.column_stack([np.convolve(dQ[:, i], g[i])[:n] for i in range(6)])

    def predict_seq(self, hist, q_new):
        """Predicted measured joints (H+1, 6) at ticks k..k+H (k: now, independent of q_new), then the steady
        state of q_new held (row H+1). ``hist`` as for ``predict``."""
        Q = np.vstack([hist, q_new])
        dq = np.diff(Q, axis=0)
        lag = np.arange(self.M - 1, -1, -1)
        out = np.empty((self.H + 2, 6))
        for j in range(0, self.H + 1):
            out[j] = Q[0] + self._row(dq, lag + j)
        out[self.H + 1] = q_new
        return self.static(out)

    def predict(self, hist, q_new):
        """Predicted measured joints (H + len(tail) + 1, 6): ticks k+1..k+H after sending q_new at tick k and
        holding it, then the tail ticks, then steady state. ``hist`` (M, 6): joint targets of ticks k-M..k-1
        (oldest first)."""
        Q = np.vstack([hist, q_new])  # ticks k-M..k
        dq = np.diff(Q, axis=0)  # steps at ticks k-M+1..k, (M, 6)
        lag = np.arange(self.M - 1, -1, -1)  # ticks since each step, at tick k
        js = list(range(1, self.H + 1)) + list(self.tail)
        out = np.empty((len(js) + 1, 6))
        for r, j in enumerate(js):
            out[r] = Q[0] + self._row(dq, lag + j)
        out[len(js)] = q_new
        return self.static(out)


def _blend_table(values):
    """{azimuth: value} per 45-degree sector -> (azimuths, values) for np.interp: flat over each sector, linear
    to the neighbour within BLEND_DEG of a border, periodic."""
    az = np.array(sorted(values))
    xs, ys = [], []
    for c in az:
        xs += [c - 22.5 + BLEND_DEG, c + 22.5 - BLEND_DEG]
        ys += [values[c], values[c]]
    xs, ys = np.array(xs), np.array(ys)
    return np.r_[xs[-1] - 360, xs, xs[0] + 360], np.r_[ys[-1], ys, ys[0]]


def tail_ticks(cfg, H):
    """Ticks past the horizon H where the head channel is also predicted: every tail_step_s up to tail_s."""
    step = max(1, int(round(cfg.tail_step_s * cfg.rate_hz)))
    end = int(round(cfg.tail_s * cfg.rate_hz))
    return tuple(range(H + step, end + 1, step)) if cfg.tail_step_s > 0 else ()


# ------------------------------------------------------------------------------------------ head geometry
def _native_glue():
    try:
        return importlib.import_module("reachy_mini_safeshell._core._native")
    except ImportError:
        return None


class HeadShell:
    """rim60 + exact head hull: (signed mm, head witness (body frame), normal (body frame)) of a body pose."""

    def __init__(self, geometry="rim60", use_native=True):
        glue = _native_glue() if use_native else None
        self.backend = "coal"
        if glue is not None:
            try:
                self._f = glue.build_filter(geometry)
                self.backend = "native (parry)"
            except Exception:  # noqa: BLE001 - fall back to coal
                glue = None
        if glue is None:
            from .envelope import Envelope

            self._env = Envelope(geometry)
        from .geometry import get_profile

        self.head_r_mm = get_profile(geometry).head_radius_m() * 1e3

    def contact(self, T_body):
        if self.backend != "coal":
            mm, w, n = self._f.contact_body(np.ascontiguousarray(T_body, float))
            return mm, np.asarray(w), np.asarray(n)
        c = self._env.clearance_body(T_body)
        return c.signed_mm, c.witness_head, c.normal

    def contacts(self, T_body, within_mm):
        """[(signed mm, head witness)] for every shell piece within ``within_mm`` of the minimum."""
        if self.backend != "coal":
            return [(mm, np.asarray(w)) for mm, w, _ in self._f.contacts_body(np.ascontiguousarray(T_body, float),
                                                                               within_mm)]
        return [(c.signed_mm, c.witness_head) for c in self._env.contacts_body(T_body, within_mm)]


def world_caps(steps, dt, cfg=None):
    """Per-tick caps (translation [m], rotation [rad]) of the output's world head pose: speed_factor x the
    request's peak step, but at least the release floor (so a request that never rotates can still be
    corrected by a small rotation), and below the library caps. ``steps``: [(m, rad)] of the request."""
    cfg = cfg or V2Config()
    t = max(max(s[0] for s in steps) * cfg.speed_factor, cfg.release_mm_s * 1e-3 * dt)
    r = max(max(s[1] for s in steps) * cfg.speed_factor, math.radians(cfg.release_deg_s) * dt)
    return min(t, cfg.library_caps[0] * dt * 0.98), min(r, cfg.library_caps[1] * dt * 0.98)


# ------------------------------------------------------------------------------------------ the filter
@dataclass
class V2Tick:
    pose: np.ndarray  # world head pose to send
    body_yaw: float  # body yaw to send
    body_pose: np.ndarray  # body-frame head pose (at the resolved body yaw)
    request_body_pose: np.ndarray
    cls: str  # ordinary | shaped | bisected | held | allowed | g6
    modified: bool
    target_head_mm: float
    target_rod_mm: float
    pred_head_slack_mm: float
    pred_rod_mm: float
    slack_mm: float
    request_head_mm: float
    request_rod_mm: float
    unreachable: bool = False
    limit_clamped: bool = False
    cost_s: float = 0.0


@dataclass
class _Eval:
    T: np.ndarray  # body pose
    q: np.ndarray  # 6 Stewart targets
    head: float
    head_w: np.ndarray
    head_n: np.ndarray
    rod: float
    pred_head: float  # min predicted (head clearance - regional margin)
    pred_rod: float  # min over the rods of the predicted c - requirement(v) - rod_margin_mm (per rod)
    slack: float
    rod_c0: np.ndarray | None = None  # predicted per-rod centre-line distance now (tick k), for the speed history
    head_c1: float | None = None  # predicted minimum head clearance at tick k+1, for the head's speed history


class FilterV2:
    def __init__(self, config: V2Config | None = None, *, use_native=True, model_path=None, rod_model_path=None):
        self.cfg = config or V2Config()
        model_path = self.cfg.track_model if model_path is None else model_path
        rod_model_path = self.cfg.track_model_rods if rod_model_path is None else rod_model_path
        self._rod = {k: self.cfg.rod_param(k) for k in ("rod_static_mm", "rod_vcap_mm_s", "rod_tau_s", "rod_cap_mm",
                                                         "rod_margin_mm")}
        self.kin = Kinematics(automatic_body_yaw=True)
        self.kin0 = Kinematics(automatic_body_yaw=False)
        self.head = HeadShell("rim60", use_native)
        self.lip = RodLip(LipRadii(), self.kin0)
        dt = 1.0 / self.cfg.rate_hz
        H = max(1, int(round(self.cfg.horizon_s * self.cfg.rate_hz)))
        self.track = Tracking(model_path, dt, horizon_ticks=H, tail_ticks=tail_ticks(self.cfg, H))
        self.track_rods = Tracking(rod_model_path, dt, horizon_ticks=H)
        self._rod_w = max(1, int(round(self.cfg.rod_window_s * self.cfg.rate_hz)))
        self._rod_hist = []  # predicted per-rod centre-line distances at the last ticks
        self._head_w = max(1, int(round(self.cfg.head_window_s * self.cfg.rate_hz)))
        self._head_hist = []  # predicted minimum head clearance at the last ticks (approach speed)
        self._blend_az, self._blend = _blend_table(self.cfg.head_bias_mm)  # #30 bias (native only, bias())
        self._hstatic = _blend_table(self.cfg.head_static_mm)[1]
        self._htau = _blend_table(self.cfg.head_tau_s)[1]
        self._hcap = _blend_table(self.cfg.head_cap_mm)[1]
        self.fk_failures = 0

    # ---------------------------------------------------------------- clearances
    def bias(self, witness):
        """#30 regional bias at the azimuth of a head witness point (the native port's head rule; Python uses
        head_need): the value of its 45-degree sector, blended with the neighbour within ``BLEND_DEG``."""
        a = math.degrees(math.atan2(witness[1], witness[0])) % 360
        return float(np.interp(a, self._blend_az, self._blend))

    def head_need(self, az, v=0.0):
        """Predicted head clearance [mm] needed at witness azimuth ``az`` [deg] for an approach speed v [mm/s]
        (before head_margin_mm): static + min(cap, tau (v - vfloor)), per sector, blended at the borders."""
        a = np.asarray(az, float) % 360
        st, ta, ca = (np.interp(a, self._blend_az, t) for t in (self._hstatic, self._htau, self._hcap))
        return st + np.minimum(ca, ta * max(float(v) - self.cfg.head_vfloor_mm_s, 0.0))

    def _head_spread(self, v):
        need = self.head_need(np.arange(0.0, 360.0, 7.5), v)
        return float(need.max() - need.min()) + 0.1

    def head_pieces(self, T_body, v_max=None):
        """[(clearance [mm], witness azimuth [deg])] of the head pieces that can bind (within the spread of the
        requirement across regions at speed v_max, default: the largest requirement)."""
        spread = self._head_spread(1e3 if v_max is None else v_max)
        return [(float(mm), math.degrees(math.atan2(w[1], w[0])) % 360) for mm, w in self.head.contacts(T_body, spread)]

    def head_slack(self, pieces, v, margin=True):
        """(min clearance, slack = min over the pieces of clearance - head_need [- head_margin_mm], azimuth of the
        worst piece)."""
        if not pieces:
            return math.inf, math.inf, math.nan
        mm = np.array([p[0] for p in pieces])
        az = np.array([p[1] for p in pieces])
        s = mm - self.head_need(az, v) - (self.cfg.head_margin_mm if margin else 0.0)
        k = int(np.argmin(s))
        return float(mm.min()), float(s[k]), float(az[k])

    def regional(self, T_body, v=0.0):
        """(min head clearance [mm], regional slack, azimuth [deg] of the worst piece) of a predicted pose for an
        approach speed v. Every piece within reach of the minimum is used: when the head is pinched between two
        walls, which witness a single query returns is arbitrary."""
        return self.head_slack(self.head_pieces(T_body, v), v)

    def head_speeds(self, t, c):
        """Approach speed [mm/s] of the head at each sample of a predicted minimum clearance series c at times
        t [s]: the largest closing speed over the last head_window_s, counted within head_speed_band_mm."""
        t, c = np.asarray(t, float), np.asarray(c, float)
        band = self.cfg.head_speed_band_mm
        v = np.zeros(len(c))
        if len(c) > 1:
            near = (c[1:] < band) & (c[:-1] < band)
            v[1:] = np.where(near, -np.diff(c) / np.maximum(np.diff(t), 1e-9), 0.0)
        out = np.array([v[(t > t[k] - self.cfg.head_window_s - 1e-9) & (t <= t[k])].max() for k in range(len(c))])
        return np.maximum(out, 0.0)

    def ik6(self, T_body):
        j = self.kin0.ik(T_body, 0.0)
        return j[1:] if np.all(np.isfinite(j)) else None

    def fk6(self, q6, *seeds):
        """Body-frame pose of six Stewart joints (Newton from each seed in turn), checked by an IK round trip
        (the iteration can converge to another branch far from the seed); None if every seed fails."""
        for seed in seeds:
            if seed is None:
                continue
            for iters in (6, 20):
                F = self.kin0.fk(np.r_[0.0, q6], seed, iters=iters)
                if np.all(np.isfinite(F)):
                    q = self.ik6(F)
                    if q is not None and float(np.max(np.abs(q - q6))) < 5e-3:
                        return F
        self.fk_failures += 1
        return None

    def rod_centres(self, T, q6=None):
        """Per-rod centre-line distance [mm] to the rim band (6,), or None out of reach."""
        r = self.lip.per_rod(T, q6)
        return None if r is None else r[0]

    def rod_requirement(self, v):
        """Centre-line distance [mm] a rod approaching the lip at v [mm/s] must keep (before the margin)."""
        r = self._rod  # per rod (6,), broadcast against v (..., 6)
        return r["rod_static_mm"] + np.minimum(r["rod_tau_s"] * np.maximum(np.asarray(v) - r["rod_vcap_mm_s"], 0.0),
                                               r["rod_cap_mm"])

    def approach_speeds(self, C):
        """C (m, 6) per-rod centre-line distances at consecutive ticks -> approach speed [mm/s] at each tick:
        the largest closing speed over the last rod_window_s."""
        rate = self.cfg.rate_hz
        V = np.vstack([np.zeros((1, C.shape[1])), -np.diff(C, axis=0) * rate])
        near = np.vstack([np.zeros((1, C.shape[1]), bool), (C[1:] < ROD_SPEED_BAND_MM) & (C[:-1] < ROD_SPEED_BAND_MM)])
        V = np.where(near, V, 0.0)  # far from the lip the rim-band distance is not continuous (window switches)
        out = np.empty_like(V)
        for i in range(len(V)):
            out[i] = V[max(0, i - self._rod_w + 1):i + 1].max(axis=0)
        return np.maximum(out, 0.0)

    def rod_mm(self, T, q6):
        if not self.cfg.rods:
            return math.inf
        return self.lip.clearance_mm(T, q6)

    def target_slack(self, T):
        """Head target slack of a commanded body pose (NaN out of IK reach)."""
        if self.ik6(T) is None:
            return math.nan
        return self.head.contact(T)[0] - self.cfg.head_target_mm

    def predicted_slack(self, P):
        """Regional head slack of a predicted measured body pose, at rest (static requirement)."""
        if self.ik6(P) is None:
            return math.nan
        return self.regional(P)[1]

    def head_slack_at(self, v):
        """Slack function of a predicted pose for a head approach speed v [mm/s] held."""
        def slack(P):
            return math.nan if self.ik6(P) is None else self.regional(P, v)[1]
        return slack

    def rod_slack_at(self, v):
        """Slack function of a rod-model predicted pose for per-rod approach speeds v (6,) [mm/s]."""
        need = self.rod_requirement(np.asarray(v)) + self._rod["rod_margin_mm"]

        def slack(P):
            c = self.rod_centres(P)
            return math.nan if c is None else float(np.min(c - need))
        return slack

    def correction(self, a, slack_of=None):
        """Weighted projection: correction (scaled axes) that brings the slack of pose ``a`` (scaled axes)
        to +overshoot_mm. ``slack_of`` is target_slack (default) or predicted_slack."""
        cfg = self.cfg
        slack_of = slack_of or self.target_slack
        f = lambda x: slack_of(pose_from_xyzrpy(*(x / SCALE)))  # noqa: E731
        s = f(a)
        if not math.isfinite(s) or s >= 0:
            return np.zeros(6)
        d = np.zeros(6)
        w0 = getattr(self, "_weights", np.array(cfg.weights, float))
        eps = 0.05
        for _ in range(cfg.proj_iters):
            x = a + d
            g = np.array([(f(x + e) - s) / eps for e in np.eye(6) * eps])
            if not np.all(np.isfinite(g)) or np.linalg.norm(g) < 1e-6:
                break
            w = w0.copy()
            exag = (np.sign(g) == np.sign(x)) & (np.abs(x) > 1e-3)  # moving further from neutral
            w[exag] *= cfg.exaggerate_weight
            step = g / w
            d = d + (-s + cfg.overshoot_mm) * step / float(g @ step)
            s = f(a + d)
            if not math.isfinite(s):
                d = d * 0.5
                s = f(a + d)
            if s >= 0:
                break
        return d

    def _taper(self, corr, lead=0):
        """Per axis, the largest of the corrections within preview_s ahead and release_s behind, weighted
        down linearly with the distance (``lead`` ticks earlier: the prediction lags the command)."""
        cfg = self.cfg
        n = len(corr)
        pf = int(round(cfg.preview_s * cfg.rate_hz))
        pb = int(round(cfg.release_s * cfg.rate_hz))
        env = np.zeros_like(corr)
        for i in np.where(np.any(corr != 0, axis=1))[0]:
            c = max(0, i - lead)
            for j in range(max(0, c - pf), min(n, c + pb + 1)):
                wgt = 1.0 - abs(c - j) / ((pf if j < c else pb) + 1)
                v = wgt * corr[i]
                m = np.abs(v) > np.abs(env[j])
                env[j][m] = v[m]
        return env

    def _smooth(self, env):
        """Smooth upper bound of a correction envelope (n, 6), per axis and sign: the largest magnitude within
        ``shape_smooth_ticks`` on each side, then its mean over the same window (>= the input magnitude where
        the sign does not change within the window). The identity when ``shape_smooth_ticks`` is 0."""
        w = int(self.cfg.shape_smooth_ticks)
        if w <= 0 or not np.any(env):
            return env
        n = len(env)

        def upper(e):
            dil = np.array([e[max(0, j - w):j + w + 1].max(axis=0) for j in range(n)])
            return np.array([dil[max(0, j - w):j + w + 1].mean(axis=0) for j in range(n)])

        P, N = upper(np.maximum(env, 0.0)), upper(np.maximum(-env, 0.0))
        return np.where(P >= N, P, -N)

    # ---------------------------------------------------------------- whole move
    def run(self, heads, body_yaws, tag=None):
        """Filter a move (world head poses (n,4,4), body yaws (n,)) at rate_hz. Returns a list of V2Tick."""
        cfg = self.cfg
        n = len(heads)
        dt = 1.0 / cfg.rate_hz
        allowed = tag in cfg.allow_tags
        # 1. effective requests (body frame, resolved body yaw)
        req_T, req_by, req_send, flags = [], [], [], []
        last = None
        for H, by in zip(heads, body_yaws):
            H = np.array(H, float)
            U, _, Vt = np.linalg.svd(H[:3, :3])
            H[:3, :3] = U @ Vt
            j = self.kin.ik(H, float(by))
            clamped = unreachable = False
            if not np.all(np.isfinite(j)):
                # No IK solution: the daemon would keep its last joints, then jump when the request becomes
                # reachable again. v2 keeps the last reachable head pose in the body frame instead, and lets
                # the body yaw follow the request, so the output never jumps.
                unreachable = True
                if last is not None:
                    Tb_last = world_to_body(last[0], float(last[2][0]))
                    H2 = body_to_world(Tb_last, float(by))
                    j2 = self.kin.ik(H2, float(by))
                    H, j = (H2, j2) if np.all(np.isfinite(j2)) else (last[0], last[2])
                    if not np.all(np.isfinite(j2)):
                        by = last[1]
            elif not self.kin.within_limits(j):
                F = self.kin.fk(self.kin.clamp(j), H)
                if np.all(np.isfinite(F)):
                    H, clamped = F, True
                    j = self.kin.ik(H, float(by))
            if np.all(np.isfinite(j)):
                last = (H, float(by), j)
            byr = float(j[0]) if np.all(np.isfinite(j)) else float(by)
            req_T.append(world_to_body(H, byr))
            req_by.append(byr)
            req_send.append(float(by))
            flags.append((unreachable, clamped))
        A = np.array([xyzrpy_from_pose(T) * SCALE for T in req_T])
        # peak request steps (body frame, where the output is rate-limited)
        steps = [pose_delta(a, b) for a, b in zip(req_T, req_T[1:])] or [(0.0, 0.0)]
        cap_mm = max(max(s[0] for s in steps) * 1e3 * cfg.speed_factor, cfg.release_mm_s * dt)
        cap_deg = max(max(math.degrees(s[1]) for s in steps) * cfg.speed_factor, cfg.release_deg_s * dt)
        # world-frame caps: the live UI refuses a filtered plan faster than 1.25x the request's own peak speeds
        # (translation, rotation of the world head pose) or than the library caps
        Wr = []
        for H in heads:
            H = np.array(H, float)
            U, _, Vt = np.linalg.svd(H[:3, :3])
            H[:3, :3] = U @ Vt
            Wr.append(H)
        wsteps = [pose_delta(a, b) for a, b in zip(Wr, Wr[1:])] or [(0.0, 0.0)]
        self._wcaps = world_caps(wsteps, dt, cfg)
        self._weights = np.array(cfg.weights, float)
        # 2. shaping (look-ahead): targets first, then the predicted measured poses of the shaped sequence
        D = A.copy()
        if not allowed:
            D = A + self._smooth(self._taper(np.array([self.correction(a) for a in A])))
            if cfg.predict:
                lead = 2  # ticks: dead time and lag between a command and the pose it produces
                for _ in range(cfg.shape_rounds):
                    pred = predict_move(self, [pose_from_xyzrpy(*(d / SCALE)) for d in D])
                    bad_h = [k for k in range(n) if pred["poses"][k] is not None and not pred["head_slack"][k] >= 0]
                    bad_r = [k for k in range(n) if cfg.rods and pred["rod_poses"][k] is not None
                             and not pred["rod_gate"][k] >= 0.0]
                    if not bad_h and not bad_r:
                        break
                    corr, corr_r = np.zeros_like(A), np.zeros_like(A)
                    for k in bad_h:  # with the head's approach speed held
                        Pk = xyzrpy_from_pose(pred["poses"][k]) * SCALE
                        corr[k] += self.correction(Pk, self.head_slack_at(pred["head_v"][k]))
                    for k in bad_r:  # rods: second step, only where violated, with the approach speed held
                        Pk = xyzrpy_from_pose(pred["rod_poses"][k]) * SCALE
                        corr_r[k] += self.correction(Pk, self.rod_slack_at(pred["rod_v"][k]))
                    if cfg.shape_smooth_ticks > 0:  # head envelope smoothed, rods as they are, per axis the larger
                        eh, er = self._smooth(self._taper(corr, lead)), self._taper(corr_r, lead)
                        D = D + np.where(np.abs(eh) >= np.abs(er), eh, er)
                    else:
                        D = D + self._taper(corr + corr_r, lead)
            for k in range(n):  # the blend itself may need a touch-up on the target
                if np.any(D[k] != A[k]):
                    D[k] = D[k] + self.correction(D[k])
        # 3. per tick gate
        self._rod_hist = []
        self._head_hist = []
        out = []
        hist = None
        prev, prev_by = None, None
        for k in range(n):
            t0 = time.perf_counter()
            by, by_send = req_by[k], req_send[k]
            Tr = req_T[k]
            Td = pose_from_xyzrpy(*(D[k] / SCALE))
            if prev is None:
                ev = self._evaluate(Td, None, allowed) or self._evaluate(Tr, None, allowed)
                q0 = ev.q if ev else self.ik6(Tr)
                hist = np.tile(q0, (self.track.M, 1))
                ev = self._evaluate(ev.T, hist, allowed) if ev else None
                acc, cls = ev, "ordinary"
            else:
                self._prev_world, self._by = body_to_world(prev.T, prev_by), by
                acc, cls = self._tick(prev, Td, hist, allowed, cap_mm, cap_deg, by, k, req_T)
            if acc is None:  # out of reach on the first frame: send the request
                acc = _Eval(Tr, self.ik6(Tr), *self.head.contact(Tr), math.inf, math.inf, math.inf, math.inf)
            hist = np.vstack([hist[1:], acc.q])
            prev, prev_by = acc, by
            if acc.rod_c0 is not None:
                self._rod_hist = (self._rod_hist + [acc.rod_c0])[-self._rod_w:]
            if acc.head_c1 is not None:
                self._head_hist = (self._head_hist + [acc.head_c1])[-self._head_w:]
            Wp = body_to_world(acc.T, by)
            dl, da = pose_delta(acc.T, Tr)
            modified = dl > 1e-7 or da > 1e-7
            if cls == "ordinary" and modified:
                cls = "shaped"
            rh, _, _ = self.head.contact(Tr)
            q_r = self.ik6(Tr)
            rr = self.rod_mm(Tr, q_r) if q_r is not None else math.nan
            out.append(V2Tick(Wp, by_send, acc.T, Tr, cls, bool(modified), acc.head, acc.rod, acc.pred_head,
                              acc.pred_rod, acc.slack, rh, rr, flags[k][0], flags[k][1], time.perf_counter() - t0))
        return out

    def _evaluate(self, T, hist, allowed):
        """Clearances of a candidate body pose; predicted ones when ``hist`` is given and not allowed."""
        cfg = self.cfg
        q = self.ik6(T)
        if q is None or not Kinematics.within_limits(np.r_[0.0, q], cfg.limit_tol_rad):
            return None
        c, w, nrm = self.head.contact(T)
        rod = self.rod_mm(T, q)
        ph, pr, c0, h1 = math.inf, math.inf, None, None
        if cfg.predict and hist is not None and not allowed:
            ph, h1 = self._head_predicted(hist, q, T)
            if cfg.rods:
                pr, c0 = self._rod_predicted(hist, q, T)
        slack = min(c - cfg.head_target_mm, ph, pr)
        return _Eval(T, q, c, w, nrm, rod, ph, pr, slack, c0, h1)

    def _head_predicted(self, hist, q, T):
        """(min over the predicted poses of the regional head slack, predicted minimum clearance at tick k+1) for a
        candidate held: ticks k+1..k+H, the tail ticks, then the steady state (at rest). The approach speed of each
        predicted tick comes from the predicted minimum clearances of the last ticks and of the ticks before it."""
        dt = 1.0 / self.cfg.rate_hz
        js = list(range(1, self.track.H + 1)) + list(self.track.tail)
        P, pieces = None, []
        for qp in self.track.predict(hist, q):
            P = self.fk6(qp, P, T)
            if P is None:  # a prediction that cannot be solved is unknown, not clear: the candidate is rejected
                return -math.inf, None
            pieces.append(self.head_pieces(P))
        cmin = [min((p[0] for p in pc), default=1e3) for pc in pieces]
        past = self._head_hist[-self._head_w:]
        t = np.r_[np.arange(-len(past) + 1, 1) * dt, np.array(js) * dt]
        v = self.head_speeds(t, np.r_[past, cmin[:-1]])[len(past):]
        ph = min(self.head_slack(pc, vk)[1] for pc, vk in zip(pieces[:-1], v))
        ph = min(ph, self.head_slack(pieces[-1], 0.0)[1])  # steady state: at rest
        return ph, cmin[0]

    def _rod_predicted(self, hist, q, T):
        """(min over the horizon and the rods of c - requirement(v) - margin, per-rod c now) for a candidate held,
        with the rod model; the approach speed uses the predicted distances of the last ticks."""
        seq = self.track_rods.predict_seq(hist, q)
        C, P, missing = [], None, False
        for qp in seq[:-1]:
            P = self.fk6(qp, P, T)
            c = self.rod_centres(P, qp) if P is not None else None
            missing |= c is None
            C.append(c if c is not None else np.full(6, np.inf))
        C = np.array(C)
        past = np.array(self._rod_hist[-self._rod_w:]) if self._rod_hist else np.empty((0, 6))
        S = np.vstack([past, C])
        S = np.where(np.isfinite(S), S, np.nan)
        S = np.where(np.isnan(S), np.nanmax(np.r_[S.ravel(), 1e3]), S)
        V = self.approach_speeds(S)[len(past):]
        margin = self._rod["rod_margin_mm"]
        slack = float(np.min(C - self.rod_requirement(V) - margin))
        Pss = self.fk6(seq[-1], P, T)
        css = self.rod_centres(Pss, seq[-1]) if Pss is not None else None
        if css is not None:
            slack = min(slack, float(np.min(css - self._rod["rod_static_mm"] - margin)))
        if missing or css is None:  # an unsolved prediction is unknown, not clear: reject
            slack = -math.inf
        return slack, C[0]

    def _rate_limit(self, Ta, Tb, cap_mm, cap_deg):
        """Largest step from Ta toward Tb within the body-frame caps (per tick) and the world-frame caps of
        the plan check (at this tick's body yaw, from the last world pose sent)."""
        def within(T):
            dl, da = pose_delta(Ta, T)
            if dl * 1e3 > cap_mm * (1 + 1e-9) or math.degrees(da) > cap_deg * (1 + 1e-9):
                return False
            wl, wa = pose_delta(self._prev_world, body_to_world(T, self._by))
            return wl <= self._wcaps[0] * (1 + 1e-9) and wa <= self._wcaps[1] * (1 + 1e-9)

        if within(Tb):
            return Tb
        lo, hi = 0.0, 1.0
        for _ in range(12):
            mid = 0.5 * (lo + hi)
            if within(interpolate(Ta, Tb, mid)):
                lo = mid
            else:
                hi = mid
        return interpolate(Ta, Tb, lo)

    def _segment_ok(self, prev: _Eval, cand: _Eval, floor):
        """Head target slack on the segment prev -> cand (displacement bound, then samples)."""
        cfg = self.cfg
        dl, da = pose_delta(prev.T, cand.T)
        D = dl * 1e3 + self.head.head_r_mm * da
        sa = prev.head - cfg.head_target_mm
        sb = cand.head - cfg.head_target_mm
        if 0.5 * (sa + sb - D) >= floor or D < 1e-9:
            return True
        m = min(cfg.seg_max_samples, max(2, math.ceil(D / cfg.seg_step_mm)))
        for i in range(1, m):
            Ti = interpolate(prev.T, cand.T, i / m)
            c, _, _ = self.head.contact(Ti)
            s = c - cfg.head_target_mm
            if s < floor - (cfg.floor_tol_mm if floor < 0 else 0.0):
                return False
        return True

    def _tick(self, prev: _Eval, Td, hist, allowed, cap_mm, cap_deg, by, k, req_T):
        cfg = self.cfg
        Tc = self._rate_limit(prev.T, Td, cap_mm, cap_deg)
        limited = Tc is not Td
        if allowed:
            return self._g6(prev, Tc, hist, req_T[k]), "allowed"
        floor = 0.0 if prev.slack >= 0 else prev.slack  # from inside, the slack may not decrease

        def ok(T):
            e = self._evaluate(T, hist, False)
            # slack -inf: an unsolved prediction (unknown), rejected whatever the floor
            if e is None or e.slack < floor or e.slack == -math.inf or not self._segment_ok(prev, e, floor):
                return None
            return e

        e = ok(Tc)
        if e is not None:
            return e, "ordinary" if not limited else "shaped"
        # slide: project the candidate onto the gate's own constraint (predicted poses with the candidate
        # held), so the output moves along the boundary instead of stopping on it
        def gate_slack(T):
            ev = self._evaluate(T, hist, False)
            return ev.slack - max(floor, 0.0) if ev is not None else math.nan

        d = self.correction(xyzrpy_from_pose(Tc) * SCALE, gate_slack)
        target = Tc
        if np.any(d):
            Tp = self._rate_limit(prev.T, pose_from_xyzrpy(*(xyzrpy_from_pose(Tc) + d / SCALE)), cap_mm, cap_deg)
            e = ok(Tp)
            if e is not None:
                return e, "projected"
            target = Tp
        lo, best = 0.0, None
        hi = 1.0
        for _ in range(cfg.bisect_iters):
            mid = 0.5 * (lo + hi)
            e = ok(interpolate(prev.T, target, mid))
            if e is not None:
                lo, best = mid, e
            else:
                hi = mid
        if best is not None:
            return best, "bisected"
        held = self._evaluate(prev.T, hist, False) or prev
        return held, "held"

    def _g6(self, prev: _Eval, Tc, hist, Tr):
        """Retract poses: follow the request with the gentle-approach limits (never held up)."""
        cfg = self.cfg
        dt = 1.0 / cfg.rate_hz
        c_goal, _, _ = self.head.contact(Tr)

        def fine(T):
            e = self._evaluate(T, None, True)
            if e is None:
                return None
            c0, c1 = min(prev.head, prev.rod), min(e.head, e.rod)
            if c1 < c0 and c1 < cfg.g6_ref_mm:
                v = max(cfg.g6_creep_mm_s, cfg.g6_rate_per_s * max(c0 - c_goal, 0.0))
                if c0 - c1 > v * dt + 1e-9:
                    return None
            if min(c0, c1) < cfg.g6_band_mm:
                p = prev.head_w
                R = T[:3, :3] @ prev.T[:3, :3].T
                dp = R @ (p - prev.T[:3, 3]) + T[:3, 3] - p
                n = prev.head_n
                tang = (dp - (dp @ n) * n) * 1e3
                if float(np.linalg.norm(tang)) > cfg.g6_tangential_mm_s * dt + 1e-9:
                    return None
            return e

        e = fine(Tc)
        if e is not None:
            return e
        lo, best = 0.0, None
        hi = 1.0
        for _ in range(cfg.bisect_iters + 2):
            mid = 0.5 * (lo + hi)
            e = fine(interpolate(prev.T, Tc, mid))
            if e is not None:
                lo, best = mid, e
            else:
                hi = mid
        if best is None:  # creep: the smallest step toward the request still moves
            best = self._evaluate(interpolate(prev.T, Tc, 2.0 ** -(cfg.bisect_iters + 2)), None, True) or prev
        return best


def filter_move(move, config: V2Config | None = None, *, use_native=True, tag=None):
    """Run filter v2 on a ``reachy_mini_safeshell._core.moves.Trajectory``. Returns (filter, ticks)."""
    cfg = config or V2Config()
    dt = np.diff(move.t)
    if len(dt):
        cfg.rate_hz = 1.0 / float(np.median(dt))
    f = FilterV2(cfg, use_native=use_native)
    return f, f.run(move.head, move.body_yaw, tag or move.name)


def _lagged(f: FilterV2, Q, track):
    return track.static(track.lagged(Q))


def predict_move(f: FilterV2, body_poses):
    """Predicted measured poses of a commanded sequence of body-frame head poses (sent at rate_hz from rest
    on the first one). Returns a dict of per-tick arrays:

    * head channel (``track_model``): ``head`` clearance [mm], ``azimuth`` of the worst head witness [deg, body
      frame, 0 = front, 90 = left], ``head_v`` the head's approach speed [mm/s], ``head_rule`` = min over the
      pieces of clearance - head_need(azimuth, v) (< 0: a predicted head contact), ``head_slack`` = the same minus
      head_margin_mm (the filter's gate), the predicted ``poses``;
    * rod channel (``track_model_rods``): ``rod_c`` per-rod centre-line distance to the rim band
      (n, 6), ``rod_v`` approach speeds (n, 6), ``rod_gate`` the same minus each rod's margin, ``rod_slack`` = min over rods of c - rod_static_mm -
      rod_tau_s * v (the filter's requirement), ``rod`` = the same with the calibrated contact criterion
      (ROD_CONTACT_*; < 0: a predicted rod hit), ``rod_poses``.

    NaN where the IK or FK fails."""
    n = len(body_poses)
    Q = np.full((n, 6), np.nan)
    for k, T in enumerate(body_poses):
        q = f.ik6(T)
        if q is not None:
            Q[k] = q
    ok = np.all(np.isfinite(Q), axis=1)
    out = {key: np.full(n, np.nan) for key in ("head", "azimuth", "head_slack", "head_rule", "rod", "rod_slack",
                                                "rod_gate")}
    out["head_v"] = np.zeros(n)
    out["rod_c"] = np.full((n, 6), np.nan)
    out["rod_v"] = np.zeros((n, 6))
    out["poses"] = [None] * n
    out["rod_poses"] = [None] * n
    if not ok.any():
        return out
    for k in range(n):  # an unreachable command: the daemon keeps its last joints
        if not ok[k]:
            Q[k] = Q[k - 1] if k else Q[int(np.argmax(ok))]
    Y = _lagged(f, Q, f.track)
    Yr = _lagged(f, Q, f.track_rods)
    pieces = [None] * n
    for k in range(n):
        F = f.fk6(Y[k], out["poses"][k - 1] if k else None, body_poses[k])
        out["poses"][k] = F
        if F is not None:
            pieces[k] = f.head_pieces(F)
            out["head"][k] = min((p[0] for p in pieces[k]), default=math.inf)
        if f.cfg.rods:
            Fr = f.fk6(Yr[k], out["rod_poses"][k - 1] if k else None, body_poses[k])
            out["rod_poses"][k] = Fr
            c = f.rod_centres(Fr, Yr[k]) if Fr is not None else None
            if c is not None:
                out["rod_c"][k] = c
    h = out["head"]
    out["head_v"] = f.head_speeds(np.arange(n) / f.cfg.rate_hz, np.where(np.isfinite(h), h, 1e3))
    for k in range(n):
        if pieces[k] is not None:
            _, out["head_rule"][k], out["azimuth"][k] = f.head_slack(pieces[k], out["head_v"][k], margin=False)
            out["head_slack"][k] = out["head_rule"][k] - f.cfg.head_margin_mm
    if f.cfg.rods:
        C = out["rod_c"]
        filled = np.where(np.isnan(C), np.nanmax(np.r_[C.ravel(), 1e3]), C)
        out["rod_v"] = f.approach_speeds(filled)
        out["rod_slack"] = np.min(C - f.rod_requirement(out["rod_v"]), axis=1)
        out["rod_gate"] = np.min(C - f.rod_requirement(out["rod_v"]) - f._rod["rod_margin_mm"], axis=1)
        need = ROD_CONTACT_STATIC_MM + np.minimum(ROD_CONTACT_TAU_S * np.maximum(out["rod_v"] - ROD_CONTACT_VCAP_MM_S, 0.0),
                                                  ROD_CONTACT_CAP_MM)
        out["rod"] = np.min(C - need, axis=1)
    return out

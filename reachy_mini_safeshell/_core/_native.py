"""Bridge to the native extension (``reachy_mini_safeshell_native``, distribution ``reachy-mini-safeshell-native``).

Builds the native objects from the Python geometry profiles and the daemon's kinematics data:

* ``build_filter()``: the native v1 Filter (A3b) from a geometry profile, the kinematics and a ``FilterConfig``;
* ``run_native()``: the native counterpart of ``reachy_mini_safeshell._core.offline.run``;
* ``NativeEnvelope``: an ``Envelope`` look-alike backed by the native (parry3d) queries;
* ``build_v2()``: the native filter v2 (full or causal mode) from a ``V2Config`` (default: the shared
  parameter file ``reachy_mini_safeshell/_core/filter_v2_config.json``).

Importing this module raises ImportError when the native wheel is not installed.
"""
import json
from dataclasses import fields

import numpy as np

import reachy_mini_safeshell_native as rcn  # noqa: F401 - ImportError when the native wheel is missing

def _placed(piece, T):
    v = np.asarray(piece.vertices, float)
    return (T[:3, :3] @ v.T).T + T[:3, 3]


def profile_vertices(geometry="pollen-coarse"):
    """(head vertices in the SDK head frame, shell pieces in the shell frame, profile) [m]."""
    from reachy_mini_safeshell._core.geometry import get_profile

    p = get_profile(geometry)
    if len(p.head) != 1:
        raise ValueError("the native filter takes one convex head piece")
    head = _placed(p.head[0], p.T_head_xl @ p.head[0].T)
    shell = [_placed(s, s.T) for s in p.shell]
    return head, shell, p


def kinematics_data():
    """The daemon's kinematics (reachy_mini assets) in the form the native Filter takes."""
    from importlib.resources import files

    import reachy_mini

    from reachy_mini_safeshell._core.kinematics import JOINT_LIMITS, MAX_BODY_YAW, MAX_RELATIVE_YAW

    d = json.load(open(str(files(reachy_mini).joinpath("assets/kinematics_data.json"))))
    branches = [(list(map(float, m["branch_position"])), np.linalg.inv(m["T_motor_world"]).tolist(),
                 1.0 if m["solution"] else -1.0) for m in d["motors"]]
    return dict(motor_arm_length=float(d["motor_arm_length"]), rod_length=float(d["rod_length"]),
                head_z_offset=float(d["head_z_offset"]), branches=branches, joint_limits=JOINT_LIMITS.tolist(),
                max_relative_yaw=float(MAX_RELATIVE_YAW), max_body_yaw=float(MAX_BODY_YAW))


def config_dict(cfg=None, **overrides):
    """FilterConfig (or None for the defaults) -> the native config dict. The Python hooks have no native
    equivalent: ``margin_map`` is refused, ``allowlist`` is replaced by ``allow_tags`` (or Filter.allowlist)."""
    from reachy_mini_safeshell._core.filter import FilterConfig

    cfg = cfg or FilterConfig()
    if cfg.margin_map is not None:
        raise ValueError("margin_map is not supported by the native filter (constant margin only)")
    d = {f.name: getattr(cfg, f.name) for f in fields(cfg) if f.name not in ("margin_map", "allowlist")}
    d.update(overrides)
    return d


def build_filter(geometry="pollen-coarse", cfg=None, head_vertices=None, extra_margin_mm=0.0, **overrides):
    """Native Filter for a geometry profile and a FilterConfig.

    ``head_vertices`` replaces the profile's head hull (simplified hull, SDK head frame); its stated inward
    error goes in ``extra_margin_mm``, which is added to the margin."""
    head, shell, p = profile_vertices(geometry)
    if head_vertices is not None:
        head = np.asarray(head_vertices, float)
    d = config_dict(cfg, **overrides)
    d["margin_mm"] = float(d["margin_mm"]) + float(extra_margin_mm)
    kin = kinematics_data()
    # same head radius as the Python filter (segment displacement bound)
    return rcn.Filter(head, shell, np.linalg.inv(p.T_bd0), p.head_radius_m() * 1e3, kin, d)


def run_native(traj, cfg=None, geometry="pollen-coarse", tag=None, filt=None, **overrides):
    """Native counterpart of ``reachy_mini_safeshell._core.offline.run``: same rate, same seed, one step per tick.
    Returns (filter, list of per-tick dicts (``Filter.last``), None for missing frames)."""
    dt = np.diff(traj.t)
    rate = 1.0 / float(np.median(dt)) if len(dt) else 50.0
    f = filt or build_filter(geometry, cfg, rate_hz=rate, **overrides)
    ok = ~traj.missing if traj.missing is not None else np.ones(len(traj), bool)
    first = int(np.argmax(ok))
    b0 = float(traj.body_yaw[first])
    f.reset(f.reachable_request(traj.head[first], b0)[0], b0)
    out = []
    for k in range(len(traj)):
        if not ok[k]:
            out.append(None)
            continue
        f.step(traj.head[k], float(traj.body_yaw[k]), float(traj.t[k]), tag or traj.name)
        out.append(f.last)
    return f, out


class NativeEnvelope:
    """``reachy_mini_safeshell._core.Envelope`` look-alike backed by the native (parry3d) queries of a Filter.

    Lets the Python reference filter run on the native geometry, which separates the port's own error from
    the coal/parry difference in the parity tests."""

    def __init__(self, filt, geometry="pollen-coarse"):
        from reachy_mini_safeshell._core.geometry import get_profile

        self._f = filt
        self.profile = get_profile(geometry)

    def _c(self, t):
        from reachy_mini_safeshell._core.envelope import Contact

        return Contact(float(t[0]), np.asarray(t[1]), np.zeros(3), np.asarray(t[2]), "")

    def clearance_body(self, T_body, witness=True):
        c = self._f.contact_body(np.ascontiguousarray(T_body, float))
        return self._c(c) if witness else c[0]

    def contacts_body(self, T_body, within_mm):
        return [self._c(c) for c in self._f.contacts_body(np.ascontiguousarray(T_body, float), within_mm)]


# ------------------------------------------------------------------------------------------ filter v2
V2_CAUSAL_DEFAULTS = dict(extrapolate="velocity", speed_window_s=0.5, max_queries=600, shape_share=0.4,
                          deadline_s=None, mode="enforce", latch_after=3, skip_bound=True, proj_iters=4,
                          bisect_iters=4)


def _track_dict(ref, legacy=None):
    """The per-motor lag model the native port runs. A coupled model (results/tracking_model.json, #42, Python
    only) falls back to ``legacy`` (the #30 per-motor file of that channel) until the port takes it."""
    from reachy_mini_safeshell._core.filter_v2 import JOINTS, load_track_model

    doc = load_track_model(ref)
    if "coupled" in doc and legacy is not None:
        doc = load_track_model(legacy)
    return dict(lags=[[float(doc["joints"][j][k]) for k in ("d", "w", "z")] for j in JOINTS[1:]],
                K=np.asarray(doc["static"]["K"], float).tolist(), b=np.asarray(doc["static"]["b"], float).tolist())


# Python-only keys (#42): the head speed rule; the native port keeps the #30 regional bias (head_bias_mm)
NATIVE_SKIPS = ("head_static_mm", "head_tau_s", "head_cap_mm", "head_vfloor_mm_s", "head_margin_mm", "head_window_s",
                "head_speed_band_mm")


def v2_config_dict(cfg=None, **overrides):
    """V2Config (default: the shared parameter file) -> the native config dict (per-rod values as 6-lists)."""
    from reachy_mini_safeshell._core.filter_v2 import V2Config

    cfg = cfg or V2Config()
    d = {}
    for f in fields(cfg):
        v = getattr(cfg, f.name)
        if f.name in ("track_model", "track_model_rods", "shape_smooth_ticks") or f.name in NATIVE_SKIPS:
            continue  # shape_smooth_ticks (#30) and the head speed rule (#42): Python only
        if f.name.startswith("rod_") and f.name not in ("rod_window_s",):
            v = cfg.rod_param(f.name).tolist()
        elif f.name == "head_bias_mm":
            v = [(float(a), float(b)) for a, b in sorted(v.items())]
        elif f.name in ("weights", "allow_tags"):
            v = list(v)
        d[f.name] = v
    d.update(overrides)
    return d


def build_v2(cfg=None, causal=False, **overrides):
    """Native filter v2 (rim60 + exact head hull, rim-lip rods, the lag models of ``cfg``).

    ``causal=True`` adds the causal defaults (V2_CAUSAL_DEFAULTS: velocity extrapolation, 400-query budget,
    enforce); ``overrides`` replace any config key."""
    from reachy_mini_safeshell._core.filter_v2 import MODEL_PATH, ROD_MODEL_PATH, V2Config
    from reachy_mini_safeshell._core.geometry import HEAD_Z_OFFSET, T_BD0
    from reachy_mini_safeshell._core.rod_lip import lip_table
    from reachy_mini_safeshell._core.rods import StewartRods

    cfg = cfg or V2Config()
    head, shell, p = profile_vertices("rim60")
    d = v2_config_dict(cfg)
    if causal:
        d.update(V2_CAUSAL_DEFAULTS)
    for k, v in overrides.items():  # per-rod values given as one scalar apply to the six rods
        if k.startswith("rod_") and k not in ("rod_window_s", "rod_cascade") and np.ndim(v) == 0:
            v = [float(v)] * 6
        d[k] = v
    rods = StewartRods()
    rod = dict(t_motor=np.array(rods.geo.T_motor, float), head_ball=np.asarray(rods.head_ball_sdk, float),
               t_bd0_inv=np.linalg.inv(T_BD0), z_offset=float(HEAD_Z_OFFSET))
    return rcn.FilterV2(head, shell, np.linalg.inv(p.T_bd0), p.head_radius_m() * 1e3, kinematics_data(),
                        np.ascontiguousarray(lip_table(), float), rod, _track_dict(cfg.track_model, MODEL_PATH),
                        _track_dict(cfg.track_model_rods, ROD_MODEL_PATH), d)

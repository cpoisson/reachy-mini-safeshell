"""Public API for app developers: ``protect``, ``check``, ``SafePoseFilter``, ``play``, ``to_dataset``.

    import reachy_mini_safeshell as safeshell

    traj = safeshell.protect("dying1")          # filtered copy of a library move, cached on disk
    print(safeshell.check("curious1"))          # verdict of the A5 checker
    safeshell.play(traj, mini)                  # set_target loop through the reachy_mini SDK

Everything works on commanded targets. The daemon adds face tracking, speech wobble and tracking lag after
the app's ``set_target``; an app cannot see them, so a protected move is protected against the shell model
for the targets it sends, not against what the daemon adds on top.
"""

from __future__ import annotations

import hashlib
import json
import time
import warnings
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from .moves import DT, Trajectory

FILTERS = ("v2", "v1")
FALLBACK_GEOMETRY = "pollen-coarse"
_RIM60_MISSING = False


def _version() -> str:
    from . import __version__

    return __version__


# ------------------------------------------------------------------------------------------- loading
def load(move, dt: float = DT) -> Trajectory:
    """A ``Trajectory`` from: an emotion or dance name (``emo:NAME`` / ``dance:NAME`` to force one), a path to
    an emotions-dataset JSON file or a ``reachy-collision-trajectory/1`` file, a dict in the dataset format,
    a ``Trajectory``, or any object with ``evaluate(t)`` and ``duration`` (a reachy_mini ``Move``, sampled
    once at 1/dt)."""
    if isinstance(move, Trajectory):
        return move
    if isinstance(move, (str, Path)):
        from .check import load_input

        s = str(move)
        tr = load_input(s)
        if s.startswith(("emo:", "dance:")):
            tr.name = s.split(":", 1)[1]
        return tr
    if isinstance(move, dict) and "set_target_data" in move:
        import os
        import tempfile

        from .check import load_dataset_file

        with tempfile.TemporaryDirectory() as d:
            p = os.path.join(d, "move.json")  # a fixed name: the move's own name never becomes a path
            Path(p).write_text(json.dumps(move))
            tr = load_dataset_file(p, dt)
        tr.name = str(move.get("name", "move"))
        return tr
    if hasattr(move, "evaluate") and hasattr(move, "duration"):
        ts = np.arange(0.0, float(move.duration), dt)
        ev = [move.evaluate(float(t)) for t in ts]
        head = np.array([e[0] if e[0] is not None else np.eye(4) for e in ev], dtype=float)
        by = np.array([float(e[2]) if len(e) > 2 and e[2] is not None else 0.0 for e in ev])
        ant = [np.asarray(e[1]).tolist() if e[1] is not None else None for e in ev]
        return Trajectory(getattr(move, "name", type(move).__name__), "sdk", ts, head, by, ant)
    raise TypeError(f"cannot load a move from {type(move).__name__}")


def _content_hash(tr: Trajectory) -> str:
    h = hashlib.sha256()
    for a in (tr.t, tr.head, tr.body_yaw):
        h.update(np.ascontiguousarray(np.asarray(a, float)).tobytes())
    h.update(json.dumps([None if a is None else [float(x) for x in a] for a in tr.antennas]).encode())
    h.update(tr.name.encode())
    return h.hexdigest()


def _resolve_geometry(geometry: str) -> str:
    """``geometry``, or the fallback when rim60 is not built and cannot be built here (with a warning)."""
    if geometry != "rim60":
        return geometry
    from .build_geometry import GeometryNotBuilt
    from .geometry import get_profile

    global _RIM60_MISSING
    if _RIM60_MISSING:
        return FALLBACK_GEOMETRY
    try:
        get_profile("rim60")
        return "rim60"
    except GeometryNotBuilt as e:
        _RIM60_MISSING = True  # warn and try to build once per process
        warnings.warn(f"{e}\nFalling back to geometry='{FALLBACK_GEOMETRY}' (Pollen's coarse blocks, filter v1, "
                      "5 mm margin): coarser and more conservative. Build rim60 with "
                      "`python -m reachy_mini_safeshell.build_geometry`.", RuntimeWarning, stacklevel=3)
        return FALLBACK_GEOMETRY


# ------------------------------------------------------------------------------------------- protect
def _v2_settings_hash() -> str:
    """Hash of filter v2's effective settings (parameter file and lag models), so a cached result is not reused
    after a tuning change (#30)."""
    import dataclasses
    import json

    from .filter_v2 import V2Config, load_track_model

    cfg = V2Config()
    d = dataclasses.asdict(cfg)
    d["track_model"] = load_track_model(cfg.track_model)
    d["track_model_rods"] = load_track_model(cfg.track_model_rods)
    return ":" + hashlib.sha256(json.dumps(d, sort_keys=True, default=str).encode()).hexdigest()[:16]


def protect(move, *, filter: str = "v2", geometry: str = "rim60", cache: bool = True) -> Trajectory:  # noqa: A002
    """Filtered copy of a move: same timing, head poses and body yaw changed only where the move comes too
    close to the shell (or the Stewart rods to the rim, with v2). Antennas are unchanged.

    ``move``: an emotion or dance name, a dataset file, a ``Trajectory`` or a reachy_mini ``Move`` (see
    ``load``). ``filter``: ``"v2"`` (offline, predicts the measured pose, needs ``geometry="rim60"``) or
    ``"v1"`` (the per-tick filter run over the move). ``cache``: the result is stored in the user cache dir,
    keyed by the move content, the filter, its effective settings (v2), the geometry hash and the package version.

    The result's ``meta`` dict says which filter and geometry were used and how many frames changed.
    """
    if filter not in FILTERS:
        raise ValueError(f"filter must be one of {FILTERS}")
    tr = load(move)
    geo = _resolve_geometry(geometry)
    flt = filter
    if flt == "v2" and geo != "rim60":
        if geometry == "rim60":  # fell back: say what runs instead
            flt = "v1"
        else:
            raise ValueError("filter v2 is calibrated for geometry='rim60' only; use filter='v1' for other profiles")
    from .geometry import get_profile

    pin = get_profile(geo).sha256
    key = hashlib.sha256(f"{_content_hash(tr)}|{flt}{_v2_settings_hash() if flt == 'v2' else ''}|{geo}|{pin}|"
                         f"{_version()}".encode()).hexdigest()[:32]
    path = None
    if cache:
        from ._cache import cache_dir

        import re

        safe = re.sub(r"[^A-Za-z0-9_.-]", "_", tr.name).lstrip(".")[:64] or "move"  # the name never makes a path
        path = cache_dir() / "protected" / f"{safe}-{key}.npz"
        if path.exists():
            return _load_npz(path)
    if flt == "v2":
        from .filter_v2 import filter_move

        _, ticks = filter_move(tr, tag=tr.name)
        head = np.array([k.pose for k in ticks])
        by = np.array([k.body_yaw for k in ticks], float)
        modified = int(sum(bool(k.modified) for k in ticks))
    else:
        from .check import DEFAULT_MARGIN
        from .envelope import Envelope
        from .filter import KNOWN_SAFE_RETRACT, FilterConfig, move_allowlist
        from .offline import run

        cfg = FilterConfig(margin_mm=DEFAULT_MARGIN.get(geo, 5.0))
        if tr.name in KNOWN_SAFE_RETRACT:
            cfg.allowlist = move_allowlist()
        _, res = run(tr, cfg, Envelope(geo), tag=tr.name)
        head = np.array([r.pose if r is not None else tr.head[k] for k, r in enumerate(res)])
        by = np.array([r.body_yaw if r is not None else tr.body_yaw[k] for k, r in enumerate(res)], float)
        modified = int(sum(bool(r and r.modified) for r in res))
    out = Trajectory(tr.name, tr.source, np.array(tr.t, float), head, by, list(tr.antennas), tr.missing)
    out.meta = dict(protected=True, filter=flt, geometry=geo, geometry_sha256=pin, package_version=_version(),
                    frames=len(tr), frames_modified=modified, key=key)
    if path is not None:
        _save_npz(path, out)
    return out


def _save_npz(path: Path, tr: Trajectory) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    ant = np.array([[np.nan, np.nan] if a is None else [float(a[0]), float(a[1])] for a in tr.antennas], float)
    # a temporary file of its own per writer, then an atomic rename: concurrent writers never mix their data
    import os
    import tempfile

    fd, tmp = tempfile.mkstemp(dir=path.parent, prefix=path.stem + ".", suffix=".tmp.npz")
    try:
        with os.fdopen(fd, "wb") as fh:
            np.savez_compressed(fh, t=tr.t, head=tr.head, body_yaw=tr.body_yaw, antennas=ant,
                                meta=json.dumps(dict(getattr(tr, "meta", {}), name=tr.name, source=tr.source)))
        os.replace(tmp, path)
    except BaseException:
        Path(tmp).unlink(missing_ok=True)
        raise


def _load_npz(path: Path) -> Trajectory:
    z = np.load(path, allow_pickle=False)
    meta = json.loads(str(z["meta"]))
    ant = [None if np.isnan(a[0]) else a.tolist() for a in z["antennas"]]
    tr = Trajectory(meta.pop("name"), meta.pop("source"), z["t"], z["head"], z["body_yaw"], ant)
    tr.meta = dict(meta, cached=True)
    return tr


# ------------------------------------------------------------------------------------------- check
@dataclass
class Verdict:
    """Result of ``check``. ``verdict`` is "OK", "near the margin" or "hits the model" (worst scenario);
    ``ok`` is True unless the plain move hits the model."""

    move: str
    verdict: str
    plain_verdict: str
    min_clearance_mm: float
    margin_mm: float
    geometry: str
    ranges: list = field(default_factory=list)  # risky frame ranges of the plain move
    report: str = ""
    details: dict = field(default_factory=dict, repr=False)

    @property
    def ok(self) -> bool:
        return self.plain_verdict != "hits the model"

    def __str__(self) -> str:
        return self.report


def check(move, *, geometry: str = "rim60", margin: float | None = None, anchor: str | None = None,
          wobble: bool = False, allow_retract: bool = False) -> Verdict:
    """Check a move against the head/shell model (the A5 checker, ``safeshell-check``).

    ``anchor`` ("face-down-left", "face-down-right") and ``wobble`` add simulated scenarios: a face-tracking
    offset and the worst-case speech wobble, which the app cannot see at run time. ``allow_retract`` accepts
    Pollen's retract moves (sleep family) down to the calibrated allowance inside the model."""
    from .check import check as _check
    from .check import format_report, to_json

    tr = load(move)
    geo = _resolve_geometry(geometry)
    r = _check(tr, geo, margin, anchor, wobble, allow_retract)
    plain = r["scenarios"][0]
    return Verdict(tr.name, r["verdict"], plain.verdict, plain.min_clearance_mm, r["margin_mm"], geo,
                   plain.ranges, format_report(r), to_json(r))


# ------------------------------------------------------------------------------------------- per tick
class SafePoseFilter:
    """Per-tick filter (v1, ticket B2a) for live targets: call ``step`` with each target before ``set_target``.

    Uses the native wheel (``reachy-mini-safeshell-native``, Rust) when it is installed, else the Python
    reference with the same semantics. Cost per tick on an M2 Pro Mac, rim60 at 3 mm:

    * native: about 27 µs median; with the default ``max_queries=256`` budget the worst tick measured was
      1.7 ms (when the budget runs out, the last safe output is held);
    * Python: about 0.3 ms median but up to about 150 ms on a hard tick, so it can miss 50 Hz ticks. On
      Windows or Python 3.14 (no coal wheel) the pure-NumPy distance backend is a further ~25x slower:
      use the native wheel for live use there, or ``protect`` moves offline.

    The robot's CM4 is about 10x slower than the Mac (estimate, not measured).
    """

    def __init__(self, geometry: str = "rim60", margin_mm: float | None = None, *, rate_hz: float = 50.0,
                 native: bool | None = None, max_queries: int | None = 256):
        from .check import DEFAULT_MARGIN
        from .filter import KNOWN_SAFE_RETRACT, FilterConfig

        self.geometry = _resolve_geometry(geometry)
        self.margin_mm = DEFAULT_MARGIN.get(self.geometry, 5.0) if margin_mm is None else float(margin_mm)
        cfg = FilterConfig(margin_mm=self.margin_mm, rate_hz=rate_hz)
        self._nat = None
        if native is not False:
            try:
                from ._native import build_filter

                self._nat = build_filter(self.geometry, cfg, allow_tags=list(KNOWN_SAFE_RETRACT),
                                         max_queries=max_queries)
            except ImportError:
                if native:
                    raise
        if self._nat is not None:
            self.backend = "native"
        else:
            from ._coal import BACKEND
            from .envelope import Envelope
            from .filter import SafetyFilter, move_allowlist

            cfg.allowlist = move_allowlist()
            self._py = SafetyFilter(Envelope(self.geometry), cfg)
            self.backend = f"python ({BACKEND})"
        self.last: dict = {}

    def reset(self, head_pose, body_yaw: float = 0.0) -> None:
        """Seed with the current (measured or last commanded) head pose and body yaw."""
        if self._nat is not None:
            self._nat.reset(np.ascontiguousarray(head_pose, float), float(body_yaw))
        else:
            self._py.reset(np.asarray(head_pose, float), float(body_yaw))

    def step(self, head_pose, body_yaw: float = 0.0, tag: str | None = None):
        """Safe (head pose 4x4, body yaw) to send for this target. ``tag`` names the move (retract moves
        such as "sleep" are allowed to go below the margin gently)."""
        if self._nat is not None:
            pose, by, cls, slack, flags = self._nat.step(np.ascontiguousarray(head_pose, float), float(body_yaw),
                                                         time.monotonic(), tag)
            self.last = dict(cls=cls, slack_mm=float(slack), flags=flags)
            return np.asarray(pose), float(by)
        r = self._py.step(np.asarray(head_pose, float), float(body_yaw), tag)
        self.last = dict(cls=r.cls, slack_mm=float(r.slack_mm), modified=bool(r.modified), clearance_mm=r.clearance_mm)
        return np.asarray(r.pose), float(r.body_yaw)

    __call__ = step


# ------------------------------------------------------------------------------------------- SDK helpers
def play(traj, mini=None, *, goto_start_s: float = 1.0, antennas: bool = True) -> None:
    """Play a (protected) trajectory through the reachy_mini SDK: ``goto_target`` to the first frame in
    ``goto_start_s`` seconds, then one ``set_target`` per frame at the trajectory's timestamps.

    ``mini``: a connected ``ReachyMini``; if None, one is opened (and closed) with the default settings.
    The approach to the first frame is the SDK's interpolation and is not filtered: start from a neutral pose.
    """
    if mini is None:
        from reachy_mini import ReachyMini

        with ReachyMini() as m:
            return play(traj, m, goto_start_s=goto_start_s, antennas=antennas)
    tr = load(traj)

    def ant(k):
        a = tr.antennas[k] if antennas and k < len(tr.antennas) else None
        return None if a is None else [float(a[0]), float(a[1])]

    if goto_start_s > 0:
        mini.goto_target(head=tr.head[0], antennas=ant(0), duration=goto_start_s, body_yaw=float(tr.body_yaw[0]))
    t0 = time.monotonic()
    for k in range(len(tr)):
        if tr.missing is not None and tr.missing[k]:
            continue
        wait = t0 + float(tr.t[k]) - time.monotonic()
        if wait > 0:
            time.sleep(wait)
        mini.set_target(head=tr.head[k], antennas=ant(k), body_yaw=float(tr.body_yaw[k]))
    return None


def to_dataset(traj, path=None, description: str | None = None) -> dict:
    """The emotions-dataset format (``time`` + ``set_target_data`` with head, antennas, body_yaw), as a dict;
    also written to ``path`` when given. Playable as a recorded move."""
    tr = load(traj)
    meta = getattr(tr, "meta", {})
    note = description or (f"{tr.name}, protected by reachy-mini-safeshell {meta.get('package_version', _version())} "
                           f"(filter {meta.get('filter')}, geometry {meta.get('geometry')})" if meta.get("protected")
                           else tr.name)
    # antennas are optional (an empty list, or None per frame): never let them shorten the move
    ants = list(tr.antennas) if tr.antennas is not None else []
    data = [{"head": np.asarray(tr.head[k]).tolist(),
             "antennas": [float(a) for a in ants[k]] if k < len(ants) and ants[k] is not None else [0.0, 0.0],
             "body_yaw": float(tr.body_yaw[k]), "check_collision": False}
            for k in range(len(tr.head))]
    d = {"description": note, "time": [float(x) for x in tr.t], "set_target_data": data}
    if path is not None:
        Path(path).write_text(json.dumps(d))
    return d

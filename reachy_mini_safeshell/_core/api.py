"""Public API for app developers: ``adjust``, ``check``, ``SafePoseFilter``, ``play``, ``to_dataset``.

    import reachy_mini_safeshell as safeshell

    traj = safeshell.adjust("dying1")          # filtered copy of a library move, cached on disk
    print(safeshell.check("curious1"))          # verdict of the A5 checker
    safeshell.play(traj, mini)                  # set_target loop through the reachy_mini SDK

Everything runs in Rust (``reachy_mini_safeshell._native``). An app works on commanded targets: the daemon adds
face tracking and speech wobble after ``set_target``, which an app cannot see; the daemon hook
(``reachy_mini_safeshell.daemon_hook``) filters after them.
"""

from __future__ import annotations

import hashlib
import json
import logging
import time
import warnings
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from .frames import pose_delta
from .moves import DT, Trajectory

FILTERS = ("predictive", "target")  # Predictive clearance, Target clearance
_ALIASES = {"v2": "predictive", "v1": "target"}  # the names in older study records


def _filter_name(name: str) -> str:
    """The one spelling of a filter's name (``meta["filter"]``, cache keys), from it or its older alias."""
    name = _ALIASES.get(name, name)
    if name not in FILTERS:
        raise ValueError(f"filter must be one of {FILTERS}")
    return name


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
    if tr.missing is not None:
        h.update(b"missing" + np.asarray(tr.missing, bool).tobytes())
    return h.hexdigest()


def _output_hash(tr: Trajectory) -> str:
    """Hash of what ``play`` sends from a trajectory and when: timing, head poses, body yaw, skipped frames."""
    h = hashlib.sha256()
    for a in (tr.t, tr.head, tr.body_yaw, [] if tr.missing is None else tr.missing):
        a = np.ascontiguousarray(a, float)
        h.update(str(a.shape).encode())
        h.update(a.tobytes())
    return h.hexdigest()


def _reachy_mini() -> str | None:
    """The installed reachy_mini version: the filters read its kinematics, URDF and rim mesh."""
    from .geometry import _reachy_version

    return _reachy_version()


def _profile(geometry):
    from .geometry import get_profile

    return get_profile(geometry)


def _rm() -> str:
    from ._cache import reachy_mini_dir

    return str(reachy_mini_dir())


# ------------------------------------------------------------------------------------------- adjust
CONFIG_ENV, CONFIG_ENV_OLD = "SAFESHELL_PREDICTIVE_CONFIG", "SAFESHELL_V2_CONFIG"


def _predictive_config_env() -> str | None:
    """The parameter file named by SAFESHELL_PREDICTIVE_CONFIG, else by its older name SAFESHELL_V2_CONFIG (the
    crate's lookup, ``safeshell::config::config_env_path``); None when both are unset or empty."""
    import os

    return os.environ.get(CONFIG_ENV) or os.environ.get(CONFIG_ENV_OLD) or None


def _predictive_settings_hash(config: str | None = None) -> str:
    """Hash of Predictive clearance's effective settings (the parameter file in use and the tracking models it names), so a
    cached result is not reused after a tuning change (#30)."""
    from ._ext import native

    h = hashlib.sha256()
    path = config or _predictive_config_env()
    text = Path(path).read_text() if path else native.shipped_config()
    h.update(text.encode())
    h.update(native.shipped_tracking_model().encode())
    if path:
        for k, v in json.loads(text).items():
            if k.startswith("track_model") and isinstance(v, str):
                # the crate's lookup order: beside the parameter file, then the current directory
                p = next((c for c in (Path(path).parent / v, Path(v)) if c.is_file()), None)
                if p is not None:
                    h.update(p.read_bytes())
    return ":" + h.hexdigest()[:16]


class NoSafeCopy(RuntimeError):
    """``adjust``: the filtered copy would still reach into the model (below 0 mm, or, for a slow contact, deeper
    than the move itself). Nothing is returned or cached; the move needs changing."""


def _present(tr: Trajectory) -> np.ndarray:
    """The frames ``play`` sends (all but the missing ones)."""
    return np.ones(len(tr), bool) if tr.missing is None else ~np.asarray(tr.missing, bool)


def _lowest(ck, tr: Trajectory, head) -> float:
    """Lowest clearance of the frames sent, as ``check`` judges them; -inf for a non-finite one."""
    cl = np.asarray(ck.resolve(np.ascontiguousarray(head, float), [float(x) for x in tr.body_yaw])[0], float)
    cl = np.where(np.isfinite(cl), cl, -np.inf)[_present(tr)]
    return float(cl.min()) if len(cl) else np.inf


# a slow contact's copy may read this much deeper than the move itself (the gentle-approach rule interpolates poses)
_SLOW_TOL_MM = 0.1


def _target_margin(geometry: str) -> float:
    from .check import DEFAULT_MARGIN

    return DEFAULT_MARGIN.get(geometry, 5.0)


def adjust(move, *, filter: str = "predictive", geometry: str = "pollen-fine", cache: bool = True) -> Trajectory:  # noqa: A002
    """Filtered copy of a move: same timing, head poses and body yaw changed only where the move comes too
    close to the shell (or the Stewart rods to the rim, with Predictive clearance). Antennas are unchanged.

    ``move``: an emotion or dance name, a dataset file, a ``Trajectory`` or a reachy_mini ``Move`` (see
    ``load``). ``filter``: ``"predictive"`` (Predictive clearance, whole move known: checks the predicted head
    and rod motion with look-ahead, needs ``geometry="pollen-fine"``) or ``"target"`` (Target clearance: checks the
    commanded poses only, tick by tick, any profile). ``cache``: the result is stored in the user cache dir, keyed by
    the move content, the filter, its effective settings, the geometry hash and the package version.

    The result's ``meta`` dict says which filter and geometry were used and how many frames changed; play it with
    ``play`` (an adjusted copy is not filtered a second time).

    A slow contact rests on the shell as the move asks, whatever its name: with Predictive clearance, a move whose
    head comes within 3 mm of the shell and never approaches it faster than 20 mm/s once within 6 mm (judged on the
    whole move) is followed down to the shell gently instead of being held at the margins, no deeper than a limit for
    each side of the shell; its frames are flagged ``allowed``. SafeShell does not know how hard it presses. Raises ``ValueError`` for a
    non-finite pose, body yaw or time in a frame that is not missing, and ``NoSafeCopy`` (nothing cached) when the
    filtered copy would still reach into the model (for a slow contact: deeper than the move itself).
    """
    filter = _filter_name(filter)  # noqa: A001
    if filter == "predictive" and geometry != "pollen-fine":
        raise ValueError("filter='predictive' needs geometry='pollen-fine'; use filter='target' for other profiles")
    from ._ext import native
    from .check import checker

    tr = load(move)
    bad = (~np.isfinite(np.asarray(tr.head, float)).all(axis=(1, 2)) | ~np.isfinite(np.asarray(tr.body_yaw, float))
           | ~np.isfinite(np.asarray(tr.t, float))) & _present(tr)
    if bad.any():
        raise ValueError(f"{tr.name}: non-finite head pose, body yaw or time at frame {int(np.argmax(bad))}")
    prof = _profile(geometry)
    pin = prof.sha256
    settings = _predictive_settings_hash() if filter == "predictive" else f"margin_mm={_target_margin(geometry)}"
    # "meta6": entries cached before the depth limit of a slow contact (#92) are made again
    key = hashlib.sha256(f"{_content_hash(tr)}|{filter}{settings}|{geometry}|{pin}|{_version()}|{_reachy_mini()}|meta6"
                         .encode()).hexdigest()[:32]
    path = None
    if cache:
        import re

        from ._cache import cache_dir

        safe = re.sub(r"[^A-Za-z0-9_.-]", "_", tr.name).lstrip(".")[:64] or "move"  # the name never makes a path
        path = cache_dir() / "adjusted" / f"{safe}-{key}.npz"
        if path.exists():
            return _load_npz(path)
    heads, yaws = np.array(tr.head, float), np.array(tr.body_yaw, float)
    gap = ~(np.isfinite(heads).all(axis=(1, 2)) & np.isfinite(yaws))  # missing frames only (checked above)
    if gap.any() and not gap.all():  # the filter sees the last frame with data instead
        ok = np.flatnonzero(~gap)
        src = ok[np.clip(np.searchsorted(ok, np.arange(len(tr)), side="right") - 1, 0, None)]
        heads[gap], yaws[gap] = heads[src[gap]], yaws[src[gap]]
    ck, _ = checker(geometry)
    dt = np.diff(tr.t)
    rate = 1.0 / float(np.median(dt)) if len(dt) else 50.0
    if filter == "predictive":
        f = native.PredictiveFilter(prof.native(), _rm(), overrides=json.dumps({"rate_hz": rate}))
        r = f.run(heads, [float(x) for x in yaws])
    else:
        f = native.TargetFilter(prof.native(), _rm(), json.dumps(dict(margin_mm=_target_margin(geometry))))
        r = f.run_move(heads, [float(x) for x in yaws], [float(x) for x in tr.t])
    # a slow contact (Predictive clearance, flagged on every frame) may rest as deep as the move itself, no deeper
    slow = any("allowed" in fl for fl in r.get("flags", ()))
    floor = min(0.0, _lowest(ck, tr, heads) - _SLOW_TOL_MM) if slow else 0.0
    head = np.asarray(r["pose"])
    by = np.asarray(r["body_yaw"], float)
    modified = int(np.sum(r["modified"]))
    out = Trajectory(tr.name, tr.source, np.array(tr.t, float), head, by, list(tr.antennas), tr.missing)
    low = _lowest(ck, out, head)
    if not low >= floor:
        raise NoSafeCopy(f"safeshell: {tr.name}: the {filter} filter's copy still reaches {low:.2f} mm into the model "
                         f"({geometry}, limit {floor:g} mm); nothing returned or cached")
    out.meta = dict(adjusted=True, filter=filter, geometry=geometry, geometry_sha256=pin, package_version=_version(),
                    reachy_mini_version=_reachy_mini(), tag=out.name,
                    settings=settings, output_sha256=_output_hash(out),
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
                                meta=json.dumps(dict(getattr(tr, "meta", {}), name=tr.name, source=tr.source)),
                                **({} if tr.missing is None else {"missing": np.asarray(tr.missing, bool)}))
        os.replace(tmp, path)
    except BaseException:
        Path(tmp).unlink(missing_ok=True)
        raise


def _load_npz(path: Path) -> Trajectory:
    z = np.load(path, allow_pickle=False)
    meta = json.loads(str(z["meta"]))
    ant = [None if np.isnan(a[0]) else a.tolist() for a in z["antennas"]]
    tr = Trajectory(meta.pop("name"), meta.pop("source"), z["t"], z["head"], z["body_yaw"], ant,
                    z["missing"] if "missing" in z.files else None)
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


def check(move, *, geometry: str = "pollen-fine", margin: float | None = None, anchor: str | None = None,
          wobble: bool = False, allow_retract: bool = False) -> Verdict:
    """Check a move against the head/shell model (``safeshell-check``).

    ``anchor`` ("face-down-left", "face-down-right") and ``wobble`` add simulated scenarios: a face-tracking
    offset and the worst-case speech wobble, which the app cannot see at run time. ``allow_retract`` accepts a slow
    contact, at any depth: a move whose head never approaches the shell faster than 20 mm/s once within 6 mm, as
    ``adjust`` lets it rest on the shell."""
    from .check import check as _check
    from .check import format_report, to_json

    tr = load(move)
    r = _check(tr, geometry, margin, anchor, wobble, allow_retract)
    plain = r["scenarios"][0]
    return Verdict(tr.name, r["verdict"], plain.verdict, plain.min_clearance_mm, r["margin_mm"], geometry,
                   plain.ranges, format_report(r), to_json(r))


# ------------------------------------------------------------------------------------------- per tick
class NoSafeOutput(RuntimeError):
    """Enforce mode: the filter has no accepted output to send for this target (its seed is inside the margins or
    out of reach, or it is latched after a reset). Keep the previous command; do not send the target."""


log = logging.getLogger("reachy_mini_safeshell")


class SafePoseFilter:
    """Per-tick filter for live targets: call ``step`` with each target before ``set_target``.

    Predictive clearance, live (default): the tracking model predicts the measured pose from the outputs already
    sent, the target is extrapolated over the horizon, and the gate keeps the predicted head (per-region speed rule)
    and the Stewart rods (per-rod speed rule) off the shell. ``filter="target"`` is Target
    clearance: the commanded poses only, on any profile (``margin_mm``). Both run in Rust with a per-tick query budget (``max_queries``).

    Enforce semantics: ``step`` returns an output the gate accepted, or the last one (held), or raises
    ``NoSafeOutput`` when there is none (seed inside the margins or out of reach, latch after a reset); a target
    is never passed through unchecked. The exceptions are explicit: ``adjusted=True`` (a target of an adjusted
    copy, already filtered offline, see ``play``) and ``mode="log"`` (the target passes; the filter only reports).

    A slow contact rests on the shell, whatever the move (``tag`` is not used). Once a target has come within 3 mm of
    the shell without approaching it faster than 20 mm/s (over 60 ms, within 6 mm of it), the head follows it down
    gently instead of being held at the margins, until the target leaves the 6 mm band. It goes no deeper than a limit
    for each side of the shell (``slow_depth_mm`` in the parameter file), then holds or slides along the shell. There is
    no slow contact at the front (``slow_none_deg``). A faster approach keeps the margins until the target has left the
    band, however long it stops there. So does a target first seen in the band, after ``reset()``; after
    ``reset(measured_pose)``, a jump from the measured pose counts as an approach. SafeShell does not know
    how hard a slow contact presses on the shell.

    ``last`` holds the last tick's report. ``last["hold"]`` says why the head has stayed in place, short of the target,
    for 0.5 s (see ``SafeShell.status``); else None. With the flag ``unknown_prediction``, the tracking model has no
    solution for the pose sent: the predicted distances and the slack are NaN, and the filter moves the head slowly toward
    neutral (class ``leaving``) until it has one. With the flag ``allowed`` (slow contact), it makes no prediction: the
    predicted distances are infinite.
    """

    def __init__(self, geometry: str = "pollen-fine", margin_mm: float | None = None, *, filter: str = "predictive",  # noqa: A002
                 rate_hz: float = 50.0, max_queries: int | None = 600, mode: str = "enforce",
                 config: str | None = None):
        from ._ext import native

        filter = _filter_name(filter)  # noqa: A001
        if mode not in ("enforce", "log"):
            raise ValueError("mode must be 'enforce' or 'log'")
        if filter == "predictive" and geometry != "pollen-fine":
            raise ValueError("filter='predictive' needs geometry='pollen-fine'; use filter='target' for other profiles")
        self.geometry, self.filter, self.mode = geometry, filter, mode
        prof = _profile(geometry)
        self._geometry_sha256 = prof.sha256
        if filter == "predictive":
            self._settings = _predictive_settings_hash(config)
            over = json.dumps(dict(rate_hz=rate_hz, max_queries=max_queries, mode=mode))
            self._f = native.PredictiveFilter(prof.native(), _rm(), config, causal=True, overrides=over)
            self.margin_mm = self._f.head_target_mm
        else:
            self.margin_mm = _target_margin(geometry) if margin_mm is None else float(margin_mm)
            self._settings = f"margin_mm={self.margin_mm}"
            self._f = native.TargetFilter(prof.native(), _rm(), json.dumps(dict(
                margin_mm=self.margin_mm, rate_hz=rate_hz, max_queries=max_queries, mode=mode)))
        self.backend = "native"
        self._after_adjusted: tuple | None = None
        self.last: dict = {}

    def _why_not_adjusted(self, tr: Trajectory) -> str | None:
        """Why ``tr`` is not the adjusted copy this filter would trust, or None when it is."""
        current = dict(filter=self.filter, geometry=self.geometry, geometry_sha256=self._geometry_sha256,
                       package_version=_version(), reachy_mini_version=_reachy_mini(), tag=tr.name,
                       settings=self._settings, output_sha256=_output_hash(tr))
        differs = [k for k, v in current.items() if tr.meta.get(k) != v]
        if not self._geometry_sha256 and "geometry_sha256" not in differs:
            differs.append("geometry_sha256")  # a profile registered without a hash cannot be compared
        return f"{', '.join(differs)} not matching" if differs else None

    @property
    def latched(self) -> bool:
        return bool(self._f.latched)

    def reset(self, measured_pose=None, body_yaw: float = 0.0) -> None:
        """Forget the filter's state. With the measured head pose (and body yaw) the filter continues from there, and
        a target far from it is an approach at that speed; without it, the next target seeds (accepted only outside
        the margins). A latch stays: see ``unlatch``. Raises ValueError, and changes nothing, for a pose the head cannot
        have (the daemon can report one)."""
        self._check_measured(measured_pose, body_yaw)
        self._seed(measured_pose, body_yaw)

    def _check_measured(self, pose, body_yaw):
        if pose is not None and self._f.measured_pose(np.ascontiguousarray(pose, float), float(body_yaw)) is None:
            raise ValueError("the head cannot have the measured pose")

    def _seed(self, measured_pose, body_yaw):
        self._after_adjusted = None
        if self.filter == "predictive":
            if measured_pose is None:
                self._f.reset()
            else:
                self._f.seed_measured(np.ascontiguousarray(measured_pose, float), float(body_yaw))
        elif measured_pose is not None:
            self._f.reset(np.ascontiguousarray(measured_pose, float), float(body_yaw))
        else:
            raise ValueError("Target clearance seeds from a pose: pass the measured head pose")

    def unlatch(self, measured_pose=None, body_yaw: float = 0.0) -> None:
        """Clear a latch (after repeated failures: deadline, error) and reset. An explicit decision: logged. Raises
        ValueError, and changes nothing, for a pose the head cannot have."""
        self._check_measured(measured_pose, body_yaw)
        log.warning("safeshell: SafePoseFilter unlatched by the caller (%s)", self.filter)
        if self.filter == "predictive":
            self._f.unlatch()
            if measured_pose is not None:
                self._f.seed_measured(np.ascontiguousarray(measured_pose, float), float(body_yaw))
        else:
            if measured_pose is None:
                raise ValueError("Target clearance seeds from a pose: pass the measured head pose")
            self._f.unlatch(np.ascontiguousarray(measured_pose, float), float(body_yaw))

    def step(self, head_pose, body_yaw: float = 0.0, tag: str | None = None, *, adjusted: bool = False):
        """Safe (head pose 4x4, body yaw) to send for this target. ``tag``: not used. ``adjusted``: the target
        comes from an adjusted copy (``adjust``): it passes as is, unchecked (the caller vouches for it; ``play``
        verifies the copy first), and the next unadjusted target continues from it. Raises NoSafeOutput (enforce) when there is nothing checked to send."""
        pose = np.ascontiguousarray(head_pose, float)
        if adjusted:
            self._after_adjusted = (pose, float(body_yaw))
            self.last = dict(cls="adjusted", flags=["adjusted"])
            return pose, float(body_yaw)
        if self._after_adjusted is not None:
            p, b = self._after_adjusted
            self._after_adjusted = None
            self._seed(p, b)  # a pose sent, not measured
        out_pose, out_by, cls, slack, flags = self._f.step(pose, float(body_yaw), time.monotonic())
        self.last = dict(self._f.last or {}, cls=cls, slack_mm=float(slack), flags=list(flags))
        if "no_safe_output" in flags:
            raise NoSafeOutput(f"safeshell: no safe output ({', '.join(flags)})")
        return np.asarray(out_pose), float(out_by)

    __call__ = step


class SafeShell:
    """Corrects live targets, one per tick, and sends them to ``robot.set_target``. For a recorded move, use
    ``adjust``. Create it once, before the control loop, and call ``set_target`` from the loop's thread only; it
    returns the (head, body yaw) sent, or None when no head was sent.

    Never raises for SafeShell (the robot's own errors do): if the filter cannot load, one error is logged,
    ``active`` is False and targets pass unfiltered. After 0.5 s without a checked pose (first call, a
    ``goto_target``, a latch, no safe pose) the filter restarts from the measured head pose and body yaw. The daemon can
    report a wrong pose: if it does not match the motors, SafeShell starts from the pose of the motors. With no
    safe pose, the antennas alone are sent. A hold or a missing output that lasts over 0.5 s is logged, every 5 s.

    ``status``: "ok", or why the head has stayed in place, short of the target, for 0.5 s; at once when the filter has
    no pose to send or fails:

    * "no_slow_approach": the target is on the shell, and it did not come there slowly, or it is at the front of the
      shell, where the head never rests: the head stays clear until the target has gone 6 mm away and comes back slowly
      on another side;
    * "depth_limit": the head rests on the shell as deep as it may, and the target is deeper;
    * "request_unsafe": the head could not rest on the target for another reason: too near the shell or the rods, or out
      of reach;
    * "blocked": the target is clear, but the filter finds no way to it;
    * "unknown_prediction": the tracking model has no solution for the pose held, and the way to neutral is not clear;
    * "budget": the tick's work budget ran out;
    * "latched": three failures in a row; it restarts after 0.5 s;
    * "unknown_pose": the robot reports a pose the head cannot have, and its motors give no other: no head is sent. It tries
      again every 0.5 s;
    * "error": the filter failed on this target (a target that is not finite, for example);
    * "inactive": the filter did not load, and targets pass unfiltered.

    ``rate_hz``: the loop's rate. The default is the daemon's own rate and suits loops near it; a loop more than 10 %
    away gets one warning with the value to pass.

    ``body_yaw=None``, the default, keeps the body where it is, as in the SDK: at the yaw asked last, or measured at a
    restart. The body yaw returned is the one that the robot takes: as the daemon does, SafeShell keeps the body within 160
    degrees, and within 65 degrees of the head. A head turned past 180 degrees stops there.

    A slow contact rests on the shell (see ``SafePoseFilter``). As the filter restarts from the measured pose, a move
    that starts on the shell (``waiting``) rests there only if the head is measured near the move's first pose;
    from elsewhere, the jump to it is a fast approach, held at the margins while the target stays near the shell.
    """

    def __init__(self, robot, rate_hz: float = 50.0):
        self.robot, self._ok, self._stuck, self._quiet = robot, -1e9, None, -1e9
        self._yaw = 0.0  # the body yaw asked last, or measured at a restart
        self._wrong, self._retry = False, -1e9  # the robot reports a wrong pose (logged once); no head is sent before this time
        self.status = "ok"
        self._rate, self._timing, self._t0, self._last, self._n = rate_hz, True, None, -1e9, 0
        try:
            self._f = SafePoseFilter(rate_hz=rate_hz)
        except Exception as e:  # noqa: BLE001 (missing meshes, a missing wheel...)
            self._f, self.status = None, "inactive"
            log.error("safeshell: could not load, the head is NOT kept off the shell (%s)", e)

    @property
    def active(self) -> bool:
        return self._f is not None

    def _warn(self, now, msg, *args):
        if now >= self._quiet:
            self._quiet = now + 5.0
            log.warning("safeshell: " + msg, *args)

    def _time_loop(self, now):
        """Compare the calls' rate, over 5 s without a pause, with ``rate_hz``; warn once."""
        if self._t0 is None or now - self._last > 0.5:
            self._t0, self._n = now, 0
        else:
            self._n += 1
        self._last = now
        if now - self._t0 >= 5.0:
            rate, self._t0 = self._n / (now - self._t0), None
            if abs(rate / self._rate - 1.0) > 0.1:
                self._timing = False
                log.warning("safeshell: the loop runs at about %.0f Hz, not %g: pass rate_hz=%.0f to SafeShell",
                            rate, self._rate, rate)

    def _measured(self):
        """(head pose, body yaw) to restart from. The pose is None when the robot reports one the head cannot have, and its
        motors give no other. Raises when the robot gives no measurement."""
        told = np.ascontiguousarray(self.robot.get_current_head_pose(), float)
        try:
            joints = np.asarray(self.robot.get_current_joint_positions()[0], float)
            yaw = float(joints[0])
        except Exception:  # no body yaw: only a wrong pose is worth a hold
            if self._f._f.measured_pose(told, self._yaw) is not None: raise
            pose, yaw = None, self._yaw
        else:
            motors = joints[1:7]  # six zeros are a placeholder: near neutral they are about +-34 degrees
            pose = self._f._f.measured_pose(told, yaw, motors if len(motors) == 6 and motors.any() else None)
        far = (np.inf, 0) if pose is None else pose_delta(pose, told)
        wrong = not (far[0] < 0.02 and far[1] < 0.35)  # nearer: read while the head moves
        if wrong and not self._wrong:
            log.warning("safeshell: the robot reports a wrong head pose (z %.0f mm, yaw %.0f deg): %s. Restart the daemon to "
                        "correct it; until then, goto_target can make the head jump", 1e3 * told[2, 3],
                        np.degrees(np.arctan2(told[1, 0], told[0, 0])),
                        "no head is sent" if pose is None else "SafeShell starts from the pose of the motors")
        self._wrong = wrong
        return pose, yaw

    def set_target(self, head, antennas=None, body_yaw: float | None = None):
        f, now = self._f, time.monotonic()
        if f is None:
            self.robot.set_target(head=head, antennas=antennas, body_yaw=body_yaw)
            return head, body_yaw
        if self._timing: self._time_loop(now)
        if now - self._ok > 0.5:  # restart from where the head is, never from the request
            try:
                if now >= self._retry:
                    pose, yaw = self._measured()
                    if pose is None:
                        self._retry = now + 0.5
                    else:
                        if f.latched: f._f.unlatch()  # the logged SafePoseFilter.unlatch would repeat every 0.5 s
                        f._seed(pose, yaw)
                        self._yaw = yaw
            except Exception as e:  # noqa: BLE001
                self._warn(now, "no measured pose to restart from (%s)", e)
                if not f.latched: f.reset()
            if now < self._retry:  # nobody knows where the head is: it stays there
                self.status, self._stuck = "unknown_pose", None
                if antennas is not None: self.robot.set_target(antennas=antennas)
                return None
        self._yaw = body_yaw = self._yaw if body_yaw is None else body_yaw
        try:
            head, body_yaw = f.step(head, body_yaw)
            self.status = f.last.get("hold") or "ok"
        except Exception as e:  # noqa: BLE001 (NoSafeOutput, or a filter error)
            head, err = None, e
            self.status = f.last.get("hold") or "error" if isinstance(e, NoSafeOutput) else "error"
        if head is None or f.last.get("cls") in ("held", "fallback"):
            self._stuck = now if self._stuck is None else self._stuck
            if now - self._stuck > 0.5:
                self._warn(now, "the head holds (%s)", err if head is None else "held" if self.status == "ok" else self.status)
        else:
            self._stuck = None
        if head is None:
            if antennas is not None: self.robot.set_target(antennas=antennas)
            return None
        if not f.latched: self._ok = now
        self.robot.set_target(head=head, antennas=antennas, body_yaw=body_yaw)
        return head, body_yaw


def guard(robot, rate_hz: float = 50.0) -> SafeShell:
    """Deprecated: the former name of ``SafeShell``."""
    warnings.warn("reachy_mini_safeshell.guard is now SafeShell", DeprecationWarning, stacklevel=2)
    return SafeShell(robot, rate_hz)


# ------------------------------------------------------------------------------------------- SDK helpers
def play(traj, mini=None, *, goto_start_s: float = 1.0, antennas: bool = True,
         safe_filter: SafePoseFilter | None = None) -> None:
    """Play a trajectory through the reachy_mini SDK: ``goto_target`` to the first frame in ``goto_start_s``
    seconds, then one ``set_target`` per frame at the trajectory's timestamps.

    ``safe_filter``: a SafePoseFilter the frames go through. An adjusted copy
    (``adjust``) is not filtered twice: its frames pass the filter as ``adjusted`` targets, and the filter
    continues from the last one afterwards. That holds only for a copy made with this filter's kind, geometry
    (and build), settings and package version, and unchanged since; any other is filtered like a live move, with
    a warning. ``mini``: a connected ``ReachyMini``; if None, one is opened (and closed)
    with the default settings. The pose approached first goes through the filter like any frame (no approach when
    it has nothing checked), but the SDK's interpolation to it is not filtered: start from a neutral pose. Through
    the filter, a move that starts on the shell (``waiting``) is kept clear of it: nothing shows that the head came there
    slowly. An adjusted
    copy plays as it is.
    """
    if mini is None:
        from reachy_mini import ReachyMini

        with ReachyMini() as m:
            return play(traj, m, goto_start_s=goto_start_s, antennas=antennas, safe_filter=safe_filter)
    tr = load(traj)
    # play what was verified: a copy, so that a later edit of a shared Trajectory is not sent
    tr = Trajectory(tr.name, tr.source, np.array(tr.t, float), np.array(tr.head, float),
                    np.array(tr.body_yaw, float), list(tr.antennas),
                    None if tr.missing is None else np.array(tr.missing, bool), dict(tr.meta))
    adjusted = False
    if safe_filter is not None and tr.meta.get("adjusted"):
        why = safe_filter._why_not_adjusted(tr)
        adjusted = why is None
        if why:
            log.warning("safeshell: %s: adjusted copy not trusted (%s): every frame goes "
                        "through the filter", tr.name, why)

    def ant(k):
        a = tr.antennas[k] if antennas and k < len(tr.antennas) else None
        return None if a is None else [float(a[0]), float(a[1])]

    def target(k):
        """What to send for frame k, or None when the filter has nothing checked."""
        head, by = tr.head[k], float(tr.body_yaw[k])
        if safe_filter is None:
            return head, by
        try:
            return safe_filter.step(head, by, tr.name, adjusted=adjusted)
        except NoSafeOutput:
            return None

    first = next((k for k in range(len(tr)) if tr.missing is None or not tr.missing[k]), None)
    if goto_start_s > 0 and first is not None and (start := target(first)) is not None:
        mini.goto_target(head=start[0], antennas=ant(first), duration=goto_start_s, body_yaw=start[1])
    t0 = time.monotonic()
    for k in range(len(tr)):
        if tr.missing is not None and tr.missing[k]:
            continue
        wait = t0 + float(tr.t[k]) - time.monotonic()
        if wait > 0:
            time.sleep(wait)
        if (out := target(k)) is None:
            continue  # keep the previous command
        mini.set_target(head=out[0], antennas=ant(k), body_yaw=out[1])
    return None


def to_dataset(traj, path=None, description: str | None = None) -> dict:
    """The emotions-dataset format (``time`` + ``set_target_data`` with head, antennas, body_yaw), as a dict;
    also written to ``path`` when given. Playable as a recorded move."""
    tr = load(traj)
    meta = getattr(tr, "meta", {})
    note = description or (f"{tr.name}, adjusted by reachy-mini-safeshell {meta.get('package_version', _version())} "
                           f"(filter {meta.get('filter')}, geometry {meta.get('geometry')})" if meta.get("adjusted")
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

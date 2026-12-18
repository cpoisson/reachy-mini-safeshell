"""Trajectory loaders: Pollen's emotions and dances libraries, and the 13 recorded runs.

Each loader returns a ``Trajectory`` of world head poses with the body yaw to send and the antennas.
The emotions dataset revision is pinned; set ``HF_HUB_OFFLINE=1`` to read it from the local cache.
"""

from __future__ import annotations

import json
import os
from functools import lru_cache
from dataclasses import dataclass, field

import numpy as np

EMO_REPO = "pollen-robotics/reachy-mini-emotions-library"
EMO_REV = "1e0cb80386adcd85b79bebe2e1c4fa7959a1a3f6"
DT = 0.02
LABELS = {"dying1": "HEAVY hit", "dance2": "hit", "dance3": "hit", "side_peekaboo": "slight hit", "fear1": "hit",
          "lonely1": "hit", "curious1": "no hit", "amazed1": "no hit", "downcast1": "no hit", "welcoming2": "no hit",
          "relief1": "no hit", "waiting": "no hit", "proud3": "no hit"}
KNOWN_HITS = {n for n, v in LABELS.items() if v != "no hit"}
DANCE_CYCLES = 4


@dataclass
class Trajectory:
    name: str
    source: str  # "emotions" | "dances" | "recorded_run" | "sdk"
    t: np.ndarray
    head: np.ndarray  # (n, 4, 4) world head poses
    body_yaw: np.ndarray  # (n,) body yaw to send [rad]
    antennas: list = field(default_factory=list)
    missing: np.ndarray | None = None  # frames with missing data (recorded runs)
    meta: dict = field(default_factory=dict)  # how it was made (reachy_mini_safeshell._core.api.protect)

    def __len__(self):
        return len(self.t)

    # the reachy_mini ``Move`` interface (``duration``, ``evaluate``), so a protected copy can replace the move an
    # app evaluates per tick (package addition, not in the study)
    @property
    def duration(self) -> float:
        return float(self.t[-1]) if len(self.t) else 0.0

    def evaluate(self, t: float):
        """(head pose 4x4, antennas (2,) or None, body yaw) at time t [s], interpolated between the frames (linear
        translation, geodesic rotation); held before the first and after the last frame."""
        from .frames import interpolate

        k = int(np.clip(np.searchsorted(self.t, t, side="right") - 1, 0, len(self.t) - 1))
        j = min(k + 1, len(self.t) - 1)
        span = float(self.t[j] - self.t[k])
        u = float(np.clip((t - self.t[k]) / span, 0.0, 1.0)) if span > 0 else 0.0
        head = interpolate(np.asarray(self.head[k], float), np.asarray(self.head[j], float), u)
        by = float(self.body_yaw[k] + u * (self.body_yaw[j] - self.body_yaw[k]))
        a0 = self.antennas[k] if k < len(self.antennas) else None
        a1 = self.antennas[j] if j < len(self.antennas) else None
        ant = None if a0 is None else np.asarray(a0, float) if a1 is None else (
            (1 - u) * np.asarray(a0, float) + u * np.asarray(a1, float))
        return head, ant, by


@lru_cache(maxsize=1)
def emotions_dir() -> str:
    d = os.environ.get("EMO_DIR")
    if d:
        return d
    from huggingface_hub import snapshot_download

    return snapshot_download(EMO_REPO, repo_type="dataset", revision=EMO_REV, allow_patterns=["*.json"])


def emotion_names() -> list[str]:
    import glob

    return sorted(os.path.basename(f)[:-5] for f in glob.glob(os.path.join(emotions_dir(), "*.json")))


def dance_names() -> list[str]:
    from reachy_mini_dances_library.collection.dance import AVAILABLE_MOVES

    return list(AVAILABLE_MOVES)


def load_emotion(name: str, dt: float = DT) -> Trajectory:
    """Dataset targets resampled at 1/dt (each sample takes the next recorded keyframe), as in the study."""
    d = json.load(open(os.path.join(emotions_dir(), name + ".json")))
    t0 = np.array(d["time"])
    ts = np.arange(t0[0], t0[-1], dt)
    idx = np.clip(np.searchsorted(t0, ts), 0, len(t0) - 1)
    st = [d["set_target_data"][i] for i in idx]
    return Trajectory(name, "emotions", ts - ts[0], np.array([s["head"] for s in st], dtype=float),
                      np.array([s.get("body_yaw", 0.0) for s in st], dtype=float),
                      [s.get("antennas") for s in st])


def load_dance(name: str, dt: float = DT, cycles: int = DANCE_CYCLES) -> Trajectory:
    from reachy_mini_dances_library.dance_move import DanceMove

    mv = DanceMove(name)
    ts = np.arange(0, mv.duration * cycles, dt)
    ev = [mv.evaluate(t) for t in ts]
    return Trajectory(name, "dances", ts, np.array([e[0] for e in ev], dtype=float),
                      np.array([float(e[2]) for e in ev]), [np.asarray(e[1]).tolist() for e in ev])


def load_move(name: str, dt: float = DT) -> Trajectory:
    """``emo:<name>``, ``dance:<name>`` or a bare name (emotions first, then dances)."""
    if name.startswith("emo:"):
        return load_emotion(name[4:], dt)
    if name.startswith("dance:"):
        return load_dance(name[6:], dt)
    if os.path.exists(os.path.join(emotions_dir(), name + ".json")):
        return load_emotion(name, dt)
    return load_dance(name, dt)


def target_body_yaw(frame: dict) -> float:
    """Commanded body yaw of a recorded frame: target_body_yaw when logged, else target_head_joints[0]
    (the first IK output, joint yaw_body), else NaN. The measured body yaw is never substituted."""
    if frame.get("target_body_yaw") is not None:
        return float(frame["target_body_yaw"])
    j = frame.get("target_head_joints")
    return float(j[0]) if j else float("nan")


def load_recorded_run(name: str, run_dir: str = "data/played_2026-12-16") -> Trajectory:
    """Commanded targets of a recorded run, with the reconstructed body yaw. Missing frames are flagged."""
    from .frames import pose_from_xyzrpy

    fr = json.load(open(os.path.join(run_dir, name + ".json")))
    t = np.array([d["t"] - fr[0]["t"] for d in fr])
    by = np.array([target_body_yaw(d) for d in fr])
    miss = ~np.isfinite(by) | np.array([d.get("target_head_pose") is None for d in fr])
    head = np.array([pose_from_xyzrpy(*[d["target_head_pose"][k] for k in ("x", "y", "z", "roll", "pitch", "yaw")])
                     if d.get("target_head_pose") else np.full((4, 4), np.nan) for d in fr])
    ant = [d.get("target_antennas_position") or d.get("antennas_position") for d in fr]
    return Trajectory(name, "recorded_run", t, head, by, ant, miss)


def sdk_sleep_trajectory(duration: float = 2.0, dt: float = DT) -> Trajectory:
    """The SDK's goto_sleep head motion: neutral to SLEEP_HEAD_POSE, min-jerk over 2 s (body yaw 0)."""
    from reachy_mini.reachy_mini import SLEEP_HEAD_POSE
    from reachy_mini.utils.interpolation import linear_pose_interpolation

    ts = np.arange(0, duration + 1e-9, dt)
    u = ts / duration
    s = 10 * u**3 - 15 * u**4 + 6 * u**5
    head = np.array([linear_pose_interpolation(np.eye(4), SLEEP_HEAD_POSE, float(k)) for k in s])
    return Trajectory("sleep", "sdk", ts, head, np.zeros(len(ts)), [None] * len(ts))

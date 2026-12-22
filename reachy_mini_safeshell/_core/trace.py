"""Filter trace: ``SAFESHELL_TRACE=<path>`` makes every ``SafePoseFilter`` write one JSON line per ``step``.

Off by default; when off, ``step`` only tests one attribute. When on, the control loop never does file I/O and
never blocks: ``step`` appends a tuple of raw values to a bounded deque, and a writer thread formats, writes and
flushes them every ``FLUSH_S``. A full deque drops the record (counted, written as a ``dropped`` line). A trace
failure (open, write, formatting) is logged once and disables the trace; it is never raised to the app.

One file per process, truncated when the first filter opens it; every filter of the process writes to it with its
own id ``f``. Lines (``k`` is the kind; times: ``t`` monotonic [s], ``w`` wall clock [s since the epoch]):

* ``header``: schema, package and reachy_mini versions, filter, geometry and its sha256, rate_hz, mode, pid;
* ``step``: tag, protected, requested and sent pose (x, y, z [mm], roll, pitch, yaw [deg], extrinsic xyz) and body
  yaw [deg], the change (``d_mm``, ``d_deg``, ``d_by_deg``), class, slack [mm], flags, latched, the step's
  duration ``ms`` and the period since the previous step ``per`` [ms]; ``sent`` is null when nothing was sent
  (``NoSafeOutput``);
* ``reset`` (``measured``: seeded from a measured pose; ``why``), ``unlatch``;
* ``dropped`` (``total`` records dropped so far).
"""

from __future__ import annotations

import atexit
import collections
import itertools
import json
import logging
import math
import os
import threading
import time

import numpy as np

SCHEMA = "safeshell-trace/1"
ENV = "SAFESHELL_TRACE"
QUEUE_MAX = 4096  # records waiting for the writer (about a minute at 60 Hz) before new ones are dropped
FLUSH_S = 0.1  # the writer drains and flushes this often: follow the file live, lose at most this on a kill

log = logging.getLogger("reachy_mini_safeshell")

_tracers: dict[str, Tracer] = {}
_lock = threading.Lock()
_ids = itertools.count(1)


def from_env() -> Tracer | None:
    """The process's tracer for ``SAFESHELL_TRACE``, or None when unset. Never raises."""
    path = os.environ.get(ENV)
    if not path:
        return None
    try:
        with _lock:
            tr = _tracers.get(path)
            if tr is None:
                tr = _tracers[path] = Tracer(path)
            return tr
    except Exception as e:  # noqa: BLE001 - tracing never breaks the app
        log.warning("safeshell: trace disabled (%s): %s", path, e)
        return None


def new_id() -> int:
    return next(_ids)


def _xyzrpy(T) -> list:
    R = T[:3, :3]
    p = -math.asin(max(-1.0, min(1.0, float(R[2, 0]))))
    r = math.atan2(float(R[2, 1]), float(R[2, 2]))
    y = math.atan2(float(R[1, 0]), float(R[0, 0]))
    return [round(float(T[0, 3]) * 1e3, 3), round(float(T[1, 3]) * 1e3, 3), round(float(T[2, 3]) * 1e3, 3),
            round(math.degrees(r), 3), round(math.degrees(p), 3), round(math.degrees(y), 3)]


def _delta(a, b) -> tuple[float, float]:
    """(translation [mm], rotation angle [deg]) between two poses."""
    dl = float(np.linalg.norm(a[:3, 3] - b[:3, 3])) * 1e3
    R = a[:3, :3].T @ b[:3, :3]
    s = math.hypot(R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]) / 2.0
    return dl, math.degrees(math.atan2(s, (float(np.trace(R)) - 1.0) / 2.0))


class Tracer:
    """A bounded queue and its writer thread for one trace file."""

    def __init__(self, path: str):
        self.path = path
        self.q: collections.deque = collections.deque()
        self.dropped = 0
        self.failed = False
        self._written_dropped = 0
        self._stop = threading.Event()
        self._fh = None
        self._th = threading.Thread(target=self._run, name="safeshell-trace", daemon=True)
        self._th.start()
        atexit.register(self.close)

    # ---- control loop side: no I/O, no lock, no exception
    def put(self, rec: tuple) -> None:
        if self.failed or len(self.q) >= QUEUE_MAX:
            self.dropped += 1
            return
        self.q.append(rec)

    # ---- writer thread
    def _fail(self, e: BaseException) -> None:
        if not self.failed:
            self.failed = True
            log.warning("safeshell: trace disabled (%s): %s: %s", self.path, type(e).__name__, e)
        self.q.clear()

    def _run(self) -> None:
        try:
            self._fh = open(self.path, "w", buffering=1 << 16, encoding="utf-8")  # noqa: SIM115
        except Exception as e:  # noqa: BLE001
            self._fail(e)
            return
        while True:
            stop = self._stop.wait(FLUSH_S)
            if not self._drain():
                return
            if stop:
                return

    def _drain(self) -> bool:
        try:
            lines = []
            while self.q:
                lines.append(_format(self.q.popleft()))
            if self.dropped != self._written_dropped:
                self._written_dropped = self.dropped
                lines.append(json.dumps(dict(k="dropped", w=time.time(), total=self.dropped)))
            if lines:
                self._fh.write("\n".join(lines) + "\n")
                self._fh.flush()
            return True
        except Exception as e:  # noqa: BLE001
            self._fail(e)
            return False

    def close(self, timeout: float = 1.0) -> None:
        """Write what is queued and close (at exit). Never raises."""
        try:
            self._stop.set()
            self._th.join(timeout)
            if self._fh is not None and not self._th.is_alive():
                self._fh.close()
        except Exception:  # noqa: BLE001
            pass


def _format(rec: tuple) -> str:
    kind = rec[0]
    if kind == "step":
        (_, f, t, w, tag, prot, req, req_by, sent, sent_by, cls, slack, flags, latched, ms, per) = rec
        d = dict(k="step", f=f, t=round(t, 6), w=round(w, 6), tag=tag, prot=prot, req=_xyzrpy(req),
                 req_by=round(math.degrees(req_by), 3), sent=None, sent_by=None, d_mm=None, d_deg=None, d_by_deg=None,
                 cls=cls, slack=None if slack is None or not math.isfinite(slack) else round(slack, 3),
                 flags=flags, latched=latched, ms=round(ms, 4), per=None if per is None else round(per, 3))
        if sent is not None:
            dl, da = _delta(req, sent)
            d.update(sent=_xyzrpy(sent), sent_by=round(math.degrees(sent_by), 3), d_mm=round(dl, 3),
                     d_deg=round(da, 3), d_by_deg=round(abs(math.degrees(sent_by - req_by)), 3))
        return json.dumps(d)
    return json.dumps(rec[1])


def header(f: int, **kw) -> dict:
    from importlib import metadata

    def ver(name):
        try:
            return metadata.version(name)
        except Exception:  # noqa: BLE001
            return None

    return dict(k="header", schema=SCHEMA, f=f, t=time.monotonic(), w=time.time(), pid=os.getpid(),
                package=ver("reachy-mini-safeshell"), reachy_mini=ver("reachy_mini"), **kw)

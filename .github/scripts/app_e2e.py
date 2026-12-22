"""App end-to-end test of an installed reachy-mini-safeshell against Pollen's simulated daemon (#4). No robot.

    python app_e2e.py

Starts Pollen's daemon in mockup-sim mode (no physics, no MuJoCo) on a free localhost port, refuses to send any
target unless that daemon reports the mockup backend under this test's own robot name, then runs a small app over
the real SDK client: ``protect("dying1")`` and ``play``; live targets through ``guard(mini, rate_hz=50)`` at 50 Hz,
some well inside the shell; a ``goto_target``; live targets again. It samples what the daemon holds as targets and
reports as measured, and checks them. Run it from a directory outside the repository so the installed package is
imported. Exit 0: all checks passed; 1: a check failed; 2: the setup failed.

The mockup backend applies each target at its next 50 Hz tick (IK, then FK of the same joints): its measured pose is
the target, one tick late. The measured poses prove the plumbing, not the motors' tracking.
"""

from __future__ import annotations

import http.client
import json
import math
import os
import shutil
import signal
import socket
import subprocess
import sys
import tempfile
import threading
import time
from importlib.metadata import version

import numpy as np

import reachy_mini_safeshell as safeshell

NAME = "safeshell-e2e-sim"  # this test's daemon; the client only accepts a daemon with this name
RATE_HZ = 50.0
DT = 1.0 / RATE_HZ
failures: list[str] = []


def expect(ok, what: str) -> bool:
    print(("  ok    " if ok else "  FAIL  ") + what, flush=True)
    if not ok:
        failures.append(what)
    return bool(ok)


def setup_error(msg: str) -> None:
    print(f"SETUP ERROR: {msg}", flush=True)
    raise SystemExit(2)


# ------------------------------------------------------------------------------------------- the daemon
def free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def listening(port: int) -> bool:
    with socket.socket() as s:
        s.settimeout(0.2)
        return s.connect_ex(("127.0.0.1", port)) == 0


def http_json(port: int, path: str, timeout: float = 2.0) -> dict:
    c = http.client.HTTPConnection("127.0.0.1", port, timeout=timeout)
    try:
        c.request("GET", path)
        r = c.getresponse()
        body = r.read()
        if r.status != 200:
            raise ConnectionError(f"{path}: HTTP {r.status}")
        return json.loads(body)
    finally:
        c.close()


def require_mockup(status: dict, where: str) -> None:
    """Refuse anything but this test's mockup-sim daemon: no target is sent before this passes."""
    st = status if isinstance(status, dict) else status.model_dump(mode="json")
    backend = st.get("backend_status") or {}
    why = [k for k, ok in (("robot_name", st.get("robot_name") == NAME),
                           ("mockup_sim_enabled", st.get("mockup_sim_enabled") is True),
                           ("simulation_enabled", not st.get("simulation_enabled")),
                           ("wireless_version", not st.get("wireless_version")),
                           ("state", st.get("state") == "running"),
                           # the real robot's backend status carries these; the mockup's does not
                           ("backend_status", backend and not ({"last_alive", "control_loop_stats"} & set(backend))))
           if not ok]
    if why:
        setup_error(f"{where}: not this test's mockup-sim daemon ({', '.join(why)}): {st}")


def start_daemon(home: str):
    port = free_port()
    if listening(port):
        setup_error(f"port {port} is already in use")
    env = dict(os.environ, HOME=home, XDG_CONFIG_HOME=os.path.join(home, ".config"),
               XDG_CACHE_HOME=os.path.join(home, ".cache"), REACHY_MINI_TELEMETRY="0", DO_NOT_TRACK="1",
               HF_HUB_OFFLINE="1")
    exe = shutil.which("reachy-mini-daemon", path=os.path.dirname(sys.executable))
    if exe is None:
        setup_error("reachy-mini-daemon not found next to this Python")
    cmd = [exe, "--mockup-sim", "--headless", "--no-media", "--no-nfc", "--no-wake-up-on-start",
           "--no-goto-sleep-on-stop", "--no-preload-datasets", "--dataset-update-interval", "0",
           "--fastapi-host", "127.0.0.1", "--fastapi-port", str(port), "--robot-name", NAME]
    log = open(os.path.join(home, "daemon.log"), "w")
    proc = subprocess.Popen(cmd, env=env, cwd=home, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    deadline, last = time.monotonic() + 90.0, None
    while time.monotonic() < deadline:  # readiness: the daemon answers and its backend is running
        if proc.poll() is not None:
            stop_daemon(proc, home)
            setup_error(f"the daemon exited ({proc.returncode})")
        try:
            last = http_json(port, "/api/daemon/status")
            if last.get("state") == "running" and last.get("backend_status"):
                break
        except (OSError, ConnectionError, ValueError):
            pass
        time.sleep(0.1)
    else:
        stop_daemon(proc, home)
        setup_error(f"the daemon was not ready in 90 s: {last}")
    require_mockup(last, "daemon status (HTTP)")
    print(f"daemon: reachy_mini {last.get('version')} mockup-sim, pid {proc.pid}, 127.0.0.1:{port}", flush=True)
    return proc, port


def stop_daemon(proc, home: str) -> None:
    if proc.poll() is None:
        os.killpg(proc.pid, signal.SIGINT)
        try:
            proc.wait(20)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid, signal.SIGKILL)
            proc.wait(10)
    if failures or proc.returncode not in (0, -signal.SIGINT):
        print("---- daemon log (tail) ----")
        with open(os.path.join(home, "daemon.log")) as f:
            print("".join(f.readlines()[-40:]))


class Sampler(threading.Thread):
    """Polls the daemon's state as fast as it answers: the targets it holds and the pose it reports as measured."""

    Q = ("/api/state/full?with_target_head_pose=true&with_target_body_yaw=true&with_target_antenna_positions=true"
         "&with_head_joints=true&use_pose_matrix=true")

    def __init__(self, port: int):
        super().__init__(daemon=True)
        self.port, self.samples, self.stop_ev, self.errors = port, [], threading.Event(), 0

    def run(self):
        c = http.client.HTTPConnection("127.0.0.1", self.port, timeout=2.0)
        while not self.stop_ev.is_set():
            try:
                c.request("GET", self.Q)
                d = json.loads(c.getresponse().read())
                self.samples.append((time.monotonic(), d))
            except (OSError, http.client.HTTPException, ValueError):
                self.errors += 1
                c.close()
                c = http.client.HTTPConnection("127.0.0.1", self.port, timeout=2.0)
            time.sleep(0.002)
        c.close()

    def window(self, t0, t1):
        return [(t, d) for t, d in self.samples if t0 <= t <= t1]


# ------------------------------------------------------------------------------------------- the app
def pose(x=0.0, y=0.0, z=0.0, roll=0.0, pitch=0.0, yaw=0.0):
    from reachy_mini.utils import create_head_pose

    return create_head_pose(x, y, z, roll, pitch, yaw, mm=True, degrees=True)


def blend(a, b, u):
    """Pose between a and b (xyz mm, rpy deg tuples), smooth in u."""
    u = 0.5 - 0.5 * math.cos(math.pi * min(max(u, 0.0), 1.0))
    return tuple(p + u * (q - p) for p, q in zip(a, b))


DEEP_A = (0.0, 0.0, -25.0, 0.0, -30.0, 0.0)  # well inside the shell (check: hits the model)
DEEP_B = (0.0, 0.0, -20.0, 20.0, 15.0, 0.0)


def ordinary(t):
    """A clear, moving pose and body yaw (looking around)."""
    return (0.0, 0.0, 3.0 * math.sin(1.3 * t), 4.0 * math.sin(0.9 * t), 5.0 * math.sin(0.7 * t),
            15.0 * math.sin(1.1 * t)), 0.15 * math.sin(0.5 * t)


def live1(t):
    """(segment, pose tuple, body yaw) of the first live phase, 10 s."""
    if t < 2.0:
        return "ordinary", *ordinary(t)
    if t < 5.0:  # smooth dive deep into the shell, hold, back
        u = (t - 2.0) / 1.0 if t < 3.0 else 1.0 if t < 4.0 else 1.0 - (t - 4.0)
        return "dive", blend(ordinary(2.0)[0], DEEP_A, u), 0.0
    if t < 7.0:
        return "ordinary", *ordinary(t)
    if t < 8.5:  # a teleoperation jump into the shell and back
        return "jump", DEEP_B, 0.0
    return "ordinary", *ordinary(t)


GOTO_C = (0.0, 0.0, 5.0, 0.0, 0.0, 20.0)


def live2(t):
    """Second live phase, 4 s, right after a goto to GOTO_C: starts inside the shell."""
    if t < 1.5:
        return "inside", DEEP_A, 0.0
    return "ordinary", *ordinary(t)


def antennas(t):
    return [0.4 * math.sin(2.0 * t), -0.4 * math.sin(2.0 * t)]


def run_live(g, script, seconds):
    """The app's 50 Hz loop: one guard.set_target per tick. Returns the ticks."""
    ticks, n = [], int(round(seconds * RATE_HZ))
    t0 = time.monotonic()
    for k in range(n):
        wait = t0 + k * DT - time.monotonic()
        if wait > 0:
            time.sleep(wait)
        t = k * DT
        seg, p, by = script(t)
        head, ant = pose(*p), antennas(t)
        a = time.monotonic()
        sent = g.set_target(head, ant, by)
        b = time.monotonic()
        ticks.append(dict(k=k, t=a, seg=seg, head=head, by=by, ant=ant, sent=sent, call_s=b - a))
    return ticks


# ------------------------------------------------------------------------------------------- the checks
def m4(d):
    return np.asarray(d["m"], float).reshape(4, 4)


def traj(name, heads, yaws):
    n = len(heads)
    return safeshell.Trajectory(name, "sdk", np.arange(n) * DT, np.asarray(heads, float).reshape(n, 4, 4),
                                np.asarray(yaws, float), [])


def received(samples):
    """Distinct consecutive targets the daemon held: (head, body yaw, antennas)."""
    out = []
    for d in samples:
        if d.get("target_head_pose") is None:
            continue
        h, by = m4(d["target_head_pose"]), d.get("target_body_yaw")
        an = d.get("target_antennas_position")
        if not out or not (np.array_equal(out[-1][0], h) and out[-1][1] == by and out[-1][2] == an):
            out.append((h, by, an))
    return out


def consistent(w):
    """Drop torn reads: the mockup sets its joints, then computes the pose (FK) later in the same tick, so a read in
    between pairs new joints with the old pose. Such a sample changed only one of the two since the previous one."""
    out = [w[0]] if w else []
    for (_, a), (t, b) in zip(w, w[1:]):
        if (a["head_pose"] != b["head_pose"]) == (a["head_joints"] != b["head_joints"]):
            out.append((t, b))
    return out


def measured(samples):
    return [(m4(d["head_pose"]), float(d["head_joints"][0]), np.asarray(d["head_joints"][1:], float))
            for d in samples]


def echo(label, w):
    """How far the measured pose is from the last targets the daemon held (this sample's and the three before): the
    mockup's measured pose is the target, one or two ticks late (its 50 Hz loop is not in step with the app's),
    through IK and an iterative FK."""
    d, last = [], []
    for _, s in w:
        if s.get("target_head_pose") is None:
            continue
        t = m4(s["target_head_pose"])
        if not last or not np.array_equal(t, last[-1]):
            last = (last + [t])[-4:]
        h = m4(s["head_pose"])
        d.append(min(1e3 * float(np.linalg.norm(h[:3, 3] - x[:3, 3])) for x in last))
    if d:
        print(f"  {label}: measured pose vs held target: median {np.median(d):.2f} mm, max {np.max(d):.2f} mm")


def head_check(label, heads, yaws):
    v = safeshell.check(traj(label, heads, yaws))
    expect(v.plain_verdict != "hits the model",
           f"{label}: head clear of the shell (check: {v.plain_verdict}, min clearance {v.min_clearance_mm:.1f} mm, "
           f"{len(heads)} poses)")
    return v


def same(a, b) -> bool:
    """The same pose up to float rounding (the filter's frame round trip changes the last bit)."""
    return np.allclose(a, b, rtol=0.0, atol=1e-9)


def body_poses(heads, yaws):
    from reachy_mini_safeshell._core.frames import world_to_body

    return np.ascontiguousarray([world_to_body(h, float(by)) for h, by in zip(heads, yaws)])


def rod_predicted(label, rodf, heads, yaws):
    """Rods as the package judges a commanded 50 Hz sequence: its tracking model predicts the measured motion
    (lag, overshoot) and each rod's centre-line distance to the rim band must keep the rod rule (rod_requirement:
    0 mm static plus up to 8 mm with the rod's approach speed), without the filter's 0.3 mm margin."""
    p = rodf.predict_move(body_poses(heads, yaws))
    c, v = np.asarray(p["rod_c"], float), np.asarray(p["rod_v"], float)
    req = np.asarray([rodf.rod_requirement([float(x) for x in r]) for r in v])
    expect(np.nanmin(c - req) >= 0.0, f"{label}: rods keep the rod rule on the package's prediction (min centre-line "
           f"distance {np.nanmin(c):.1f} mm, min slack {np.nanmin(c - req):.1f} mm, {len(heads)} targets)")


def rod_check(label, rodf, meas):
    """Rods on the measured poses: each rod's centre-line distance to the rim band (the filter's rod measure), from
    the measured pose and joints, stays >= 0. The speed part of the rod rule is printed, not asserted: the mockup
    moves at the commanded speed, without the motors' lag the rule was calibrated with."""
    from reachy_mini_safeshell._core.frames import world_to_body

    ts, cs = [], []
    for (t, (h, by, q6)) in meas:
        c = rodf.rod_centres(world_to_body(h, by), [float(x) for x in q6])
        if c is not None:
            ts.append(t)
            cs.append(c)
    if not cs:
        expect(False, f"{label}: rods measured")
        return
    ts, cs = np.asarray(ts), np.asarray(cs)
    worst = np.inf
    for i in range(len(ts)):
        j = int(np.searchsorted(ts, ts[i] - 0.1))
        v = np.maximum((cs[j] - cs[i]) / max(ts[i] - ts[j], 1e-3), 0.0) if j < i else np.zeros(6)
        worst = min(worst, float(np.min(cs[i] - np.asarray(rodf.rod_requirement([float(x) for x in v])))))
    expect(cs.min() >= 0.0, f"{label}: rods clear of the rim band (min centre-line distance {cs.min():.1f} mm, "
           f"{len(cs)} measured poses; rod rule at the echoed speed, not asserted: min slack {worst:.1f} mm)")


def main() -> int:
    from reachy_mini import ReachyMini

    from reachy_mini_safeshell._core.check import checker

    print(f"reachy-mini-safeshell {safeshell.__version__} ({safeshell.__file__}), reachy_mini {version('reachy_mini')}")
    if "site-packages" not in safeshell.__file__ and "dist-packages" not in safeshell.__file__:
        setup_error("not the installed package: run from outside the repository")
    t_start = time.monotonic()
    # the app's preparation, before the robot: unprotected and protected move
    raw = safeshell.check("dying1")
    expect(raw.plain_verdict == "hits the model", f"unprotected dying1 hits the model ({raw.min_clearance_mm:.1f} mm)")
    tr = safeshell.protect("dying1")
    expect(tr.meta.get("frames_modified", 0) > 0, f"protect changed dying1 ({tr.meta.get('frames_modified')} frames)")

    home = tempfile.mkdtemp(prefix="safeshell-e2e-")
    proc, port = start_daemon(home)
    sampler = Sampler(port)
    marks: dict[str, tuple[float, float]] = {}
    try:
        with ReachyMini(robot_name=NAME, port=port, connection_mode="localhost_only", media_backend="no_media",
                        timeout=10.0) as mini:
            if mini.client.host not in ("localhost", "127.0.0.1") or mini.connection_mode != "localhost_only":
                setup_error(f"the client is not on localhost: {mini.client.host} {mini.connection_mode}")
            require_mockup(mini.client.get_status(timeout=5.0), "daemon status (SDK client)")
            # count the guard's restarts from the measured pose: it reads the measured pose only to restart
            reads = []
            orig_pose = mini.get_current_head_pose
            mini.get_current_head_pose = lambda: (reads.append(time.monotonic()), orig_pose())[1]

            sampler.start()
            g = safeshell.guard(mini, rate_hz=RATE_HZ)  # once, before the loop
            expect(g.active, "guard is active (SafeShell loaded)")

            mini.goto_target(head=tr.head[0], antennas=tr.antennas[0] if tr.antennas else None, duration=1.0,
                             body_yaw=float(tr.body_yaw[0]))
            a = time.monotonic()
            safeshell.play(tr, mini)
            marks["play"] = (a + 0.05, time.monotonic())

            a = time.monotonic()
            ticks1 = run_live(g, live1, 10.0)
            marks["live1"] = (a, time.monotonic())

            mini.goto_target(head=pose(*GOTO_C), duration=1.0, body_yaw=0.0)  # unfiltered, longer than 0.5 s
            measured_c = orig_pose()

            a = time.monotonic()
            ticks2 = run_live(g, live2, 4.0)
            marks["live2"] = (a, time.monotonic())
            time.sleep(0.1)  # the last target's measured pose (two mockup ticks)
            marks["live2"] = (marks["live2"][0], time.monotonic())
            require_mockup(mini.client.get_status(timeout=5.0), "daemon status at the end")
    finally:
        sampler.stop_ev.set()
        if sampler.is_alive():
            sampler.join(5)
        stop_daemon(proc, home)
    print(f"daemon stopped ({proc.returncode}); {len(sampler.samples)} daemon samples "
          f"({len(sampler.samples) / max(sampler.samples[-1][0] - sampler.samples[0][0], 1e-3):.0f}/s), "
          f"{sampler.errors} errors", flush=True)

    rodf = safeshell.SafePoseFilter()._f  # the package's rod measure (private: no public rod API)
    ck, _ = checker()  # check's per-frame clearance, to find the inputs that hit

    print("\nplay(protect('dying1'))")
    w = sampler.window(*marks["play"])
    rec = received([d for _, d in w])
    w = consistent(w)
    echo("play", w)
    # play's goto_target to the first frame starts from the measured pose, which the mockup's FK puts a fraction of
    # a millimetre off the target: those interpolated targets lie within 1 mm of the first frame
    frame = [any(same(h, f) for f in tr.head) for h, _, _ in rec]
    approach = [1e3 * float(np.abs(h[:3, 3] - tr.head[0][:3, 3]).max()) < 1.0 for h, _, _ in rec]
    expect(all(f or a for f, a in zip(frame, approach)) and sum(frame) > 0.9 * len(tr),
           f"the daemon held only frames of the protected copy ({sum(frame)} distinct frames of {len(tr)}) and "
           f"play's approach to its first frame ({sum(a and not f for f, a in zip(frame, approach))} targets)")
    head_check("play, received targets", [h for h, _, _ in rec], [by or 0.0 for _, by, _ in rec])
    meas = measured([d for _, d in w])
    head_check("play, measured poses", [h for h, _, _ in meas], [by for _, by, _ in meas])
    rod_check("play, measured", rodf, [(t, m) for (t, _), m in zip(w, meas)])
    rod_predicted("play, protected copy", rodf, tr.head, tr.body_yaw)

    for name, ticks in (("live1", ticks1), ("live2", ticks2)):
        print(f"\nguard, {name}")
        heads_in = [k["head"] for k in ticks]
        v_in = safeshell.check(traj(f"{name} input", heads_in, [k["by"] for k in ticks]))
        expect(v_in.plain_verdict == "hits the model",
               f"the unprotected input would hit ({v_in.min_clearance_mm:.1f} mm)")
        cl = np.asarray(ck.resolve(np.ascontiguousarray(heads_in, float), [float(k["by"]) for k in ticks])[0])
        hit = [k for k, c in zip(ticks, cl) if c < 0]
        changed = [k for k in hit if k["sent"] is None or not same(k["sent"][0], k["head"])]
        expect(hit and len(changed) == len(hit), f"guard changed every input that hits ({len(changed)}/{len(hit)})")
        sent = [k for k in ticks if k["sent"] is not None]
        expect(len(sent) >= 0.9 * len(ticks), f"a head was sent on {len(sent)}/{len(ticks)} ticks")
        head_check(f"{name}, sent by guard", [k["sent"][0] for k in sent], [k["sent"][1] for k in sent])

        w = sampler.window(*marks[name])
        rec = received([d for _, d in w])
        w = consistent(w)
        echo(name, w)
        rec_live = [r for r in rec if any(np.array_equal(r[0], k["sent"][0]) for k in sent)]
        expect(len(rec_live) >= 0.5 * len(sent),
               f"the daemon received the guard's poses ({len(rec_live)} distinct seen of {len(sent)} sent)")
        bad = [r for r in rec if any(same(r[0], k["head"]) for k in hit)]
        expect(not bad, f"no unprotected pose that hits reached the daemon ({len(bad)})")
        head_check(f"{name}, received targets", [h for h, _, _ in rec_live], [by or 0.0 for _, by, _ in rec_live])
        ants = [r[2] for r in rec_live]
        expect(all(any(a == k["ant"] for k in ticks) for a in ants),
               f"antennas reached the daemon unchanged ({len(ants)} targets)")
        meas = measured([d for _, d in w])
        head_check(f"{name}, measured poses", [h for h, _, _ in meas], [by for _, by, _ in meas])
        rod_check(f"{name}, measured", rodf, [(t, m) for (t, _), m in zip(w, meas)])
        held, last = [], None  # what the daemon held per tick: the last head sent
        for k in ticks:
            last = k["sent"] or last
            if last is not None:
                held.append(last)
        rod_predicted(f"{name}, sent by guard", rodf, [h for h, _ in held], [by for _, by in held])

        # ordinary targets pass unchanged once the output has caught up with them (after a restart from the measured
        # pose or a return from the shell, the filter limits the speed): the last second of each ordinary stretch
        segs, cur = [], None
        for k in ticks:
            if cur is None or k["seg"] != cur[0]:
                cur = (k["seg"], [])
                segs.append(cur)
            cur[1].append(k)
        for seg, ks in segs:
            if seg != "ordinary":
                continue
            ok = [k for k in ks if k["sent"] is not None and same(k["sent"][0], k["head"])
                  and abs(k["sent"][1] - k["by"]) < 1e-12]
            chk = ks[-int(RATE_HZ):]
            n = sum(1 for k in chk if k in ok)
            expect(n == len(chk), f"ordinary targets pass unchanged (stretch from t={ks[0]['k'] * DT:.1f} s: last 1 s "
                   f"{n}/{len(chk)}, whole stretch {len(ok)}/{len(ks)})")

        dt = np.diff([k["t"] for k in ticks]) * 1e3
        calls = np.asarray([k["call_s"] for k in ticks]) * 1e3
        print(f"  timing: period {dt.mean():.2f} ms mean, p95 {np.percentile(dt, 95):.2f}, max {dt.max():.2f}; "
              f"guard.set_target {np.median(calls):.2f} ms median, p95 {np.percentile(calls, 95):.2f}, "
              f"max {calls.max():.2f}")
        expect(dt.mean() < 2 * DT * 1e3, f"the loop ran at {1e3 / dt.mean():.1f} Hz (fails only below 25 Hz)")

    print("\nrestart from the measured pose")
    expect(len(reads) == 2 and marks["live1"][0] <= reads[0] <= marks["live1"][1]
           and marks["live2"][0] <= reads[1] <= marks["live2"][1],
           f"guard read the measured pose once at the start of each live phase ({len(reads)} reads)")
    first = ticks2[0]["sent"]
    if expect(first is not None, "after the goto, guard sent a head on the first tick (target inside the shell)"):
        d_mm = 1e3 * float(np.linalg.norm(first[0][:3, 3] - measured_c[:3, 3]))
        d_in = 1e3 * float(np.linalg.norm(first[0][:3, 3] - ticks2[0]["head"][:3, 3]))
        expect(d_mm < d_in, f"it starts from the measured pose ({d_mm:.1f} mm from it, {d_in:.1f} mm from the target)")

    print(f"\n{'FAILED: ' + str(len(failures)) + ' check(s)' if failures else 'app e2e OK'} "
          f"in {time.monotonic() - t_start:.0f} s")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())

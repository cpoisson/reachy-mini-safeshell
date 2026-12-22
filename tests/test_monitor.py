"""Filter trace (SAFESHELL_TRACE) and safeshell-monitor: a fake daemon state stream, synthetic and real traces."""

import json
import logging
import os
import signal
import subprocess
import sys
import threading
import time
import urllib.request
from datetime import datetime, timezone

import numpy as np
import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
os.environ.setdefault("HF_HUB_OFFLINE", "1")

import reachy_mini_safeshell as safeshell  # noqa: E402
from reachy_mini_safeshell._core import monitor as M  # noqa: E402
from reachy_mini_safeshell._core import trace  # noqa: E402
from reachy_mini_safeshell._core.frames import pose_from_xyzrpy  # noqa: E402

INSIDE = pose_from_xyzrpy(0.0, 0.0, -0.03, 0.0, np.radians(25), 0.0)  # about 9.6 mm into the shell model


@pytest.fixture
def traced(tmp_path, monkeypatch):
    path = tmp_path / "trace.jsonl"
    monkeypatch.setenv(trace.ENV, str(path))
    trace._tracers.clear()
    yield path
    for t in trace._tracers.values():
        t.close()
    trace._tracers.clear()


def _records(path):
    return [json.loads(line) for line in path.read_text().splitlines()]


def _close(f):
    f._trace.close()


def _move(name):
    from reachy_mini_safeshell._core.moves import load_move

    try:
        return load_move(name)
    except Exception:  # noqa: BLE001
        pytest.skip("emotions dataset not available")


# --------------------------------------------------------------------------------------------- trace
def test_trace_is_off_by_default(monkeypatch):
    monkeypatch.delenv(trace.ENV, raising=False)
    assert safeshell.SafePoseFilter()._trace is None


def test_trace_records_steps_events_and_no_safe_output(traced):
    f = safeshell.SafePoseFilter(rate_hz=60)
    f.step(np.eye(4), 0.0, "curious1")
    f.step(pose_from_xyzrpy(0.0, 0.0, 0.005, 0.0, 0.1, 0.0), 0.0, "curious1", protected=True)
    f.step(np.eye(4), 0.0, "curious1")
    f.reset()
    f._f.set_budget(1e-9, 600)  # every tick overruns its deadline: holds, then latches, then NoSafeOutput
    for _ in range(5):
        try:
            f.step(np.eye(4), 0.0, "x")
        except safeshell.NoSafeOutput:
            pass
    f.unlatch()
    _close(f)
    recs = _records(traced)
    h = recs[0]
    assert h["k"] == "header" and h["schema"] == trace.SCHEMA and h["rate_hz"] == 60.0 and h["filter"] == "v2"
    assert h["geometry"] == "rim60" and len(h["geometry_sha256"]) == 64 and h["reachy_mini"]
    steps = [r for r in recs if r["k"] == "step"]
    s0 = steps[0]
    for k in ("t", "w", "tag", "prot", "req", "req_by", "sent", "sent_by", "cls", "slack", "flags", "ms", "per",
              "d_mm", "d_deg", "latched"):
        assert k in s0, k
    assert s0["per"] is None and steps[1]["per"] > 0 and steps[1]["prot"] and steps[1]["cls"] == "protected"
    assert [r["why"] for r in recs if r["k"] == "reset"] == ["after protected", "caller"]
    nso = [s for s in steps if "no_safe_output" in s["flags"]]
    assert nso and all(s["sent"] is None for s in nso) and nso[-1]["latched"]
    assert any(r["k"] == "unlatch" for r in recs)


def test_trace_failure_is_logged_once_and_never_raised(tmp_path, monkeypatch, caplog):
    monkeypatch.setenv(trace.ENV, str(tmp_path / "missing-dir" / "trace.jsonl"))
    trace._tracers.clear()
    with caplog.at_level(logging.WARNING, logger="reachy_mini_safeshell"):
        f = safeshell.SafePoseFilter()
        for _ in range(20):
            f.step(np.eye(4), 0.0)
        time.sleep(3 * trace.FLUSH_S)
        for _ in range(20):
            f.step(np.eye(4), 0.0)
    assert caplog.text.count("trace disabled") == 1
    assert f._trace.failed and f._trace.dropped > 0
    trace._tracers.clear()


def test_a_write_error_disables_the_trace_once(traced, caplog):
    f = safeshell.SafePoseFilter()
    f.step(np.eye(4), 0.0)
    time.sleep(3 * trace.FLUSH_S)

    class Broken:
        def write(self, s):
            raise OSError("disk full")

        def flush(self):
            pass

        def close(self):
            pass

    with caplog.at_level(logging.WARNING, logger="reachy_mini_safeshell"):
        f._trace._fh = Broken()
        for _ in range(30):
            f.step(np.eye(4), 0.0)
            time.sleep(0.01)
        time.sleep(3 * trace.FLUSH_S)
    assert caplog.text.count("disk full") == 1 and f._trace.failed


def test_a_dead_writer_never_blocks_the_loop(traced, monkeypatch):
    monkeypatch.setattr(trace, "QUEUE_MAX", 8)
    f = safeshell.SafePoseFilter()
    f._trace._stop.set()  # the writer thread exits: nothing drains the queue
    f._trace._th.join(1.0)
    t = time.perf_counter()
    for _ in range(50):
        f.step(np.eye(4), 0.0)
    assert time.perf_counter() - t < 1.0
    assert len(f._trace.q) == 8 and f._trace.dropped >= 42


def test_a_killed_app_leaves_a_readable_trace(tmp_path):
    path = tmp_path / "trace.jsonl"
    code = ("import time, numpy as np, reachy_mini_safeshell as s\n"
            "f = s.SafePoseFilter(rate_hz=60)\n"
            "while True:\n    f.step(np.eye(4), 0.0, 'idle'); time.sleep(1 / 60)\n")
    p = subprocess.Popen([sys.executable, "-c", code], env=dict(os.environ, **{trace.ENV: str(path)}), cwd=ROOT)
    try:
        deadline = time.monotonic() + 60
        while time.monotonic() < deadline and (not path.exists() or path.read_text().count('"step"') < 30):
            time.sleep(0.1)
    finally:
        p.send_signal(signal.SIGKILL)
        p.wait()
    lines = path.read_text().splitlines()
    parsed = [M.parse_trace_line(x) for x in lines]
    assert parsed[0]["k"] == "header" and sum(r is not None and r["k"] == "step" for r in parsed) >= 30
    assert all(r is not None for r in parsed[:-1])  # at most the last line is cut


# --------------------------------------------------------------------------------------------- monitor
def _state(T, by=0.0, joints=None, mode="enabled", ts=None):
    return json.dumps(dict(control_mode=mode, head_pose=dict(m=np.asarray(T, float).ravel().tolist()),
                           head_joints=joints, body_yaw=by, target_head_pose=None,
                           timestamp=(ts or datetime.now(timezone.utc)).isoformat()))


@pytest.fixture(scope="module")
def clearance():
    return M.Clearance()


@pytest.fixture
def mon(tmp_path, clearance):
    m = M.Monitor(tmp_path / "run", clearance, None, "test")
    yield m
    m.close()


def test_clear_move_is_all_right_and_a_pose_inside_the_shell_is_contact(mon):
    for k in range(20):
        mon.on_state(_state(pose_from_xyzrpy(0.0, 0.0, 0.005 * k / 20, 0.0, 0.0, 0.1 * k / 20)))
    s = mon.snapshot()
    assert s["status"] == "all right" and s["head_mm"] > 10 and s["rod_mm"] > M.ROD_TOUCH_MM
    mon.on_state(_state(INSIDE))
    s = mon.snapshot()
    assert s["status"] == "contact predicted" and "into the shell model" in s["reasons"][0]["text"]
    assert s["min_head"]["mm"] < -5


def test_sleep_pose_uses_the_retract_allowance(mon):
    from reachy_mini_safeshell._core.moves import sdk_sleep_trajectory

    t0 = time.time() - 3
    for k, T in enumerate(sdk_sleep_trajectory().head):  # Pollen's goto_sleep: down to -0.8 mm at the sleep pose
        mon.on_state(_state(T, ts=datetime.fromtimestamp(t0 + 0.02 * k, timezone.utc)))
    s = mon.snapshot()
    assert s["head_mm"] < 0 and s["sleep"] and s["status"] == "all right", s["reasons"]
    lv, why = M.assess(dict(head_mm=-0.8, sleep_d=50.0, rods=[9.0] * 6), None)  # the same reading elsewhere
    assert lv == M.CONTACT
    assert M.assess(dict(head_mm=-0.8, sleep_d=50.0, rods=[9.0] * 6), "sleep")[0] == M.OK  # a retract tag


def test_no_state_is_never_all_right(mon):
    assert mon.snapshot()["status"] == "no data"
    mon.on_state(_state(np.eye(4)), rx=time.monotonic() - 2 * M.STALE_S)
    s = mon.snapshot()
    assert s["status"] == "no data" and s["head_mm"] is None and "No robot state" in s["reasons"][0]["text"]


def test_bad_state_messages_are_counted(mon):
    mon.on_state("not json")
    mon.on_state(json.dumps(dict(head_pose=None)))
    assert mon.bad_samples == 2 and mon.snapshot()["status"] == "no data"


def _step(w, tag="move", ms=0.5, per=16.7, cls="ordinary", flags=(), sent=True, **kw):
    req = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
    return json.dumps(dict(k="step", f=1, t=w, w=w, tag=tag, prot=False, req=req, req_by=0.0,
                           sent=req if sent else None, sent_by=0.0 if sent else None, d_mm=0.0, d_deg=0.0, cls=cls,
                           slack=5.0, flags=list(flags), latched=False, ms=ms, per=per, **kw))


def _header():
    return json.dumps(dict(k="header", f=1, schema=trace.SCHEMA, rate_hz=60.0, w=time.time()))


@pytest.fixture
def tmon(tmp_path, clearance):
    m = M.Monitor(tmp_path / "run", clearance, "-", "test", M.Effective())
    yield m
    m.close()


def test_slow_filter_late_ticks_holds_and_malformed_lines_need_a_look(tmon):
    tmon.on_trace_line(_header())
    w = time.time()
    tmon.on_state(_state(np.eye(4)))
    for k in range(100):
        tmon.on_trace_line(_step(w + k / 60, ms=0.5))
    assert tmon.snapshot()["status"] == "all right"
    for k in range(10):
        tmon.on_trace_line(_step(w + 2 + k / 60, ms=30.0, per=40.0, cls="held"))  # slow steps, late ticks, holds
    tmon.on_trace_line('{"k": "step", "w": ')  # a cut line
    tmon.on_trace_line("garbage")
    tmon.on_state(_state(np.eye(4)))
    s = tmon.snapshot()
    text = " | ".join(r["text"] for r in s["reasons"])
    assert s["status"] == "look", text
    for part in ("late ticks", "holds", "Filter step p99", "2 malformed trace lines"):
        assert part in text, part
    assert s["filter"]["budget_ms"] == pytest.approx(1000 / 60) and s["filter"]["late"] == 10


def test_stale_trace_needs_a_look(tmon):
    tmon.on_trace_line(_header(), rx=time.monotonic() - 5)
    tmon.on_trace_line(_step(time.time() - 5), rx=time.monotonic() - 5)
    tmon.on_state(_state(np.eye(4)))
    s = tmon.snapshot()
    assert s["status"] == "look" and any("No filter step" in r["text"] for r in s["reasons"])


def _run_filter(path, names):
    f = safeshell.SafePoseFilter()
    for name in names:
        tr = _move(name)
        for H, by in zip(tr.head, tr.body_yaw):
            try:
                f.step(H, by, name)
            except safeshell.NoSafeOutput:
                pass
    _close(f)
    return f


def test_effective_change_holds_unreachable_requests(traced):
    """cheerful1 asks for poses the IK cannot reach (raw change 10.8 mm / 44 deg): the effective change is smaller,
    its largest part where the request has no IK solution. dying1 is reachable and changed a lot."""
    _run_filter(traced, ["cheerful1", "dying1"])
    recs = [M.parse_trace_line(x) for x in traced.read_text().splitlines()]
    eff = M.Effective()
    by = {}
    for r in recs:
        if r["k"] == "step":
            r["e_mm"], r["e_deg"], r["e_unr"] = eff(r)
            by.setdefault(r["tag"], []).append(r)
    ch = M.step_stats(by["cheerful1"], {})
    assert ch["raw_max_deg"] > 40 and ch["max_deg"] < 35 and ch["mean_mm"] < 2
    assert ch["unreachable"] > 0.5 * ch["ticks"]
    assert ch["reach_max_deg"] < 12 < ch["unr_max_deg"]  # the large part only where the original would freeze
    why = M.filter_reasons(ch, False)
    assert [r for r in why if r[1] == "unreachable" and r[0] == M.OK], why
    dy = M.step_stats(by["dying1"], {})
    assert dy["unreachable"] == 0 and dy["reach_max_mm"] > 30 and dy["mean_mm"] > 10


def test_summary_per_move_and_without_trace(tmp_path, traced, clearance):
    _run_filter(traced, ["cheerful1"])
    out = tmp_path / "run"
    m = M.Monitor(out, clearance, str(traced), "test")
    steps = [M.parse_trace_line(x) for x in traced.read_text().splitlines()]
    w = [r["w"] for r in steps if r["k"] == "step"]
    for line in traced.read_text().splitlines():
        m.on_trace_line(line + "\n")
    m.on_trace_line("not json\n")
    for k in range(10):  # robot state during the move, then a pose inside the shell outside any step
        t = datetime.fromtimestamp(w[0] + k * (w[-1] - w[0]) / 10, timezone.utc)
        m.on_state(_state(np.eye(4), ts=t))
    m.on_state(_state(INSIDE, ts=datetime.fromtimestamp(w[-1] + 5, timezone.utc)))
    m.close()
    text = M.write_summary(out)
    r = json.loads((out / "summary.json").read_text())
    rows = {x["move"]: x for x in r["moves"]}
    assert rows["cheerful1"]["unreachable"] > 0 and rows["cheerful1"]["change_max_deg"] > 20
    assert rows["cheerful1"]["head_min_mm"] > 10 and rows["(no filter step)"]["head_min_mm"] < -5
    assert r["verdict"] == "contact predicted" and r["malformed"] == 1
    assert "Verdict: contact predicted" in text and "cheerful1" in text
    # no trace
    (out / "trace.jsonl").unlink()
    r = M.summarize(out)
    assert not r["trace"] and [x["move"] for x in r["moves"]] == ["(whole run)"]
    assert "per-move and filter data are missing" in M.format_summary(r)
    assert M.main(["--summary", str(out)]) == 0


# --------------------------------------------------------------------------------------------- live stream
@pytest.fixture
def fake_daemon():
    """A fake daemon state stream: sends the queued messages, records anything the client sends."""
    from websockets.sync.server import serve

    st = dict(queue=[], received=[], paths=[], stall=threading.Event())

    def handler(ws):
        st["paths"].append(ws.request.path)
        threading.Thread(target=lambda: [st["received"].append(m) for m in ws], daemon=True).start()
        while True:
            if st["queue"] and not st["stall"].is_set():
                ws.send(st["queue"].pop(0))
            else:
                time.sleep(0.01)

    srv = serve(handler, "127.0.0.1", 0)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    st["url"] = f"http://127.0.0.1:{srv.socket.getsockname()[1]}"
    yield st
    srv.shutdown()


def test_live_stream_read_only_stall_and_page(fake_daemon, tmp_path, clearance):
    mon = M.Monitor(tmp_path / "run", clearance, None, fake_daemon["url"])
    stop = threading.Event()
    th = threading.Thread(target=M.read_state, args=(mon, M.state_url(fake_daemon["url"], 50), stop), daemon=True)
    th.start()
    httpd = M.serve(mon, 0)
    try:
        for _ in range(10):
            fake_daemon["queue"].append(_state(np.eye(4)))
        deadline = time.monotonic() + 5
        while mon.n_samples < 10 and time.monotonic() < deadline:
            time.sleep(0.02)
        port = httpd.server_address[1]
        s = json.loads(urllib.request.urlopen(f"http://127.0.0.1:{port}/status.json").read())
        assert s["status"] == "all right" and s["samples"] == 10
        page = urllib.request.urlopen(f"http://127.0.0.1:{port}/").read().decode()
        assert "status.json" in page and "http://" not in page and "https://" not in page  # no external resource
        q = fake_daemon["paths"][0]
        assert q.startswith("/api/state/ws/full?") and "use_pose_matrix=true" in q and "with_head_joints=true" in q
        fake_daemon["stall"].set()  # the stream stalls: stale, never "all right"
        fake_daemon["queue"].append(_state(np.eye(4)))
        time.sleep(M.STALE_S + 0.3)
        assert mon.snapshot()["status"] == "no data"
        fake_daemon["stall"].clear()
        time.sleep(0.3)
        assert mon.snapshot()["status"] == "all right"
        assert fake_daemon["received"] == []  # read-only: the monitor never sends a message
        assert httpd.server_address[0] == "127.0.0.1"
    finally:
        stop.set()
        httpd.shutdown()
        th.join(3)
        mon.close()

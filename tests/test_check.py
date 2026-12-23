"""The move checker (safeshell-check): verdicts, simulated scenarios, CLI, proposed fix."""

import json
import os
import sys

import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
os.environ.setdefault("HF_HUB_OFFLINE", "1")

from reachy_mini_safeshell._core import check as ck  # noqa: E402
from reachy_mini_safeshell._core.moves import load_move  # noqa: E402

try:
    load_move("curious1")
except Exception:  # dataset not cached
    pytest.skip("emotions dataset not available", allow_module_level=True)


@pytest.fixture(scope="module")
def tools():
    return ck.checker("pollen-fine")


def _check(name, tools, **kw):
    return ck.check(load_move(name), "pollen-fine", tools=tools, **kw)


def test_dying1_hits(tools):
    r = _check("dying1", tools)
    assert r["verdict"] == "hits the model"
    assert r["scenarios"][0].min_clearance_mm < -20
    assert any(g["hits"] for g in r["scenarios"][0].ranges)
    assert ck.exit_code(r) == 1


def test_curious1_ok(tools):
    r = _check("curious1", tools)
    assert r["verdict"] == "OK" and not r["scenarios"][0].ranges and ck.exit_code(r) == 0


def test_slow_contact_needs_flag(tools):
    assert _check("mini-deep-sleep", tools)["verdict"] == "hits the model"
    r = _check("mini-deep-sleep", tools, allow_retract=True)
    assert r["verdict"] == "OK" and ck.exit_code(r) == 0
    tr = load_move("mini-deep-sleep")
    tr.name = "any-name"  # judged on its speed, not its name
    assert ck.check(tr, "pollen-fine", tools=tools, allow_retract=True)["verdict"] == "OK"
    assert _check("dying1", tools, allow_retract=True)["verdict"] == "hits the model"  # fast


def test_simulated_is_labelled_separately(tools):
    r = _check("curious1", tools, anchor="face-down-left", wobble=True)
    plain, *sim = r["scenarios"]
    assert not plain.simulated and plain.verdict == "OK"
    assert len(sim) == 2 and all(s.simulated for s in sim)
    assert sim[1].verdict == "hits the model"  # worst-case wobble is an upper bound
    assert ck.exit_code(r) == 3  # only simulated findings hit
    out = ck.to_json(r)
    assert out["plain_verdict"] == "OK" and out["scenarios"][2]["simulated"]


def test_cli_exit_codes_and_json(capsys):
    assert ck.main(["dying1", "--json"]) == 1
    assert json.loads(capsys.readouterr().out)["verdict"] == "hits the model"
    assert ck.main(["curious1"]) == 0
    assert ck.main(["no-such-move-xyz"]) == 2


def test_propose_fix_round_trip(tmp_path, capsys):
    out = tmp_path / "dying1_fix.json"
    assert ck.main(["dying1", "--propose-fix", str(out)]) == 1  # the original still hits
    assert "frames touched" in capsys.readouterr().out
    d = json.loads(out.read_text())
    assert len(d["time"]) == len(d["set_target_data"]) and set(d["set_target_data"][0]) >= {"head", "antennas", "body_yaw"}
    # the fix, read back as a dataset file, no longer hits the model
    r = ck.check(ck.load_dataset_file(str(out)), "pollen-fine")
    assert r["verdict"] != "hits the model" and ck.exit_code(r) == 0
    # and it moves no faster than the original, tick by tick (plus the filter's release floor)
    from reachy_mini_safeshell._core.frames import pose_delta

    a, b = load_move("dying1"), ck.load_dataset_file(str(out))
    n = len(b)
    for k in range(1, n):
        lo, _ = pose_delta(b.head[k - 1], b.head[k])
        ro, _ = pose_delta(a.head[k - 1], a.head[k])
        assert lo * 1e3 <= max(ro * 1e3, 0.5) + 1e-6  # 25 mm/s at 50 Hz = 0.5 mm per tick


def test_fix_of_a_clean_move_is_small(tools):
    # curious1 never nears the shell; the filter only replaces frames that ask for joints beyond the motor limits
    tr = load_move("curious1")
    poses, by, info = ck.propose_fix(tr, "pollen-fine", tools=tools)
    assert info["max_dev_mm"] < 10 and info["frames_touched"] <= 2 * info["joint_limit_frames"]

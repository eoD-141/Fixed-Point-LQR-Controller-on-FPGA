"""hmi.rtl_replay: replay flight segments through the Verilog (Plan 3, Task 1)."""
import json
import shutil
import subprocess
import sys

import pytest

from hmi import rtl_replay as R
from hmi.engine import Engine, Tuning, replay_segment
from model.fixed import quantize
from model.gen_params import render_vh

needs_iverilog = pytest.mark.skipif(shutil.which("iverilog") is None,
                                    reason="Icarus Verilog not installed")


def _flight(W=18):
    """300 ticks: setpoint at 0, kicks at 150..169 (clamping), same-format retune at 120."""
    e = Engine(W=W)
    e.set_setpoint(1.0, 0.5)
    e.step(120)
    assert e.set_tuning(Tuning(q_pos=1.5))
    assert len(e.segments) == 1
    e.step(30)
    e.kick(0.3, -0.3, 20)
    e.step(150)
    return e


def test_slice_mid_segment_replays_exactly():
    seg = _flight().segment
    s = R.slice_segment(seg, 100, 150)
    r = replay_segment(s)
    assert (r["x_p"], r["u"], r["flags"]) == (seg.x_p[100:250], seg.u[100:250], seg.flags[100:250])
    assert s.events[20]["K"] == seg.events[120]["K"]
    assert s.start_tick == 100 and s.consts.K == seg.consts.K
    s2 = R.slice_segment(seg, 200, 50)                  # after the retune: K in consts
    assert s2.consts.K == seg.events[120]["K"]
    r2 = replay_segment(s2)
    assert r2["u"] == seg.u[200:250]


def test_last_window():
    seg = _flight().segment
    w = R.last_window(seg, 0.05)
    assert w.n_ticks == 50 and w.start_tick == seg.start_tick + seg.n_ticks - 50
    assert R.last_window(seg, 10.0).n_ticks == seg.n_ticks


def _fake_result(seg):
    r = replay_segment(seg)
    n = seg.n_ticks
    return {"x": r["x_p"][1:] + [r["x_p_end"]], "u": [list(u) for u in r["u"]],
            "status": list(r["flags"]), "tick_count": n}


def test_compare_reports_first_mismatch():
    seg = R.last_window(_flight().segment, 0.1)
    res = _fake_result(seg)
    assert R.compare(seg, res).ok
    res["u"][37][1] += 1
    v = R.compare(seg, res)
    assert not v.ok and v.first_tick == 37 and v.field == "u"
    res = _fake_result(seg)
    res["status"] = res["status"][:-1]
    assert R.compare(seg, res).field == "length"


def test_write_job(tmp_path):
    seg = R.last_window(_flight().segment, 0.2)
    d = R.write_job(seg, tmp_path / "job", n_mac=6, mul_lat=1)
    job = R.load_job(d)
    assert job["n_ticks"] == 200 and job["n_mac"] == 6 and job["mul_lat"] == 1
    js = R.job_segment(job)
    assert js.fmt == seg.fmt and js.consts == seg.consts and js.events == seg.events
    r = replay_segment(js, 200)
    assert r["u"] == seg.u
    vh = (d / "lqr_params.vh").read_text()
    assert "`define LQR_W 18" in vh and vh == render_vh(seg.fmt, seg.consts)
    with pytest.raises(ValueError):
        R.write_job(seg, tmp_path / "bad", n_mac=4)


@needs_iverilog
def test_rtl_matches_twin_with_events(tmp_path):
    e = _flight()
    e.set_setpoint(0.2, -0.2)
    e.step(100)
    seg = R.slice_segment(e.segment, 100, 300)
    kinds = {k for ev in seg.events.values() for k in ev}
    assert kinds == {"x_ref", "K", "dist"}
    assert any(f & 4 for f in seg.flags)                # thrust clamp in the window
    res = R.run_job(R.write_job(seg, tmp_path / "job"))
    v = R.compare(seg, res)
    assert v.ok, v.detail
    assert v.n == 300


@needs_iverilog
def test_rtl_other_word_length_and_nmac(tmp_path):
    e = Engine(W=12)
    e.set_setpoint(0.5, 0.3)
    e.step(200)
    seg = e.segment
    res = R.run_job(R.write_job(seg, tmp_path / "job", n_mac=6, mul_lat=1))
    v = R.compare(seg, res)
    assert v.ok, v.detail


@needs_iverilog
@pytest.mark.parametrize("mode,pmode", [("nearest", "trunc"), ("trunc", "nearest")])
def test_rtl_separate_plant_rounding(tmp_path, mode, pmode):
    """A segment whose plant rounds differently from the controller replays bit-exact (the
    job header carries LQR_ROUND and LQR_PROUND separately)."""
    e = Engine(W=14)
    assert e.set_mode(mode) and e.set_pmode(pmode)
    e.set_setpoint(0.8, -0.4)
    e.kick(0.3, -0.3, 20)
    e.step(250)
    seg = e.segment
    job = R.write_job(seg, tmp_path / "job")
    vh = (job / "lqr_params.vh").read_text()
    assert f"`define LQR_ROUND {int(mode == 'nearest')}" in vh
    assert f"`define LQR_PROUND {int(pmode == 'nearest')}" in vh
    v = R.compare(seg, R.run_job(job))
    assert v.ok, v.detail
    assert v.n == 250


@needs_iverilog
def test_rtl_nmac12_adder_tree(tmp_path):
    """N_MAC = 12 (registered balanced adder tree) replays bit-exact, with and without
    multiplier pipelining, over a window that holds a retune, a kick and thrust clamping."""
    seg = R.slice_segment(_flight().segment, 100, 200)
    assert any(f & 4 for f in seg.flags)
    for mul_lat in (0, 2):
        res = R.run_job(R.write_job(seg, tmp_path / f"job{mul_lat}", n_mac=12, mul_lat=mul_lat))
        v = R.compare(seg, res)
        assert v.ok, v.detail
        assert v.n == 200


@needs_iverilog
def test_cli_progress(tmp_path):
    e = Engine()
    e.set_setpoint(0.3, 0.0)
    e.step(150)
    d = R.write_job(e.segment, tmp_path / "job")
    p = subprocess.run([sys.executable, "-m", "hmi.rtl_replay", str(d)], capture_output=True,
                       text=True, cwd=str(R.ROOT), timeout=300)
    assert p.returncode == 0, p.stderr[-2000:]
    lines = p.stdout.splitlines()
    assert "PROGRESS 100 150" in lines and "PROGRESS 150 150" in lines
    assert lines[-1] == f"DONE {d.resolve() / 'result.json'}"
    res = json.loads((d / "result.json").read_text())
    assert R.compare(e.segment, res).ok


def test_compare_catches_job_drift():
    """A job that is not the recorded flight fails even if RTL and twin agree on it."""
    seg = R.last_window(_flight().segment, 0.1)
    bad = R.slice_segment(seg, 0, seg.n_ticks)
    bad.events = {k: dict(v) for k, v in bad.events.items()}
    bad.events[5] = {"dist": [100, -100]}
    r = replay_segment(bad)
    res = {"x": r["x_p"][1:] + [r["x_p_end"]], "u": r["u"], "status": r["flags"]}
    v = R.compare(bad, res)
    assert not v.ok and v.field == "job"


@needs_iverilog
def test_failed_run_never_returns_stale_result(tmp_path, monkeypatch):
    e = Engine()
    e.step(20)
    d = R.write_job(e.segment, tmp_path / "job")
    good = R.run_job(d)
    assert R.compare(e.segment, good).ok
    job = json.loads((d / "job.json").read_text())
    job["x_ref0"] = None                                   # the testbench raises TypeError
    (d / "job.json").write_text(json.dumps(job))
    with pytest.raises(RuntimeError):
        R.run_job(d)
    assert not (d / "result.json").exists()


def test_missing_iverilog_is_a_clear_error(tmp_path, monkeypatch):
    e = Engine()
    e.step(5)
    d = R.write_job(e.segment, tmp_path / "job")
    monkeypatch.setattr(R.shutil, "which", lambda name: None)
    with pytest.raises(RuntimeError, match="iverilog"):
        R.run_job(d, sim="icarus")

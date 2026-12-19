"""hmi.engine: live simulation on the bit-exact twin (Plan 2, Task 2)."""
import numpy as np
import pytest

from hmi.engine import ARENA, HISTORY, Engine, Tuning, replay_segment
from model import formats, twin
from model.fixed import quantize


def _hover_word(e):
    return e.consts.u_hover


def test_hover_stays_at_origin():
    e = Engine()
    e.step(200)
    s = e.segment
    assert all(x == [0] * 6 for x in s.x_p)
    assert all(u == _hover_word(e) for u in s.u)
    assert set(s.flags) == {0}


def test_matches_run_loop():
    e = Engine()
    e.set_setpoint(1.0, 0.0)
    e.step(300)
    s = e.segment
    xr = [quantize(v, e.fmt.qs)[0] for v in [1.0, 0, 0, 0, 0, 0]]
    exp = twin.run_loop([0] * 6, xr, 300, e.consts, e.fmt)
    assert s.x_p == exp["x_p"] and s.u == exp["u"] and s.flags == exp["flags"]
    assert s.events == {0: {"x_ref": xr}}


def test_float_reference_close():
    e = Engine()
    e.set_setpoint(1.0, 0.0)
    e.step(3000)
    a = e.history.arrays()
    assert np.abs(a["x"][:, :2] - a["x_float"][:, :2]).max() < 1e-3


def test_kick_and_overlapping_kicks():
    e = Engine()
    e.kick(0.1, -0.1, 20)
    e.step(10)
    e.kick(0.1, -0.1, 20)
    e.step(3000)
    s = e.segment
    q = lambda v: quantize(v, e.fmt.qu)[0]
    for k in range(30):
        want = [q(0.2), q(-0.2)] if 10 <= k < 20 else [q(0.1), q(-0.1)]
        assert s.events[k]["dist"] == want, k
    assert 30 not in s.events
    assert not any(f & twin.FLAG_PLANT_SAT for f in s.flags)
    assert np.abs(e.x_phys[:2]).max() < 1e-3


def test_kick_saturates_to_thrust_format():
    e = Engine(W=8)
    for _ in range(40):
        e.kick(0.3, -0.3, 1)                      # 12 N, far outside Q8.FU
    e.step(1)
    assert e.segment.events[0]["dist"] == [e.fmt.qu.max_int, e.fmt.qu.min_int]


def test_setpoint_clamped():
    e = Engine()
    assert e.set_setpoint(50, -50) == (ARENA["px"][1], ARENA["pz"][0])
    e8 = Engine(W=8)
    px, _ = e8.set_setpoint(50, 0)
    f = e8.fmt
    assert abs(px) * 2 ** f.FS <= (2 ** 7 - 1) / formats.HEADROOM


def test_retune_same_formats_logs_K_event():
    e = Engine()
    e.step(5)
    assert e.set_tuning(Tuning(q_pos=1.5))
    assert len(e.segments) == 1
    assert e.segment.events[5]["K"] == e.consts.K
    assert e.consts.K != e.segment.consts.K


def test_retune_changes_formats_starts_segment():
    e = Engine()
    e.set_setpoint(0.5, 0.5)
    e.step(100)
    last = list(e._x_p)
    fk = e.fmt.FK
    assert e.set_tuning(Tuning(r=0.01))
    assert len(e.segments) == 2
    assert e.fmt.FK < fk
    assert e.segment.x0_p == last
    assert e.segment.start_tick == 100
    e.step(10)


def test_retune_diverging_under_clamp_rejected():
    e = Engine()
    assert not e.set_tuning(Tuning(q_pos=100, r=0.01))
    assert "diverges under the thrust clamp" in e.last_error


def test_retune_rejected():
    e = Engine()
    t = e.tuning
    assert not e.set_tuning(Tuning(r=1e-6))
    assert e.last_error and "rejected" in e.last_error
    assert e.tuning == t and len(e.segments) == 1


def test_word_length_change_keeps_state():
    e = Engine()
    e.set_setpoint(1.0, 0.0)
    e.step(500)
    before = e.x_phys
    e.set_word_length(10)
    assert len(e.segments) == 2 and e.fmt.W == 10
    assert np.abs(e.x_phys - before).max() <= 2.0 ** -e.fmt.FP
    e.step(5000)
    assert abs(e.x_phys[0] - 1.0) < 0.05


def test_mode_change_starts_segment():
    e = Engine()
    e.step(3)
    e.set_mode("trunc")
    assert e.fmt.mode == "trunc" and len(e.segments) == 2


def test_plant_rounding_independent_of_controller():
    """Plant rounding switches on its own: new segment, controller mode untouched, and the
    trajectory differs from the all-nearest run; the segment still replays bit for bit."""
    ref, e = Engine(), Engine()
    for x in (ref, e):
        x.set_setpoint(0.5, 0.2)
        x.step(3)
    assert e.set_pmode("trunc")
    assert (e.fmt.mode, e.fmt.pmode, e.pmode) == ("nearest", "trunc", "trunc")
    assert len(e.segments) == 2
    ref.step(200)
    e.step(200)
    assert ref.segment.x_p[-1] != e.segment.x_p[-1]
    r = replay_segment(e.segment)
    assert (r["x_p"], r["u"], r["flags"]) == (e.segment.x_p, e.segment.u, e.segment.flags)
    assert e.set_mode("trunc") and e.set_word_length(12)      # pmode kept across reformats
    assert e.fmt.pmode == "trunc"
    e.reset()
    assert e.fmt.pmode == "trunc"
    assert not e.set_pmode("banker")
    assert "rejected" in e.last_error and e.fmt.pmode == "trunc"


def test_engine_pmode_argument():
    e = Engine(pmode="trunc")
    assert (e.fmt.mode, e.fmt.pmode) == ("nearest", "trunc")


def test_reset():
    e = Engine(W=12)
    e.set_setpoint(1, 1)
    e.kick(0.1, 0.1, 50)
    e.step(10)
    e.reset()
    assert e.tick == 0 and len(e.segments) == 1 and e.fmt.W == 12
    assert np.all(e.x_ref_phys == 0) and len(e.history) == 0
    e.step(100)
    assert set(e.segment.flags) == {0} and all(x == [0] * 6 for x in e.segment.x_p)


def test_history_ring_buffer():
    e = Engine()
    e.step(25000)
    a = e.history.arrays()
    assert len(a["t"]) == HISTORY
    assert a["t"][-1] == pytest.approx(24.999)
    assert a["t"][0] == pytest.approx(5.0)
    assert np.all(np.diff(a["t"]) > 0)


def test_export_csv(tmp_path):
    e = Engine()
    e.set_setpoint(0.5, 0)
    e.step(50)
    e.set_word_length(12)
    e.step(30)
    p = e.export_csv(tmp_path / "run.csv")
    lines = p.read_text().splitlines()
    comments = [l for l in lines if l.startswith("#")]
    assert len(comments) == 2
    header = lines[len(comments)].split(",")
    assert header == ["tick", "t", "seg", "px", "pz", "theta", "vx", "vz", "omega",
                      "px_ref", "pz_ref", "F1", "F2", "d1", "d2", "flags", "px_float",
                      "pz_float", "theta_float", "vx_float", "vz_float", "omega_float"]
    data = np.loadtxt(p, delimiter=",", comments="#", skiprows=len(comments) + 1)
    assert data.shape == (80, 22)
    assert list(data[:, 0]) == list(range(80))
    assert data[60, 2] == 1 and data[10, 9] == 0.5


def test_segments_replay_exactly():
    """Every recorded segment re-runs bit for bit from its start values and events (what the
    RTL replay relies on), through setpoints, overlapping kicks, retunes and reformats."""
    e = Engine()
    e.set_setpoint(0.5, 0.2)
    e.step(50)
    e.set_setpoint(0.1, 0.0)
    e.set_setpoint(0.7, -0.3)                     # two in one tick: the last one wins
    e.kick(0.1, -0.1, 30)
    e.step(10)
    e.kick(0.05, 0.05, 10)
    e.step(40)
    assert e.set_tuning(Tuning(q_pos=1.5))        # same formats: K event
    e.step(60)
    e.set_setpoint(1.0, 0.5)                      # event at n_ticks, then a reformat
    e.set_word_length(10)
    e.set_mode("trunc")                           # back-to-back: no empty segment
    e.step(80)
    assert e.set_tuning(Tuning(r=0.01))           # new formats
    e.kick(-0.2, 0.2, 5)
    e.step(70)
    assert all(s.n_ticks > 0 for s in e.segments)
    assert len(e.segments) == 3
    for s in e.segments:
        assert all(k < s.n_ticks for k in s.events)
        r = replay_segment(s)
        assert (r["x_p"], r["u"], r["flags"]) == (s.x_p, s.u, s.flags)
    kinds = {k for s in e.segments for ev in s.events.values() for k in ev}
    assert kinds == {"x_ref", "K", "dist"}


def test_bad_mode_and_word_length_rejected():
    e = Engine()
    assert not e.set_mode("banker")
    assert "rejected" in e.last_error and e.fmt.mode == "nearest"
    assert not e.set_word_length(30)
    assert e.fmt.W == 18 and len(e.segments) == 1

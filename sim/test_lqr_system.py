"""cocotb tests (run inside the simulator) and pytest runner for lqr_system.

The closed loop (plant state -> plant_to_ctrl -> lqr_core -> plant_linear, once per tick) is
compared tick by tick, bit for bit, with model.twin.run_loop. The host side uses the register
map of docs/register_map.md through the helpers in sim/scenarios.py; ticks are issued with
CTRL.STEP so runs are not bound to real time (only tick_rate uses RUN with a small DIV).

cocotb test functions are deliberately not named test_*, so pytest does not collect them.
"""
import pytest

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge

from model import twin
from scenarios import (CTRL, CTRL_COMMIT_PENDING, CTRL_LOAD_X0, CTRL_RUN, CTRL_SOFT_RESET, CTRL_STEP, COMMIT, DIST0,
                       ID, ID_VALUE, K0, SCENARIOS, STATUS, ST_CLAMP, ST_OVERRUN, TICK_COUNT,
                       UFF0, UMAX, UMIN, X00, XREF0, build_setup, bus_read, bus_write,
                       read_state, read_u, run_scenario, setup_scenario, step_tick, to_ints,
                       wait_tick)

STATUS_MASK = 0xF               # bits that mirror twin flags (bit4 = overrun, RUN mode only)


def expected_tick_latency(n_mac, mul_lat):
    """Documented lqr_system TICK_LATENCY: edge accepting the tick -> edge raising tick_done
    = lqr_core latency + plant_linear latency + 3 sequencer edges."""
    return (12 // n_mac + mul_lat + 2 + (1 if n_mac >= 6 else 0)) + (48 + mul_lat + 1) + 3


async def _start(dut):
    cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())
    dut.addr.value = 0
    dut.wdata.value = 0
    dut.we.value = 0
    dut.re.value = 0
    dut.rst.value = 1
    for _ in range(2):
        await FallingEdge(dut.clk)
    dut.rst.value = 0
    await FallingEdge(dut.clk)


def _twin_tick(x_p, x_ref, c, f, d=(0, 0)):
    """One tick of twin.run_loop: returns (x_p', u, flags)."""
    x_c = twin.plant_to_ctrl(x_p, f)
    u, fl = twin.ctrl_step(x_c, x_ref, c, f)
    xn, psat = twin.plant_step(x_p, u, list(d), c, f)
    return xn, u, fl | (twin.FLAG_PLANT_SAT if psat else 0)


@cocotb.test()
async def id_and_defaults(dut):
    p, f, c = build_setup()
    await _start(dut)
    assert await bus_read(dut, ID) == ID_VALUE
    k = [await bus_read(dut, K0 + i) for i in range(12)]
    assert k == c.K[0] + c.K[1], f"K reset {k} expected {c.K}"
    assert [await bus_read(dut, XREF0 + i) for i in range(6)] == [0] * 6
    assert [await bus_read(dut, UFF0 + i) for i in range(2)] == c.u_ff
    assert await bus_read(dut, UMIN) == c.u_min
    assert await bus_read(dut, UMAX) == c.u_max
    assert [await bus_read(dut, DIST0 + i) for i in range(2)] == [0, 0]
    assert [await bus_read(dut, X00 + i) for i in range(6)] == [0] * 6
    assert await read_state(dut) == [0] * 6
    assert await read_u(dut) == [0, 0]
    for a in (CTRL, STATUS, TICK_COUNT, 0x04, 0x0F, 0x1C, 0x2D, 0x36, 0xFF):
        assert await bus_read(dut, a) == 0, f"addr {a:#x} not 0 after reset"
    # read-only registers ignore writes; values read back sign-extended
    await bus_write(dut, ID, 0)
    await bus_write(dut, TICK_COUNT, 77)
    assert await bus_read(dut, ID) == ID_VALUE and await bus_read(dut, TICK_COUNT) == 0
    neg = -(1 << (f.W - 1))
    await bus_write(dut, XREF0 + 3, neg)
    assert await bus_read(dut, XREF0 + 3) == neg
    await bus_write(dut, XREF0 + 3, (0x5A5A << f.W) | 1)       # bits above W are dropped
    assert await bus_read(dut, XREF0 + 3) == 1
    await bus_write(dut, X00 + 5, -(1 << (f.WP - 1)))
    assert await bus_read(dut, X00 + 5) == -(1 << (f.WP - 1))


@cocotb.test()
@cocotb.parametrize(scenario=[cocotb.Param(value=n, name=n) for n in SCENARIOS])
async def scenario_bit_exact(dut, scenario):
    name = scenario
    p, f, c = build_setup()
    await _start(dut)
    x0, xr, n, dist = to_ints(SCENARIOS[name], f)
    exp = twin.run_loop(x0, xr, n, c, f, dist)
    tr = await run_scenario(dut, name, f)
    for k in range(n):
        x_after = exp["x_p"][k + 1] if k + 1 < n else exp["x_p_end"]
        got = (tr["x"][k], tr["u"][k], tr["status"][k])
        want = (x_after, exp["u"][k], exp["flags"][k])
        assert got == want, f"{name} tick {k}: got {got} expected {want}"
    assert tr["tick_count"] == n
    seen = 0
    for fl in exp["flags"]:
        seen |= fl
    if name == "kick_saturating":
        assert seen & twin.FLAG_CLAMP, "kick_saturating did not reach the thrust clamp"
    if name == "hover":
        assert all(x == [0] * 6 for x in tr["x"]) and seen == 0


@cocotb.test()
async def shadow_update_atomic(dut):
    p, f, c = build_setup()
    await _start(dut)
    x0, xr, _, _ = to_ints(SCENARIOS["kick_saturating"], f)
    await setup_scenario(dut, x0, xr)
    x = list(x0)

    async def check(c_now, xr_now, n, what):
        nonlocal x
        for t in range(n):
            x, u, fl = _twin_tick(x, xr_now, c_now, f)
            got = await step_tick(dut)
            assert got == (x, u, fl), f"{what} tick {t}: got {got} expected {(x, u, fl)}"

    await check(c, xr, 3, "defaults")
    # new values, written over several bus cycles and ticks without COMMIT: no effect
    k_new = [[v // 2 for v in row] for row in c.K]
    xr_new = to_ints({"x0": [0] * 6, "x_ref": [0.2, -0.1, 0.0, 0.0, 0.0, 0.0], "n_ticks": 0,
                      "dist": {}}, f)[1]
    uff_new = [v + 3 for v in c.u_ff]
    umax_new = c.u_max - 5
    c_new = twin.Consts(K=k_new, Ad=c.Ad, Bd=c.Bd, u_ff=uff_new, u_hover=c.u_hover,
                        u_min=c.u_min, u_max=umax_new)
    for i in range(6):
        await bus_write(dut, K0 + i, k_new[0][i])
    await check(c, xr, 2, "half of K written")
    for i in range(6):
        await bus_write(dut, K0 + 6 + i, k_new[1][i])
        await bus_write(dut, XREF0 + i, xr_new[i])
    await bus_write(dut, UFF0, uff_new[0])
    await bus_write(dut, UFF0 + 1, uff_new[1])
    await bus_write(dut, UMAX, umax_new)
    assert [await bus_read(dut, K0 + i) for i in range(12)] == k_new[0] + k_new[1]
    await check(c, xr, 3, "all written, no COMMIT")
    # COMMIT written in the cycle right after STEP (the tick boundary has just passed):
    # the tick in progress keeps the old values, the next one uses the new values
    await bus_write(dut, CTRL, CTRL_STEP)
    await bus_write(dut, COMMIT, 1)
    await wait_tick(dut)
    x, u, fl = _twin_tick(x, xr, c, f)
    assert await read_state(dut) == x and await read_u(dut) == u
    st = await bus_read(dut, STATUS)
    assert st == fl, f"STATUS {st:#x} expected {fl:#x}"
    if st:
        await bus_write(dut, STATUS, st)
    await check(c_new, xr_new, 4, "after COMMIT")
    # a COMMIT before the STEP applies from that tick
    await bus_write(dut, K0, c.K[0][0])
    await bus_write(dut, COMMIT, 0)
    c_mix = twin.Consts(K=[[c.K[0][0]] + k_new[0][1:], k_new[1]], Ad=c.Ad, Bd=c.Bd,
                        u_ff=uff_new, u_hover=c.u_hover, u_min=c.u_min, u_max=umax_new)
    await check(c_mix, xr_new, 2, "second COMMIT")


@cocotb.test()
async def commit_pending(dut):
    """CTRL bit4 (COMMIT_PENDING, read-only) is 1 from a COMMIT write until the tick boundary
    that copies shadow -> active; plain shadow writes and SOFT_RESET do not change it."""
    p, f, c = build_setup()
    await _start(dut)                                    # hard reset: nothing pending
    assert await bus_read(dut, CTRL) == 0
    for a in (K0, XREF0, UFF0, UMIN, UMAX):              # shadow writes alone: not pending
        await bus_write(dut, a, await bus_read(dut, a))
    assert await bus_read(dut, CTRL) == 0
    await bus_write(dut, COMMIT, 1)
    assert await bus_read(dut, CTRL) == CTRL_COMMIT_PENDING
    await bus_write(dut, CTRL, CTRL_COMMIT_PENDING)       # read-only: writing it changes nothing
    await bus_write(dut, K0, c.K[0][0])
    assert await bus_read(dut, CTRL) == CTRL_COMMIT_PENDING
    await bus_write(dut, CTRL, CTRL_SOFT_RESET)          # a pending COMMIT survives soft reset
    assert await bus_read(dut, CTRL) == CTRL_COMMIT_PENDING
    await bus_write(dut, CTRL, CTRL_STEP)
    await wait_tick(dut)
    assert await bus_read(dut, CTRL) == 0, "still pending after the tick boundary"
    # a COMMIT written while a tick runs stays pending until the next tick boundary
    await bus_write(dut, CTRL, CTRL_STEP)
    await bus_write(dut, COMMIT, 1)
    await wait_tick(dut)
    assert await bus_read(dut, CTRL) == CTRL_COMMIT_PENDING
    await bus_write(dut, CTRL, CTRL_STEP)
    await wait_tick(dut)
    assert await bus_read(dut, CTRL) == 0


@cocotb.test()
async def status_w1c(dut):
    p, f, c = build_setup()
    await _start(dut)
    await setup_scenario(dut, [0] * 6, [0] * 6)
    # UMAX below hover thrust: every tick clamps
    await bus_write(dut, UMAX, c.u_ff[0] // 2)
    await bus_write(dut, COMMIT, 1)
    await bus_write(dut, CTRL, CTRL_STEP)
    await wait_tick(dut)
    assert await bus_read(dut, STATUS) & ST_CLAMP
    await bus_write(dut, UMAX, c.u_max)
    await bus_write(dut, COMMIT, 1)
    for _ in range(3):                                # no clamp any more, bit stays (sticky)
        await bus_write(dut, CTRL, CTRL_STEP)
        await wait_tick(dut)
        assert await bus_read(dut, STATUS) == ST_CLAMP
    for v in (0, ST_CLAMP ^ 0x1F, 0xFFFFFFFB):          # writing 0 to bit2 keeps it
        await bus_write(dut, STATUS, v)
        assert await bus_read(dut, STATUS) == ST_CLAMP, f"cleared by writing {v:#x}"
    await bus_write(dut, STATUS, ST_CLAMP)
    assert await bus_read(dut, STATUS) == 0
    # soft reset clears STATUS and TICK_COUNT
    await bus_write(dut, UMAX, 0)
    await bus_write(dut, COMMIT, 1)
    await bus_write(dut, CTRL, CTRL_STEP)
    await wait_tick(dut)
    assert await bus_read(dut, STATUS) == ST_CLAMP and await bus_read(dut, TICK_COUNT) == 5
    await bus_write(dut, CTRL, CTRL_SOFT_RESET)
    await FallingEdge(dut.clk)
    assert await bus_read(dut, STATUS) == 0 and await bus_read(dut, TICK_COUNT) == 0


@cocotb.test()
async def tick_latency(dut):
    """TICK_LATENCY localparam and the STEP-to-tick_done distance equal the documented formula."""
    p, f, c = build_setup()
    lat = expected_tick_latency(p.get("N_MAC", 2), p.get("MUL_LAT", 0))
    assert int(dut.TICK_LATENCY.value) == lat, "TICK_LATENCY differs from documented formula"
    await _start(dut)
    x0, xr, _, _ = to_ints(SCENARIOS["kick_saturating"], f)
    await setup_scenario(dut, x0, xr)
    await bus_write(dut, CTRL, CTRL_STEP)
    assert await wait_tick(dut) == lat + 1


@cocotb.test()
async def tick_rate(dut):
    """RUN mode: tick_done every DIV cycles (DIV >= TICK_LATENCY+1), or every 2*DIV with
    STATUS.OVERRUN when DIV is too short; STEP latency equals TICK_LATENCY+1 cycles."""
    p, f, c = build_setup()
    div = p["DIV"]
    lat = expected_tick_latency(p.get("N_MAC", 2), p.get("MUL_LAT", 0))
    assert int(dut.TICK_LATENCY.value) == lat, "TICK_LATENCY differs from documented formula"
    await _start(dut)
    x0, xr, _, _ = to_ints(SCENARIOS["kick_saturating"], f)
    await setup_scenario(dut, x0, xr)
    # STEP latency: write edge -> go accepted next edge -> tick_done after TICK_LATENCY more
    await bus_write(dut, CTRL, CTRL_STEP)
    assert await wait_tick(dut) == lat + 1
    assert await bus_read(dut, CTRL) == 0, "STEP did not self-clear"
    # RUN
    await bus_write(dut, CTRL, CTRL_RUN)
    assert await bus_read(dut, CTRL) == CTRL_RUN
    await wait_tick(dut, limit=4 * div + 4 * lat)
    period = div if div > lat else 2 * div if 2 * div > lat else None
    assert period is not None, "test only covers DIV > TICK_LATENCY/2"
    for _ in range(5):
        assert await wait_tick(dut, limit=4 * div + 4 * lat) == period
    await bus_write(dut, CTRL, 0)                       # stop; let a tick in flight finish
    for _ in range(lat + 2):
        await FallingEdge(dut.clk)
    n = await bus_read(dut, TICK_COUNT)
    assert n >= 7
    st = await bus_read(dut, STATUS)
    assert bool(st & ST_OVERRUN) == (div <= lat), f"STATUS {st:#x} with DIV={div}"
    # the free-running ticks were real closed-loop ticks
    exp = twin.run_loop(x0, xr, n, c, f)
    assert await read_state(dut) == exp["x_p_end"]
    acc = 0
    for fl in exp["flags"]:
        acc |= fl
    assert st & STATUS_MASK == acc
    # nothing more happens while stopped
    for _ in range(2 * div):
        await FallingEdge(dut.clk)
        assert int(dut.tick_done.value) == 0
    assert await bus_read(dut, TICK_COUNT) == n


@cocotb.test()
async def load_x0_and_soft_reset(dut):
    p, f, c = build_setup()
    await _start(dut)
    x0, xr, _, _ = to_ints(SCENARIOS["kick_saturating"], f)
    for i, v in enumerate(x0):
        await bus_write(dut, X00 + i, v)
    assert await read_state(dut) == [0] * 6, "X0 written but not loaded"
    await bus_write(dut, CTRL, CTRL_LOAD_X0)
    await FallingEdge(dut.clk)
    assert await read_state(dut) == x0
    assert await bus_read(dut, CTRL) == 0, "LOAD_X0 did not self-clear"
    await step_tick(dut)
    assert await read_state(dut) != x0
    await bus_write(dut, CTRL, CTRL_SOFT_RESET)
    await FallingEdge(dut.clk)
    assert await read_state(dut) == [0] * 6 and await read_u(dut) == [0, 0]
    assert [await bus_read(dut, X00 + i) for i in range(6)] == x0, "soft reset cleared X0"
    # DIST armed then soft reset: disarmed
    await bus_write(dut, DIST0, 1234)
    await bus_write(dut, CTRL, CTRL_SOFT_RESET)
    assert await bus_read(dut, DIST0) == 0
    # DIST is applied for one tick only and reads 0 afterwards
    d = to_ints({"x0": [0] * 6, "x_ref": [0] * 6, "n_ticks": 0, "dist": {0: [0.05, -0.02]}}, f)[3][0]
    await bus_write(dut, DIST0, d[0])
    await bus_write(dut, DIST0 + 1, d[1])
    assert [await bus_read(dut, DIST0 + i) for i in range(2)] == d
    x = [0] * 6
    for t in range(3):
        x, u, fl = _twin_tick(x, [0] * 6, c, f, d if t == 0 else (0, 0))
        assert await step_tick(dut) == (x, u, fl), f"tick {t}"
        assert [await bus_read(dut, DIST0 + i) for i in range(2)] == [0, 0]


# --- pure-model checks on the scenarios ---------------------------------------

@pytest.mark.parametrize("W", [12, 18, 24])
def test_scenarios_fit_and_clamp(W):
    """Every scenario converts into W's formats; kick_saturating hits the thrust clamp and
    recovers (no clamp in the last half of the run)."""
    from model import formats, params
    f = formats.choose(W)
    Ad, Bd, K = formats.default_model()
    c = twin.make_consts(f, Ad, Bd, K, params.PARAMS)
    for name, sc in SCENARIOS.items():
        x0, xr, n, dist = to_ints(sc, f)
        r = twin.run_loop(x0, xr, n, c, f, dist)
        if name == "kick_saturating":
            fl = r["flags"]
            assert any(v & twin.FLAG_CLAMP for v in fl)
            assert not any(v & twin.FLAG_CLAMP for v in fl[n // 2:])


# --- pytest runners -------------------------------------------------------------

SRC = ["rtl/fxp_round_sat.v", "rtl/fxp_mul.v", "rtl/lqr_core.v", "rtl/plant_linear.v",
       "rtl/plant_nonlinear.v", "rtl/cordic_sincos.v", "rtl/tick_gen.v", "rtl/regfile.v", "rtl/lqr_system.v"]
SCENARIO_TESTS = [f"scenario_bit_exact/scenario={n}" for n in SCENARIOS]
ALL_BUT_RATE = ["id_and_defaults", "shadow_update_atomic", "commit_pending", "status_w1c",
                "load_x0_and_soft_reset"] + SCENARIO_TESTS


def _run(W, n_mac, mul_lat, div, testcase, rnd=(1, 1)):
    """Build and run; also checks that every requested cocotb test actually ran (a name that
    matches nothing would otherwise pass silently)."""
    import xml.etree.ElementTree as ET
    from conftest import build_and_test, gen_params_for
    modes = ["nearest" if r else "trunc" for r in rnd]
    gdir, _ = gen_params_for(W, mode=modes[0], pmode=modes[1])
    xml = build_and_test("lqr_system", SRC,
                         {"W": W, "N_MAC": n_mac, "MUL_LAT": mul_lat, "DIV": div,
                          "ROUND": rnd[0], "PROUND": rnd[1]},
                         "test_lqr_system", includes=[str(gdir)], testcase=testcase)
    ran = [tc.get("name") for tc in ET.parse(xml).getroot().iter("testcase")]
    assert sorted(ran) == sorted(testcase), f"ran {ran}, requested {testcase}"


def test_lqr_system_runner():
    """Default build (W=18, N_MAC=2, MUL_LAT=0, DIV=50000): every test except tick_rate."""
    _run(18, 2, 0, 50000, ALL_BUT_RATE)


@pytest.mark.parametrize("W,n_mac,mul_lat", [(12, 1, 0), (24, 6, 1), (18, 2, 2)])
def test_scenario_bit_exact_formats(W, n_mac, mul_lat):
    """The full loop is format-, N_MAC- and MUL_LAT-generic; (18, 2, 2) is the Quartus timing
    fallback build (quartus/README.md)."""
    _run(W, n_mac, mul_lat, 50000, SCENARIO_TESTS)


@pytest.mark.parametrize("div", [100, 40])
def test_tick_rate(div):
    _run(18, 2, 0, div, ["tick_rate"])


@pytest.mark.parametrize("rnd", [(0, 1), (1, 0)])
def test_system_mixed_rounding(rnd):
    """Controller (ROUND) and plant (PROUND) rounding are independent; RTL == twin every tick."""
    _run(18, 2, 0, 50000, [f"scenario_bit_exact/scenario={n}" for n in ("step_x", "kick")],
         rnd=rnd)


def test_system_nmac12():
    """12 multipliers (pipelined adder tree, one extra core cycle), MUL_LAT=2: bit-exact closed
    loop incl. thrust saturation, and TICK_LATENCY equals the formula."""
    assert expected_tick_latency(12, 2) == (1 + 2 + 2 + 1) + (48 + 2 + 1) + 3
    _run(18, 12, 2, 50000, ["scenario_bit_exact/scenario=kick_saturating", "tick_latency"])

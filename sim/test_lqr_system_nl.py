"""cocotb tests and pytest runners for lqr_system with PLANT=1 (nonlinear plant).

Same structure as sim/test_lqr_system.py (its helpers are imported, not copied): every tick of
each SCENARIOS_NL scenario is compared, bit for bit (plant state, U, STATUS), with
model.twin.run_loop(plant_step_fn=twin_nl.nl_plant_step). Ticks are issued with CTRL.STEP and
waited on with tick_done (the plant time depends on the angle, so TICK_LATENCY is a worst case).

cocotb test functions are deliberately not named test_*, so pytest does not collect them.
"""
import json

import pytest

import cocotb

from model import twin, twin_nl
from scenarios import (CTRL, CTRL_STEP, bus_write, build_setup, run_scenario, setup_scenario,
                       to_ints, wait_tick)
from scenarios_nl import SCENARIOS_NL
from test_lqr_system import _start


def _nl_setup():
    """(params, Formats, Consts, NLConsts) of the build under test."""
    from conftest import gen_default_json_dir
    p, f, c = build_setup()
    data = json.loads((gen_default_json_dir(p["W"]) / "default.json").read_text())
    return p, f, c, twin_nl.NLConsts(**data["nl"])


def expected_tick_latency_nl(n_mac, mul_lat, nred, nc):
    """Documented lqr_system TICK_LATENCY for PLANT=1: lqr_core latency + worst-case
    plant_nonlinear latency (NRED + NC + 15, independent of MUL_LAT) + 3 sequencer edges."""
    return ((12 // n_mac + mul_lat + 2 + (1 if n_mac >= 6 else 0))
            + (nred + nc + 15) + 3)


def _nred(f, n):
    return -(-((1 << (f.WP - 1)) - n.PI) // n.TWO_PI)


def _n_wraps(theta, n):
    k = 0
    while theta > n.PI:
        theta, k = theta - n.TWO_PI, k + 1
    while theta < -n.PI:
        theta, k = theta + n.TWO_PI, k + 1
    return k


@cocotb.test()
@cocotb.parametrize(scenario=[cocotb.Param(value=nm, name=nm) for nm in SCENARIOS_NL])
async def scenario_bit_exact_nl(dut, scenario):
    name = scenario
    p, f, c, n = _nl_setup()
    assert p["PLANT"] == 1
    await _start(dut)
    x0, xr, nt, dist = to_ints(SCENARIOS_NL[name], f)
    exp = twin.run_loop(x0, xr, nt, c, f, dist,
                        plant_step_fn=lambda x, u, d: twin_nl.nl_plant_step(x, u, d, c, n, f))
    tr = await run_scenario(dut, name, f, scenarios=SCENARIOS_NL)
    for k in range(nt):
        x_after = exp["x_p"][k + 1] if k + 1 < nt else exp["x_p_end"]
        got = (tr["x"][k], tr["u"][k], tr["status"][k])
        want = (x_after, exp["u"][k], exp["flags"][k])
        assert got == want, f"{name} tick {k}: got {got} expected {want}"
    assert tr["tick_count"] == nt
    seen = 0
    for fl in exp["flags"]:
        seen |= fl
    if name == "nl_hover":
        # hover: no flags, state within a few LSB (a tiny pz/vz residue from the quantised
        # hover thrust is allowed; bit-exactness is checked above)
        assert seen == 0 and all(abs(v) < (1 << (f.FP - 12)) for x in tr["x"] for v in x)
    if name == "nl_large_angle":
        assert x0[2] == int(1.0 * 2 ** f.FP) and max(abs(x[2]) for x in tr["x"]) > x0[2] // 2
    if name == "nl_large_step":
        assert max(abs(x[2]) for x in tr["x"]) > n.HALF_PI, "fold path not reached"
    if name == "nl_freefall_kick":
        # the absolute thrust u+d really goes negative on the kick ticks, and the run recovers
        assert min(u + d for k in range(20) for u, d in zip(exp["u"][k], dist[k])) < 0
        peak = max(abs(v) for x in tr["x"] for v in x)
        assert max(abs(v) for v in tr["x"][-1]) < peak, "run did not stay bounded"
    if name in ("nl_step_x", "nl_large_angle", "nl_large_step"):
        assert seen & twin.FLAG_CLAMP, f"{name} never reached the thrust clamp"


@cocotb.test()
async def tick_latency_nl(dut):
    """TICK_LATENCY localparam is the worst case; the actual STEP-to-tick_done distance is
    TICK_LATENCY + 1 - (NRED - n_w) for a plant state whose angle needs n_w wrap steps."""
    p, f, c, n = _nl_setup()
    lat = expected_tick_latency_nl(p["N_MAC"], p["MUL_LAT"], _nred(f, n), n.NC)
    assert int(dut.TICK_LATENCY.value) == lat, "TICK_LATENCY differs from documented formula"
    await _start(dut)
    seen = set()
    for theta in (0, n.PI + 5, 5 * n.PI, -(1 << (f.WP - 1))):
        x0 = [0, 0, theta, 0, 0, 0]
        await setup_scenario(dut, x0, [0] * 6)
        n_w = _n_wraps(theta, n)
        await bus_write(dut, CTRL, CTRL_STEP)
        got = await wait_tick(dut)
        # the controller sees the saturated theta, but the plant wraps the full angle
        assert got == lat + 1 - (_nred(f, n) - n_w), f"theta={theta} n_w={n_w}: {got} cycles"
        seen.add(n_w)
    assert seen == {0, 1, 2, 3}, "latency test did not cover several wrap counts"


# --- pytest runners -------------------------------------------------------------

SRC = ["rtl/fxp_round_sat.v", "rtl/fxp_mul.v", "rtl/lqr_core.v", "rtl/plant_linear.v",
       "rtl/plant_nonlinear.v", "rtl/cordic_sincos.v", "rtl/tick_gen.v", "rtl/regfile.v",
       "rtl/lqr_system.v"]
SCENARIO_TESTS_NL = [f"scenario_bit_exact_nl/scenario={nm}" for nm in SCENARIOS_NL]


def _run(W, n_mac, mul_lat, testcase, rnd=(1, 1)):
    """Build lqr_system with PLANT=1 and run; checks that every requested test ran."""
    import xml.etree.ElementTree as ET
    from conftest import build_and_test, gen_params_for
    modes = ["nearest" if r else "trunc" for r in rnd]
    gdir, _ = gen_params_for(W, mode=modes[0], pmode=modes[1])
    xml = build_and_test("lqr_system", SRC,
                         {"W": W, "N_MAC": n_mac, "MUL_LAT": mul_lat, "DIV": 50000,
                          "ROUND": rnd[0], "PROUND": rnd[1], "PLANT": 1},
                         "test_lqr_system_nl", includes=[str(gdir)], testcase=testcase)
    ran = [tc.get("name") for tc in ET.parse(xml).getroot().iter("testcase")]
    assert sorted(ran) == sorted(testcase), f"ran {ran}, requested {testcase}"


def test_system_nonlinear():
    """Every SCENARIOS_NL scenario at W=18, default build + PLANT=1: RTL == twin each tick."""
    _run(18, 2, 0, SCENARIO_TESTS_NL + ["tick_latency_nl"])


def test_system_nonlinear_nmac12_mul2():
    """Large angle with 12 multipliers and MUL_LAT=2 (slowest controller timing; the plant
    pipeline is the same for every MUL_LAT)."""
    _run(18, 12, 2, ["scenario_bit_exact_nl/scenario=nl_large_angle", "tick_latency_nl"])


@pytest.mark.parametrize("rnd", [(0, 1), (1, 0)])
def test_system_nonlinear_rounding(rnd):
    """Controller (ROUND) and plant (PROUND) rounding independent with the nonlinear plant."""
    _run(18, 2, 0, ["scenario_bit_exact_nl/scenario=nl_large_angle"], rnd=rnd)

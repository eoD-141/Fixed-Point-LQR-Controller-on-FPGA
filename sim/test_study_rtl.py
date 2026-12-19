"""Closed-loop RTL vs twin, bit for bit, across controller word lengths (Task 8 study).

Default: W in (8, 24) x PLANT in (0, 1). With env LQR_SWEEP=1: W in 8..24. The plant setting
comes from env LQR_STUDY_WP (default 32) and LQR_STUDY_PMODE (default nearest), the controller
rounding modes from LQR_STUDY_MODES (comma list, default nearest); scripts/fxp_study.py --rtl
sets them per sweep. W above WP - 2 is skipped (the plant must be 2 bits wider). Each build
runs two
short study scenarios (step_xz 200 ticks, kick 100 ticks). The helpers are those of
test_lqr_system / test_lqr_system_nl (imported, not copied).

cocotb test functions are deliberately not named test_*, so pytest does not collect them.
"""
import os

import pytest

import cocotb

from model import study, twin, twin_nl
from scenarios import build_setup, run_scenario, to_ints
from test_lqr_system_nl import SRC, _nl_setup
from test_lqr_system import _start

RTL_SCENARIOS = {
    "step_xz": dict(study.STUDY_SCENARIOS["step_xz"], n_ticks=200),
    "kick": dict(study.STUDY_SCENARIOS["kick"], n_ticks=100),
}
STUDY_WP = int(os.environ.get("LQR_STUDY_WP", study.WP))
STUDY_PMODE = os.environ.get("LQR_STUDY_PMODE", study.PMODE)
STUDY_MODES = [m for m in os.environ.get("LQR_STUDY_MODES", "nearest").split(",") if m]
WS = [W for W in (range(8, 25) if os.environ.get("LQR_SWEEP") == "1" else (8, 24))
      if W <= study.max_w(STUDY_WP)]


@cocotb.test()
@cocotb.parametrize(scenario=[cocotb.Param(value=nm, name=nm) for nm in RTL_SCENARIOS])
async def study_bit_exact(dut, scenario):
    import json
    p = json.loads(os.environ["LQR_PARAMS"])
    if p["PLANT"] == 1:
        _, f, c, n = _nl_setup()
        step = lambda x, u, d: twin_nl.nl_plant_step(x, u, d, c, n, f)  # noqa: E731
    else:
        _, f, c = build_setup()
        step = None
    await _start(dut)
    x0, xr, nt, dist = to_ints(RTL_SCENARIOS[scenario], f)
    exp = twin.run_loop(x0, xr, nt, c, f, dist, plant_step_fn=step)
    tr = await run_scenario(dut, scenario, f, scenarios=RTL_SCENARIOS)
    for k in range(nt):
        x_after = exp["x_p"][k + 1] if k + 1 < nt else exp["x_p_end"]
        got = (tr["x"][k], tr["u"][k], tr["status"][k])
        want = (x_after, exp["u"][k], exp["flags"][k])
        assert got == want, f"W={p['W']} PLANT={p['PLANT']} {scenario} tick {k}: got {got} expected {want}"
    assert tr["tick_count"] == nt


@pytest.mark.parametrize("mode", STUDY_MODES)
@pytest.mark.parametrize("plant", [0, 1])
@pytest.mark.parametrize("W", WS)
def test_study_rtl(W, plant, mode):
    """RTL == twin every tick for the study scenarios at (W, PLANT, controller mode) and the
    plant setting (STUDY_WP, STUDY_PMODE); each setting gets its own generated-header folder."""
    import xml.etree.ElementTree as ET
    from conftest import build_and_test, gen_params_for
    gdir, f = gen_params_for(W, STUDY_WP, mode, STUDY_PMODE)
    want = [f"study_bit_exact/scenario={nm}" for nm in RTL_SCENARIOS]
    xml = build_and_test("lqr_system", SRC,
                         {"W": W, "N_MAC": 2, "MUL_LAT": 0, "DIV": 50000,
                          "ROUND": int(mode == "nearest"), "PROUND": int(STUDY_PMODE == "nearest"),
                          "PLANT": plant},
                         "test_study_rtl", includes=[str(gdir)], testcase=want)
    ran = [tc.get("name") for tc in ET.parse(xml).getroot().iter("testcase")]
    assert sorted(ran) == sorted(want), f"ran {ran}, requested {want}"
    assert not list(ET.parse(xml).getroot().iter("failure"))

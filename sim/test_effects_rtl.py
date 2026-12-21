"""Closed-loop RTL vs twin, bit for bit, for the hand-shifted fraction-bit formats of the
fixed-point effects study (model.fxp_effects E5, docs/results/fxp_effects.md).

The word-length sweep (test_study_rtl.py) only builds the range-analysis formats of
model.formats.choose. E5 moves one class (FS, FK or FU) by dF bits; this test builds the RTL
with such a header (model.gen_params.main(fmt=...)) and checks every tick of the study
scenarios step_xz (200 ticks) and kick (100 ticks) against the twin, both plants. Cases whose
constants do not fit (the build would be rejected) are not built.

cocotb test functions are reused from test_study_rtl (study_bit_exact).
"""
import pytest

from model import fxp_effects, params, twin, twin_nl
from model.formats import default_model

SRC_MOD = "test_study_rtl"
CASES = [(W, cls, dF) for W in fxp_effects.QPOINT_W for cls in fxp_effects.QPOINT_CLASSES
         for dF in fxp_effects.QPOINT_DF if dF != 0]


def _fits(g):
    Ad, Bd, K = default_model()
    try:
        twin.make_consts(g, Ad, Bd, K, params.PARAMS)
        twin_nl.make_nl_consts(g, params.PARAMS)
    except ValueError:
        return False
    return True


@pytest.mark.parametrize("plant", [0, 1])
@pytest.mark.parametrize("W,cls,dF", CASES)
def test_effects_rtl(W, cls, dF, plant):
    import xml.etree.ElementTree as ET
    from conftest import SIM_DIR, build_and_test
    from model import gen_params
    from test_study_rtl import RTL_SCENARIOS, SRC
    g = fxp_effects.shifted_formats(W, cls, dF)
    if not _fits(g):
        pytest.skip(f"constants do not fit {g}")
    gdir = SIM_DIR / f"sim_build_lqr_gen_W{W}_{cls}{dF:+d}"
    gen_params.main(fmt=g, out_vh=gdir / "lqr_params.vh", out_json=gdir / "default.json")
    want = [f"study_bit_exact/scenario={nm}" for nm in RTL_SCENARIOS]
    xml = build_and_test("lqr_system", SRC,
                         {"W": W, "N_MAC": 2, "MUL_LAT": 0, "DIV": 50000, "ROUND": 1,
                          "PROUND": 1, "PLANT": plant},
                         SRC_MOD, includes=[str(gdir)], testcase=want)
    ran = [tc.get("name") for tc in ET.parse(xml).getroot().iter("testcase")]
    assert sorted(ran) == sorted(want), f"ran {ran}, requested {want}"
    assert not list(ET.parse(xml).getroot().iter("failure"))

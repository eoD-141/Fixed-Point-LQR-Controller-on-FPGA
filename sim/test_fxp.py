"""cocotb tests (run inside the simulator) and pytest runners for fxp_round_sat / fxp_mul.

cocotb test functions are deliberately not named test_*, so pytest does not collect them.
"""
import json
import os
import random

import pytest

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import RisingEdge, Timer

from model.fixed import round_shift, saturate, to_unsigned

N_RANDOM = 2000
SEED = 20261211


def _params():
    return json.loads(os.environ["LQR_PARAMS"])


def _edges(w):
    lo, hi = -(1 << (w - 1)), (1 << (w - 1)) - 1
    return [lo, lo + 1, -1, 0, 1, hi - 1, hi]


def _vectors(w, rng, extra=()):
    lo, hi = -(1 << (w - 1)), (1 << (w - 1)) - 1
    return _edges(w) + list(extra) + [rng.randint(lo, hi) for _ in range(N_RANDOM)]


async def _check_round_sat(dut, din):
    p = _params()
    mode = "nearest" if p.get("ROUND", 1) else "trunc"
    dut.din.value = to_unsigned(din, p["IN_W"])
    await Timer(1, unit="ns")
    exp, exp_sat = saturate(round_shift(din, p["SHIFT"], mode), p["OUT_W"])
    got = dut.dout.value.to_signed()
    assert got == exp, f"din={din}: dout={got} expected {exp}"
    assert int(dut.sat.value) == int(exp_sat), f"din={din}: sat={int(dut.sat.value)} expected {int(exp_sat)}"


@cocotb.test()
async def round_sat_random_and_edges(dut):
    p = _params()
    rng = random.Random(SEED)
    s = p["SHIFT"]
    half = (1 << (s - 1)) if s > 0 else 0
    # values around rounding boundaries and saturation thresholds
    extra = []
    for k in (-3, -2, -1, 0, 1, 2, 3):
        extra += [(k << s) - half, (k << s) - half - 1, (k << s) + half, (k << s) + half - 1]
    top = (1 << (p["OUT_W"] - 1 + s)) if p["IN_W"] > p["OUT_W"] + s else 0
    if top:
        for d in (-2, -1, 0, 1, 2):
            extra += [top + d, -top + d, top + half + d, -top - half + d]
    lo, hi = -(1 << (p["IN_W"] - 1)), (1 << (p["IN_W"] - 1)) - 1
    extra = [v for v in extra if lo <= v <= hi]
    for v in _vectors(p["IN_W"], rng, extra):
        await _check_round_sat(dut, v)


@cocotb.test()
async def round_negative_half(dut):
    """Negative half-LSB: nearest rounds half toward +inf, trunc floors."""
    p = _params()
    s = p["SHIFT"]
    if s == 0:
        return
    half = 1 << (s - 1)
    for k in (-2, -1, 0, 1):
        for v in (k * (1 << s) - half, k * (1 << s) - half + 1, k * (1 << s) - half - 1):
            await _check_round_sat(dut, v)
    # concrete anchor independent of the model: -0.5 LSB -> 0 (nearest) / -1 (trunc)
    dut.din.value = to_unsigned(-half, p["IN_W"])
    await Timer(1, unit="ns")
    assert dut.dout.value.to_signed() == (0 if p.get("ROUND", 1) else -1)


@cocotb.test()
async def mul_random_and_edges(dut):
    p = _params()
    wa, wb, lat = p["WA"], p["WB"], p.get("LAT", 0)
    rng = random.Random(SEED)
    cases = [(x, y) for x in _edges(wa) for y in _edges(wb)]
    cases += [(rng.randint(-(1 << (wa - 1)), (1 << (wa - 1)) - 1),
               rng.randint(-(1 << (wb - 1)), (1 << (wb - 1)) - 1)) for _ in range(N_RANDOM)]
    if lat == 0:
        dut.clk.value = 0
        for a, b in cases:
            dut.a.value = to_unsigned(a, wa)
            dut.b.value = to_unsigned(b, wb)
            await Timer(1, unit="ns")
            assert dut.p.value.to_signed() == a * b, f"{a}*{b}"
    else:
        cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())
        await Timer(1, unit="ns")
        expected = []
        for i, (a, b) in enumerate(cases):
            dut.a.value = to_unsigned(a, wa)
            dut.b.value = to_unsigned(b, wb)
            expected.append(a * b)
            await RisingEdge(dut.clk)
            await Timer(1, unit="ns")
            # one new operand pair per clock: output after edge i is product of pair i-(lat-1)
            j = i - (lat - 1)
            if j >= 0:
                assert dut.p.value.to_signed() == expected[j], f"cycle {i}: pair {j}"


def _srcs(*names):
    return [f"rtl/{n}.v" for n in names]


@pytest.mark.parametrize("in_w,shift,out_w,rnd", [(39, 14, 18, 1), (39, 14, 18, 0), (19, 4, 8, 1), (51, 20, 24, 1),
                                                   (20, 0, 20, 1), (20, 0, 8, 0), (18, 4, 20, 1), (24, 6, 18, 1)])
def test_round_sat_runner(in_w, shift, out_w, rnd):
    from conftest import build_and_test
    build_and_test("fxp_round_sat", _srcs("fxp_round_sat"),
                   {"IN_W": in_w, "SHIFT": shift, "OUT_W": out_w, "ROUND": rnd}, "test_fxp",
                   testcase=["round_sat_random_and_edges", "round_negative_half"])


@pytest.mark.parametrize("wa,wb,lat", [(8, 8, 0), (18, 18, 0), (24, 24, 1), (24, 24, 2)])
def test_mul_runner(wa, wb, lat):
    from conftest import build_and_test
    build_and_test("fxp_mul", _srcs("fxp_mul"), {"WA": wa, "WB": wb, "LAT": lat}, "test_fxp",
                   testcase="mul_random_and_edges")

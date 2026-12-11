"""cocotb tests (run inside the simulator) and pytest runner for cordic_sincos.

Every result is compared bit for bit with model.twin_nl.cordic. The ATAN / CINV constants
come from the per-config generated header (defaults of the module); the cocotb side reads
the same constants from the JSON written next to it.

cocotb test functions are deliberately not named test_*, so pytest does not collect them.
"""
import json
import os
import random

import pytest

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge

from model import twin_nl
from model.fixed import from_unsigned, to_unsigned

SEED = 20261211
N_RANDOM = 500
MAX_CYCLES = 100


def _setup():
    from conftest import gen_default_json_dir
    p = json.loads(os.environ["LQR_PARAMS"])
    data = json.loads((gen_default_json_dir(None) / "default.json").read_text())
    n = twin_nl.NLConsts(**data["nl"])
    assert data["formats"]["WP"] == p["WC"] and n.NC == p["NC"]
    return p, data["formats"]["FP"], n


async def _start(dut):
    cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())
    dut.start.value = 0
    dut.z.value = 0
    dut.rst.value = 1
    for _ in range(2):
        await FallingEdge(dut.clk)
    dut.rst.value = 0
    await FallingEdge(dut.clk)


async def _run(dut, wc, z, during_busy=None):
    """One rotation from a falling edge. Returns (sin, cos, latency)."""
    dut.z.value = to_unsigned(z, wc)
    dut.start.value = 1
    for k in range(MAX_CYCLES):
        await FallingEdge(dut.clk)
        if k == 0:
            dut.start.value = 0
        if int(dut.done.value):
            dut.start.value = 0
            assert int(dut.busy.value) == 0, "busy still high with done"
            sn, cs = from_unsigned(int(dut.sin.value), wc), from_unsigned(int(dut.cos.value), wc)
            await FallingEdge(dut.clk)
            assert int(dut.done.value) == 0, "done is not a 1-cycle pulse"
            assert (from_unsigned(int(dut.sin.value), wc),
                    from_unsigned(int(dut.cos.value), wc)) == (sn, cs), "outputs not held"
            return sn, cs, k
        assert int(dut.busy.value) == 1, f"busy low at cycle {k} before done"
        if during_busy is not None:
            await during_busy(k)
    raise AssertionError("done never asserted")


@cocotb.test()
async def matches_twin_random(dut):
    p, fp, n = _setup()
    wc = p["WC"]
    rng = random.Random(SEED + wc)
    await _start(dut)
    zmax = (n.HALF_PI << (n.FC - fp))            # pi/2 as seen by the plant (frac FC)
    zq = int(round(1.5707963267948966 * 2 ** n.FC))     # pi/2 quantized directly at FC
    zs = [zmax, -zmax, zq, -zq, 0, 1, -1] + [rng.randint(-zmax, zmax) for _ in range(N_RANDOM)]
    for i, z in enumerate(zs):
        exp = twin_nl.cordic(z, n)
        sn, cs, k = await _run(dut, wc, z)
        assert (sn, cs) == exp, f"z[{i}]={z}: got {(sn, cs)} expected {exp}"
        assert k == n.NC, f"latency {k} expected {n.NC}"


@cocotb.test()
async def handshake(dut):
    p, _, n = _setup()
    wc = p["WC"]
    assert int(dut.LATENCY.value) == n.NC
    await _start(dut)
    z0 = 12345 << 8
    exp = twin_nl.cordic(z0, n)

    async def poke(k):                     # start while busy and a changing z are ignored
        dut.z.value = to_unsigned(-z0, wc)
        dut.start.value = 1
    sn, cs, k = await _run(dut, wc, z0, poke)
    dut.start.value = 0
    assert (sn, cs) == exp and k == n.NC
    # reset mid-rotation aborts
    dut.z.value = to_unsigned(z0, wc)
    dut.start.value = 1
    await FallingEdge(dut.clk)
    dut.start.value = 0
    for _ in range(5):
        await FallingEdge(dut.clk)
    assert int(dut.busy.value) == 1
    dut.rst.value = 1
    await FallingEdge(dut.clk)
    dut.rst.value = 0
    assert int(dut.busy.value) == 0 and int(dut.done.value) == 0
    for _ in range(n.NC + 3):
        await FallingEdge(dut.clk)
        assert int(dut.done.value) == 0, "done after reset abort"


# --- pytest runner ------------------------------------------------------------

@pytest.mark.parametrize("W,WP", [(18, 32), (18, 24)])
def test_cordic_runner(W, WP):
    from conftest import build_and_test, gen_params_for
    gdir, f = gen_params_for(W, WP)
    build_and_test("cordic_sincos", ["rtl/cordic_sincos.v"],
                   {"WC": WP, "NC": twin_nl.NC},
                   "test_cordic", includes=[str(gdir)])

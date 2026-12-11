"""cocotb tests (run inside the simulator) and pytest runner for plant_linear.

Every result is compared bit for bit with model.twin.plant_step. Ad, Bd and u_hover come
from model.gen_params, regenerated per W into a build directory (ruling R2); the cocotb
side reads the JSON written next to the header.

cocotb test functions are deliberately not named test_*, so pytest does not collect them.
"""
import json
import os
import random
from pathlib import Path

import pytest

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge

from model import twin
from model.fixed import from_unsigned, to_unsigned
from model.formats import Formats

ROOT = Path(__file__).resolve().parent.parent
SEED = 20261211
N_RANDOM = 300
MAX_CYCLES = 200
WP = 32


def _gen_dir(W):
    from conftest import gen_default_json_dir
    return gen_default_json_dir(W)


def expected_latency(mul_lat):
    """Documented plant_linear latency (module header): start edge -> done edge."""
    return 48 + mul_lat + 1


def _setup():
    p = json.loads(os.environ["LQR_PARAMS"])
    data = json.loads((_gen_dir(p["W"]) / "default.json").read_text())
    fm = data["formats"]
    f = Formats(W=fm["W"], FS=fm["FS"], FK=fm["FK"], FU=fm["FU"], WP=fm["WP"], FP=fm["FP"],
                FA=fm["FA"], FB=fm["FB"], mode=fm["mode"],
                pmode="nearest" if p["ROUND"] else "trunc")
    assert fm["pmode"] == f.pmode, "header generated for another plant rounding mode"
    assert (f.W, f.WP, f.FP, f.FA, f.FB, f.FU) == (p["W"], p["WP"], p["FP"], p["FA"], p["FB"], p["FU"])
    c = twin.Consts(K=data["K"], Ad=data["Ad"], Bd=data["Bd"], u_ff=data["u_ff"],
                    u_hover=data["u_hover"], u_min=data["u_min"], u_max=data["u_max"])
    return p, f, c


def _flat(values, w):
    acc = 0
    for i, v in enumerate(values):
        acc |= to_unsigned(v, w) << (i * w)
    return acc


def _unflat(value, n, w):
    v = int(value)
    return [from_unsigned(v >> (i * w), w) for i in range(n)]


async def _start(dut, c, f):
    cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())
    dut.start.value = 0
    dut.load.value = 0
    dut.x_init_flat.value = 0
    dut.u_flat.value = 0
    dut.d_flat.value = 0
    dut.uhover_flat.value = _flat(c.u_hover, f.W)          # R1: tied to the hover thrust
    dut.rst.value = 1
    for _ in range(2):
        await FallingEdge(dut.clk)
    dut.rst.value = 0
    await FallingEdge(dut.clk)


async def _load(dut, f, x):
    dut.x_init_flat.value = _flat(x, f.WP)
    dut.load.value = 1
    await FallingEdge(dut.clk)
    dut.load.value = 0
    assert _unflat(dut.x_flat.value, 6, f.WP) == x, "load did not take effect"


async def _step(dut, f, u, d, during_busy=None):
    """Run one update from a falling edge. Returns (x', sat, latency)."""
    dut.u_flat.value = _flat(u, f.W)
    dut.d_flat.value = _flat(d, f.W)
    dut.start.value = 1
    for k in range(MAX_CYCLES):
        await FallingEdge(dut.clk)
        if k == 0:
            dut.start.value = 0
        if int(dut.done.value):
            dut.start.value = 0          # a poke may have left start high
            assert int(dut.busy.value) == 0, "busy still high with done"
            x = _unflat(dut.x_flat.value, 6, f.WP)
            sat = int(dut.sat.value)
            await FallingEdge(dut.clk)
            assert int(dut.done.value) == 0, "done is not a 1-cycle pulse"
            assert _unflat(dut.x_flat.value, 6, f.WP) == x and int(dut.sat.value) == sat, \
                "outputs not held after done"
            return x, sat, k
        assert int(dut.busy.value) == 1, f"busy low at cycle {k} before done"
        if during_busy is not None:
            await during_busy(k)
    raise AssertionError("done never asserted")


def _rand_state(rng, f):
    lo, hi = -(1 << (f.WP - 1)), (1 << (f.WP - 1)) - 1
    kind = rng.randrange(4)
    if kind == 0:      # realistic: a few metres / rad scale
        s = 1 << (f.FP + 2)
        return [rng.randint(-s, s) for _ in range(6)]
    if kind == 1:
        return [rng.randint(lo, hi) for _ in range(6)]
    if kind == 2:
        return [rng.choice([lo, lo + 1, -1, 0, 1, hi - 1, hi]) for _ in range(6)]
    return [rng.randint(-8, 8) for _ in range(6)]


def _rand_inputs(rng, f):
    lo, hi = -(1 << (f.W - 1)), (1 << (f.W - 1)) - 1
    ext = [lo, lo + 1, -1, 0, 1, hi - 1, hi]
    def one():
        k = rng.randrange(3)
        return rng.choice(ext) if k == 0 else rng.randint(lo, hi) if k == 1 else rng.randint(lo // 8, hi // 8)
    return [one(), one()], [one(), one()]


@cocotb.test()
async def matches_twin_random(dut):
    p, f, c = _setup()
    rng = random.Random(SEED + f.W)
    await _start(dut, c, f)
    x = [0] * 6
    for n in range(N_RANDOM):
        if n % 3 == 0 or n == 0:                     # fresh state; otherwise chain on the RTL state
            x = _rand_state(rng, f)
            await _load(dut, f, x)
        u, d = _rand_inputs(rng, f)
        exp_x, exp_sat = twin.plant_step(x, u, d, c, f)
        x, sat, _ = await _step(dut, f, u, d)
        assert x == exp_x, f"vector {n}: x={x} expected {exp_x}"
        assert sat == int(exp_sat), f"vector {n}: sat={sat} expected {int(exp_sat)}"


@cocotb.test()
async def load_initial_state(dut):
    p, f, c = _setup()
    rng = random.Random(SEED + 1)
    await _start(dut, c, f)
    assert _unflat(dut.x_flat.value, 6, f.WP) == [0] * 6 and int(dut.sat.value) == 0, "reset state"
    for _ in range(5):
        x0 = _rand_state(rng, f)
        await _load(dut, f, x0)
        assert int(dut.busy.value) == 0 and int(dut.done.value) == 0 and int(dut.sat.value) == 0
    # hover input, zero disturbance, zero state: stays at the origin, no saturation
    await _load(dut, f, [0] * 6)
    x, sat, _ = await _step(dut, f, c.u_hover, [0, 0])
    assert x == [0] * 6 and sat == 0
    # load is ignored while busy: the step finishes on the pre-load state
    x0 = _rand_state(rng, f)
    await _load(dut, f, x0)
    u, d = _rand_inputs(rng, f)
    exp, _ = twin.plant_step(x0, u, d, c, f)
    other = _rand_state(rng, f)

    async def poke(k):
        if k == 5:
            dut.x_init_flat.value = _flat(other, f.WP)
            dut.load.value = 1
        else:
            dut.load.value = 0
    x, _, _ = await _step(dut, f, u, d, poke)
    dut.load.value = 0
    assert x == exp, "load while busy changed the result"


@cocotb.test()
async def saturates(dut):
    p, f, c = _setup()
    rng = random.Random(SEED + 2)
    await _start(dut, c, f)
    hi, lo = (1 << (f.WP - 1)) - 1, -(1 << (f.WP - 1))
    seen_pos = seen_neg = False
    for n in range(40):
        x0 = [hi - rng.randint(0, 3), lo + rng.randint(0, 3), hi, lo, hi - 1, lo + 1]
        if n % 2:
            x0 = [-v - 1 for v in x0]
        await _load(dut, f, x0)
        u, d = _rand_inputs(rng, f)
        exp_x, exp_sat = twin.plant_step(x0, u, d, c, f)
        x, sat, _ = await _step(dut, f, u, d)
        assert (x, sat) == (exp_x, int(exp_sat)), f"vector {n}"
        seen_pos |= any(v == hi for v in x)
        seen_neg |= any(v == lo for v in x)
    assert seen_pos or seen_neg
    # sat is held after done, then cleared by the next (non-saturating) start
    await _load(dut, f, [hi] * 6)
    x, sat, _ = await _step(dut, f, c.u_hover, [0, 0])
    assert sat == 1 and any(v == hi for v in x)
    for _ in range(5):
        await FallingEdge(dut.clk)
        assert int(dut.sat.value) == 1, "sat not held"
    await _load(dut, f, [0] * 6)
    _, sat, _ = await _step(dut, f, c.u_hover, [0, 0])
    assert sat == 0, "sat not cleared by next step"


@cocotb.test()
async def latency_and_handshake(dut):
    p, f, c = _setup()
    lat = expected_latency(p["MUL_LAT"])
    assert int(dut.LATENCY.value) == lat, "LATENCY localparam differs from documented formula"
    await _start(dut, c, f)
    x = [1 << 10] * 6
    await _load(dut, f, x)
    for _ in range(3):
        exp, _ = twin.plant_step(x, [5, 5], [0, 0], c, f)
        x, _, k = await _step(dut, f, [5, 5], [0, 0])
        assert k == lat, f"latency {k} expected {lat}"
        assert x == exp
    # start while busy is ignored (and does not restart the step)
    x0 = [1 << 12] * 6
    await _load(dut, f, x0)
    exp, _ = twin.plant_step(x0, [7, 9], [1, 0], c, f)

    async def poke(k):
        dut.u_flat.value = 0                     # inputs may change after start
        dut.start.value = 1
    x, _, k = await _step(dut, f, [7, 9], [1, 0], poke)
    dut.start.value = 0
    assert x == exp and k == lat
    # reset mid-step aborts
    await _load(dut, f, x0)
    dut.start.value = 1
    await FallingEdge(dut.clk)
    dut.start.value = 0
    for _ in range(4):
        await FallingEdge(dut.clk)
    assert int(dut.busy.value) == 1
    dut.rst.value = 1
    await FallingEdge(dut.clk)
    dut.rst.value = 0
    assert int(dut.busy.value) == 0 and int(dut.done.value) == 0
    assert _unflat(dut.x_flat.value, 6, f.WP) == [0] * 6 and int(dut.sat.value) == 0


# --- pytest runner ------------------------------------------------------------

@pytest.mark.parametrize("W,mul_lat,pround", [(8, 0, 1), (18, 0, 1), (24, 0, 1), (18, 1, 1),
                                               (24, 2, 1), (18, 0, 0)])
def test_plant_linear_runner(W, mul_lat, pround):
    from conftest import build_and_test, gen_params_for
    gdir, f = gen_params_for(W, WP, pmode="nearest" if pround else "trunc")
    build_and_test("plant_linear", ["rtl/fxp_round_sat.v", "rtl/fxp_mul.v", "rtl/plant_linear.v"],
                   {"W": W, "WP": WP, "FP": f.FP, "FA": f.FA, "FB": f.FB, "FU": f.FU,
                    "ROUND": pround, "MUL_LAT": mul_lat},
                   "test_plant_linear", includes=[str(gdir)])

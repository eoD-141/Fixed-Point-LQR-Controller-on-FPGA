"""cocotb tests (run inside the simulator) and pytest runner for plant_nonlinear.

Every result is compared bit for bit with model.twin_nl.nl_plant_step (states and sat), and
every step's start -> done latency with the exact cycle count documented in the module
header. The constants come from model.gen_params, regenerated per config into a build
directory; the cocotb side reads the JSON written next to the header.

cocotb test functions are deliberately not named test_*, so pytest does not collect them.
"""
import json
import os
import random

import pytest

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge

from model import twin, twin_nl
from model.fixed import from_unsigned, to_unsigned
from model.formats import Formats

SEED = 20261211
N_RANDOM = 300
MAX_CYCLES = 200


def n_wraps(theta, n):
    """Wrap iterations of reduce_angle (one +-TWO_PI per cycle in the RTL)."""
    k = 0
    while theta > n.PI:
        theta, k = theta - n.TWO_PI, k + 1
    while theta < -n.PI:
        theta, k = theta + n.TWO_PI, k + 1
    return k


def expected_cycles(theta, n, mul_lat):
    """Documented plant_nonlinear step time (module header): start edge -> done edge.
    The plant's pipeline is fixed, so mul_lat does not change it."""
    return n_wraps(theta, n) + n.NC + 15


def expected_latency(f, n, mul_lat):
    """Documented LATENCY localparam: the worst case over all WP-bit theta."""
    nred = -(-((1 << (f.WP - 1)) - n.PI) // n.TWO_PI)
    return nred + n.NC + 15


def _setup():
    from conftest import gen_default_json_dir
    p = json.loads(os.environ["LQR_PARAMS"])
    data = json.loads((gen_default_json_dir(p["W"]) / "default.json").read_text())
    fm = data["formats"]
    f = Formats(W=fm["W"], FS=fm["FS"], FK=fm["FK"], FU=fm["FU"], WP=fm["WP"], FP=fm["FP"],
                FA=fm["FA"], FB=fm["FB"], mode=fm["mode"],
                pmode="nearest" if p["ROUND"] else "trunc")
    assert fm["pmode"] == f.pmode, "header generated for another plant rounding mode"
    assert (f.W, f.WP, f.FP, f.FA, f.FB, f.FU) == (p["W"], p["WP"], p["FP"], p["FA"], p["FB"], p["FU"])
    c = twin.Consts(K=data["K"], Ad=data["Ad"], Bd=data["Bd"], u_ff=data["u_ff"],
                    u_hover=data["u_hover"], u_min=data["u_min"], u_max=data["u_max"])
    n = twin_nl.NLConsts(**data["nl"])
    return p, f, c, n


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
    dut.uhover_flat.value = _flat(c.u_hover, f.W)          # unused by the nonlinear plant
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


async def _check_step(dut, p, f, c, n, x, u, d, tag):
    exp_x, exp_sat = twin_nl.nl_plant_step(x, u, d, c, n, f)
    xr, sat, k = await _step(dut, f, u, d)
    assert xr == exp_x, f"{tag}: x={xr} expected {exp_x}"
    assert sat == int(exp_sat), f"{tag}: sat={sat} expected {int(exp_sat)}"
    assert k == expected_cycles(x[2], n, p["MUL_LAT"]), f"{tag}: {k} cycles"
    return xr, sat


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


def _rand_inputs(rng, f, c):
    """Thrusts mostly in [0, u_max] (incl. both ends), sometimes the full W range; d != 0."""
    lo, hi = -(1 << (f.W - 1)), (1 << (f.W - 1)) - 1
    umax = c.u_max

    def thrust():
        k = rng.randrange(4)
        if k == 0:
            return rng.choice([0, umax, lo, hi])
        if k == 1:
            return rng.randint(lo, hi)
        return rng.randint(0, umax)

    def dist():
        v = 0
        while v == 0:
            v = rng.choice([lo, hi, -1, 1]) if rng.randrange(4) == 0 else rng.randint(lo // 8, hi // 8)
        return v
    return [thrust(), thrust()], [dist(), dist()]


@cocotb.test()
async def matches_twin_random(dut):
    p, f, c, n = _setup()
    rng = random.Random(SEED + f.W + f.WP)
    await _start(dut, c, f)
    x = [0] * 6
    for i in range(N_RANDOM):
        if i % 3 == 0:                     # fresh state; otherwise chain on the RTL state
            x = _rand_state(rng, f)
            await _load(dut, f, x)
        u, d = _rand_inputs(rng, f, c)
        x, _ = await _check_step(dut, p, f, c, n, x, u, d, f"vector {i}")


@cocotb.test()
async def nl_angle_edges(dut):
    p, f, c, n = _setup()
    rng = random.Random(SEED + 3)
    await _start(dut, c, f)
    lo, hi = -(1 << (f.WP - 1)), (1 << (f.WP - 1)) - 1
    thetas = [0, 1, -1]
    for a in (n.PI, n.HALF_PI):
        for e in (-1, 0, 1):
            thetas += [a + e, -a + e]
    for j in range(1, 4):                  # wrap boundaries PI + j*TWO_PI (+-1 LSB)
        for e in (-1, 0, 1):
            for v in (n.PI + j * n.TWO_PI + e, -n.PI - j * n.TWO_PI + e):
                if lo <= v <= hi:
                    thetas.append(v)
    thetas += [hi, hi - 1, lo, lo + 1]     # +-2^(WP-1-FP) rad
    worst = 0
    umax = c.u_max
    for i, th in enumerate(thetas):
        x = [rng.randint(-(1 << f.FP), 1 << f.FP) for _ in range(6)]
        x[2] = th
        await _load(dut, f, x)
        u, d = [umax, umax // 3], [rng.randint(1, 50), -rng.randint(1, 50)]
        await _check_step(dut, p, f, c, n, x, u, d, f"theta[{i}]={th}")
        worst = max(worst, expected_cycles(th, n, p["MUL_LAT"]))
    assert int(dut.LATENCY.value) == expected_latency(f, n, p["MUL_LAT"])
    assert worst == int(dut.LATENCY.value), "theta = -2^(WP-1) must take LATENCY cycles"


@cocotb.test()
async def load_initial_state(dut):
    p, f, c, n = _setup()
    rng = random.Random(SEED + 1)
    await _start(dut, c, f)
    assert _unflat(dut.x_flat.value, 6, f.WP) == [0] * 6 and int(dut.sat.value) == 0, "reset state"
    for _ in range(5):
        x0 = _rand_state(rng, f)
        await _load(dut, f, x0)
        assert int(dut.busy.value) == 0 and int(dut.done.value) == 0 and int(dut.sat.value) == 0
    # hover thrust, zero state: stays (almost) at the origin, no saturation
    await _load(dut, f, [0] * 6)
    await _check_step(dut, p, f, c, n, [0] * 6, c.u_hover, [0, 0], "hover")
    # load is ignored while busy: the step finishes on the pre-load state
    x0 = _rand_state(rng, f)
    x0[2] = 5 * n.PI                       # two wrap steps: known phase boundaries
    n_w = n_wraps(x0[2], n)
    assert n_w == 2
    await _load(dut, f, x0)
    u, d = _rand_inputs(rng, f, c)
    exp, _ = twin_nl.nl_plant_step(x0, u, d, c, n, f)
    other = _rand_state(rng, f)
    # poke(k) runs after falling edge k (start edge = 0): wrap steps are edges 1..n_w, the
    # CORDIC runs to edge n_w+1+NC, the multiplies from n_w+2+NC to the done edge.
    done_k = expected_cycles(x0[2], n, p["MUL_LAT"])
    pokes = (1, n_w + 1 + n.NC // 2, n_w + 2 + n.NC + 1)
    assert pokes[0] <= n_w and pokes[1] < n_w + 1 + n.NC and n_w + 2 + n.NC <= pokes[2] < done_k

    async def poke(k):
        if k in pokes:                     # during the wrap, the CORDIC and the multiply phase
            dut.x_init_flat.value = _flat(other, f.WP)
            dut.load.value = 1
        else:
            dut.load.value = 0
    x, _, _ = await _step(dut, f, u, d, poke)
    dut.load.value = 0
    assert x == exp, "load while busy changed the result"


@cocotb.test()
async def saturates(dut):
    p, f, c, n = _setup()
    rng = random.Random(SEED + 2)
    await _start(dut, c, f)
    hi, lo = (1 << (f.WP - 1)) - 1, -(1 << (f.WP - 1))
    seen_pos = seen_neg = False
    for i in range(40):
        x0 = [hi - rng.randint(0, 3), lo + rng.randint(0, 3), rng.randint(lo, hi), lo, hi - 1, lo + 1]
        if i % 2:
            x0 = [-v - 1 for v in x0]
        await _load(dut, f, x0)
        u, d = _rand_inputs(rng, f, c)
        x, _ = await _check_step(dut, p, f, c, n, x0, u, d, f"vector {i}")
        seen_pos |= any(v == hi for v in x)
        seen_neg |= any(v == lo for v in x)
    assert seen_pos and seen_neg
    # sat is held after done, then cleared by the next (non-saturating) start
    x0 = [hi, hi, 0, hi, hi, hi]
    await _load(dut, f, x0)
    _, sat = await _check_step(dut, p, f, c, n, x0, c.u_hover, [0, 0], "sat hold")
    assert sat == 1
    for _ in range(5):
        await FallingEdge(dut.clk)
        assert int(dut.sat.value) == 1, "sat not held"
    await _load(dut, f, [0] * 6)
    _, sat = await _check_step(dut, p, f, c, n, [0] * 6, c.u_hover, [0, 0], "sat clear")
    assert sat == 0, "sat not cleared by next step"


@cocotb.test()
async def latency_and_handshake(dut):
    p, f, c, n = _setup()
    await _start(dut, c, f)
    # start while busy is ignored (and does not restart the step); inputs may change
    x0 = [1 << 12] * 6
    x0[2] = 5 * n.PI                       # two wraps
    await _load(dut, f, x0)
    exp, _ = twin_nl.nl_plant_step(x0, [7, 9], [1, 0], c, n, f)

    async def poke(k):
        dut.u_flat.value = 0
        dut.d_flat.value = _flat([100, -100], f.W)
        dut.start.value = 1
    x, _, k = await _step(dut, f, [7, 9], [1, 0], poke)
    dut.start.value = 0
    assert x == exp and k == expected_cycles(x0[2], n, p["MUL_LAT"])
    # reset mid-step aborts, in each phase (reduction, CORDIC, multiplies)
    for at in (1, 6, n.NC + 6):
        await _load(dut, f, x0)
        dut.start.value = 1
        await FallingEdge(dut.clk)
        dut.start.value = 0
        for _ in range(at):
            await FallingEdge(dut.clk)
        assert int(dut.busy.value) == 1
        dut.rst.value = 1
        await FallingEdge(dut.clk)
        dut.rst.value = 0
        assert int(dut.busy.value) == 0 and int(dut.done.value) == 0
        assert _unflat(dut.x_flat.value, 6, f.WP) == [0] * 6 and int(dut.sat.value) == 0
        for _ in range(expected_latency(f, n, p["MUL_LAT"]) + 3):
            await FallingEdge(dut.clk)
            assert int(dut.done.value) == 0 and int(dut.busy.value) == 0, "activity after reset"
        # a full step works after the abort
        await _load(dut, f, x0)
        await _check_step(dut, p, f, c, n, x0, [7, 9], [1, 0], f"after reset at {at}")


# --- pytest runner ------------------------------------------------------------

@pytest.mark.parametrize("W,WP,mul_lat,pround", [
    (18, 32, 0, 1), (18, 32, 2, 1), (18, 32, 0, 0), (18, 32, 2, 0),
    (8, 32, 1, 1), (24, 32, 0, 1), (18, 24, 0, 1)])
def test_plant_nonlinear_runner(W, WP, mul_lat, pround):
    from conftest import build_and_test, gen_params_for
    gdir, f = gen_params_for(W, WP, pmode="nearest" if pround else "trunc")
    build_and_test("plant_nonlinear",
                   ["rtl/fxp_round_sat.v", "rtl/fxp_mul.v", "rtl/cordic_sincos.v",
                    "rtl/plant_nonlinear.v"],
                   {"W": W, "WP": WP, "FP": f.FP, "FA": f.FA, "FB": f.FB, "FU": f.FU,
                    "ROUND": pround, "MUL_LAT": mul_lat},
                   "test_plant_nonlinear", includes=[str(gdir)])

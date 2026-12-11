"""cocotb tests (run inside the simulator) and pytest runner for lqr_core.

Every result is compared bit for bit with model.twin.ctrl_step. Constants (K, u_ff,
u_min, u_max) come from model.gen_params, regenerated per W into a build directory
(ruling R2); the cocotb side reads the JSON written next to the header.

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
N_DEFAULT = 500          # vectors for the default build (W=18, N_MAC=2)
N_OTHER = 150            # vectors for the other 14 builds (runtime)
MAX_CYCLES = 100


def _gen_dir(W):
    from conftest import gen_default_json_dir
    return gen_default_json_dir(W)


def _params():
    return json.loads(os.environ["LQR_PARAMS"])


def expected_latency(n_mac, mul_lat):
    """Documented lqr_core latency (module header): start edge -> done edge."""
    return 12 // n_mac + mul_lat + 2 + (1 if n_mac >= 6 else 0)


def _setup():
    """(params, Formats, Consts) for the build under test."""
    p = _params()
    data = json.loads((_gen_dir(p["W"]) / "default.json").read_text())
    fm = data["formats"]
    f = Formats(W=fm["W"], FS=fm["FS"], FK=fm["FK"], FU=fm["FU"], WP=fm["WP"], FP=fm["FP"],
                FA=fm["FA"], FB=fm["FB"], mode="nearest" if p["ROUND"] else "trunc",
                pmode=fm.get("pmode", "nearest"))
    assert (f.W, f.FS, f.FK, f.FU) == (p["W"], p["FS"], p["FK"], p["FU"])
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


async def _start(dut):
    cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())
    dut.start.value = 0
    dut.rst.value = 1
    for _ in range(2):
        await FallingEdge(dut.clk)
    dut.rst.value = 0
    await FallingEdge(dut.clk)


def _drive(dut, W, x, x_ref, c):
    dut.x_flat.value = _flat(x, W)
    dut.xref_flat.value = _flat(x_ref, W)
    dut.k_flat.value = _flat(c.K[0] + c.K[1], W)
    dut.uff_flat.value = _flat(c.u_ff, W)
    dut.umin.value = to_unsigned(c.u_min, W)
    dut.umax.value = to_unsigned(c.u_max, W)


async def _step(dut, W, x, x_ref, c, during_busy=None):
    """Run one evaluation from a falling edge. Returns (u, flags, latency).

    latency = k where edge 0 samples start and done is high after edge k.
    during_busy(k) is awaited at each falling edge while busy (k >= 1).
    """
    _drive(dut, W, x, x_ref, c)
    dut.start.value = 1
    for k in range(MAX_CYCLES):
        await FallingEdge(dut.clk)
        if k == 0:
            dut.start.value = 0
        if int(dut.done.value):
            dut.start.value = 0          # a poke may have left start high
            assert int(dut.busy.value) == 0, "busy still high with done"
            u = _unflat(dut.u_flat.value, 2, W)
            flags = int(dut.flags.value)
            await FallingEdge(dut.clk)
            assert int(dut.done.value) == 0, "done is not a 1-cycle pulse"
            assert _unflat(dut.u_flat.value, 2, W) == u and int(dut.flags.value) == flags, \
                "outputs not held after done"
            return u, flags, k
        assert int(dut.busy.value) == 1, f"busy low at cycle {k} before done"
        if during_busy is not None:
            await during_busy(k)
    raise AssertionError("done never asserted")


def _vectors(W, rng, n):
    """x, x_ref pairs: realistic (small errors), full range, and near the limits."""
    lo, hi = -(1 << (W - 1)), (1 << (W - 1)) - 1
    near = [lo, lo + 1, lo + 2, -1, 0, 1, hi - 2, hi - 1, hi]
    out = []
    for k in range(n):
        kind = k % 3
        if kind == 0:      # small errors around a reference (normal operation)
            r = [rng.randint(lo // 4, hi // 4) for _ in range(6)]
            span = max(1, 1 << max(0, W - 7))
            x = [ri + rng.randint(-span, span) for ri in r]
        elif kind == 1:    # anywhere in range
            r = [rng.randint(lo, hi) for _ in range(6)]
            x = [rng.randint(lo, hi) for _ in range(6)]
        else:              # near the limits
            r = [rng.choice(near) for _ in range(6)]
            x = [rng.choice(near) for _ in range(6)]
        out.append((x, r))
    return out


@cocotb.test()
async def matches_twin_random(dut):
    p, f, c = _setup()
    W = f.W
    n = N_DEFAULT if (W == 18 and p["N_MAC"] == 2) else N_OTHER
    rng = random.Random(SEED)
    await _start(dut)
    seen = 0
    for x, r in _vectors(W, rng, n):
        exp_u, exp_fl = twin.ctrl_step(x, r, c, f)
        u, fl, lat = await _step(dut, W, x, r, c)
        assert (u, fl) == (exp_u, exp_fl), f"x={x} x_ref={r}: got {u},{fl:03b} expected {exp_u},{exp_fl:03b}"
        assert lat == expected_latency(p["N_MAC"], p["MUL_LAT"])
        seen |= exp_fl
    assert seen & twin.FLAG_ERR_SAT and seen & twin.FLAG_CLAMP, f"flag coverage {seen:03b}"


@cocotb.test()
async def matches_twin_random_gains(dut):
    """Random K / u_ff / limits: exercises output saturation (flag bit1) as well."""
    p, f, c0 = _setup()
    W = f.W
    lo, hi = -(1 << (W - 1)), (1 << (W - 1)) - 1
    rng = random.Random(SEED + 1)
    await _start(dut)
    seen = 0
    for x, r in _vectors(W, rng, 120):
        a, b = sorted(rng.randint(lo, hi) for _ in range(2))
        c = twin.Consts(K=[[rng.randint(lo, hi) for _ in range(6)] for _ in range(2)],
                        Ad=c0.Ad, Bd=c0.Bd, u_ff=[rng.randint(lo, hi) for _ in range(2)],
                        u_hover=c0.u_hover, u_min=a, u_max=b)
        exp = twin.ctrl_step(x, r, c, f)
        u, fl, _ = await _step(dut, W, x, r, c)
        assert (u, fl) == exp, f"x={x} x_ref={r} K={c.K}: got {u},{fl:03b} expected {exp}"
        seen |= exp[1]
    assert seen == 0b111, f"flag coverage {seen:03b}"


@cocotb.test()
async def error_saturates_at_extremes(dut):
    p, f, c = _setup()
    W = f.W
    lo, hi = -(1 << (W - 1)), (1 << (W - 1)) - 1
    await _start(dut)
    for x, r in (([lo] * 6, [hi] * 6), ([hi] * 6, [lo] * 6),
                 ([lo, 0, 0, 0, 0, 0], [hi, 0, 0, 0, 0, 0]),
                 ([0, 0, 0, 0, 0, hi], [0, 0, 0, 0, 0, lo])):
        exp = twin.ctrl_step(x, r, c, f)
        assert exp[1] & twin.FLAG_ERR_SAT
        got = await _step(dut, W, x, r, c)
        assert got[:2] == exp, f"x={x} x_ref={r}: got {got[:2]} expected {exp}"


@cocotb.test()
async def start_while_busy_ignored(dut):
    p, f, c = _setup()
    W = f.W
    lat = expected_latency(p["N_MAC"], p["MUL_LAT"])
    rng = random.Random(SEED + 2)
    await _start(dut)
    x, r = [rng.randint(-(1 << (W - 3)), 1 << (W - 3)) for _ in range(6)], [0] * 6
    exp = twin.ctrl_step(x, r, c, f)

    async def poke(k):
        # pulse start with different operands and scramble every input while busy
        dut.start.value = 1
        _drive(dut, W, [rng.randint(-(1 << (W - 1)), (1 << (W - 1)) - 1) for _ in range(6)],
               [rng.randint(-(1 << (W - 1)), (1 << (W - 1)) - 1) for _ in range(6)],
               twin.Consts(K=[[rng.randint(-99, 99) for _ in range(6)] for _ in range(2)],
                           Ad=c.Ad, Bd=c.Bd, u_ff=[rng.randint(-99, 99)] * 2,
                           u_hover=c.u_hover, u_min=-5, u_max=5))

    u, fl, k = await _step(dut, W, x, r, c, during_busy=poke)
    assert (u, fl) == exp and k == lat, f"got {u},{fl},{k} expected {exp},{lat}"

    # rst in the middle of a step: busy, done, u_flat, flags all cleared
    await FallingEdge(dut.clk)
    hi = (1 << (W - 1)) - 1
    _drive(dut, W, [hi] * 6, [-hi] * 6, c)
    dut.start.value = 1
    await FallingEdge(dut.clk)
    dut.start.value = 0
    await FallingEdge(dut.clk)
    assert int(dut.busy.value) == 1
    dut.rst.value = 1
    await FallingEdge(dut.clk)
    dut.rst.value = 0
    assert int(dut.busy.value) == 0 and int(dut.done.value) == 0
    assert int(dut.u_flat.value) == 0 and int(dut.flags.value) == 0
    for _ in range(lat + 2):
        await FallingEdge(dut.clk)
        assert int(dut.done.value) == 0 and int(dut.busy.value) == 0, "aborted step completed"
    # and the core works normally afterwards
    u, fl, k = await _step(dut, W, x, r, c)
    assert (u, fl) == exp and k == lat


@cocotb.test()
async def latency(dut):
    p, f, c = _setup()
    lat = expected_latency(p["N_MAC"], p["MUL_LAT"])
    assert lat <= 12 // p["N_MAC"] + p["MUL_LAT"] + 5                      # ruling R4 bound
    assert int(dut.LATENCY.value) == lat, "LATENCY localparam differs from documented formula"
    await _start(dut)
    for _ in range(3):
        *_, k = await _step(dut, f.W, [1] * 6, [0] * 6, c)
        assert k == lat, f"latency {k} expected {lat}"
    # back-to-back: start in the cycle right after done
    *_, k = await _step(dut, f.W, [5] * 6, [0] * 6, c)
    assert k == lat


# --- pytest runner ------------------------------------------------------------

CORE_CASES = ([(n, 18, m) for n in (1, 2, 3, 6, 12) for m in (0, 2)]
              + [(n, w, 0) for n in (1, 2, 3, 6) for w in (8, 24)]
              + [(12, 8, 0), (12, 24, 0), (3, 18, 1), (1, 24, 1), (6, 24, 2)])


@pytest.mark.parametrize("n_mac,W,mul_lat", CORE_CASES)
def test_lqr_core_runner(n_mac, W, mul_lat):
    from conftest import build_and_test
    from conftest import gen_params_for
    gdir, f = gen_params_for(W)
    build_and_test("lqr_core", ["rtl/fxp_round_sat.v", "rtl/fxp_mul.v", "rtl/lqr_core.v"],
                   {"W": W, "FS": f.FS, "FK": f.FK, "FU": f.FU, "N_MAC": n_mac, "ROUND": 1,
                    "MUL_LAT": mul_lat},
                   "test_lqr_core", includes=[str(gdir)])


def test_lqr_core_trunc_runner():
    """Truncating rounding mode at the default width."""
    from conftest import build_and_test
    from conftest import gen_params_for
    gdir, f = gen_params_for(18)
    build_and_test("lqr_core", ["rtl/fxp_round_sat.v", "rtl/fxp_mul.v", "rtl/lqr_core.v"],
                   {"W": 18, "FS": f.FS, "FK": f.FK, "FU": f.FU, "N_MAC": 2, "ROUND": 0,
                    "MUL_LAT": 0},
                   "test_lqr_core", includes=[str(gdir)])

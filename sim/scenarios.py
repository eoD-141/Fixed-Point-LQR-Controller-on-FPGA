"""Closed-loop scenarios and host-bus helpers for lqr_system tests.

SCENARIOS holds values in physical units (metres, radians, m/s, rad/s, newtons); `to_ints`
converts them to the integer words of a given model.formats.Formats, exactly as the bit-exact
twin (model.twin.run_loop) consumes them:

    x0     plant initial state      (WP, FP)   -> X0 registers
    x_ref  reference                (W,  FS)   -> XREF registers
    dist   {tick: [d1, d2]} thrust  (W,  FU)   -> DIST registers, armed before that tick

The async helpers assume they are called right after a falling clock edge, and return right
after one (all signals are driven at falling edges, sampled by the DUT at rising edges).
"""
import json
import os

from cocotb.triggers import FallingEdge

from model import twin
from model.fixed import from_unsigned, quantize, to_unsigned
from model.formats import Formats

# --- register map (docs/register_map.md) ---------------------------------------
CTRL, STATUS, TICK_COUNT, ID = 0x00, 0x01, 0x02, 0x03
K0, XREF0, UFF0, UMIN, UMAX, DIST0, COMMIT = 0x10, 0x20, 0x26, 0x28, 0x29, 0x2A, 0x2C
X00, X_0, U0 = 0x30, 0x38, 0x3E
CTRL_RUN, CTRL_STEP, CTRL_SOFT_RESET, CTRL_LOAD_X0 = 1, 2, 4, 8
CTRL_COMMIT_PENDING = 16          # read-only
ST_ERR_SAT, ST_OUT_SAT, ST_CLAMP, ST_PLANT_SAT, ST_OVERRUN = 1, 2, 4, 8, 16
ID_VALUE = 0x4C515201

MAX_TICK_CYCLES = 400            # watchdog for one tick (actual: lqr_system TICK_LATENCY + 1)

# Kept to a few hundred ticks (Ts = 1 ms) so the RTL suite stays fast.
SCENARIOS = {
    # at the origin with zero reference: u = u_ff = hover thrust, state stays 0
    "hover": {"x0": [0.0] * 6, "x_ref": [0.0] * 6, "n_ticks": 100, "dist": {}},
    # 1 m step in px (tilts, then the thrust clamp engages)
    "step_x": {"x0": [0.0] * 6, "x_ref": [1.0, 0.0, 0.0, 0.0, 0.0, 0.0], "n_ticks": 300,
               "dist": {}},
    # 1 m step in pz (climb; thrust clamp at F_max)
    "step_z": {"x0": [0.0] * 6, "x_ref": [0.0, 1.0, 0.0, 0.0, 0.0, 0.0], "n_ticks": 300,
               "dist": {}},
    # differential kick +0.1 N / -0.1 N for 20 ms: stays inside the thrust limits
    "kick": {"x0": [0.0] * 6, "x_ref": [0.0] * 6, "n_ticks": 300,
             "dist": {k: [0.1, -0.1] for k in range(20)}},
    # off-origin start plus a +0.3 N / -0.3 N kick for 10 ms: drives a rotor into the
    # thrust clamp (STATUS bit2), then recovers
    "kick_saturating": {"x0": [0.05, -0.05, 0.1, 0.0, 0.0, 0.0], "x_ref": [0.0] * 6,
                        "n_ticks": 400, "dist": {k: [0.3, -0.3] for k in range(10)}},
}


def _q(v, q, what):
    n, sat = quantize(float(v), q)
    if sat:
        raise ValueError(f"{what} = {v} does not fit Q{q.total}.{q.frac}")
    return n


def to_ints(sc, f):
    """Scenario dict (physical units) -> (x0_p, x_ref, n_ticks, dist) as integer words of f."""
    x0 = [_q(v, f.qp, "x0") for v in sc["x0"]]
    xr = [_q(v, f.qs, "x_ref") for v in sc["x_ref"]]
    dist = {k: [_q(v, f.qu, "dist") for v in d] for k, d in sc["dist"].items()}
    return x0, xr, sc["n_ticks"], dist


# --- bus helpers -----------------------------------------------------------------

async def bus_write(dut, addr, val):
    """One write cycle: the DUT samples addr/wdata/we on the next rising edge."""
    dut.addr.value = addr
    dut.wdata.value = to_unsigned(int(val), 32)
    dut.we.value = 1
    await FallingEdge(dut.clk)
    dut.we.value = 0


async def bus_read(dut, addr):
    """One read cycle; rdata is registered, valid after the rising edge. Returns signed int."""
    dut.addr.value = addr
    dut.re.value = 1
    await FallingEdge(dut.clk)
    dut.re.value = 0
    return from_unsigned(int(dut.rdata.value), 32)


async def wait_tick(dut, limit=MAX_TICK_CYCLES):
    """Wait for the tick_done pulse; returns the number of falling edges waited (>= 1)."""
    for k in range(1, limit + 1):
        await FallingEdge(dut.clk)
        if int(dut.tick_done.value):
            return k
    raise AssertionError("tick_done never asserted")


async def read_state(dut, n_x=6):
    return [await bus_read(dut, X_0 + i) for i in range(n_x)]


async def read_u(dut):
    return [await bus_read(dut, U0 + i) for i in range(2)]


async def step_tick(dut):
    """STEP one tick; returns (x after the tick, u, STATUS), then clears STATUS (W1C) so the
    next tick's STATUS holds only that tick's flags."""
    await bus_write(dut, CTRL, CTRL_STEP)
    await wait_tick(dut)
    x = await read_state(dut)
    u = await read_u(dut)
    st = await bus_read(dut, STATUS)
    if st:
        await bus_write(dut, STATUS, st)
    return x, u, st


async def setup_scenario(dut, x0, x_ref):
    """Soft reset + load X0, then set XREF (shadowed) and COMMIT for the first tick."""
    for i, v in enumerate(x0):
        await bus_write(dut, X00 + i, v)
    await bus_write(dut, CTRL, CTRL_SOFT_RESET | CTRL_LOAD_X0)
    for i, v in enumerate(x_ref):
        await bus_write(dut, XREF0 + i, v)
    await bus_write(dut, COMMIT, 1)
    await FallingEdge(dut.clk)


def build_setup():
    """(params, Formats, Consts) of the build under test, from env LQR_PARAMS (set by
    conftest.build_and_test) and the per-W default.json next to the generated header."""
    from conftest import gen_default_json_dir
    p = json.loads(os.environ["LQR_PARAMS"])
    data = json.loads((gen_default_json_dir(p["W"]) / "default.json").read_text())
    fm = data["formats"]
    f = Formats(W=fm["W"], FS=fm["FS"], FK=fm["FK"], FU=fm["FU"], WP=fm["WP"], FP=fm["FP"],
                FA=fm["FA"], FB=fm["FB"], mode=fm["mode"],
                pmode=fm.get("pmode", "nearest"))
    c = twin.Consts(K=data["K"], Ad=data["Ad"], Bd=data["Bd"], u_ff=data["u_ff"],
                    u_hover=data["u_hover"], u_min=data["u_min"], u_max=data["u_max"])
    return p, f, c


async def run_scenario(dut, name, f=None, scenarios=None):
    """Run scenario `name` with STEP ticks (f defaults to the build's formats); returns per-tick trace dict(x, u, status,
    tick_count) where x[k] is the plant state after tick k, u[k] and status[k] that tick's
    thrusts and flags (STATUS is cleared after every tick)."""
    if f is None:
        f = build_setup()[1]
    x0, xr, n, dist = to_ints((scenarios or SCENARIOS)[name], f)
    await setup_scenario(dut, x0, xr)
    tr = {"x": [], "u": [], "status": []}
    for k in range(n):
        for j, d in enumerate(dist.get(k, [])):
            await bus_write(dut, DIST0 + j, d)
        x, u, st = await step_tick(dut)
        tr["x"].append(x)
        tr["u"].append(u)
        tr["status"].append(st)
    tr["tick_count"] = await bus_read(dut, TICK_COUNT)
    return tr

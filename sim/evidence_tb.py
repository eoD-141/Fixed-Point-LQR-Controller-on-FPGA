"""cocotb testbench for scripts/verification_evidence.py: runs one evidence case on lqr_system.

The case is $LQR_EVIDENCE_CASE/case.json (integer words, written by the script). The test
drives the host bus exactly as docs/register_map.md describes and writes rtl.json next to it.

step_case (CTRL.STEP ticks, one at a time):
    hard reset; X0 + CTRL.SOFT_RESET|LOAD_X0; XREF; COMMIT. Per tick k: if the case has an
    event at k, write its XREF and/or K into the shadow registers and COMMIT (shadow -> active
    at this tick's boundary), then its DIST; write CTRL.STEP and count clock cycles until
    tick_done. Then read the plant state and thrusts from the x_flat_o / u_flat taps and STATUS
    from status_o, and clear STATUS (W1C) so each tick's flags stand alone. Every
    `bus_check_every` ticks and on the last tick the X and U registers are also read over the
    bus and must equal the taps (so the taps are the register values a host would see).

run_case (CTRL.RUN, free running from tick_gen with the build's DIV):
    used for the overrun case. Runs `n_cycles` clock cycles with RUN set, clears RUN, lets a
    running tick finish, and records STATUS, TICK_COUNT, the number of tick_gen pulses and the
    number of tick_done pulses seen.

Not named test_*, so pytest does not collect it.
"""
import json
import os
from pathlib import Path

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge

from model.fixed import from_unsigned
from scenarios import (COMMIT, CTRL, CTRL_LOAD_X0, CTRL_RUN, CTRL_SOFT_RESET, CTRL_STEP, DIST0,
                       K0, STATUS, TICK_COUNT, U0, X00, X_0, XREF0, bus_read, bus_write)

MAX_CYCLES = 1000


def _split(v, n, w):
    return [from_unsigned(v >> (w * i), w) for i in range(n)]


async def _reset(dut):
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


def _case():
    d = Path(os.environ["LQR_EVIDENCE_CASE"])
    return d, json.loads((d / "case.json").read_text())


async def _load(dut, case):
    for i, v in enumerate(case["x0_p"]):
        await bus_write(dut, X00 + i, v)
    await bus_write(dut, CTRL, CTRL_SOFT_RESET | CTRL_LOAD_X0)
    for i, v in enumerate(case["x_ref"]):
        await bus_write(dut, XREF0 + i, v)
    await bus_write(dut, COMMIT, 1)
    await FallingEdge(dut.clk)


@cocotb.test()
async def step_case(dut):
    d, case = _case()
    if case.get("kind", "step") != "step":
        return
    W, WP, n = case["W"], case["WP"], case["n_ticks"]
    events = {int(k): v for k, v in case.get("events", {}).items()}
    every = case.get("bus_check_every", 250)
    await _reset(dut)
    await _load(dut, case)
    out = {"x": [], "u": [], "status": [], "cycles": [], "bus_checks": 0}
    for k in range(n):
        ev = events.get(k, {})
        if "x_ref" in ev:
            for i, v in enumerate(ev["x_ref"]):
                await bus_write(dut, XREF0 + i, v)
        if "K" in ev:
            for i, v in enumerate(ev["K"][0] + ev["K"][1]):
                await bus_write(dut, K0 + i, v)
        if "x_ref" in ev or "K" in ev:
            await bus_write(dut, COMMIT, 1)
        for i, v in enumerate(ev.get("dist", [])):
            await bus_write(dut, DIST0 + i, v)
        await bus_write(dut, CTRL, CTRL_STEP)
        cyc = 0
        while True:                       # cycles from the STEP write to tick_done
            await FallingEdge(dut.clk)
            cyc += 1
            if int(dut.tick_done.value):
                break
            if cyc > MAX_CYCLES:
                raise AssertionError(f"tick {k}: tick_done never asserted")
        x = _split(int(dut.x_flat_o.value), 6, WP)
        u = _split(int(dut.u_flat.value), 2, W)
        st = int(dut.status_o.value)
        if (k + 1) % every == 0 or k + 1 == n:
            xb = [await bus_read(dut, X_0 + i) for i in range(6)]
            ub = [await bus_read(dut, U0 + i) for i in range(2)]
            sb = await bus_read(dut, STATUS)
            assert (xb, ub, sb) == (x, u, st), f"tick {k}: bus {xb, ub, sb} != taps {x, u, st}"
            out["bus_checks"] += 1
        out["x"].append(x)
        out["u"].append(u)
        out["status"].append(st)
        out["cycles"].append(cyc)
        if st:
            await bus_write(dut, STATUS, st)
    out["tick_count"] = await bus_read(dut, TICK_COUNT)
    out["tick_latency_param"] = int(dut.TICK_LATENCY.value)
    (d / "rtl.json").write_text(json.dumps(out))


@cocotb.test()
async def run_case(dut):
    d, case = _case()
    if case.get("kind") != "run":
        return
    await _reset(dut)
    await _load(dut, case)
    await bus_write(dut, CTRL, CTRL_RUN)
    pulses = done = 0
    for _ in range(case["n_cycles"]):
        await FallingEdge(dut.clk)
        pulses += int(dut.tick.value)
        done += int(dut.tick_done.value)
    await bus_write(dut, CTRL, 0)
    for _ in range(MAX_CYCLES):           # let a tick that is still running finish
        done += int(dut.tick_done.value)
        await FallingEdge(dut.clk)
    st = await bus_read(dut, STATUS)
    tc = await bus_read(dut, TICK_COUNT)
    (d / "rtl.json").write_text(json.dumps({"status": st, "tick_count": tc, "pulses": pulses,
                                            "tick_done": done,
                                            "tick_latency_param": int(dut.TICK_LATENCY.value),
                                            "n_cycles": case["n_cycles"]}))

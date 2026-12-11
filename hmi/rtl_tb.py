"""cocotb test run by hmi.rtl_replay.run_job: replays the job in $HMI_RTL_JOB through
lqr_system's host bus (docs/register_map.md) and writes result.json next to job.json.

Per tick k: write the tick's XREF and/or K and COMMIT (shadow -> active at this tick's
boundary), write its DIST, write CTRL.STEP, wait for tick_done, then read the plant state
(x_flat_o), the thrusts (u_flat) and STATUS (status_o) directly, and clear STATUS (W1C) so each
tick's flags stand alone. Prints "PROGRESS k n" every 100 ticks.
"""
import json
import os
from pathlib import Path

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge, RisingEdge

from hmi.rtl_replay import load_job
from model.fixed import from_unsigned
from scenarios import (COMMIT, CTRL, CTRL_LOAD_X0, CTRL_SOFT_RESET, CTRL_STEP, DIST0, K0,
                       STATUS, X00, XREF0, bus_write)

PROGRESS_EVERY = 100


def _split(v: int, n: int, w: int) -> list:
    return [from_unsigned(v >> (w * i), w) for i in range(n)]


@cocotb.test()
async def replay(dut):
    job_dir = Path(os.environ["HMI_RTL_JOB"])
    job = load_job(job_dir)
    W, WP = job["formats"]["W"], job["formats"]["WP"]
    n = job["n_ticks"]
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
    for i, v in enumerate(job["x0_p"]):
        await bus_write(dut, X00 + i, v)
    await bus_write(dut, CTRL, CTRL_SOFT_RESET | CTRL_LOAD_X0)
    for i, v in enumerate(job["x_ref0"]):
        await bus_write(dut, XREF0 + i, v)
    await bus_write(dut, COMMIT, 1)
    out = {"x": [], "u": [], "status": []}
    for k in range(n):
        ev = job["events"].get(k, {})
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
        await RisingEdge(dut.tick_done)
        await FallingEdge(dut.clk)
        out["x"].append(_split(int(dut.x_flat_o.value), 6, WP))
        out["u"].append(_split(int(dut.u_flat.value), 2, W))
        st = int(dut.status_o.value)
        out["status"].append(st & 0xF)
        if st:
            await bus_write(dut, STATUS, st)
        if (k + 1) % PROGRESS_EVERY == 0 or k + 1 == n:
            print(f"PROGRESS {k + 1} {n}", flush=True)
    out["tick_count"] = n
    (job_dir / "result.json").write_text(json.dumps(out))

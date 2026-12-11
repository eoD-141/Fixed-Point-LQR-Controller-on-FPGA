"""cocotb tests and pytest runner for de10lite_top (board pins + UART host bridge).

The serial line (GPIO[0] in, GPIO[1] out) is driven by a small cocotb UART helper at
CLKS_PER_BIT=8; DIV is reduced so ticks are quick. Protocol: docs in rtl/uart_bridge.v.

cocotb test functions are deliberately not named test_*, so pytest does not collect them.
"""
import json
import os

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge, RisingEdge, Timer

from model import twin
from scenarios import (CTRL, CTRL_LOAD_X0, CTRL_STEP, COMMIT, ID, ID_VALUE, K0, STATUS,
                       X00, X_0, build_setup as _build_setup, from_unsigned)

CPB = 8                         # CLKS_PER_BIT of the simulated build
CLK_NS = 20                     # 50 MHz
BIT_NS = CPB * CLK_NS


def _drive_rx(dut, bit):
    """GPIO[0] is the UART RX pin (input): drive it, leave the other GPIO bits to the DUT."""
    dut.rx_drv.value = bit


async def uart_send_byte(dut, b):
    _drive_rx(dut, 0)
    await Timer(BIT_NS, "ns")
    for i in range(8):
        _drive_rx(dut, (b >> i) & 1)
        await Timer(BIT_NS, "ns")
    _drive_rx(dut, 1)
    await Timer(BIT_NS, "ns")


async def uart_recv_byte(dut, timeout_bits=200):
    """Wait for a start bit on GPIO[1], sample at bit centres, check the stop bit."""
    for _ in range(timeout_bits * CPB):
        if int(dut.tx_mon.value) == 0:
            break
        await RisingEdge(dut.MAX10_CLK1_50)
    else:
        raise AssertionError("no UART byte received")
    await Timer(BIT_NS // 2, "ns")
    assert int(dut.tx_mon.value) == 0, "start bit glitch"
    b = 0
    for i in range(8):
        await Timer(BIT_NS, "ns")
        b |= int(dut.tx_mon.value) << i
    await Timer(BIT_NS, "ns")
    assert int(dut.tx_mon.value) == 1, "stop bit not high"
    return b


async def uart_write(dut, addr, val):
    for b in [0x57, addr] + list((val & 0xFFFFFFFF).to_bytes(4, "big")):
        await uart_send_byte(dut, b)
    ack = await uart_recv_byte(dut)
    assert ack == 0x06, f"write ack {ack:#x}"


async def uart_read(dut, addr):
    for b in (0x52, addr):
        await uart_send_byte(dut, b)
    raw = bytes([await uart_recv_byte(dut) for _ in range(4)])
    return from_unsigned(int.from_bytes(raw, "big"), 32)


def build_setup():
    """Consts of the default W=18 build (the top has no W parameter; LQR_PARAMS lacks W)."""
    os.environ["LQR_PARAMS"] = json.dumps({"W": 18})
    return _build_setup()


async def _start(dut):
    cocotb.start_soon(Clock(dut.MAX10_CLK1_50, CLK_NS, unit="ns").start())
    dut.KEY.value = 0b10            # KEY[0] low = reset
    dut.SW.value = 0
    _drive_rx(dut, 1)
    await ClockCycles(dut.MAX10_CLK1_50, 6)
    dut.KEY.value = 0b11
    await ClockCycles(dut.MAX10_CLK1_50, 6)


@cocotb.test()
async def uart_write_read_id(dut):
    await _start(dut)
    assert await uart_read(dut, ID) == ID_VALUE
    assert int(dut.tx_mon.value) == 1, "TX idles high"


@cocotb.test()
async def uart_write_k_and_commit(dut):
    p, f, c = build_setup()
    await _start(dut)
    assert await uart_read(dut, K0) == c.K[0][0]
    new = [-1234, 777]
    await uart_write(dut, K0, new[0])
    await uart_write(dut, K0 + 11, new[1])
    await uart_write(dut, COMMIT, 1)
    assert await uart_read(dut, K0) == new[0]
    assert await uart_read(dut, K0 + 11) == new[1]


@cocotb.test()
async def unknown_command_ignored(dut):
    await _start(dut)
    for b in (0x00, 0x41, 0xFF, 0x06, 0x57 ^ 0x01):
        await uart_send_byte(dut, b)
    await ClockCycles(dut.MAX10_CLK1_50, 20 * CPB)
    assert int(dut.tx_mon.value) == 1, "ignored bytes must not trigger a reply"
    # the bridge is still in sync: a normal read works and nothing was written
    assert await uart_read(dut, ID) == ID_VALUE
    p, f, c = build_setup()
    assert await uart_read(dut, K0) == c.K[0][0]


@cocotb.test()
async def hex_shows_selected_state(dut):
    p, f, c = build_setup()
    await _start(dut)
    vals = [0x12345678, -0x00ABCDEF, 0x7FFFFFFF, 0x0F0E0D0C, -1, -0x80000000]
    for i, v in enumerate(vals):
        await uart_write(dut, X00 + i, v)
    await uart_write(dut, CTRL, CTRL_LOAD_X0)       # plant state <- X0 (no tick needed)
    await ClockCycles(dut.MAX10_CLK1_50, 10)
    for sel in range(8):
        dut.SW.value = sel
        await ClockCycles(dut.MAX10_CLK1_50, 6)
        v = (vals[sel] & 0xFFFFFFFF) >> 8 if sel < 6 else 0
        digits = [(v >> (4 * i)) & 0xF for i in range(6)]
        got = [int(getattr(dut, f"HEX{i}").value) for i in range(6)]
        want = [SEG[d] | 0x80 for d in digits]
        assert got == want, f"SW={sel}: HEX {[hex(g) for g in got]} expected {[hex(w) for w in want]}"
    # heartbeat / status LEDs: one tick toggles LEDR[9]
    led0 = (int(dut.LEDR.value) >> 9) & 1
    await uart_write(dut, CTRL, CTRL_STEP)
    await ClockCycles(dut.MAX10_CLK1_50, 400)
    led1 = (int(dut.LEDR.value) >> 9) & 1
    assert led0 != led1, "LEDR[9] did not toggle on tick_done"


@cocotb.test()
async def reset_via_key0(dut):
    await _start(dut)
    await uart_write(dut, K0, 4242)
    assert await uart_read(dut, K0) == 4242
    dut.KEY.value = 0b10
    await ClockCycles(dut.MAX10_CLK1_50, 6)
    dut.KEY.value = 0b11
    await ClockCycles(dut.MAX10_CLK1_50, 6)
    p, f, c = build_setup()
    assert await uart_read(dut, K0) == c.K[0][0], "KEY[0] reset restores K defaults"
    assert await uart_read(dut, ID) == ID_VALUE


# active-low {g,f,e,d,c,b,a} for 0..F (DE10-Lite)
SEG = [0x40, 0x79, 0x24, 0x30, 0x19, 0x12, 0x02, 0x78,
       0x00, 0x10, 0x08, 0x03, 0x46, 0x21, 0x06, 0x0E]


# --- pytest runners -------------------------------------------------------------

SRC = ["rtl/fxp_round_sat.v", "rtl/fxp_mul.v", "rtl/lqr_core.v", "rtl/plant_linear.v",
       "rtl/plant_nonlinear.v", "rtl/cordic_sincos.v", "rtl/tick_gen.v", "rtl/regfile.v", "rtl/lqr_system.v", "rtl/uart_rx.v", "rtl/uart_tx.v",
       "rtl/uart_bridge.v", "rtl/hex7seg.v", "rtl/de10lite_top.v", "sim/tb_top.v"]
TESTS = ["uart_write_read_id", "uart_write_k_and_commit", "unknown_command_ignored",
         "hex_shows_selected_state", "reset_via_key0"]


def test_top_runner():
    import xml.etree.ElementTree as ET
    from conftest import build_and_test, gen_params_for
    gdir, _ = gen_params_for(18)
    xml = build_and_test("tb_top", SRC, {"CLKS_PER_BIT": CPB, "DIV": 200}, "test_top",
                         includes=[str(gdir)], testcase=TESTS)
    ran = [tc.get("name") for tc in ET.parse(xml).getroot().iter("testcase")]
    assert sorted(ran) == sorted(TESTS), f"ran {ran}, requested {TESTS}"

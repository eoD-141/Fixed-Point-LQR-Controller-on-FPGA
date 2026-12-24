"""cocotb tests and pytest runner for de10lite_demo_top (switches, keys, UART, display value).

The flights are replayed on the bit-exact twin from what the controller and plant really used
each tick (K, XREF, DIST taps in sim/tb_demo.v), so "flies correctly" means equal integers.
cocotb test functions are deliberately not named test_*, so pytest does not collect them.
"""
import sys
from pathlib import Path

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "scripts"))
import board_link  # noqa: E402
from model import twin, twin_nl  # noqa: E402
from model.fixed import from_unsigned  # noqa: E402
from model.params import PARAMS  # noqa: E402
from test_top import SEG, uart_read, uart_write  # noqa: E402

CLK_NS = 20
DIV, SLOW_DIV, DEB, KICK_TICKS = 200, 2000, 20, 20      # tb_demo defaults
SW_PX_P, SW_PX_M, SW_PZ_P, SW_PZ_M = 1 << 3, 1 << 4, 1 << 5, 1 << 6
SW_GUST, SW_SLOW, SW_OFF = 1 << 7, 1 << 8, 1 << 9


def words(sig, n, w):
    v = int(sig.value)
    return [from_unsigned((v >> (i * w)) & ((1 << w) - 1), w) for i in range(n)]


async def start(dut, sw=0):
    cocotb.start_soon(Clock(dut.MAX10_CLK1_50, CLK_NS, unit="ns").start())
    dut.KEY.value = 0b10
    dut.SW.value = sw
    dut.rx_drv.value = 1
    await ClockCycles(dut.MAX10_CLK1_50, 6)
    dut.KEY.value = 0b11


class Recorder:
    """One entry per tick: state after it, thrust, disturbance, reference and gains used."""

    def __init__(self, dut, f):
        self.dut, self.f, self.t = dut, f, []
        self.cycle = 0
        cocotb.start_soon(self._run())

    async def _run(self):
        d, W = self.dut, self.f.W
        while True:
            await FallingEdge(d.MAX10_CLK1_50)
            self.cycle += 1
            if d.tick_done.value.is_resolvable and int(d.tick_done.value):
                self.t.append(dict(at=self.cycle, x=words(d.x_flat, 6, self.f.WP),
                                   u=words(d.u_core, 2, W), d=words(d.d_used, 2, W),
                                   xref=words(d.xref_used, 6, W), k=words(d.k_used, 12, W)))

    async def ticks(self, n):
        want = len(self.t) + n
        while len(self.t) < want:
            await FallingEdge(self.dut.MAX10_CLK1_50)

    def check_twin(self, c):
        """Replay every tick from the zero state; all states and thrusts must be equal."""
        f, n = self.f, twin_nl.make_nl_consts(self.f, PARAMS)
        x = [0] * 6
        for i, t in enumerate(self.t):
            cc = twin.Consts(**{**c.__dict__, "K": [t["k"][:6], t["k"][6:]]})
            u, _ = twin.ctrl_step(twin.plant_to_ctrl(x, f), t["xref"], cc, f)
            x, _ = twin_nl.nl_plant_step(x, u, t["d"], cc, n, f)
            assert (t["x"], t["u"]) == (x, u), f"tick {i}: RTL {t['x']} {t['u']} twin {x} {u}"


RAMP = 12                       # demo_ctrl RAMP at FS = 13: 1.5 mm per tick


def check_ramp(ticks, start=(0, 0)):
    """The reference never moves more than RAMP per axis and tick, and only px and pz move."""
    last = list(start)
    for t in ticks:
        assert t["xref"][2:] == [0] * 4
        assert all(abs(a - b) <= RAMP for a, b in zip(t["xref"], last)), (last, t["xref"])
        last = t["xref"][:2]


async def press_kick(dut):
    dut.KEY.value = 0b01
    await ClockCycles(dut.MAX10_CLK1_50, 3 * DEB)
    dut.KEY.value = 0b11


@cocotb.test()
async def flight_from_the_switches(dut):
    """Power-up hover, target, both kicks, controller off and on: every tick equals the twin."""
    f, c = board_link.default_setup()
    await start(dut)
    rec = Recorder(dut, f)
    await rec.ticks(5)
    assert all(t["x"] == [0] * 6 or max(map(abs, t["x"])) < 2 ** (f.FP - 10) for t in rec.t)
    flat_k = c.K[0] + c.K[1]
    px, pz, F = 3 << (f.FS - 2), 1 << (f.FS - 1), 1 << (f.FU - 2)

    dut.SW.value = SW_PX_P | SW_PZ_M
    await rec.ticks(12)
    a, b = rec.t[-2]["xref"], rec.t[-1]["xref"]
    assert [b[i] - a[i] for i in range(2)] == [RAMP, -RAMP] and rec.t[-1]["k"] == flat_k
    dut.SW.value = SW_PX_M | SW_PZ_P
    await rec.ticks(150)

    n0 = len(rec.t)
    await press_kick(dut)
    await ClockCycles(dut.MAX10_CLK1_50, 10)
    assert (int(dut.LEDR.value) >> 5) & 1, "kick LED"
    await rec.ticks(KICK_TICKS + 5)
    hit = [t["d"] for t in rec.t[n0:] if t["d"] != [0, 0]]
    assert hit == [[F, -F]] * KICK_TICKS, f"{len(hit)} kick ticks: {hit[:2]}"
    assert not (int(dut.LEDR.value) >> 5) & 1

    dut.SW.value = SW_PX_M | SW_PZ_P | SW_GUST
    await rec.ticks(3)
    n0 = len(rec.t)
    await press_kick(dut)
    await rec.ticks(KICK_TICKS + 5)
    hit = [t["d"] for t in rec.t[n0:] if t["d"] != [0, 0]]
    assert hit == [[-F, -F]] * KICK_TICKS

    dut.SW.value = SW_PX_M | SW_PZ_P | SW_OFF
    await rec.ticks(4)
    assert rec.t[-1]["k"] == [0] * 12 and rec.t[-1]["u"] == c.u_ff
    assert (int(dut.LEDR.value) >> 7) & 1, "controller-off LED"
    dut.SW.value = SW_PX_M | SW_PZ_P
    await rec.ticks(350)
    assert rec.t[-1]["k"] == flat_k
    assert rec.t[-1]["xref"] == [-px, pz, 0, 0, 0, 0], "the reference arrives at the target"
    check_ramp(rec.t)
    assert words(dut.u_shown, 2, f.W) in (rec.t[-1]["u"], rec.t[-2]["u"])
    rec.check_twin(c)
    # it is flying to the target (left and up), not just matching
    assert rec.t[-1]["x"][0] < 0 < rec.t[-1]["x"][1]
    gaps = {b["at"] - a["at"] for a, b in zip(rec.t, rec.t[1:])}
    assert min(gaps) > DIV - 30 and max(gaps) < DIV + 30, gaps      # angle-dependent tick length
    assert not (int(dut.LEDR.value) >> 4) & 1, "overrun"


@cocotb.test()
async def slow_motion(dut):
    f, c = board_link.default_setup()
    await start(dut, SW_SLOW | SW_PX_P)
    rec = Recorder(dut, f)
    await rec.ticks(6)
    gaps = [b["at"] - a["at"] for a, b in zip(rec.t[2:], rec.t[3:])]
    assert all(abs(g - SLOW_DIV) < 30 for g in gaps), gaps
    assert (int(dut.LEDR.value) >> 6) & 1, "slow LED"
    dut.SW.value = SW_PX_P
    n0 = len(rec.t)
    await rec.ticks(20)
    gaps = [b["at"] - a["at"] for a, b in zip(rec.t[n0 + 1:], rec.t[n0 + 2:])]
    assert all(abs(g - DIV) < 30 for g in gaps), gaps
    rec.check_twin(c)


@cocotb.test()
async def bounce_is_ignored(dut):
    f, c = board_link.default_setup()
    await start(dut)
    rec = Recorder(dut, f)
    await rec.ticks(3)
    for _ in range(30):                                 # contacts bouncing faster than DEB
        dut.KEY.value = 0b01
        dut.SW.value = SW_PX_P
        await ClockCycles(dut.MAX10_CLK1_50, DEB // 2)
        dut.KEY.value = 0b11
        dut.SW.value = 0
        await ClockCycles(dut.MAX10_CLK1_50, DEB // 2)
    await rec.ticks(4)
    assert all(t["d"] == [0, 0] and t["xref"] == [0] * 6 for t in rec.t)


def digits(v):
    """HEX5..HEX0 patterns for v (float)."""
    n = int(abs(v) * 1000 + 0.5)
    d = [n // 10 ** i % 10 for i in range(5)]
    return [0xBF if v < 0 and n else 0xFF, 0xFF if d[4] == 0 else 0x80 | SEG[d[4]],
            SEG[d[3]], 0x80 | SEG[d[2]], 0x80 | SEG[d[1]], 0x80 | SEG[d[0]]]


@cocotb.test()
async def display_in_decimal(dut):
    f, c = board_link.default_setup()
    await start(dut)
    await ClockCycles(dut.MAX10_CLK1_50, 100)
    await uart_write(dut, 0x00, 4)                      # stop RUN, zero state
    vals = [1.2345, -0.75, -12.3456, 15.9996, -0.0004, 0.0005]
    for i, v in enumerate(vals):
        await uart_write(dut, 0x30 + i, round(v * 2 ** f.FP))
    await uart_write(dut, 0x00, 8)                      # LOAD_X0
    for sel, v in enumerate(vals):
        dut.SW.value = sel
        await ClockCycles(dut.MAX10_CLK1_50, 300)
        got = [int(getattr(dut, f"HEX{i}").value) for i in range(5, -1, -1)]
        want = digits(round(v * 2 ** f.FP) / 2 ** f.FP)
        assert got == want, f"{v}: {[hex(g) for g in got]} expected {[hex(w) for w in want]}"
    # thrusts: one tick at hover gives the feed-forward thrust
    await uart_write(dut, 0x00, 4)
    await uart_write(dut, 0x00, 2)
    for sel in (6, 7):
        dut.SW.value = sel
        await ClockCycles(dut.MAX10_CLK1_50, 300)
        got = [int(getattr(dut, f"HEX{i}").value) for i in range(5, -1, -1)]
        assert got == digits(c.u_ff[sel - 6] / 2 ** f.FU)


@cocotb.test()
async def pc_selftest_passes(dut):
    """scripts/board_link.py selftest, over the simulated serial line, right after power-up."""
    await start(dut)
    await ClockCycles(dut.MAX10_CLK1_50, 1000)
    seq = board_link.selftest_seq(plant=1, ticks=100, every=10)
    op = next(seq)
    try:
        while True:
            op = seq.send(await uart_read(dut, op[1]) if op[0] == "r"
                          else await uart_write(dut, op[1], op[2]))
    except StopIteration as e:
        assert e.value == 100


@cocotb.test()
async def pc_and_switches_share_the_bus(dut):
    """UART accesses swept across the cycles in which the board writes DIST and reads U: no
    access of either side is lost, and collisions really happened."""
    f, c = board_link.default_setup()
    await start(dut)
    rec = Recorder(dut, f)
    seen = {"r": 0, "w": 0}

    async def collisions():
        while True:
            await FallingEdge(dut.MAX10_CLK1_50)
            if int(dut.dut.d_req.value):
                seen["r"] += int(dut.dut.h_re.value)
                seen["w"] += int(dut.dut.h_we.value)

    async def thrust_shown():
        while True:
            await FallingEdge(dut.MAX10_CLK1_50)
            if int(dut.tick_done.value):
                want = words(dut.u_core, 2, f.W)
                await ClockCycles(dut.MAX10_CLK1_50, 40)
                assert words(dut.u_shown, 2, f.W) == want

    await rec.ticks(3)
    cocotb.start_soon(collisions())
    watcher = cocotb.start_soon(thrust_shown())

    async def one(op, phase):
        """Start a UART command so that its bus access lands `phase` cycles into the board's."""
        if not (int(dut.LEDR.value) >> 5) & 1:
            await press_kick(dut)
        await rec.ticks(1)
        await ClockCycles(dut.MAX10_CLK1_50, 34 + phase)
        if op == "r":
            assert await uart_read(dut, 0x03) == board_link.ID_VALUE
        else:
            await uart_write(dut, 0x30, phase * 1001 + 7)
            assert await uart_read(dut, 0x30) == phase * 1001 + 7

    for phase in range(24):
        await one("r", phase)
    for phase in range(24):                             # 4 bytes later = 320 cycles = 1.6 ticks
        await one("w", (phase + 80) % DIV)
    await rec.ticks(KICK_TICKS + 5)
    assert not watcher.done()
    assert seen["r"] >= 3 and seen["w"] >= 3, seen
    F = 1 << (f.FU - 2)
    runs, last = [], [0, 0]
    for t in rec.t:
        if t["d"] != [0, 0]:
            assert t["d"] == [F, -F], t["d"]
            runs = runs + [1] if last == [0, 0] else runs[:-1] + [runs[-1] + 1]
        last = t["d"]
    assert runs and set(runs) == {KICK_TICKS}, runs
    rec.check_twin(c)


@cocotb.test()
async def key0_restarts(dut):
    f, c = board_link.default_setup()
    await start(dut, SW_PX_P)
    rec = Recorder(dut, f)
    await rec.ticks(40)
    dut.KEY.value = 0b10
    await ClockCycles(dut.MAX10_CLK1_50, 10)
    rec.t.clear()
    assert words(dut.x_flat, 6, f.WP) == [0] * 6
    dut.KEY.value = 0b11
    await rec.ticks(40)
    assert rec.t[0]["xref"] == [0] * 6 and rec.t[-1]["xref"][0] > 30 * RAMP
    check_ramp(rec.t)
    rec.check_twin(c)


TESTS = ["flight_from_the_switches", "slow_motion", "bounce_is_ignored", "display_in_decimal",
         "pc_selftest_passes", "pc_and_switches_share_the_bus", "key0_restarts"]


def test_demo_runner():
    import xml.etree.ElementTree as ET
    from conftest import ROOT, build_and_test, gen_params_for
    gdir, _ = gen_params_for(18)
    src = sorted(str(p) for d in ("rtl", "rtl/demo") for p in (ROOT / d).glob("*.v"))
    xml = build_and_test("tb_demo", src + ["sim/tb_demo.v"], {}, "test_demo",
                         includes=[str(gdir)], testcase=TESTS)
    ran = {tc.get("name"): tc for tc in ET.parse(xml).getroot().iter("testcase")}
    assert sorted(ran) == sorted(TESTS)
    assert not [n for n, tc in ran.items() if tc.find("failure") is not None or tc.find("error") is not None]

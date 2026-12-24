"""PC side of the UART register bridge (rtl/uart_bridge.v): status, watch and a bit-exact self-test.

    python scripts/board_link.py --port COM5 status
    python scripts/board_link.py --port COM5 watch
    python scripts/board_link.py --port COM5 selftest

`selftest` is the hardware acceptance test: it single-steps a flight on the board and compares
every state, thrust and flag it reads with the Python twin, integer for integer. It works with
the demo (de10lite_demo_top, nonlinear plant) and, with --plant 0, with de10lite_top.
Needs pyserial, and a 3.3 V USB-serial adapter on GPIO[0] (RX) / GPIO[1] (TX): docs/bring_up.md.

The sequences are generators that yield register operations, so sim/test_demo.py runs the same
code against the RTL: ("w", addr, value) and ("r", addr); a read is answered with a signed int.
"""
import argparse
import json
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from model import twin, twin_nl  # noqa: E402
from model.formats import Formats  # noqa: E402
from model.params import PARAMS  # noqa: E402

CTRL, STATUS, TICKS, ID = 0x00, 0x01, 0x02, 0x03
K0, XREF0, UFF0, UMIN, UMAX, DIST0, COMMIT = 0x10, 0x20, 0x26, 0x28, 0x29, 0x2A, 0x2C
X00, X_0, U0 = 0x30, 0x38, 0x3E
RUN, STEP, SOFT_RESET, LOAD_X0 = 1, 2, 4, 8
ID_VALUE = 0x4C515201
BAUD = 115200

# the self-test flight: off-origin start, a target, a kick that drives a rotor into its limit
X0 = [0.05, -0.05, 0.1, 0.0, 0.0, 0.0]
XREF = [0.5, 0.25, 0.0, 0.0, 0.0, 0.0]
KICK = {k: [0.25, -0.25] for k in range(60, 80)}


class LinkError(RuntimeError):
    pass


class SelfTestError(RuntimeError):
    pass


def default_setup():
    """(Formats, Consts) of the committed W=18 build."""
    d = json.loads((ROOT / "sim" / "vectors" / "default.json").read_text())
    f = Formats(**{k: d["formats"][k] for k in
                   ("W", "FS", "FK", "FU", "WP", "FP", "FA", "FB", "mode", "pmode")})
    c = twin.Consts(**{k: d[k] for k in ("K", "Ad", "Bd", "u_ff", "u_hover", "u_min", "u_max")})
    return f, c


def expected_flight(f, c, plant, ticks):
    """Twin flight: per tick the state after it, the thrusts, and the sticky flags so far."""
    q = lambda v, frac: round(v * 2 ** frac)  # noqa: E731
    x0 = [q(v, f.FP) for v in X0]
    xref = [q(v, f.FS) for v in XREF]
    dist = {k: [q(v, f.FU) for v in d] for k, d in KICK.items()}
    step = None
    if plant == 1:
        n = twin_nl.make_nl_consts(f, PARAMS)
        step = lambda x, u, d: twin_nl.nl_plant_step(x, u, d, c, n, f)  # noqa: E731
    o = twin.run_loop(x0, xref, ticks, c, f, dist, step)
    sticky, flags = 0, []
    for v in o["flags"]:
        sticky |= v
        flags.append(sticky)
    return x0, xref, dist, (o["x_p"] + [o["x_p_end"]])[1:], o["u"], flags


def selftest_seq(plant=1, ticks=300, every=10):
    """Generator of register operations; returns the number of compared words or raises
    SelfTestError with the first mismatch."""
    f, c = default_setup()
    x0, xref, dist, xs, us, flags = expected_flight(f, c, plant, ticks)
    got = yield ("r", ID)
    if got & 0xFFFFFFFF != ID_VALUE:
        raise SelfTestError(f"ID register reads {got & 0xFFFFFFFF:#010x}, expected {ID_VALUE:#010x}")
    yield ("w", CTRL, SOFT_RESET)                   # also stops RUN
    for i in range(12):
        yield ("w", K0 + i, c.K[i // 6][i % 6])
    for i, v in enumerate(xref):
        yield ("w", XREF0 + i, v)
    for i, v in enumerate(c.u_ff):
        yield ("w", UFF0 + i, v)
    yield ("w", UMIN, c.u_min)
    yield ("w", UMAX, c.u_max)
    yield ("w", COMMIT, 1)
    for i, v in enumerate(x0):
        yield ("w", X00 + i, v)
    yield ("w", CTRL, SOFT_RESET | LOAD_X0)
    n = 0
    for k in range(ticks):
        for i, v in enumerate(dist.get(k, [])):
            yield ("w", DIST0 + i, v)
        yield ("w", CTRL, STEP)                     # the tick (~1.5 us) ends before the next byte
        if (k + 1) % every and k != ticks - 1:
            continue
        want = [("TICK_COUNT", TICKS, k + 1)]
        want += [(f"X[{i}]", X_0 + i, xs[k][i]) for i in range(6)]
        want += [(f"U[{i}]", U0 + i, us[k][i]) for i in range(2)]
        want += [("STATUS", STATUS, flags[k])]
        for name, addr, w in want:
            got = yield ("r", addr)
            if got != w:
                hint = " (is SW[8], slow motion, down?)" if name == "TICK_COUNT" else ""
                raise SelfTestError(f"tick {k + 1}: {name} = {got}, twin says {w}{hint}")
            n += 1
    return n


def drive(seq, link):
    """Run a generator of operations on a link with write(addr, v) and read(addr)."""
    try:
        op = next(seq)
        while True:
            op = seq.send(link.read(op[1]) if op[0] == "r" else link.write(op[1], op[2]))
    except StopIteration as e:
        return e.value


class SerialLink:
    """Register access over a serial port object (pyserial API: read, write, reset_input_buffer)."""

    def __init__(self, ser):
        self.ser = ser

    def sync(self):
        """Finish a command that an earlier program left half sent. The bridge has no timeout;
        five zero bytes complete any partial command and are ignored otherwise."""
        self.ser.write(bytes(5))
        time.sleep(0.05)
        self.ser.reset_input_buffer()

    def _get(self, n):
        b = self.ser.read(n)
        if len(b) != n:
            raise LinkError(f"no reply from the board ({len(b)} of {n} bytes). Check the port, "
                            "that TX and RX are crossed, GND, and that KEY[0] is not pressed")
        return b

    def write(self, addr, v):
        self.ser.write(bytes([0x57, addr]) + (int(v) & 0xFFFFFFFF).to_bytes(4, "big"))
        b = self._get(1)
        if b != b"\x06":
            raise LinkError(f"write to {addr:#04x}: reply {b.hex()}, expected 06")

    def read(self, addr):
        self.ser.write(bytes([0x52, addr]))
        return int.from_bytes(self._get(4), "big", signed=True)


def snapshot(link, f):
    """(ticks, state in SI units, thrusts in N, STATUS). In real time the words of one line can
    come from different ticks."""
    t = link.read(TICKS) & 0xFFFFFFFF
    x = [link.read(X_0 + i) / 2 ** f.FP for i in range(6)]
    u = [link.read(U0 + i) / 2 ** f.FU for i in range(2)]
    return t, x, u, link.read(STATUS)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--port", required=True, help="serial port, e.g. COM5 or /dev/ttyUSB0")
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("status", help="ID and one line of state")
    sub.add_parser("watch", help="state, continuously (Ctrl+C stops)")
    st = sub.add_parser("selftest", help="step a flight and compare it with the twin")
    st.add_argument("--plant", type=int, choices=(0, 1), default=1,
                    help="1: demo build (default); 0: de10lite_top, linear plant")
    st.add_argument("--ticks", type=int, default=300)
    st.add_argument("--every", type=int, default=10, help="compare every N ticks")
    a = ap.parse_args(argv)

    import serial
    with serial.Serial(a.port, BAUD, timeout=1) as ser:
        link = SerialLink(ser)
        link.sync()
        try:
            if a.cmd == "selftest":
                n = drive(selftest_seq(a.plant, a.ticks, a.every), link)
                print(f"PASS: {a.ticks} ticks, {n} words read, all equal to the twin. "
                      "Press KEY[0] to give control back to the switches.")
                return 0
            f, _ = default_setup()
            got = link.read(ID) & 0xFFFFFFFF
            print(f"ID {got:#010x} ({'ok' if got == ID_VALUE else 'WRONG'})")
            while True:
                t, x, u, s = snapshot(link, f)
                print(f"tick {t:9d}  px {x[0]:+7.3f}  pz {x[1]:+7.3f} m  theta {x[2]:+7.3f} rad  "
                      f"F {u[0]:.3f} {u[1]:.3f} N  STATUS {s:05b}")
                if a.cmd == "status":
                    return 0
                time.sleep(0.1)
        except (LinkError, SelfTestError) as e:
            print(f"FAIL: {e}")
            return 1
        except KeyboardInterrupt:
            return 0


if __name__ == "__main__":
    sys.exit(main())

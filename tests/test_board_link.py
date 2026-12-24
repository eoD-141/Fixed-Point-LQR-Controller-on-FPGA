"""scripts/board_link.py against a fake serial port that behaves like uart_bridge + the twin."""
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "scripts"))
import board_link as bl  # noqa: E402


class FakeBoard:
    """pyserial-like object: same byte protocol, registers served from a precomputed twin flight."""

    def __init__(self, plant, flip_at=None, dead=False):
        f, c = bl.default_setup()
        _, _, _, self.xs, self.us, self.flags = bl.expected_flight(f, c, plant, 300)
        self.tick, self.flip_at, self.dead = 0, flip_at, dead
        self.rx, self.tx = b"", b""

    def _read(self, a):
        k = self.tick - 1
        if a == bl.ID:
            return bl.ID_VALUE
        if a == bl.TICKS:
            return self.tick
        if a == bl.STATUS:
            return self.flags[k]
        if a >= bl.U0:
            return self.us[k][a - bl.U0]
        return self.xs[k][a - bl.X_0] ^ (1 if self.tick == self.flip_at and a == bl.X_0 + 2 else 0)

    def write(self, b):
        if self.dead:
            return
        self.rx += b
        while self.rx:
            if self.rx[0] == 0x57 and len(self.rx) >= 6:
                a, v = self.rx[1], int.from_bytes(self.rx[2:6], "big")
                if a == bl.CTRL:
                    self.tick = 0 if v & bl.SOFT_RESET else self.tick + (v & bl.STEP) // bl.STEP
                self.tx += b"\x06"
                self.rx = self.rx[6:]
            elif self.rx[0] == 0x52 and len(self.rx) >= 2:
                self.tx += (self._read(self.rx[1]) & 0xFFFFFFFF).to_bytes(4, "big")
                self.rx = self.rx[2:]
            elif self.rx[0] in (0x57, 0x52):
                return
            else:
                self.rx = self.rx[1:]

    def read(self, n):
        out, self.tx = self.tx[:n], self.tx[n:]
        return out

    def reset_input_buffer(self):
        self.tx = b""


@pytest.mark.parametrize("plant", [0, 1])
def test_selftest_passes_on_a_good_board(plant):
    assert bl.drive(bl.selftest_seq(plant), bl.SerialLink(FakeBoard(plant))) == 300


def test_selftest_reports_a_one_bit_error():
    with pytest.raises(bl.SelfTestError, match=r"tick 150: X\[2\]"):
        bl.drive(bl.selftest_seq(1), bl.SerialLink(FakeBoard(1, flip_at=150)))


def test_wrong_plant_is_detected():
    with pytest.raises(bl.SelfTestError):
        bl.drive(bl.selftest_seq(0), bl.SerialLink(FakeBoard(1)))


def test_sync_recovers_from_a_half_sent_command():
    b = FakeBoard(1)
    b.write(bytes([0x57, bl.K0]))
    link = bl.SerialLink(b)
    link.sync()
    assert link.read(bl.ID) == bl.ID_VALUE


def test_no_reply_is_explained():
    with pytest.raises(bl.LinkError, match="no reply"):
        bl.SerialLink(FakeBoard(1, dead=True)).read(bl.ID)


def test_flight_exercises_the_clamp():
    f, c = bl.default_setup()
    flags = bl.expected_flight(f, c, 1, 300)[-1]
    assert flags[0] in (0, 4) and flags[-1] == 4

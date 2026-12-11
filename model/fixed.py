"""Fixed-point helpers; semantics must match the RTL bit-exactly."""
import math
from dataclasses import dataclass


@dataclass(frozen=True)
class QFormat:
    total: int
    frac: int

    @property
    def min_int(self) -> int:
        return -(1 << (self.total - 1))

    @property
    def max_int(self) -> int:
        return (1 << (self.total - 1)) - 1

    @property
    def lsb(self) -> float:
        return 2.0 ** -self.frac


def saturate(v: int, total: int) -> tuple[int, bool]:
    lo, hi = -(1 << (total - 1)), (1 << (total - 1)) - 1
    if v > hi:
        return hi, True
    if v < lo:
        return lo, True
    return v, False


def round_shift(v: int, s: int, mode: str = "nearest") -> int:
    """Arithmetic right shift by s>=0. "nearest" adds 2^(s-1) first (half toward +inf); "trunc" floors."""
    if s < 0:
        raise ValueError("s must be >= 0")
    if mode == "nearest":
        if s > 0:
            v += 1 << (s - 1)
    elif mode != "trunc":
        raise ValueError(f"unknown rounding mode {mode!r}")
    return v >> s


def quantize(x: float, q: QFormat) -> tuple[int, bool]:
    """Round-to-nearest (half toward +inf, as the RTL) and saturate to q."""
    return saturate(math.floor(x * (1 << q.frac) + 0.5), q.total)


def to_unsigned(v: int, total: int) -> int:
    return v & ((1 << total) - 1)


def from_unsigned(u: int, total: int) -> int:
    u &= (1 << total) - 1
    return u - (1 << total) if u >> (total - 1) else u

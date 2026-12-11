"""Fixed-point formats per signal class, chosen by range analysis.

Every signal class is a signed two's-complement word with a fixed number of
fraction bits:

    class            word  frac  used for
    state / ref      W     FS    x_c (controller view of the state), x_ref, e
    gain             W     FK    K
    thrust           W     FU    u, u_ff, u_hover, u_min, u_max, d, v = K.e
    plant state      WP    FP    x_p
    Ad               WP    FA    plant matrix
    Bd               WP    FB    plant input matrix

Range analysis (`choose`): the float closed loop is run on RANGE_SCENARIOS
(1 m step in x and z, and a differential-thrust kick). For each signal class
the largest magnitude seen, times HEADROOM, must fit; the fraction is the
largest one that allows that. Gains get the same headroom (host-tunable).
Ad and Bd are fixed constants, so they get no headroom: just the largest
fraction whose rounded value still fits.

`choose(..., K=)` reruns the range analysis with the given gains, so the formats follow a
Q/R retune (the HMI calls it on every retune; results are cached per K).
"""
import functools
import math
from dataclasses import dataclass

import numpy as np

from model import gains, params, plant
from model.fixed import QFormat

HEADROOM = 2.0
# A range-analysis run whose |state| exceeds this (m, rad, m/s, rad/s) is taken as divergent:
# gains that are stable when linear can still diverge once the thrust clamp is active.
DIVERGE_LIMIT = 100.0
W_MIN, W_MAX = 8, 24
# WP upper bound: X0/X are read and written through the 32-bit host bus (docs/register_map.md).
# Lower bound W+2: plant_linear forms du = u - u_hover + d (three W-bit values) in WP bits.
WP_MAX = 32

# Float scenarios used for range analysis. Times in ticks (Ts = 1 ms).
RANGE_SCENARIOS = {
    # 1 m step in px and pz from hover at the origin (thrust clamp becomes active).
    "step": {"x0": [0.0] * 6, "x_ref": [1.0, 1.0, 0.0, 0.0, 0.0, 0.0], "n": 5000,
             "dist": {}},
    # Differential kick: +0.1 N / -0.1 N on rotors 1 / 2 for 20 ms, holding hover.
    "kick": {"x0": [0.0] * 6, "x_ref": [0.0] * 6, "n": 3000,
             "dist": {k: [0.1, -0.1] for k in range(20)}},
}


@dataclass(frozen=True)
class Formats:
    W: int        # controller word length
    FS: int       # state / reference / error fraction bits
    FK: int       # gain fraction bits
    FU: int       # thrust fraction bits
    WP: int       # plant word length
    FP: int       # plant state fraction bits
    FA: int       # Ad fraction bits (stored in WP-bit words)
    FB: int       # Bd fraction bits (stored in WP-bit words)
    mode: str = "nearest"   # controller rounding (ctrl_step, plant_to_ctrl): "nearest" or "trunc"
    pmode: str = "nearest"  # plant rounding (plant_step): "nearest" or "trunc"

    @property
    def qs(self) -> QFormat:
        return QFormat(self.W, self.FS)

    @property
    def qk(self) -> QFormat:
        return QFormat(self.W, self.FK)

    @property
    def qu(self) -> QFormat:
        return QFormat(self.W, self.FU)

    @property
    def qp(self) -> QFormat:
        return QFormat(self.WP, self.FP)

    @property
    def qa(self) -> QFormat:
        return QFormat(self.WP, self.FA)

    @property
    def qb(self) -> QFormat:
        return QFormat(self.WP, self.FB)


def default_model():
    """(Ad, Bd, K) from the default parameters and Q/R."""
    p = params.PARAMS
    A, B = plant.continuous(p)
    Ad, Bd = plant.discretize(A, B, p["Ts"])
    K = gains.design(Ad, Bd, params.Q_DEFAULT, params.R_DEFAULT)
    return Ad, Bd, K


def _k_key(K):
    """Hashable cache key for a gain matrix (None = default gains). K must be finite, 2x6."""
    if K is None:
        return None
    K = np.asarray(K, float)
    if K.shape != (2, 6):
        raise ValueError(f"K must be 2x6, got shape {K.shape}")
    if not np.all(np.isfinite(K)):
        raise ValueError("K must be finite")
    return tuple(float(v) + 0.0 for v in K.ravel())     # + 0.0 maps -0.0 to 0.0


@functools.lru_cache(maxsize=64)
def _range_maxima(k_key=None) -> tuple:
    p = params.PARAMS
    Ad, Bd, K = default_model()
    if k_key is not None:
        K = np.asarray(k_key, float).reshape(2, 6)
        rho = float(np.abs(np.linalg.eigvals(Ad - Bd @ K)).max())
        if rho >= 1.0:
            raise ValueError(f"closed loop with these gains is unstable "
                             f"(spectral radius of Ad - Bd.K = {rho:.6f})")
    u_ff = p["m"] * p["g"] / 2
    state = thrust = 0.0
    for name, sc in RANGE_SCENARIOS.items():
        n = sc["n"]
        d = np.zeros((n, 2))
        for k, dk in sc["dist"].items():
            d[k] = dk
        x_ref = np.asarray(sc["x_ref"], float)
        r = plant.simulate_float(Ad, Bd, K, np.asarray(sc["x0"], float), x_ref, n,
                                 u_ff, 0.0, p["F_max"], d=d)
        x = r["x"]
        if not np.all(np.abs(x) <= DIVERGE_LIMIT):     # also catches NaN / inf
            raise ValueError(f"closed loop with these gains diverges under the thrust clamp "
                             f"(range scenario {name!r})")
        e = x[:-1] - x_ref
        v = e @ K.T                     # K.e before subtraction from u_ff
        state = max(state, np.abs(x).max(), np.abs(x_ref).max(), np.abs(e).max())
        thrust = max(thrust, np.abs(v).max(), np.abs(u_ff - v).max(), np.abs(r["u"]).max(),
                     np.abs(d).max(), u_ff, p["F_max"])
    return (("state", float(state)), ("thrust", float(thrust)),
            ("gain", float(np.abs(K).max())), ("Ad", float(np.abs(Ad).max())),
            ("Bd", float(np.abs(Bd).max())))


def range_maxima(K=None) -> dict:
    """Largest magnitude per signal class over RANGE_SCENARIOS (no headroom applied), for the
    closed loop with gains K (default: the default Q/R gains)."""
    return dict(_range_maxima(_k_key(K)))


def _frac_signal(maxabs: float, total: int) -> int:
    """Largest F with HEADROOM * maxabs * 2^F <= 2^(total-1) - 1."""
    return _largest_frac(lambda F: HEADROOM * maxabs * 2.0 ** F <= (1 << (total - 1)) - 1, total)


def _frac_const(maxabs: float, total: int) -> int:
    """Largest F such that maxabs, rounded to F fraction bits, still fits `total` bits."""
    return _largest_frac(lambda F: math.floor(maxabs * 2.0 ** F + 0.5) <= (1 << (total - 1)) - 1,
                         total)


def _largest_frac(fits, total: int) -> int:
    if not fits(0):
        raise ValueError("value range does not fit even with 0 fraction bits")
    F = 0
    while F < 2 * total and fits(F + 1):
        F += 1
    return F


def choose(W: int, WP: int = 32, mode: str = "nearest", pmode: str = "nearest",
           K=None) -> Formats:
    """Pick fraction bits for word length W (8..24) and plant width WP (W+2..32).

    K (2x6, optional): the gains the controller will use. The range analysis is run with them,
    so the gain (and state/thrust) formats follow a Q/R retune. None means the default gains.

    Guarantees: all fractions >= 0, FP >= FS (plant_to_ctrl shifts right),
    FK + FS >= FU (controller output shifts right) and FB + FU <= FA + FP
    (plant input shifts left). If the last one does not hold naturally, Bd
    precision (FB) is reduced to meet it.
    """
    if not W_MIN <= W <= W_MAX:
        raise ValueError(f"W must be in {W_MIN}..{W_MAX}, got {W}")
    if not W + 2 <= WP <= WP_MAX:
        raise ValueError(f"WP must be in W+2..{WP_MAX} = {W + 2}..{WP_MAX}, got {WP}")
    if mode not in ("nearest", "trunc"):
        raise ValueError(f"unknown rounding mode {mode!r}")
    if pmode not in ("nearest", "trunc"):
        raise ValueError(f"unknown plant rounding mode {pmode!r}")
    m = range_maxima(K)
    try:
        FS = _frac_signal(m["state"], W)
        FK = _frac_signal(m["gain"], W)
        FU = _frac_signal(m["thrust"], W)
    except ValueError:
        big = max(("state", "gain", "thrust"), key=lambda k: m[k])
        raise ValueError(f"{big} range {m[big]:.3g} (x{HEADROOM:g} headroom) does not fit "
                         f"{W}-bit words") from None
    FP = _frac_signal(m["state"], WP)
    FA = _frac_const(m["Ad"], WP)
    FB = min(_frac_const(m["Bd"], WP), FA + FP - FU)
    f = Formats(W=W, FS=FS, FK=FK, FU=FU, WP=WP, FP=FP, FA=FA, FB=FB, mode=mode,
                pmode=pmode)
    if not (FB >= 0 and FP >= FS and FK + FS >= FU):
        raise ValueError(f"no consistent formats for W={W}, WP={WP}: {f}")
    return f

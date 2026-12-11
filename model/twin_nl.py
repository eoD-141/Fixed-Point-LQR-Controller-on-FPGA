"""Bit-exact integer twin of the nonlinear planar-quadrotor plant (plant_nl, Task 6 RTL).

Same conventions as model.twin: Python ints, unbounded except at the explicit
sat/rs steps. The arithmetic below is the contract the RTL must reproduce bit
for bit. The float reference is model.nonlinear.step_float (absolute thrusts
F = u + d, constant-acceleration step).

Per tick (rs = round_shift(., ., f.pmode), sat = saturate(., WP), every sat ORs
into the returned flag)::

    F_j = u_j + d_j;  S = F_0 + F_1;  D = F_0 - F_1             # exact, frac FU
    theta -> reduce_angle -> (t, neg);  (sn, cs) = cordic(t << (FC-FP)), cs negated if neg
    Sm  = sat(rs(KTM*S,  FTM+FU-FP))
    dvx = sat(-rs(Sm*sn, FC))
    dvz = sat(rs(Sm*cs, FC) - TG)
    dw  = sat(rs(KTLI*D, FTLI+FU-FP))
    for (p, v, dv) in ((0,3,dvx), (1,4,dvz), (2,5,dw)):
        h     = x_p[v] + rs(dv, 1)                               # exact
        x'[p] = sat(x_p[p] + rs(KTS*h, FTS));  x'[v] = sat(x_p[v] + dv)

Intermediate widths (signed bits; measured at W=18, WP=32 and held by rtl/plant_nonlinear.v
without wrap, which is bit-exact with this code at the tested (W, WP) pairs (8, 32), (18, 32),
(24, 32) and (18, 24))::

    value                             bits      RTL
    S, D                              W+2       exact
    t during the wrap, folded t       WP        t-TWO_PI only if t>PI, t+TWO_PI only if t<-PI
    CORDIC xc, yc, z                  WP        |xc|,|yc| <= 2^FC + a few LSB, FC = WP-2
    cs (negated when neg)             WP        multiplier operand B is WP+1 bits
    KTM*S, KTLI*D                     ~W+WP+2   product 2WP+1 bits (fxp_mul WP x WP+1)
    rs(KTM*S,.), rs(KTLI*D,.)         can exceed WP at large W (pre-sat 2WP+3 bits in RTL)
    Sm*sn, Sm*cs                      ~2WP
    -rs(Sm*sn,FC), rs(Sm*cs,FC)-TG    WP+1      (|sn|,|cs| may exceed 2^FC by a few LSB)
    h = x_p[v] + rs(dv, 1)            WP+1      multiplier operand B
    KTS*h                             ~2WP+1
    x_p[p] + rs(KTS*h,FTS), x_p[v]+dv WP+1      then sat to WP
    nearest rounding (+2^(s-1)) can add one bit on full-scale products.

Angle wrap: |theta| <= 2^(WP-1-FP) rad, so each while loop runs at most
ceil((2^(WP-1) - PI) / TWO_PI) times (3 at WP=32, FP=27). TWO_PI is the rounded 2*pi
(2*PI + 1 LSB at FP=27), so the reduced angle is the unique representative in [-PI, PI].
"""
import math
from dataclasses import dataclass

from model.fixed import round_shift, saturate
from model.formats import Formats, _frac_const
from model.twin import Consts, _ints

NC = 24  # CORDIC iterations


@dataclass(frozen=True)
class NLConsts:
    KTM: int      # Ts/m, frac FTM
    TG: int       # Ts*g, frac FP
    KTLI: int     # Ts*L/I, frac FTLI
    KTS: int      # Ts, frac FTS
    PI: int       # frac FP
    HALF_PI: int  # frac FP
    TWO_PI: int   # frac FP
    ATAN: list    # atan(2^-i), frac FC, i < NC
    CINV: int     # prod 1/sqrt(1+2^-2i), frac FC
    FTM: int
    FTLI: int
    FTS: int
    FC: int
    NC: int


def make_nl_consts(f: Formats, p: dict) -> NLConsts:
    """Quantize the nonlinear-plant constants (WP-bit words, largest fraction that fits)."""
    WP, FP = f.WP, f.FP
    FC = WP - 2
    if FC < FP:
        raise ValueError(f"FC={FC} < FP={FP}")

    def q(x, frac):
        v = math.floor(x * 2.0 ** frac + 0.5)
        if abs(v) > (1 << (WP - 1)) - 1:
            raise ValueError(f"constant {x!r} does not fit Q{WP}.{frac}")
        return v

    ktm, ktli, kts = p["Ts"] / p["m"], p["Ts"] * p["L"] / p["I"], p["Ts"]
    FTM, FTLI, FTS = (_frac_const(v, WP) for v in (ktm, ktli, kts))
    cinv = 1.0
    for i in range(NC):
        cinv /= math.sqrt(1.0 + 2.0 ** (-2 * i))
    n = NLConsts(
        KTM=q(ktm, FTM), TG=q(p["Ts"] * p["g"], FP), KTLI=q(ktli, FTLI), KTS=q(kts, FTS),
        PI=q(math.pi, FP), HALF_PI=q(math.pi / 2, FP), TWO_PI=q(2 * math.pi, FP),
        ATAN=[q(math.atan(2.0 ** -i), FC) for i in range(NC)], CINV=q(cinv, FC),
        FTM=FTM, FTLI=FTLI, FTS=FTS, FC=FC, NC=NC)
    for name, s in (("FTM+FU-FP", FTM + f.FU - FP), ("FTLI+FU-FP", FTLI + f.FU - FP),
                    ("FTS", FTS), ("FC", FC)):
        if s < 0:
            raise ValueError(f"negative shift {name} = {s}")
    return n


def reduce_angle(t: int, n: NLConsts) -> tuple:
    """Wrap t (frac FP) to [-PI, PI], then fold to [-HALF_PI, HALF_PI]. Returns (t_r, neg);
    neg means cos must be negated after the CORDIC."""
    while t > n.PI:
        t -= n.TWO_PI
    while t < -n.PI:
        t += n.TWO_PI
    if t > n.HALF_PI:
        return n.PI - t, True
    if t < -n.HALF_PI:
        return -n.PI - t, True
    return t, False


def cordic(z: int, n: NLConsts) -> tuple:
    """Rotation-mode CORDIC. z: angle in [-pi/2, pi/2], frac FC. Returns (sin, cos), frac FC."""
    xc, yc = n.CINV, 0
    for i in range(n.NC):
        if z >= 0:
            xc, yc, z = xc - (yc >> i), yc + (xc >> i), z - n.ATAN[i]
        else:
            xc, yc, z = xc + (yc >> i), yc - (xc >> i), z + n.ATAN[i]
    return yc, xc


def nl_plant_step(x_p: list, u: list, d: list, c: Consts, n: NLConsts, f: Formats) -> tuple:
    """One nonlinear plant tick. Returns (x_p', sat). c is unused (absolute thrusts; no
    hover offset) and kept for interface parity with twin.plant_step."""
    x_p = _ints(x_p, 6, f.WP, "x_p")
    u = _ints(u, 2, f.W, "u")
    d = _ints(d, 2, f.W, "d")
    rs = lambda v, s: round_shift(v, s, f.pmode)  # noqa: E731
    sat_any = False

    def sat(v):
        nonlocal sat_any
        v, s = saturate(v, f.WP)
        sat_any = sat_any or s
        return v

    F = [u[j] + d[j] for j in range(2)]
    S, D = F[0] + F[1], F[0] - F[1]
    t, neg = reduce_angle(x_p[2], n)
    sn, cs = cordic(t << (n.FC - f.FP), n)
    if neg:
        cs = -cs
    Sm = sat(rs(n.KTM * S, n.FTM + f.FU - f.FP))
    dvx = sat(-rs(Sm * sn, n.FC))
    dvz = sat(rs(Sm * cs, n.FC) - n.TG)
    dw = sat(rs(n.KTLI * D, n.FTLI + f.FU - f.FP))
    x_next = [0] * 6
    for p_, v_, dv in ((0, 3, dvx), (1, 4, dvz), (2, 5, dw)):
        h = x_p[v_] + rs(dv, 1)
        x_next[p_] = sat(x_p[p_] + rs(n.KTS * h, n.FTS))
        x_next[v_] = sat(x_p[v_] + dv)
    return x_next, sat_any

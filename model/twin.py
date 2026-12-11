"""Bit-exact integer twin of the RTL controller (lqr_core) and linear plant (plant_linear).

All values are Python ints holding signed two's-complement words in the formats
of model.formats.Formats. This module is the arithmetic contract: the RTL must
reproduce every function here bit for bit. Python ints are unbounded, so every
intermediate below is exact unless a sat_*/round_shift is written explicitly.
"""
from dataclasses import dataclass

from model.fixed import quantize, round_shift, saturate
from model.formats import Formats

# sat_flags bits (same meaning as lqr_core.flags and the STATUS register)
FLAG_ERR_SAT = 1 << 0     # some e_i = x_c_i - x_ref_i saturated to W bits
FLAG_OUT_SAT = 1 << 1     # some v_r or u_ff_r - v_r saturated to W bits
FLAG_CLAMP = 1 << 2       # some u_r was outside [u_min, u_max] and got clamped
FLAG_PLANT_SAT = 1 << 3   # (run_loop only) some plant state saturated to WP bits


@dataclass(frozen=True)
class Consts:
    K: list        # 2x6, (W, FK)
    Ad: list       # 6x6, (WP, FA)
    Bd: list       # 6x2, (WP, FB)
    u_ff: list     # 2, (W, FU)  feed-forward used by the controller (host-tunable)
    u_hover: list  # 2, (W, FU)  physical hover thrust m*g/2 used by the plant (fixed)
    u_min: int     # (W, FU)
    u_max: int     # (W, FU)


def _q(x: float, q, what: str) -> int:
    v, sat = quantize(float(x), q)
    if sat:
        raise ValueError(f"{what} = {x!r} does not fit Q{q.total}.{q.frac}")
    return v


def make_consts(fmt: Formats, Ad, Bd, K, p) -> Consts:
    """Quantize float Ad, Bd, K and the thrust limits of params p into fmt."""
    hover = _q(p["m"] * p["g"] / 2, fmt.qu, "u_hover")
    return Consts(
        K=[[_q(K[r][i], fmt.qk, f"K[{r}][{i}]") for i in range(6)] for r in range(2)],
        Ad=[[_q(Ad[i][j], fmt.qa, f"Ad[{i}][{j}]") for j in range(6)] for i in range(6)],
        Bd=[[_q(Bd[i][j], fmt.qb, f"Bd[{i}][{j}]") for j in range(2)] for i in range(6)],
        u_ff=[hover, hover],
        u_hover=[hover, hover],
        u_min=_q(0.0, fmt.qu, "u_min"),
        u_max=_q(p["F_max"], fmt.qu, "u_max"),
    )


def _ints(v, n: int, width: int, what: str) -> list:
    """Coerce a length-n vector to Python ints (numpy int64 would wrap) and check it fits
    `width` signed bits."""
    out = [int(x) for x in v]
    if len(out) != n:
        raise ValueError(f"{what} has {len(out)} elements, expected {n}")
    lo, hi = -(1 << (width - 1)), (1 << (width - 1)) - 1
    for i, x in enumerate(out):
        if not lo <= x <= hi:
            raise ValueError(f"{what}[{i}] = {x} does not fit {width} bits")
    return out


def ctrl_step(x_c: list, x_ref: list, c: Consts, f: Formats) -> tuple:
    """One controller evaluation. Returns (u, sat_flags).

    Arithmetic order (must equal RTL exactly)::

        e_i   = sat_W(x_c_i - x_ref_i)                       # frac FS
        acc_r = sum_i K_ri * e_i                             # exact, frac FK+FS
        v_r   = sat_W(round_shift(acc_r, FK+FS-FU))          # frac FU
        u_r   = clamp(sat_W(u_ff_r - v_r), u_min, u_max)

    Inputs are coerced to Python ints and must fit W bits (ValueError otherwise).
    round_shift uses f.mode ("nearest": add 2^(s-1) then arithmetic shift;
    "trunc": arithmetic shift). Flags: bit0 any e_i saturated, bit1 any v_r or
    u_ff_r - v_r saturated, bit2 any u_r clamped.
    """
    W = f.W
    x_c = _ints(x_c, 6, W, "x_c")
    x_ref = _ints(x_ref, 6, W, "x_ref")
    flags = 0
    e = []
    for xi, ri in zip(x_c, x_ref):
        ei, s = saturate(xi - ri, W)
        flags |= FLAG_ERR_SAT if s else 0
        e.append(ei)
    u = []
    for r in range(2):
        acc = sum(c.K[r][i] * e[i] for i in range(6))
        v, s1 = saturate(round_shift(acc, f.FK + f.FS - f.FU, f.mode), W)
        ur, s2 = saturate(c.u_ff[r] - v, W)
        flags |= FLAG_OUT_SAT if (s1 or s2) else 0
        if ur < c.u_min:
            ur, flags = c.u_min, flags | FLAG_CLAMP
        elif ur > c.u_max:
            ur, flags = c.u_max, flags | FLAG_CLAMP
        u.append(ur)
    return u, flags


def plant_step(x_p: list, u: list, d: list, c: Consts, f: Formats) -> tuple:
    """One linear plant update x_p' = Ad.x_p + Bd.(u - u_hover + d). Returns (x_p', sat).

    Arithmetic order (must equal RTL exactly)::

        du_j   = u_j - u_hover_j + d_j                       # exact, WP bits, frac FU
        accp_i = sum_j Ad_ij*x_p_j  +  sum_j (Bd_ij*du_j) << (FA+FP-FB-FU)
                                                             # exact, frac FA+FP
        x_p'_i = sat_WP(round_shift(accp_i, FA))             # frac FP, rounded with f.pmode

    u, u_hover and d are thrust-format (W, FU) words; u_hover is the physical
    hover thrust, not the controller's tunable u_ff. sat is True if any state
    saturated. Inputs are coerced to Python ints; x_p must fit WP bits and u, d
    W bits (ValueError otherwise).
    """
    x_p = _ints(x_p, 6, f.WP, "x_p")
    u = _ints(u, 2, f.W, "u")
    d = _ints(d, 2, f.W, "d")
    sh = f.FA + f.FP - f.FB - f.FU
    du = [u[j] - c.u_hover[j] + d[j] for j in range(2)]
    if any(saturate(v, f.WP)[1] for v in du):
        raise ValueError(f"plant input du={du} does not fit WP={f.WP} bits")
    x_next, sat = [], False
    for i in range(6):
        acc = sum(c.Ad[i][j] * x_p[j] for j in range(6))
        acc += sum((c.Bd[i][j] * du[j]) << sh for j in range(2))
        xi, s = saturate(round_shift(acc, f.FA, f.pmode), f.WP)
        sat = sat or s
        x_next.append(xi)
    return x_next, sat


def plant_to_ctrl(x_p: list, f: Formats) -> list:
    """Plant state (WP, FP) -> controller state (W, FS): x_c_i = sat_W(round_shift(x_p_i, FP-FS)).

    x_p is coerced to Python ints and must fit WP bits (ValueError otherwise)."""
    x_p = _ints(x_p, 6, f.WP, "x_p")
    return [saturate(round_shift(v, f.FP - f.FS, f.mode), f.W)[0] for v in x_p]


def run_loop(x0_p: list, x_ref: list, n: int, c: Consts, f: Formats, dist: dict = None,
             plant_step_fn=None) -> dict:
    """Closed loop for n ticks. dist maps tick index -> [d1, d2] (W, FU), applied that tick only.

    Per tick k:  x_c = plant_to_ctrl(x_p); (u, flags) = ctrl_step(x_c, x_ref);
                 x_p = plant_step(x_p, u, d_k).
    plant_step_fn(x_p, u, d) -> (x_p', sat) replaces the linear plant_step (default).
    Returns per-tick lists x_p (state *before* the tick's update), x_c, u,
    flags (ctrl flags | FLAG_PLANT_SAT), and x_p_end (state after the last tick).
    """
    dist = dist or {}
    if plant_step_fn is None:
        def plant_step_fn(x_p, u, d):
            return plant_step(x_p, u, d, c, f)
    out = {"x_p": [], "x_c": [], "u": [], "flags": []}
    x_p = list(x0_p)
    for k in range(n):
        x_c = plant_to_ctrl(x_p, f)
        u, flags = ctrl_step(x_c, x_ref, c, f)
        x_next, psat = plant_step_fn(x_p, u, list(dist.get(k, [0, 0])))
        out["x_p"].append(x_p)
        out["x_c"].append(x_c)
        out["u"].append(u)
        out["flags"].append(flags | (FLAG_PLANT_SAT if psat else 0))
        x_p = x_next
    out["x_p_end"] = x_p
    return out

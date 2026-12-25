"""Fixed-point effects study: where the controller's fixed-point error comes from, and why.

Builds on the word-length study (model.study, docs/results/fxp_study.md), which measured *how
much* error each controller word length W gives. This module explains it with five experiments.
Every function returns plain dicts; scripts/fxp_effects.py runs the grid and writes the report.

E1  Error-source decomposition (linear plant). The controller has three quantizers: the gain
    K (to FK fraction bits), the measured state x_c (FS) and the controller output v = K.e (FU).
    `decompose` runs the float closed loop with any subset of them switched on, emulated in float
    arithmetic with the exact rounding and saturation of model.twin (all three on reproduces the
    twin up to the 32-bit plant's own rounding; the report checks this against results.csv of
    the word-length study).

E2  Gain (coefficient) quantization, analytically: closed-loop poles of Ad - Bd.Kq and the LQR
    cost of Kq against K (`gain_quantization`).

E3  Round-off noise model vs measurement (linear plant). Each signal quantizer is replaced by
    additive noise e with mean mu and variance s2 (`quantizer_moments`; for a quantizer of step q
    fed by a grid of step delta: round-half-up mu = +delta/2, floor mu = -(q - delta)/2, both
    s2 = (q^2 - delta^2)/12, assuming the input residue is uniform on the finer grid). With
    Acl = Ad - Bd.Kq the deviation from the float loop with the *same* Kq obeys

        dx' = Acl.dx + G.[e_s; e_u],   G = -Bd.[Kq, I2]

    so the predicted mean is (I - Acl)^-1 G mu and the covariance solves the discrete Lyapunov
    equation P = Acl P Acl' + G S G' (`noise_prediction`). The model needs the quantizer inputs
    to be "busy" (Widrow & Kollar, Quantization Noise, Cambridge UP 2008, ch. 17: the input
    standard deviation should be at least about one quantum); `noise_measurement` excites the
    loop with seeded white thrust noise and measures the twin against the float loop with Kq and
    the same quantized noise, and reports that busyness ratio.

E4  Limit cycles and dead band (both plants): the twin left alone at hover after hover_offset,
    with no excitation, analysed over the last LC_WINDOW ticks (`limit_cycle`).

E5  Fraction-bit (Q-point) allocation at fixed W: one signal class at a time (state FS, gain
    FK, thrust FU) gets dF extra fraction bits against the range-analysis choice of
    model.formats (`qpoint_run`). More fraction bits means finer steps but less range.
"""
import dataclasses
import math
from functools import lru_cache

import numpy as np
import scipy.linalg as sl

from model import formats, nonlinear, params, plant, study, twin, twin_nl
from model.fixed import quantize, saturate

PLANTS = study.PLANTS
MODES = study.MODES
SCENARIOS = ("hover_offset", "step_xz", "kick", "large_angle")   # float loop converges (study)
QUANT_SETS = ("K", "meas", "out", "all")
NOISE_SIGMA = 0.05          # N, std of the white thrust excitation per rotor per tick (E3)
NOISE_TICKS = 30000         # E3 run length (Ts = 1 ms)
NOISE_SKIP = 2000           # E3 transient skipped before statistics
NOISE_SEED = 20261221
LC_TICKS = 12000            # E4 run length
LC_WINDOW = 4000            # E4 analysis window (last ticks)
QPOINT_W = (12, 18)
QPOINT_DF = (-2, -1, 0, 1, 2, 3)
QPOINT_CLASSES = ("FS", "FK", "FU")


@lru_cache(maxsize=None)
def _model():
    return formats.default_model()


def _kq(f):
    """Gain matrix quantized to (W, FK), as a float matrix."""
    _, _, K = _model()
    return np.array([[quantize(float(v), f.qk)[0] for v in row] for row in K]) / 2.0 ** f.FK


def _q_float(x, frac, total, mode, in_frac=None):
    """Float emulation of a twin quantizer: value x (exactly on the 2^-in_frac grid, or
    continuous if in_frac is None) to `frac` fraction bits, rounding as model.fixed.round_shift
    (nearest = half toward +inf), then saturate to `total` bits. Returns the float value."""
    s = x * 2.0 ** frac
    v = math.floor(s + 0.5) if mode == "nearest" else math.floor(s)
    return saturate(int(v), total)[0] / 2.0 ** frac


# ---------------------------------------------------------------- E1 decomposition

def split_state_fracs(W):
    """Fraction bits per state if each state had its own binary point: the largest F for which
    HEADROOM times that state's own range-analysis maximum fits a W-bit word (the rule that
    formats.choose applies to the largest of the six)."""
    Ad, Bd, K = _model()
    p = params.PARAMS
    top = np.zeros(6)
    for sc in formats.RANGE_SCENARIOS.values():
        d = np.zeros((sc["n"], 2))
        for k, dk in sc["dist"].items():
            d[k] = dk
        xr = np.asarray(sc["x_ref"], float)
        x = plant.simulate_float(Ad, Bd, K, np.asarray(sc["x0"], float), xr, sc["n"],
                                 p["m"] * p["g"] / 2, 0.0, p["F_max"], d=d)["x"]
        top = np.maximum(top, np.maximum(np.abs(x), np.abs(x - xr)).max(axis=0))
    return [next(F for F in range(W + 8, -1, -1)
                 if formats.HEADROOM * v <= ((1 << (W - 1)) - 1) / 2.0 ** F) for v in top]


def decompose(W, mode, scenario, quant, state_fracs=None):
    """Linear plant, float controller with the quantizers in `quant` ("K", "meas", "out", or
    "all") switched on. Returns rms_pos (m) against the float loop with no quantizer, and sat,
    the number of ticks on which a state or error word saturated. state_fracs: fraction bits of
    each of the six state words (default: FS of the word length for all of them)."""
    if quant not in QUANT_SETS:
        raise ValueError(f"unknown quantizer set {quant!r}")
    on = {"K", "meas", "out"} if quant == "all" else {quant}
    f = formats.choose(W, study.WP, mode, study.PMODE)
    fs = [f.FS] * 6 if state_fracs is None else state_fracs
    Ad, Bd, K = _model()
    p = params.PARAMS
    sc = study.STUDY_SCENARIOS[scenario]
    n = sc["n_ticks"]
    Kc = _kq(f) if "K" in on else K
    u_ff = p["m"] * p["g"] / 2
    u_max = p["F_max"]
    if "out" in on:     # the twin's u_ff, u_min, u_max are thrust-format words
        u_ff = _q_float(u_ff, f.FU, W, "nearest")
        u_max = _q_float(u_max, f.FU, W, "nearest")
    xr = np.asarray(sc["x_ref"], float)
    if "meas" in on:
        xr = np.array([_q_float(v, F, W, "nearest") for v, F in zip(xr, fs)])
    d = study._dist_array(sc)
    if "out" in on:
        d = np.array([[_q_float(v, f.FU, W, "nearest") for v in row] for row in d])
    x = np.asarray(sc["x0"], float).copy()
    xs = np.empty((n, 6))
    lim = 2.0 ** (W - 1 - np.asarray(fs, float))
    sat = 0
    for k in range(n):
        xs[k] = x
        if "meas" in on:
            xc = np.array([_q_float(v, F, W, mode) for v, F in zip(x, fs)])
            e = np.array([saturate(int(round((a - b) * 2.0 ** F)), W)[0] / 2.0 ** F
                          for a, b, F in zip(xc, xr, fs)])
            sat += bool(np.any(np.abs(x) >= lim) or np.any(np.abs(xc - xr) >= lim))
        else:
            e = x - xr
        v = Kc @ e
        if "out" in on:
            v = np.array([_q_float(vi, f.FU, W, mode) for vi in v])
            u = np.array([saturate(int(round((u_ff - vi) * 2.0 ** f.FU)), W)[0]
                          for vi in v]) / 2.0 ** f.FU
        else:
            u = u_ff - v
        u = np.clip(u, 0.0, u_max)
        x = Ad @ x + Bd @ (u - u_ff + d[k])
    ref = study._float_ref("linear", sc)[:-1]
    err = xs - ref
    return {"W": W, "mode": mode, "scenario": scenario, "quant": quant, "sat": sat,
            "rms_pos": float(np.sqrt(np.mean(err[:, 0] ** 2 + err[:, 1] ** 2)))}


# ---------------------------------------------------------------- E2 gain quantization

def _lqr_cost(Ad, Bd, K):
    """trace(P) of the closed-loop LQR cost matrix: J = x0' P x0 summed over unit x0."""
    Acl = Ad - Bd @ K
    Qc = params.Q_DEFAULT + K.T @ params.R_DEFAULT @ K
    return float(np.trace(sl.solve_discrete_lyapunov(Acl.T, Qc)))


def _match_shift(a, b):
    """Largest |a_i - b_pi(i)| under the pairing of eigenvalues that minimizes it."""
    from itertools import permutations
    best = math.inf
    for perm in permutations(range(len(b))):
        best = min(best, max(abs(a[i] - b[j]) for i, j in enumerate(perm)))
    return best


def gain_quantization(W):
    """Closed-loop effect of quantizing K to (W, FK). Keys: W, FK, max_rel_K_err (largest
    |Kq - K| / |K| over the 12 entries), rho (spectral radius of Ad - Bd.Kq), rho_float,
    min_margin (1 - rho), pole_shift (largest eigenvalue displacement), cost_ratio
    (J(Kq) / J(K) - 1)."""
    Ad, Bd, K = _model()
    f = formats.choose(W)
    Kq = _kq(f)
    lam = np.linalg.eigvals(Ad - Bd @ K)
    lamq = np.linalg.eigvals(Ad - Bd @ Kq)
    rho, rhoq = float(np.abs(lam).max()), float(np.abs(lamq).max())
    return {"W": W, "FK": f.FK, "max_rel_K_err": float(np.max(np.abs(Kq - K) / np.abs(K))),
            "rho_float": rho, "rho": rhoq, "margin": 1.0 - rhoq,
            "pole_shift": _match_shift(lam, lamq),
            "cost_ratio": _lqr_cost(Ad, Bd, Kq) / _lqr_cost(Ad, Bd, K) - 1.0}


# ---------------------------------------------------------------- E3 noise model

def quantizer_moments(q, delta, mode):
    """(mean, variance) of the error of a quantizer of step q fed by a grid of step delta."""
    var = (q * q - delta * delta) / 12.0
    mu = delta / 2.0 if mode == "nearest" else -(q - delta) / 2.0
    return mu, var


def noise_prediction(W, mode):
    """Additive-noise model of the two signal quantizers (linear plant, see module docstring).
    Returns mean (6,) and std (6,) of the predicted deviation, plus rms_pos (sqrt of
    E[dpx^2 + dpz^2]) and rms_theta."""
    Ad, Bd, _ = _model()
    f = formats.choose(W, study.WP, mode, study.PMODE)
    Kq = _kq(f)
    Acl = Ad - Bd @ Kq
    G = -Bd @ np.hstack([Kq, np.eye(2)])
    mu_s, v_s = quantizer_moments(2.0 ** -f.FS, 2.0 ** -f.FP, mode)
    mu_u, v_u = quantizer_moments(2.0 ** -f.FU, 2.0 ** -(f.FK + f.FS), mode)
    mu = np.array([mu_s] * 6 + [mu_u] * 2)
    S = np.diag([v_s] * 6 + [v_u] * 2)
    mean = np.linalg.solve(np.eye(6) - Acl, G @ mu)
    P = sl.solve_discrete_lyapunov(Acl, G @ S @ G.T)
    return {"mean": mean, "std": np.sqrt(np.diag(P)),
            "rms_pos": float(math.sqrt(mean[0] ** 2 + mean[1] ** 2 + P[0, 0] + P[1, 1])),
            "rms_theta": float(math.sqrt(mean[2] ** 2 + P[2, 2]))}


def _noise_ints(f, n, sigma, seed):
    rng = np.random.default_rng(seed)
    d = rng.normal(0.0, sigma, size=(n, 2))
    return [[quantize(float(v), f.qu)[0] for v in row] for row in d]


def noise_measurement(W, mode, sigma=NOISE_SIGMA, n=NOISE_TICKS, skip=NOISE_SKIP,
                      seed=NOISE_SEED):
    """Twin (linear plant, hover reference) excited by seeded white thrust noise, against the
    float loop with the same quantized gains Kq and the same quantized noise. Statistics over
    ticks skip..n. Keys: mean (6,), std (6,), rms_pos, rms_theta, busy (smallest ratio of a
    quantizer input's std, in the float loop, to that quantizer's step: Widrow & Kollar's
    validity condition asks for about 1 or more), meas_err_lag1 (lag-1 autocorrelation of the
    measurement quantization error per state; 0 for white noise), meas_err_std (its std per state)
    against meas_err_std_model, move_lsb (std of the per-tick change of each state in the float
    loop, in state LSBs: below about 1 the measurement error cannot decorrelate), plus the prediction (pred_*)."""
    Ad, Bd, _ = _model()
    p = params.PARAMS
    f = formats.choose(W, study.WP, mode, study.PMODE)
    c = twin.make_consts(f, Ad, Bd, _model()[2], p)
    di = _noise_ints(f, n, sigma, seed)
    dist = {k: di[k] for k in range(n)}
    out = twin.run_loop([0] * 6, [0] * 6, n, c, f, dist)
    x_fx = np.array(out["x_p"], dtype=float) / 2.0 ** f.FP
    if any(fl & ~twin.FLAG_CLAMP & 0xF for fl in out["flags"]):
        raise RuntimeError(f"saturation during the noise run at W={W} {mode}")
    Kq = _kq(f)
    u_h = c.u_hover[0] / 2.0 ** f.FU
    d = np.array(di, dtype=float) / 2.0 ** f.FU
    x = np.zeros(6)
    x_fl = np.empty((n, 6))
    v_fl = np.empty((n, 2))
    for k in range(n):
        x_fl[k] = x
        v = Kq @ x
        v_fl[k] = v
        u = np.clip(u_h - v, c.u_min / 2.0 ** f.FU, c.u_max / 2.0 ** f.FU)
        x = Ad @ x + Bd @ (u - u_h + d[k])
    dx = (x_fx - x_fl)[skip:]
    x_c = np.array(out["x_c"], dtype=float)[skip:] / 2.0 ** f.FS
    e_s = x_c - x_fx[skip:]                     # measurement quantization error per state
    e_s = e_s - e_s.mean(axis=0)
    with np.errstate(all="ignore"):
        r1 = (e_s[1:] * e_s[:-1]).sum(axis=0) / (e_s * e_s).sum(axis=0)
    move = np.std(np.diff(x_fl[skip:], axis=0), axis=0) / 2.0 ** -f.FS
    busy_s = float(np.std(x_fl[skip:], axis=0).min() / 2.0 ** -f.FS)
    busy_u = float(np.std(v_fl[skip:], axis=0).min() / 2.0 ** -f.FU)
    pr = noise_prediction(W, mode)
    return {"W": W, "mode": mode,
            "mean": dx.mean(axis=0), "std": dx.std(axis=0),
            "rms_pos": float(np.sqrt(np.mean(dx[:, 0] ** 2 + dx[:, 1] ** 2))),
            "rms_theta": float(np.sqrt(np.mean(dx[:, 2] ** 2))),
            "busy": min(busy_s, busy_u), "busy_meas": busy_s, "busy_out": busy_u,
            "meas_err_lag1": r1, "move_lsb": move, "meas_err_std": e_s.std(axis=0),
            "meas_err_std_model": math.sqrt(quantizer_moments(2.0 ** -f.FS, 2.0 ** -f.FP, mode)[1]),
            "pred_rms_pos": pr["rms_pos"], "pred_rms_theta": pr["rms_theta"],
            "pred_mean": pr["mean"], "pred_std": pr["std"]}


# ---------------------------------------------------------------- E4 limit cycles

def _period(sig):
    """Dominant period (ticks) of sig from the largest non-DC FFT bin; None if sig is constant."""
    s = np.asarray(sig, float) - np.mean(sig)
    if not np.any(s):
        return None
    spec = np.abs(np.fft.rfft(s))
    k = int(np.argmax(spec[1:])) + 1
    return len(s) / k


def limit_cycle(W, mode, plant_name, n=LC_TICKS, window=LC_WINDOW):
    """Twin from the hover_offset start, no excitation, last `window` ticks of n. Keys: offset
    (mean px, pz, theta), osc (std px, pz, theta), pp_lsb (peak-to-peak of px, pz, theta in
    state LSBs 2^-FS), period (ticks, of theta; None = constant), inside (|px|, |pz| < 0.02 m and
    |theta| < 0.02 rad on every tick of the window: the study's settling box), pred_bias (noise-model mean of px, pz, theta; linear only)."""
    Ad, Bd, K = _model()
    p = params.PARAMS
    f = formats.choose(W, study.WP, mode, study.PMODE)
    c = twin.make_consts(f, Ad, Bd, K, p)
    x0, xr, _ = study._ints(dict(study.STUDY_SCENARIOS["hover_offset"]), f)
    out = twin.run_loop(x0, xr, n, c, f, {}, plant_step_fn=study._plant_fns(plant_name, c, f))
    x = np.array(out["x_p"], dtype=float)[-window:, :3] / 2.0 ** f.FP
    pp = (x.max(axis=0) - x.min(axis=0)) / 2.0 ** -f.FS
    res = {"W": W, "mode": mode, "plant": plant_name, "offset": x.mean(axis=0),
           "osc": x.std(axis=0), "pp_lsb": pp, "period": _period(x[:, 2]),
           "inside": bool(np.all(np.abs(x) < study.CONV_POS))}
    res["pred_bias"] = noise_prediction(W, mode)["mean"][:3] if plant_name == "linear" else None
    return res


# ---------------------------------------------------------------- E5 Q-point allocation

def shifted_formats(W, cls, dF, mode="nearest"):
    """formats.choose(W) with dF more fraction bits in class cls ("FS", "FK" or "FU").
    Raises ValueError if the result breaks a formats.choose guarantee."""
    if cls not in QPOINT_CLASSES:
        raise ValueError(f"unknown class {cls!r}")
    f = formats.choose(W, study.WP, mode, study.PMODE)
    g = dataclasses.replace(f, **{cls: getattr(f, cls) + dF})
    if g.FB + g.FU > g.FA + g.FP:
        g = dataclasses.replace(g, FB=g.FA + g.FP - g.FU)
    if not (min(g.FS, g.FK, g.FU) >= 0 and g.FP >= g.FS and g.FK + g.FS >= g.FU and g.FB >= 0):
        raise ValueError(f"inconsistent formats {g}")
    return g


def qpoint_run(W, cls, dF, plant_name, scenario, mode="nearest"):
    """Twin with shifted_formats(W, cls, dF) on one study scenario, against the float loop.
    status: "ok", or "K does not fit" / "thrust limits do not fit" when a constant overflows
    (the build would be rejected). Keys as model.study metrics plus err_sat / out_sat ticks (STATUS flags) and meas_sat_ticks
    (ticks where some plant state is outside the W-bit state range, so plant_to_ctrl saturates
    it; the twin and the RTL set no flag for that)."""
    Ad, Bd, K = _model()
    p = params.PARAMS
    base = {"W": W, "cls": cls, "dF": dF, "plant": plant_name, "scenario": scenario}
    g = shifted_formats(W, cls, dF, mode)
    try:
        c = twin.make_consts(g, Ad, Bd, K, p)
        if plant_name == "nonlinear":
            twin_nl.make_nl_consts(g, p)
    except ValueError as exc:
        what = "K does not fit" if str(exc).startswith("K[") else "thrust limits do not fit"
        return {**base, "status": what}
    sc = study.STUDY_SCENARIOS[scenario]
    x0, xr, dist = study._ints(sc, g)
    out = twin.run_loop(x0, xr, sc["n_ticks"], c, g, dist,
                        plant_step_fn=study._plant_fns(plant_name, c, g))
    x = np.array(out["x_p"], dtype=float) / 2.0 ** g.FP
    m = study._metrics(x, study._float_ref(plant_name, sc)[:-1], sc["x_ref"], out["flags"])
    fl = out["flags"]
    lim = (1 << (g.W - 1)) / 2.0 ** g.FS        # plant_to_ctrl saturates here, with no flag
    return {**base, "status": "ok", **m,
            "meas_sat_ticks": int(np.sum(np.any(np.abs(x) >= lim, axis=1))),
            "err_sat_ticks": sum(1 for v in fl if v & twin.FLAG_ERR_SAT),
            "out_sat_ticks": sum(1 for v in fl if v & twin.FLAG_OUT_SAT)}

"""Controller word-length study: closed-loop error of the fixed-point controller vs float.

For a controller word length W the formats come from formats.choose(W, WP=32, mode, "nearest")
(the plant word length and plant rounding are held fixed, so only the controller varies). The
bit-exact twin (twin.run_loop, with twin_nl.nl_plant_step for the nonlinear plant) is compared
with the float closed loop of the *same* plant and the same discretisation (plant.simulate_float
for the linear plant, nonlinear.simulate_float_nl for the nonlinear one). Metrics are computed
on the physical plant state: x_p / 2^FP against the float state before each tick.

Scenario values (physical units) follow the sim/scenarios.py schema. Values that do not fit a
format are saturated (not rejected): a controller too narrow for a scenario is a result, not an
error. Non-finite metrics are reported as inf.
"""
import math
from functools import lru_cache

import numpy as np

from model import formats, nonlinear, plant, twin, twin_nl
from model.fixed import quantize
from model.params import PARAMS

N_TICKS = 4000
SS_TICKS = 1000          # steady-state window: last SS_TICKS ticks
CONV_POS, CONV_THETA = 0.02, 0.02   # converged: |px-ref|, |pz-ref| < 0.02 m and |theta| < 0.02 rad
PLANTS = ("linear", "nonlinear")
MODES = ("nearest", "trunc")
WP = 32

_Z = [0.0] * 6
STUDY_SCENARIOS = {
    "hover_offset": {"x0": [0.1, 0.1, 0.1, 0.0, 0.0, 0.0], "x_ref": list(_Z),
                     "n_ticks": N_TICKS, "dist": {}},
    "step_xz": {"x0": list(_Z), "x_ref": [1.0, 1.0, 0.0, 0.0, 0.0, 0.0], "n_ticks": N_TICKS,
                "dist": {}},
    "kick": {"x0": list(_Z), "x_ref": list(_Z), "n_ticks": N_TICKS,
             "dist": {k: [0.1, -0.1] for k in range(20)}},
    "large_angle": {"x0": [0.0, 0.0, 1.0, 0.0, 0.0, 0.0], "x_ref": list(_Z),
                    "n_ticks": N_TICKS, "dist": {}},
    "large_step": {"x0": list(_Z), "x_ref": [3.0, 0.0, 0.0, 0.0, 0.0, 0.0], "n_ticks": N_TICKS,
                   "dist": {}},
}


def _qsat(v, q) -> int:
    """Quantize to q, saturating (flagging is left to the loop; here only the value matters)."""
    return quantize(float(v), q)[0]


def _ints(sc, f):
    """Scenario (physical) -> (x0_p, x_ref, dist) integer words of f; out-of-range values saturate."""
    x0 = [_qsat(v, f.qp) for v in sc["x0"]]
    xr = [_qsat(v, f.qs) for v in sc["x_ref"]]
    dist = {k: [_qsat(v, f.qu) for v in d] for k, d in sc["dist"].items()}
    return x0, xr, dist


def _dist_array(sc):
    d = np.zeros((sc["n_ticks"], 2))
    for k, dk in sc["dist"].items():
        d[k] = dk
    return d


@lru_cache(maxsize=None)
def _model():
    return formats.default_model()


def _plant_fns(plant_name, c, f):
    """(plant_step_fn for twin.run_loop or None for linear)."""
    if plant_name == "linear":
        return None
    if plant_name != "nonlinear":
        raise ValueError(f"unknown plant {plant_name!r}")
    n = twin_nl.make_nl_consts(f, PARAMS)
    return lambda x, u, d: twin_nl.nl_plant_step(x, u, d, c, n, f)


def _float_ref(plant_name, sc):
    """Float closed loop of the same plant: states x[0..n] (n+1 rows)."""
    Ad, Bd, K = _model()
    p = PARAMS
    u_ff = p["m"] * p["g"] / 2
    x0 = np.asarray(sc["x0"], float)
    xr = np.asarray(sc["x_ref"], float)
    d = _dist_array(sc)
    with np.errstate(all="ignore"):
        if plant_name == "linear":
            return plant.simulate_float(Ad, Bd, K, x0, xr, sc["n_ticks"], u_ff, 0.0,
                                        p["F_max"], d=d)["x"]
        return nonlinear.simulate_float_nl(K, x0, xr, sc["n_ticks"], u_ff, 0.0, p["F_max"],
                                           d=d)["x"]


def _fin(x) -> float:
    x = float(x)
    return x if math.isfinite(x) else math.inf


def _converged(x, x_ref) -> bool:
    """Final-tick convergence criterion (also applied to the float reference)."""
    with np.errstate(all="ignore"):
        return bool(abs(x[-1, 0] - x_ref[0]) < CONV_POS and abs(x[-1, 1] - x_ref[1]) < CONV_POS
                    and abs(x[-1, 2]) < CONV_THETA)


def _metrics(x, ref, x_ref, ticks_flags):
    """Metrics of the physical state trace x (n rows, before each tick) vs the float trace ref
    (None for the plant-only baseline's own metrics: then only absolute metrics are filled)."""
    with np.errstate(all="ignore"):
        err = x - ref
        pos = np.hypot(err[:, 0], err[:, 1])
        th = err[:, 2]
        return {
            "rms_pos": _fin(np.sqrt(np.mean(pos ** 2))),
            "rms_theta": _fin(np.sqrt(np.mean(th ** 2))),
            "max_pos": _fin(pos.max()),
            "max_theta": _fin(np.abs(th).max()),
            "ss_rms_theta": _fin(np.sqrt(np.mean(x[-SS_TICKS:, 2] ** 2))),
            "converged": _converged(x, x_ref),
            # float reference of the same plant: does the float LQR loop itself settle?
            "float_converged": _converged(ref, x_ref),
            "float_max_abs": _fin(np.abs(ref).max()),
            "flags": int(np.bitwise_or.reduce(ticks_flags)),
            "plant_sat_ticks": int(sum(1 for fl in ticks_flags if fl & twin.FLAG_PLANT_SAT)),
        }


def simulate(W, mode, plant_name, scenario):
    """Fixed-point and float closed loop. Returns dict x_fx, x_fl (n x 6 physical states before
    each tick), flags (per tick)."""
    sc = STUDY_SCENARIOS[scenario]
    Ad, Bd, K = _model()
    f = formats.choose(W, WP, mode, "nearest")
    c = twin.make_consts(f, Ad, Bd, K, PARAMS)
    x0, xr, dist = _ints(sc, f)
    out = twin.run_loop(x0, xr, sc["n_ticks"], c, f, dist, plant_step_fn=_plant_fns(plant_name, c, f))
    x_fx = np.array(out["x_p"], dtype=float) / 2.0 ** f.FP
    x_fl = _float_ref(plant_name, sc)[:-1]
    return {"x_fx": x_fx, "x_fl": x_fl, "flags": out["flags"]}


def run_one(W: int, mode: str, plant: str, scenario: str) -> dict:
    """One grid point; see the module docstring. Keys: W, mode, plant, scenario, rms_pos,
    rms_theta, max_pos, max_theta, ss_rms_theta, converged, float_converged, float_max_abs (max |state| of
    the float run, all states), flags, plant_sat_ticks."""
    s = simulate(W, mode, plant, scenario)
    m = _metrics(s["x_fx"], s["x_fl"], STUDY_SCENARIOS[scenario]["x_ref"], s["flags"])
    return {"W": W, "mode": mode, "plant": plant, "scenario": scenario, **m}


def plant_only_baseline(plant: str, scenario: str) -> dict:
    """Float controller driving the integer plant (WP=32, nearest plant rounding): isolates
    the plant quantisation. The thrust is rounded to the thrust format of W=24 (the finest the
    plant interface accepts). Metrics are against the float closed loop of the same plant."""
    sc = STUDY_SCENARIOS[scenario]
    Ad, Bd, K = _model()
    f = formats.choose(24, WP, "nearest", "nearest")
    c = twin.make_consts(f, Ad, Bd, K, PARAMS)
    step = _plant_fns(plant, c, f)
    if step is None:
        def step(x, u, d):
            return twin.plant_step(x, u, d, c, f)
    x0, _, dist = _ints(sc, f)
    xr = np.asarray(sc["x_ref"], float)
    u_ff = PARAMS["m"] * PARAMS["g"] / 2
    x_p, xs, flags = x0, [], []
    for k in range(sc["n_ticks"]):
        x = np.array(x_p, dtype=float) / 2.0 ** f.FP
        with np.errstate(all="ignore"):
            u = np.clip(u_ff - K @ (x - xr), 0.0, PARAMS["F_max"])
        u_i = [_qsat(v, f.qu) for v in u]
        x_p, sat = step(x_p, u_i, list(dist.get(k, [0, 0])))
        xs.append(x)
        flags.append(twin.FLAG_PLANT_SAT if sat else 0)
    m = _metrics(np.array(xs), _float_ref(plant, sc)[:-1], sc["x_ref"], flags)
    return {"plant": plant, "scenario": scenario, **m}

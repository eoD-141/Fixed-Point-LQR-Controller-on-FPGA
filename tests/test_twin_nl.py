"""Tests for the bit-exact nonlinear plant twin (model.twin_nl)."""
import dataclasses
import json
import math
import re

import numpy as np
import pytest

from model import formats, gen_params, nonlinear, params, twin, twin_nl
from model.fixed import QFormat, quantize

P = params.PARAMS
UFF = P["m"] * P["g"] / 2
F = formats.choose(18)
AD, BD, K = formats.default_model()
C = twin.make_consts(F, AD, BD, K, P)
NL = twin_nl.make_nl_consts(F, P)


def _sincos(t_int):
    t, neg = twin_nl.reduce_angle(t_int, NL)
    sn, cs = twin_nl.cordic(t << (NL.FC - F.FP), NL)
    return sn / 2.0 ** NL.FC, (-cs if neg else cs) / 2.0 ** NL.FC


def test_cordic_accuracy():
    for a in np.linspace(-math.pi / 2, math.pi / 2, 2001):
        z = int(round(a * 2 ** NL.FC))
        sn, cs = twin_nl.cordic(z, NL)
        tol = 2.0 ** -(NL.NC - 2)
        assert abs(sn / 2.0 ** NL.FC - math.sin(a)) < tol
        assert abs(cs / 2.0 ** NL.FC - math.cos(a)) < tol


def test_reduce_angle_edges():
    pi, lsb = NL.PI, 1
    lim = (1 << (F.WP - 1)) - 1
    for t in (0, NL.HALF_PI, -NL.HALF_PI, pi, -pi, pi + lsb, pi - lsb, -pi + lsb, -pi - lsb,
              3 * pi, -3 * pi, int(10 * 2 ** F.FP), -int(10 * 2 ** F.FP), lim, -lim,
              -lim - 1):                  # -lim-1 = -2^(WP-1): the true minimum
        sn, cs = _sincos(t)
        th = t / 2.0 ** F.FP
        assert abs(sn - math.sin(th)) < 1e-6, (t, sn, math.sin(th))
        assert abs(cs - math.cos(th)) < 1e-6, (t, cs, math.cos(th))


def test_nl_step_matches_float():
    rng = np.random.default_rng(1)
    s = 2.0 ** -F.FP
    for _ in range(200):
        x = rng.uniform(-1, 1, 6) * [1, 1, 3, 1, 1, 1]
        x[2] = rng.uniform(-3, 3)
        x_p = [int(round(v * 2 ** F.FP)) for v in x]
        u = rng.uniform(0, P["F_max"], 2)
        u_int = [int(round(v * 2 ** F.FU)) for v in u]
        xn, sat = twin_nl.nl_plant_step(x_p, u_int, [0, 0], C, NL, F)
        assert not sat
        ref = nonlinear.step_float(np.array(x_p) * s, np.array(u_int) * 2.0 ** -F.FU, P)
        assert np.abs(np.array(xn) * s - ref).max() < 1e-6


def _cl_nl(W):
    f = formats.choose(W)
    c = twin.make_consts(f, AD, BD, K, P)
    n = twin_nl.make_nl_consts(f, P)
    return f, c, n


def test_nl_loop_tracks_float():
    f, c, n = _cl_nl(18)
    N = 3000
    ref = np.array([1.0, 1.0, 0, 0, 0, 0])
    x_ref = [quantize(v, QFormat(f.W, f.FS))[0] for v in ref]
    r = twin.run_loop([0] * 6, x_ref, N, c, f,
                      plant_step_fn=lambda x, u, d: twin_nl.nl_plant_step(x, u, d, c, n, f))
    xs = np.array(r["x_p"] + [r["x_p_end"]], float) * 2.0 ** -f.FP
    xf = nonlinear.simulate_float_nl(K, np.zeros(6), ref, N, UFF, 0.0, P["F_max"])["x"]
    e = np.abs(xs - xf)
    assert e[:, :2].max() < 0.01 and e[:, 2].max() < 0.01, (e[:, :2].max(), e[:, 2].max())


def _rms(x, xf):
    return float(np.sqrt(np.mean((x - xf)[:, :3] ** 2)))


def test_nl_plant_error_below_controller_error():
    """Float controller + integer NL plant vs all-float NL: plant arithmetic alone (WP=32)."""
    N = 3000
    ref = np.array([1.0, 1.0, 0, 0, 0, 0])
    xf = nonlinear.simulate_float_nl(K, np.zeros(6), ref, N, UFF, 0.0, P["F_max"])["x"]
    # Widen W (range check only) and use FU = FP so thrust words carry the full plant precision.
    fh = dataclasses.replace(F, FU=F.FP, W=F.WP - 1)
    nh = twin_nl.make_nl_consts(fh, P)
    x_p, xs = [0] * 6, [[0] * 6]
    for _ in range(N):
        x = np.array(x_p, float) * 2.0 ** -F.FP
        u = np.clip(UFF - K @ (x - ref), 0.0, P["F_max"])
        u_int = [int(np.floor(v * 2 ** fh.FU + 0.5)) for v in u]
        x_p, _ = twin_nl.nl_plant_step(x_p, u_int, [0, 0], C, nh, fh)
        xs.append(x_p)
    e_plant = _rms(np.array(xs, float) * 2.0 ** -F.FP, xf)
    f, c, n = _cl_nl(18)
    x_ref = [quantize(v, QFormat(f.W, f.FS))[0] for v in ref]
    r = twin.run_loop([0] * 6, x_ref, N, c, f,
                      plant_step_fn=lambda x, u, d: twin_nl.nl_plant_step(x, u, d, c, n, f))
    e_ctrl = _rms(np.array(r["x_p"] + [r["x_p_end"]], float) * 2.0 ** -f.FP, xf)
    assert e_plant < 0.1 * e_ctrl, (e_plant, e_ctrl)


def test_generator_nl_roundtrip(tmp_path):
    vh, js = tmp_path / "lqr_params.vh", tmp_path / "default.json"
    gen_params.main(W=18, WP=32, out_vh=str(vh), out_json=str(js))
    assert re.search(r"^`define LQR_NL_NC 24$", vh.read_text(), re.M)
    assert json.loads(js.read_text())["nl"] == dataclasses.asdict(NL)


def test_make_nl_consts_errors():
    with pytest.raises(ValueError, match=r"FC=30 < FP=31"):           # checked before quantizing PI
        twin_nl.make_nl_consts(dataclasses.replace(F, FP=31), P)
    with pytest.raises(ValueError, match="does not fit"):            # Ts*g at frac FP
        twin_nl.make_nl_consts(F, dict(P, g=1e5))
    with pytest.raises(ValueError, match=r"negative shift FTM\+FU-FP"):
        twin_nl.make_nl_consts(dataclasses.replace(F, FU=0), dict(P, m=1e-6))
    with pytest.raises(ValueError, match=r"negative shift FTLI\+FU-FP"):
        twin_nl.make_nl_consts(dataclasses.replace(F, FU=0), dict(P, I=1e-9))

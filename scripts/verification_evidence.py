#!/usr/bin/env python
"""Verification evidence: run the Verilog against its bit-exact twin and the float model over
every kind of case, and write the report docs/verification/README.md with its plots.

    python scripts/verification_evidence.py --jobs 4 [--pytest] [--quick] [--out docs/verification]

What one *case* is: a controller/plant configuration (W, WP, rounding, plant, N_MAC, MUL_LAT),
a start state, a reference, and per-tick events (new reference, new gains, thrust kicks). For
each case the script

  1. generates the case's lqr_params.vh / default.json with model.gen_params (the same
     generator the CI checks),
  2. builds lqr_system with Icarus and runs sim/evidence_tb.py under cocotb, which drives the
     host bus as docs/register_map.md describes and records, per tick, the plant state, the
     thrusts, STATUS and the clock cycles the tick took (taps are cross-checked against the
     bus registers every 250 ticks),
  3. runs the bit-exact twin (model.twin / model.twin_nl) and the float closed loop of the same
     plant with the same events,
  4. compares RTL and twin on every tick and every word, and checks the case's expectation
     (bit-exact, a set of STATUS flags that must appear, or, for the negative controls, a
     mismatch that must be found).

--pytest also runs the whole pytest suite (tests/ and sim/) and the closed-loop RTL word-length
sweep (sim/test_study_rtl.py, LQR_SWEEP=1, both controller rounding modes) with JUnit XML, and
puts the per-file results in the report. The Quartus section is read from
docs/results/quartus_sweep.csv and quartus_default.md (Quartus does not run here).

Every number in the generated report comes from this run; nothing in it is typed by hand.
"""
import argparse
import csv
import dataclasses
import datetime
import hashlib
import json
import math
import multiprocessing as mp
import os
import platform
import re
import shutil
import subprocess
import sys
import time
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
SIM = ROOT / "sim"
for _p in (str(ROOT), str(SIM)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from model import formats, gains, gen_params, nonlinear, twin, twin_nl  # noqa: E402
from model.fixed import quantize  # noqa: E402
from model.params import PARAMS, Q_DEFAULT, R_DEFAULT  # noqa: E402

SRC = ["rtl/fxp_round_sat.v", "rtl/fxp_mul.v", "rtl/lqr_core.v", "rtl/plant_linear.v",
       "rtl/plant_nonlinear.v", "rtl/cordic_sincos.v", "rtl/tick_gen.v", "rtl/regfile.v",
       "rtl/lqr_system.v"]
FLAG_NAMES = {1: "ERR_SAT", 2: "OUT_SAT", 4: "CLAMP", 8: "PLANT_SAT", 16: "OVERRUN"}
STATE_NAMES = ["px", "pz", "θ", "vx", "vz", "ω"]
Z = [0.0] * 6
FMAX = PARAMS["F_max"]
U_FF = PARAMS["m"] * PARAMS["g"] / 2


# ----------------------------------------------------------------------------- cases
def case(name, group, what, **kw):
    c = dict(name=name, group=group, what=what, plant="linear", W=18, WP=32, mode="nearest",
             pmode="nearest", n_mac=2, mul_lat=0, div=50000, x0=list(Z), x_ref=list(Z),
             n_ticks=2000, events={}, expect="exact", expect_flags=0, fault=None, plot=False,
             kind="step")
    c.update(kw)
    return c


def kick(t0, n, d):
    return {k: {"dist": list(d)} for k in range(t0, t0 + n)}


def retuned_K(pos_scale=4.0):
    """Gains after the HMI-style retune: position weights in Q scaled by pos_scale."""
    Ad, Bd, _ = formats.default_model()
    Q = Q_DEFAULT.copy()
    Q[0, 0] *= pos_scale
    Q[1, 1] *= pos_scale
    return gains.design(Ad, Bd, Q, R_DEFAULT)


def all_cases(quick=False):
    T = (lambda n: max(200, n // 5)) if quick else (lambda n: n)
    cs = []
    # A. closed loop, linear plant, default build
    g = "closed_loop_linear"
    cs += [
        case("lin_hover", g, "At the origin with zero reference: u = u_ff, state stays 0",
             n_ticks=T(1000), plot=True),
        case("lin_hover_offset", g, "Start 0.1 m / 0.1 m / 0.1 rad off, return to origin",
             x0=[0.1, 0.1, 0.1, 0, 0, 0], n_ticks=T(4000), plot=True),
        case("lin_step_x", g, "1 m step in px (tilts, thrust clamp engages)",
             x_ref=[1, 0, 0, 0, 0, 0], n_ticks=T(4000), plot=True, expect_flags=4),
        case("lin_step_z", g, "1 m climb in pz (thrust clamp at F_max)",
             x_ref=[0, 1, 0, 0, 0, 0], n_ticks=T(4000), plot=True, expect_flags=4),
        case("lin_step_xz", g, "1 m / 1 m diagonal step",
             x_ref=[1, 1, 0, 0, 0, 0], n_ticks=T(4000), plot=True, expect_flags=4),
        case("lin_kick", g, "+0.1 N / -0.1 N differential kick for 20 ms",
             events=kick(0, 20, [0.1, -0.1]), n_ticks=T(3000), plot=True),
        case("lin_kick_saturating", g, "Off-origin start + 0.3 N kick: a rotor hits the clamp",
             x0=[0.05, -0.05, 0.1, 0, 0, 0], events=kick(0, 10, [0.3, -0.3]),
             n_ticks=T(3000), plot=True, expect_flags=4),
    ]
    # B. closed loop, nonlinear plant (default build: N_MAC = 2, MUL_LAT = 0)
    g = "closed_loop_nonlinear"
    nl = dict(plant="nonlinear")
    cs += [
        case("nl_hover", g, "Origin, zero reference: absolute thrust = hover, stays put",
             n_ticks=T(1000), plot=True, **nl),
        case("nl_step_x", g, "1 m step in px (tilt ~0.6 rad, brief clamp)",
             x_ref=[1, 0, 0, 0, 0, 0], n_ticks=T(4000), plot=True, expect_flags=4, **nl),
        case("nl_step_xz", g, "1 m / 1 m diagonal step",
             x_ref=[1, 1, 0, 0, 0, 0], n_ticks=T(4000), plot=True, expect_flags=4, **nl),
        case("nl_large_angle", g, "Recover from θ0 = 1.0 rad (57°)",
             x0=[0, 0, 1.0, 0, 0, 0], n_ticks=T(4000), plot=True, expect_flags=4, **nl),
        case("nl_freefall_kick", g, "d = -F_max on both rotors for 20 ms (free fall), recover",
             events=kick(0, 20, [-FMAX, -FMAX]), n_ticks=T(3000), plot=True, **nl),
    ]
    # C. word length sweep (both plants), step_xz
    g = "word_length"
    for W in range(8, 25):
        for pl in ("linear", "nonlinear"):
            cs.append(case(f"wl_{pl[:3]}_W{W}", g, f"step_xz, W = {W}, {pl} plant", W=W,
                           plant=pl, 
                           x_ref=[1, 1, 0, 0, 0, 0], n_ticks=T(3000)))
    # D. rounding modes (controller x plant)
    g = "rounding"
    for W in (12, 18):
        for mode in ("nearest", "trunc"):
            for pmode in ("nearest", "trunc"):
                cs.append(case(f"rnd_lin_W{W}_{mode}_{pmode}", g,
                               f"step_xz, W = {W}, controller {mode}, plant {pmode}", W=W,
                               mode=mode, pmode=pmode, x_ref=[1, 1, 0, 0, 0, 0],
                               n_ticks=T(3000)))
    for mode in ("nearest", "trunc"):
        for pmode in ("nearest", "trunc"):
            cs.append(case(f"rnd_nl_W12_{mode}_{pmode}", g,
                           f"step_xz, W = 12, nonlinear, controller {mode}, plant {pmode}",
                           W=12, mode=mode, pmode=pmode, plant="nonlinear",
                           x_ref=[1, 1, 0, 0, 0, 0], n_ticks=T(3000)))
    for WP in (24, 28):
        cs.append(case(f"rnd_lin_W18_WP{WP}", g, f"step_xz, W = 18, plant word length {WP}",
                       WP=WP, x_ref=[1, 1, 0, 0, 0, 0], n_ticks=T(3000)))
    # E. N_MAC x MUL_LAT: same numbers, different cycle counts
    g = "nmac_mullat"
    for nm in (1, 2, 3, 6, 12):
        for ml in (0, 1, 2):
            cs.append(case(f"arch_lin_N{nm}_L{ml}", g, f"linear, N_MAC = {nm}, MUL_LAT = {ml}",
                           n_mac=nm, mul_lat=ml, x_ref=[1, 1, 0, 0, 0, 0], n_ticks=T(1000)))
        for ml in (0, 2):
            cs.append(case(f"arch_nl_N{nm}_L{ml}", g, f"nonlinear, N_MAC = {nm}, MUL_LAT = {ml}",
                           plant="nonlinear", n_mac=nm, mul_lat=ml, x0=[0, 0, 0.5, 0, 0, 0],
                           x_ref=[1, 1, 0, 0, 0, 0], n_ticks=T(1000)))
    # F. run-time reconfiguration through the shadow registers
    g = "runtime"
    Kr = retuned_K().tolist()
    ev_seq = {0: {"x_ref": [1, 0, 0, 0, 0, 0]}, T(1500): {"x_ref": [1, 1, 0, 0, 0, 0]},
              T(3000): {"x_ref": [-0.5, 0.5, 0, 0, 0, 0]}}
    ev_tune = {T(1500): {"K": Kr, "x_ref": [0.5, 0.5, 0, 0, 0, 0]}}
    ev_mix = {**kick(T(500), 30, [0.2, -0.2]), **kick(T(1500), 15, [-0.25, 0.25]),
              T(2500): {"x_ref": [0.5, -0.5, 0, 0, 0, 0]}}
    for pl, extra in (("linear", {}), ("nonlinear", nl)):
        p = pl[:3]
        cs += [
            case(f"rt_{p}_setpoints", g, f"{pl}: three setpoints written while flying",
                 events=ev_seq, n_ticks=T(4500), plot=True, **extra),
            case(f"rt_{p}_retune", g, f"{pl}: new gains K (Q_pos x4) + setpoint, one COMMIT",
                 events=ev_tune, n_ticks=T(3500), plot=True, **extra),
            case(f"rt_{p}_disturbance_train", g, f"{pl}: two opposite kicks and a setpoint",
                 events=ev_mix, n_ticks=T(4000), plot=True, **extra),
        ]
    # G. edge and failure cases
    g = "edge"
    cs += [
        case("edge_err_sat", g, "px = +8 m, reference -8 m: the 16 m error saturates the "
             "W-bit error word", x0=[8, 0, 0, 0, 0, 0], x_ref=[-8, 0, 0, 0, 0, 0],
             n_ticks=T(1500), plot=True, expect_flags=1 | 4),
        case("edge_lin_large_step", g, "3 m step on the linear plant: ω leaves the ±16 rad/s "
             "plant range, the plant saturates (flagged)", x_ref=[3, 0, 0, 0, 0, 0], n_ticks=T(3000),
             plot=True, expect_flags=4 | 8),
        case("edge_nl_large_step", g, "3 m step on the nonlinear plant: far outside the "
             "range the formats were sized for; θ passes π/2 and π (fold and wrap paths)", plant="nonlinear",
             x_ref=[3, 0, 0, 0, 0, 0], n_ticks=T(3000), plot=True, expect_flags=4),
        case("edge_nl_theta_wrap", g, "θ0 = 2π + 0.3 rad, reference θ = 2π: the plant wraps "
             "the angle by -2π before the CORDIC; must fly like a 0.3 rad recovery",
             plant="nonlinear", x0=[0, 0, 2 * math.pi + 0.3, 0, 0, 0],
             x_ref=[0, 0, 2 * math.pi, 0, 0, 0], n_ticks=T(2000), plot=True),
        case("edge_nl_theta_wrap_neg", g, "θ0 = -2π - 0.3 rad, reference θ = -2π: wrap by +2π",
             plant="nonlinear", x0=[0, 0, -2 * math.pi - 0.3, 0, 0, 0],
             x_ref=[0, 0, -2 * math.pi, 0, 0, 0], n_ticks=T(2000), plot=True),
        case("edge_nl_theta_far", g, "θ0 = 6.0 rad, reference 0: the LQR drives ω past the "
             "±16 rad/s range of the plant format, so the plant saturates (flagged)",
             plant="nonlinear", x0=[0, 0, 6.0, 0, 0, 0], n_ticks=T(1000),
             plot=True, expect_flags=4 | 8),
        case("edge_W8_limit_cycle", g, "W = 8 hover_offset: bounded, but a quantization limit "
             "cycle instead of settling", W=8, x0=[0.1, 0.1, 0.1, 0, 0, 0], n_ticks=T(4000),
             plot=True),
        case("edge_overrun", g, "RUN with DIV = 20 < tick latency: pulses are dropped and "
             "STATUS.OVERRUN is set", kind="run", div=20, n_cycles=3000, expect_flags=16),
        case("edge_no_overrun", g, "RUN with DIV = TICK_LATENCY + 1 (62): every pulse is a "
             "tick, no OVERRUN", kind="run", div=62, n_cycles=3000, expect_flags=0),
    ]
    # H. negative controls: the checker must catch a 1-LSB or rounding difference
    g = "negative_control"
    cs += [
        case("neg_twin_gain_lsb", g, "Twin uses K[0][0] + 1 LSB; RTL unchanged",
             x_ref=[1, 1, 0, 0, 0, 0], n_ticks=T(500), expect="mismatch",
             fault={"twin_k_lsb": [0, 0]}),
        case("neg_rtl_truncates", g, "RTL built with ROUND = 0 (truncate); twin rounds to "
             "nearest", x_ref=[1, 1, 0, 0, 0, 0], n_ticks=T(500), expect="mismatch",
             fault={"rtl_round": 0}),
        case("neg_twin_gravity_lsb", g, "Nonlinear twin with g·Ts (TG) + 1 LSB; RTL "
             "unchanged", plant="nonlinear", n_ticks=T(500), expect="mismatch",
             fault={"twin_tg_lsb": 1}),
        case("neg_rtl_nmac_ok", g, "Control for the control: RTL with N_MAC = 12, MUL_LAT = 2 "
             "vs the same twin is still exact", n_mac=12, mul_lat=2,
             x_ref=[1, 1, 0, 0, 0, 0], n_ticks=T(500)),
    ]
    return cs


# --------------------------------------------------------------------------- one case
def _qs(v, q):
    n, sat = quantize(float(v), q)
    return n, sat


def _ints(c, f):
    sat = []
    x0 = []
    for v in c["x0"]:
        n, s = _qs(v, f.qp)
        x0.append(n)
        sat.append(s)
    xr = [_qs(v, f.qs)[0] for v in c["x_ref"]]
    ev = {}
    for k, e in c["events"].items():
        o = {}
        if "x_ref" in e:
            o["x_ref"] = [_qs(v, f.qs)[0] for v in e["x_ref"]]
        if "dist" in e:
            o["dist"] = [_qs(v, f.qu)[0] for v in e["dist"]]
        if "K" in e:
            o["K"] = []
            for row in e["K"]:
                r = []
                for v in row:
                    n, s = _qs(v, f.qk)
                    if s:
                        raise ValueError(f"{c['name']}: retuned gain {v} does not fit {f.qk}")
                    r.append(n)
                o["K"].append(r)
        ev[int(k)] = o
    if any(sat):
        raise ValueError(f"{c['name']}: x0 does not fit the plant format")
    return x0, xr, ev


def twin_run(x0, xr, n, c, f, ev, step_fn):
    x_p, out = list(x0), {"x": [], "u": [], "status": []}
    for k in range(n):
        e = ev.get(k, {})
        xr = e.get("x_ref", xr)
        if "K" in e:
            c = dataclasses.replace(c, K=e["K"])
        x_c = twin.plant_to_ctrl(x_p, f)
        u, fl = twin.ctrl_step(x_c, xr, c, f)
        x_p, psat = step_fn(x_p, u, e.get("dist", [0, 0]), c)
        out["x"].append(list(x_p))
        out["u"].append(u)
        out["status"].append(fl | (twin.FLAG_PLANT_SAT if psat else 0))
    return out


def float_run(c, n):
    """Float closed loop of the same plant with the same events (physical units)."""
    Ad, Bd, K = formats.default_model()
    x = np.zeros((n + 1, 6))
    u = np.zeros((n, 2))
    x[0] = c["x0"]
    xr = np.array(c["x_ref"], float)
    with np.errstate(all="ignore"):
        for k in range(n):
            e = c["events"].get(k, {})
            if "x_ref" in e:
                xr = np.array(e["x_ref"], float)
            if "K" in e:
                K = np.array(e["K"], float)
            d = np.array(e.get("dist", [0, 0]), float)
            u[k] = np.clip(U_FF - K @ (x[k] - xr), 0.0, FMAX)
            if c["plant"] == "linear":
                x[k + 1] = Ad @ x[k] + Bd @ (u[k] - U_FF + d)
            else:
                x[k + 1] = nonlinear.step_float(x[k], u[k] + d)
    return x[1:], u


def _run_cocotb(cdir, c, params):
    from cocotb_tools.runner import get_results, get_runner
    build = cdir / "sim_build"
    shutil.rmtree(build, ignore_errors=True)
    runner = get_runner(os.getenv("SIM", "icarus"))
    runner.build(sources=[str(ROOT / s) for s in SRC], hdl_toplevel="lqr_system",
                 parameters=params, includes=[str(cdir), str(ROOT / "rtl" / "gen")],
                 build_dir=str(build), always=True, build_args=["-g2005"],
                 timescale=("1ns", "1ps"))
    xml = runner.test(hdl_toplevel="lqr_system", test_module="evidence_tb", test_dir=str(SIM),
                      build_dir=str(build), results_xml=str(build / "results.xml"),
                      extra_env={"LQR_EVIDENCE_CASE": str(cdir),
                                 "PYTHONPATH": os.pathsep.join([str(ROOT), str(SIM)])})
    n_tests, n_failed = get_results(Path(xml))
    if n_failed:
        raise RuntimeError(f"cocotb test failed, see {build / 'results.xml'}")
    return json.loads((cdir / "rtl.json").read_text())


def _sha(tr):
    return hashlib.sha256(json.dumps([tr["x"], tr["u"], tr["status"]]).encode()).hexdigest()


def run_case(c, work, img):
    t0 = time.time()
    cdir = Path(work) / c["name"]
    shutil.rmtree(cdir, ignore_errors=True)
    cdir.mkdir(parents=True)
    f, cs = gen_params.main(W=c["W"], WP=c["WP"], mode=c["mode"], pmode=c["pmode"],
                            out_vh=cdir / "lqr_params.vh", out_json=cdir / "default.json")
    data = json.loads((cdir / "default.json").read_text())
    ncs = twin_nl.NLConsts(**data["nl"])
    x0, xr, ev = _ints(c, f)
    fault = c["fault"] or {}
    params = {"W": c["W"], "N_MAC": c["n_mac"], "MUL_LAT": c["mul_lat"], "DIV": c["div"],
              "ROUND": fault.get("rtl_round", int(c["mode"] == "nearest")),
              "PROUND": int(c["pmode"] == "nearest"), "PLANT": int(c["plant"] == "nonlinear")}
    job = {"kind": c["kind"], "W": c["W"], "WP": c["WP"], "x0_p": x0, "x_ref": xr,
           "n_ticks": c["n_ticks"], "events": {str(k): v for k, v in ev.items()},
           "n_cycles": c.get("n_cycles", 0)}
    (cdir / "case.json").write_text(json.dumps(job))
    rtl = _run_cocotb(cdir, c, params)
    res = {k: c[k] for k in ("name", "group", "what", "plant", "W", "WP", "mode", "pmode",
                             "n_mac", "mul_lat", "div", "n_ticks", "expect", "expect_flags",
                             "kind")}
    res["fault"] = c["fault"]
    res["formats"] = dataclasses.asdict(f)
    res["tick_latency_param"] = rtl["tick_latency_param"]
    if c["kind"] == "run":
        res.update(status=rtl["status"], tick_count=rtl["tick_count"], pulses=rtl["pulses"],
                   tick_done=rtl["tick_done"], n_cycles=rtl["n_cycles"])
        res["flags_seen"] = rtl["status"]
        over = bool(c["expect_flags"] & 16)
        res["pass"] = (bool(rtl["status"] & 16) == over
                       and rtl["tick_done"] == rtl["tick_count"]
                       and (rtl["tick_done"] < rtl["pulses"] if over
                            else rtl["tick_done"] == rtl["pulses"]))
        res["seconds"] = round(time.time() - t0, 1)
        return res
    # twin (with an optional injected fault) and float
    ct = cs
    if "twin_k_lsb" in fault:
        i, j = fault["twin_k_lsb"]
        K = [list(r) for r in ct.K]
        K[i][j] += 1
        ct = dataclasses.replace(ct, K=K)
    if "twin_tg_lsb" in fault:
        ncs = dataclasses.replace(ncs, TG=ncs.TG + fault["twin_tg_lsb"])
    if c["plant"] == "nonlinear":
        def step(x, u, d, cc):
            return twin_nl.nl_plant_step(x, u, d, cc, ncs, f)
    else:
        def step(x, u, d, cc):
            return twin.plant_step(x, u, d, cc, f)
    n = c["n_ticks"]
    tw = twin_run(x0, xr, n, ct, f, ev, step)
    xf, uf = float_run(c, n)
    # tick-by-tick comparison
    first = None
    mism = {"x": 0, "u": 0, "status": 0}
    for k in range(n):
        for fld in ("x", "u", "status"):
            if rtl[fld][k] != tw[fld][k]:
                mism[fld] += 1
                if first is None:
                    first = {"tick": k, "field": fld, "rtl": rtl[fld][k], "twin": tw[fld][k]}
    xr_rtl = np.array(rtl["x"], float) / 2.0 ** f.FP
    ur_rtl = np.array(rtl["u"], float) / 2.0 ** f.FU
    dx_lsb = np.abs(np.array(rtl["x"], dtype=object) - np.array(tw["x"], dtype=object))
    dx_lsb = np.array(dx_lsb.max(axis=1), dtype=float)
    flags_seen = 0
    counts = {}
    for st in rtl["status"]:
        flags_seen |= st
        for b, nm in FLAG_NAMES.items():
            if st & b:
                counts[nm] = counts.get(nm, 0) + 1
    with np.errstate(all="ignore"):
        pe = np.hypot(xr_rtl[:, 0] - xf[:, 0], xr_rtl[:, 1] - xf[:, 1])
        rms_pos = float(np.sqrt(np.mean(pe ** 2)))
        float_bad = not np.all(np.isfinite(xf)) or float(np.abs(xf).max()) > 50
    exact = all(v == 0 for v in mism.values())
    cyc = rtl["cycles"]
    xr_end = np.array(c["x_ref"], float)
    for k in sorted(c["events"]):
        if "x_ref" in c["events"][k]:
            xr_end = np.array(c["events"][k]["x_ref"], float)

    def settled(x):          # same criterion as model.study: 2 cm / 0.02 rad at the end
        with np.errstate(all="ignore"):
            return bool(abs(x[-1, 0] - xr_end[0]) < 0.02 and abs(x[-1, 1] - xr_end[1]) < 0.02
                        and abs(x[-1, 2] - xr_end[2]) < 0.02)
    res.update(
        ticks_compared=n, words_compared=n * 9, mismatches=mism, first_mismatch=first,
        bit_exact=exact, tick_count=rtl["tick_count"], bus_checks=rtl["bus_checks"],
        cycles_min=min(cyc), cycles_max=max(cyc), flags_seen=flags_seen, flag_ticks=counts,
        rms_pos_vs_float=rms_pos, float_lost=bool(float_bad),
        max_abs_theta=float(np.abs(xr_rtl[:, 2]).max()),
        float_max_abs_theta=float(np.abs(xf[:, 2]).max()),
        float_max_abs_omega=float(np.abs(xf[:, 5]).max()),
        rtl_settled=settled(xr_rtl), float_settled=settled(xf),
        final_rtl={"x": rtl["x"][-1], "u": rtl["u"][-1], "status": rtl["status"][-1]},
        final_twin={"x": tw["x"][-1], "u": tw["u"][-1], "status": tw["status"][-1]},
        final_phys=[float(v) for v in xr_rtl[-1]], sha256=_sha(rtl),
        ss_theta_rms=float(np.sqrt(np.mean((xr_rtl[-1000:, 2] - xr_end[2]) ** 2))),
    )
    ok_flags = (flags_seen & c["expect_flags"]) == c["expect_flags"]
    if c["expect"] == "exact":
        res["pass"] = exact and rtl["tick_count"] == n and rtl["bus_checks"] > 0 and ok_flags
    else:
        res["pass"] = (not exact) and rtl["tick_count"] == n
    if c["plot"]:
        _plot_case(c, res, xr_rtl, ur_rtl, xf, uf, dx_lsb, rtl["status"], f, Path(img))
    # small trace for group plots
    np.savez_compressed(cdir / "trace.npz", x=xr_rtl, u=ur_rtl, xf=xf, uf=uf)
    res["seconds"] = round(time.time() - t0, 1)
    return res


def _job(args):
    c, work, img = args
    try:
        return run_case(c, work, img)
    except Exception as e:  # keep going; the report shows the error
        import traceback
        return {**{k: c[k] for k in ("name", "group", "what")}, "pass": False,
                "error": f"{type(e).__name__}: {e}", "trace": traceback.format_exc()[-2000:]}


# ------------------------------------------------------------------------------ plots
def _plt():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams.update({"font.size": 9, "axes.grid": True, "grid.alpha": 0.3,
                         "axes.spines.top": False, "axes.spines.right": False})
    return plt


C_RTL, C_FL, C_REF = "#1f5fbf", "#d9822b", "#555555"


def _plot_case(c, r, x, u, xf, uf, dx_lsb, status, f, img):
    plt = _plt()
    img.mkdir(parents=True, exist_ok=True)
    n = len(x)
    t = (np.arange(n) + 1) * PARAMS["Ts"]
    fig, ax = plt.subplots(5, 1, figsize=(9, 9.5), sharex=True,
                           gridspec_kw={"height_ratios": [3, 2, 2, 1.4, 1]})
    ev = sorted(c["events"].items())
    xr = np.zeros((n, 6))
    cur = np.array(c["x_ref"], float)
    j = 0
    for k in range(n):
        while j < len(ev) and ev[j][0] <= k:
            if "x_ref" in ev[j][1]:
                cur = np.array(ev[j][1]["x_ref"], float)
            j += 1
        xr[k] = cur
    for i, (nm, ls) in enumerate((("px", "-"), ("pz", "-"))):
        ax[0].plot(t, x[:, i], color=C_RTL if i == 0 else "#2a9d8f", lw=1.6,
                   label=f"{nm}  RTL (= twin)")
        ax[0].plot(t, xf[:, i], color=C_FL if i == 0 else "#e76f51", lw=1, ls="--",
                   label=f"{nm}  float")
        ax[0].plot(t, xr[:, i], color=C_REF, lw=0.8, ls=":")
    ax[0].set_ylabel("position (m)")
    ax[0].legend(loc="best", ncol=2, fontsize=8)
    ax[1].plot(t, x[:, 2], color=C_RTL, lw=1.6, label="θ RTL (= twin)")
    ax[1].plot(t, xf[:, 2], color=C_FL, lw=1, ls="--", label="θ float")
    ax[1].set_ylabel("θ (rad)")
    ax[1].legend(loc="best", fontsize=8)
    ax[2].plot(t, u[:, 0], color=C_RTL, lw=1.3, label="F1 RTL")
    ax[2].plot(t, u[:, 1], color="#2a9d8f", lw=1.3, label="F2 RTL")
    ax[2].plot(t, uf[:, 0], color=C_FL, lw=0.9, ls="--", label="F1 float")
    ax[2].plot(t, uf[:, 1], color="#e76f51", lw=0.9, ls="--", label="F2 float")
    ax[2].axhline(FMAX, color=C_REF, lw=0.7, ls=":")
    ax[2].axhline(0, color=C_REF, lw=0.7, ls=":")
    ax[2].set_ylabel("thrust (N)")
    ax[2].legend(loc="best", ncol=4, fontsize=8)
    ax[3].step(t, dx_lsb, where="post", color="#c0392b" if dx_lsb.any() else "#2e7d32", lw=1.4)
    ax[3].set_ylabel("|RTL−twin|\n(LSB, max of 6)")
    ax[3].set_ylim(-0.5, max(1.5, float(dx_lsb.max()) * 1.1))
    tot = r["mismatches"]["x"] + r["mismatches"]["u"] + r["mismatches"]["status"]
    ax[3].text(0.01, 0.85, f"{n} ticks × 9 words compared, {tot} mismatching ticks·fields",
               transform=ax[3].transAxes, fontsize=8, va="top")
    st = np.array(status)
    for row, (b, nm) in enumerate(FLAG_NAMES.items()):
        on = (st & b) != 0
        if on.any():
            ax[4].scatter(t[on], np.full(on.sum(), row), s=4, marker="|", color="#7b2cbf")
    ax[4].set_yticks(range(5), list(FLAG_NAMES.values()), fontsize=7)
    ax[4].set_ylim(-0.7, 4.7)
    ax[4].set_xlabel("time (s)")
    ax[4].set_ylabel("STATUS")
    ttl = (f"{c['name']}: {c['what']}\n{c['plant']} plant, W={c['W']}, WP={c['WP']}, "
           f"ctrl {c['mode']}, plant {c['pmode']}, N_MAC={c['n_mac']}, MUL_LAT={c['mul_lat']}"
           f" — {'BIT-EXACT' if r['bit_exact'] else 'MISMATCH'}")
    fig.suptitle(ttl, fontsize=9.5)
    fig.tight_layout()
    fig.savefig(img / f"{c['name']}.png", dpi=100)
    plt.close(fig)


def _group_plots(results, work, img):
    plt = _plt()
    by = {r["name"]: r for r in results if "error" not in r}
    # word length: RMS error vs W, both plants
    fig, ax = plt.subplots(1, 2, figsize=(10, 3.8))
    for pl, col in (("lin", C_RTL), ("non", C_FL)):
        Ws = [W for W in range(8, 25) if f"wl_{pl}_W{W}" in by]
        if not Ws:
            continue
        e = [by[f"wl_{pl}_W{W}"]["rms_pos_vs_float"] for W in Ws]
        ok = [by[f"wl_{pl}_W{W}"]["bit_exact"] for W in Ws]
        lab = "linear" if pl == "lin" else "nonlinear"
        ax[0].semilogy(Ws, e, "o-", color=col, label=lab)
        ax[1].bar(np.array(Ws) + (-0.2 if pl == "lin" else 0.2), [1 if o else 0 for o in ok],
                  width=0.4, color=col, label=lab)
    ax[0].set_xlabel("controller word length W (bits)")
    ax[0].set_ylabel("RMS position error, RTL vs float (m)")
    ax[0].set_title("Error of the Verilog closed loop vs float (step_xz)")
    ax[0].legend()
    ax[1].set_ylim(0, 1.3)
    ax[1].set_yticks([0, 1], ["mismatch", "bit-exact"])
    ax[1].set_xlabel("controller word length W (bits)")
    ax[1].set_xticks(range(8, 25, 2))
    ax[1].set_title("RTL vs twin, every tick and word")
    ax[1].legend(loc="upper center", ncol=2, fontsize=8)
    fig.tight_layout()
    fig.savefig(img / "word_length.png", dpi=100)
    plt.close(fig)
    # word length: pz traces at a few W from the RTL
    fig, ax = plt.subplots(1, 2, figsize=(10, 3.6), sharey=True)
    for a, pl, ttl in ((ax[0], "lin", "linear"), (ax[1], "non", "nonlinear")):
        for W, col in ((8, "#c0392b"), (10, "#e67e22"), (12, "#2a9d8f"), (18, C_RTL)):
            p = Path(work) / f"wl_{pl}_W{W}" / "trace.npz"
            if p.exists():
                d = np.load(p)
                t = (np.arange(len(d["x"])) + 1) * PARAMS["Ts"]
                a.plot(t, d["x"][:, 0], color=col, lw=1.2, label=f"RTL W={W}")
                if W == 18:
                    a.plot(t, d["xf"][:, 0], color="k", lw=0.8, ls="--", label="float")
        a.set_title(f"px, step_xz, {ttl} plant")
        a.set_xlabel("time (s)")
        a.legend(fontsize=8)
    ax[0].set_ylabel("px (m)")
    fig.tight_layout()
    fig.savefig(img / "word_length_traces.png", dpi=100)
    plt.close(fig)
    # N_MAC x MUL_LAT cycles
    fig, ax = plt.subplots(figsize=(9, 3.4))
    labels, vals, cols, lats = [], [], [], []
    for pl, col in (("lin", C_RTL), ("nl", C_FL)):
        for nm in (1, 2, 3, 6, 12):
            for ml in (0, 1, 2):
                r = by.get(f"arch_{pl}_N{nm}_L{ml}")
                if r:
                    labels.append(f"{'L' if pl == 'lin' else 'NL'} {nm}/{ml}")
                    vals.append((r["cycles_min"], r["cycles_max"]))
                    cols.append(col)
                    lats.append(r["tick_latency_param"] + 1)
    xs = np.arange(len(labels))
    ax.bar(xs, [v[1] for v in vals], color=cols, alpha=0.35)
    ax.bar(xs, [v[0] for v in vals], color=cols)
    ax.scatter(xs, lats, marker="_", s=300, color="k", label="TICK_LATENCY + 1 (RTL parameter)")
    ax.legend(fontsize=8, loc="lower left")
    ax.set_xticks(xs, labels, rotation=70, fontsize=7)
    ax.set_ylabel("clock cycles per tick")
    ax.set_title("Measured cycles per control tick (STEP → tick_done), blue linear, orange "
                 "nonlinear; labels: plant N_MAC/MUL_LAT", fontsize=9)
    fig.tight_layout()
    fig.savefig(img / "nmac_cycles.png", dpi=100)
    plt.close(fig)
    # rounding: px error vs float traces
    fig, ax = plt.subplots(1, 2, figsize=(10, 3.6))
    for a, W in zip(ax, (12, 18)):
        for mode, pmode, col, ls in (("nearest", "nearest", C_RTL, "-"),
                                     ("trunc", "nearest", "#c0392b", "-"),
                                     ("nearest", "trunc", "#2a9d8f", "--"),
                                     ("trunc", "trunc", "#7b2cbf", "--")):
            p = Path(work) / f"rnd_lin_W{W}_{mode}_{pmode}" / "trace.npz"
            if p.exists():
                d = np.load(p)
                t = (np.arange(len(d["x"])) + 1) * PARAMS["Ts"]
                e = np.hypot(d["x"][:, 0] - d["xf"][:, 0], d["x"][:, 1] - d["xf"][:, 1])
                a.semilogy(t, np.maximum(e, 1e-12), color=col, ls=ls, lw=1,
                           label=f"ctrl {mode} / plant {pmode}")
        a.set_title(f"|position error| vs float, W = {W}, linear, step_xz", fontsize=9)
        a.set_xlabel("time (s)")
        a.legend(fontsize=7)
    ax[0].set_ylabel("m")
    fig.tight_layout()
    fig.savefig(img / "rounding.png", dpi=100)
    plt.close(fig)


def _quartus_rows():
    """Quartus results for the current RTL. Linear rows (PLANT=0) come from
    docs/results/quartus_sweep.csv, Fmax joined from the table in quartus_sweep.md. Nonlinear
    rows (PLANT=1) come from quartus_sweep_pipelined.csv, the sweep of the pipelined
    plant_nonlinear, when it exists; their Fmax is 1000 / (20 - slack), the formula
    quartus_sweep.md documents for that sweep. Each row gets source = "main" or "pipelined";
    superseded nonlinear rows of the main sweep are returned with source = "superseded"."""
    res = ROOT / "docs" / "results"
    p = res / "quartus_sweep.csv"
    if not p.exists():
        return []
    rows = [r for r in csv.DictReader(p.open()) if r["status"] == "ok"]
    fmax = {}
    md = res / "quartus_sweep.md"
    for line in md.read_text().splitlines() if md.exists() else []:
        m = re.match(r"\|\s*(\d+)\s*\|\s*(\d+)\s*\|\s*(\d+)\s*\|\s*(\d+)\s*\|"
                     r"(?:[^|]*\|){5}\s*([\d.]+)\s*\|", line)
        if m:
            fmax[m.group(1, 2, 3, 4)] = float(m.group(5))
    for r in rows:
        r["fmax"] = fmax.get((r["W"], r["N_MAC"], r["MUL_LAT"], r["PLANT"]))
        r["source"] = "main"
    pp = res / "quartus_sweep_pipelined.csv"
    if pp.exists():
        new = [r for r in csv.DictReader(pp.open()) if r["status"] == "ok"]
        for r in new:
            r["fmax"] = 1000.0 / (20.0 - float(r["worst_setup_slack"]))
            r["source"] = "pipelined"
        for r in rows:
            if r["PLANT"] == "1":
                r["source"] = "superseded"
        rows += new
    return rows


def _quartus_plot(img):
    allrows = _quartus_rows()
    rows = [r for r in allrows if r["source"] != "superseded"]
    if not rows:
        return allrows
    plt = _plt()
    fig, ax = plt.subplots(figsize=(10, 3.8))
    keys = sorted({(r["PLANT"], r["MUL_LAT"]) for r in rows})
    cols = {("0", "0"): C_RTL, ("0", "2"): "#2a9d8f", ("1", "0"): "#c0392b", ("1", "2"): C_FL}
    for k in keys:
        rr = [r for r in rows if (r["PLANT"], r["MUL_LAT"]) == k]
        xs = [int(r["W"]) + (0.25 if r["N_MAC"] == "12" else -0.25) for r in rr]
        ys = [float(r["worst_setup_slack"]) for r in rr]
        lab = f"{'nonlinear' if k[0] == '1' else 'linear'}, MUL_LAT={k[1]}"
        ax.scatter(xs, ys, color=cols.get(k, "k"), label=lab, s=22)
    ax.axhline(0, color="k", lw=0.8)
    ax.set_xlabel("W (left dot N_MAC = 2, right dot N_MAC = 12)")
    ax.set_ylabel("worst setup slack, slow 85 °C (ns)")
    ax.set_title(f"{len(rows)} Quartus builds of the current RTL at 50 MHz "
                 "(above 0 = timing met)", fontsize=9)
    ax.legend(fontsize=8, ncol=2)
    fig.tight_layout()
    fig.savefig(img / "quartus_slack.png", dpi=100)
    plt.close(fig)
    return allrows


def _sanity(img):
    """Float model checks that do not involve the RTL: gains against python-control's dlqr,
    and the discrete nonlinear step against a 20-substep RK4 integration (closed loop)."""
    from scipy.linalg import solve_discrete_are
    Ad, Bd, K = formats.default_model()
    # independent of model.gains (python-control dlqr): SciPy's DARE solver + the LQR formula
    P = solve_discrete_are(Ad, Bd, Q_DEFAULT, R_DEFAULT)
    Ks = np.linalg.solve(R_DEFAULT + Bd.T @ P @ Bd, Bd.T @ P @ Ad)
    resid = Ad.T @ P @ Ad - P - Ad.T @ P @ Bd @ Ks + Q_DEFAULT
    dK = float(np.abs(Ks - K).max())
    rho = float(max(abs(np.linalg.eigvals(Ad - Bd @ K))))
    out = {"dK_vs_scipy": dK, "K_max": float(np.abs(K).max()), "rho": rho, "K": K.tolist(),
           "dare_residual_rel": float(np.abs(resid).max() / np.abs(P).max())}
    res = {}
    plt = _plt()
    fig, ax = plt.subplots(1, 2, figsize=(10, 3.4))
    for a, (nm, x0, xr) in zip(ax, (("1 m / 1 m step", Z, [1, 1, 0, 0, 0, 0]),
                                    ("θ0 = 1 rad", [0, 0, 1, 0, 0, 0], Z))):
        n = 4000
        a1 = nonlinear.simulate_float_nl(K, np.array(x0, float), np.array(xr, float), n, U_FF,
                                         0.0, FMAX)["x"]
        a2 = nonlinear.simulate_float_nl(K, np.array(x0, float), np.array(xr, float), n, U_FF,
                                         0.0, FMAX, stepper=nonlinear.step_rk4)["x"]
        t = np.arange(n + 1) * PARAMS["Ts"]
        a.plot(t, a2[:, 0], color="k", lw=2.5, alpha=0.35, label="px RK4 (20 substeps)")
        a.plot(t, a1[:, 0], color=C_RTL, lw=1, label="px constant-acceleration step")
        a.plot(t, a2[:, 2], color="#2a9d8f", lw=2.5, alpha=0.35, label="θ RK4")
        a.plot(t, a1[:, 2], color=C_FL, lw=1, label="θ constant-acceleration step")
        a.set_title(f"Nonlinear float plant, closed loop: {nm}", fontsize=9)
        a.set_xlabel("time (s)")
        a.legend(fontsize=7)
        res[nm] = {s_: float(np.abs(a1[:, i] - a2[:, i]).max())
                   for i, s_ in enumerate(("px", "pz", "theta"))}
    fig.tight_layout()
    fig.savefig(img / "plant_model_vs_rk4.png", dpi=100)
    plt.close(fig)
    out["rk4_max_abs_diff"] = res
    m = re.search(r"max\|K_matlab - K_python\| = ([^,]+), relative ([^ ]+)",
                  (ROOT / "matlab" / "check_gains.m").read_text())
    out["matlab"] = (f"max |K_matlab − K_python| = {m.group(1)}, relative {m.group(2)}"
                     if m else "no result block found")
    return out


# ------------------------------------------------------------------------------ pytest
COMPONENT = {
    "tests/test_fixed.py": "Fixed-point arithmetic (Python)",
    "tests/test_formats_k.py": "Q-format choice, K-aware",
    "tests/test_plant.py": "Linear plant model",
    "tests/test_nonlinear.py": "Nonlinear plant model",
    "tests/test_twin.py": "Bit-exact twin (linear)",
    "tests/test_twin_nl.py": "Bit-exact twin (nonlinear, CORDIC)",
    "tests/test_study.py": "Word-length study",
    "tests/test_fxp_effects.py": "Fixed-point effects study",
    "tests/test_paper.py": "Paper numbers match the study data",
    "tests/test_waveforms.py": "Waveform page is current",
    "tests/test_verification_evidence.py": "This report's runner",
    "tests/test_board_link.py": "Board demo: PC link and self-test",
    "tests/test_demo_flights.py": "Board demo: random flights on the twin",
    "tests/test_quartus_demo.py": "Board demo: Quartus project files",
    "tests/test_hmi_engine.py": "HMI engine (live mode)",
    "tests/test_hmi_gui.py": "HMI GUI (live mode, headless)",
    "tests/test_rtl_replay.py": "HMI RTL mode (Verilog replay)",
    "tests/test_parallel_sim.py": "Parallel-safe sim folders",
    "tests/test_quartus_project.py": "Quartus project files",
    "tests/test_quartus_sweep.py": "Quartus sweep script",
    "sim/test_fxp.py": "RTL: multiplier, round/saturate",
    "sim/test_cordic.py": "RTL: CORDIC sin/cos",
    "sim/test_lqr_core.py": "RTL: LQR core (all N_MAC, MUL_LAT)",
    "sim/test_plant_linear.py": "RTL: linear plant",
    "sim/test_plant_nonlinear.py": "RTL: nonlinear plant",
    "sim/test_lqr_system.py": "RTL: closed loop + register file",
    "sim/test_lqr_system_nl.py": "RTL: closed loop, nonlinear",
    "sim/test_study_rtl.py": "RTL: closed loop vs twin, W sweep",
    "sim/test_effects_rtl.py": "RTL: closed loop, shifted fraction bits",
    "sim/test_demo.py": "RTL: board demo, whole design",
    "sim/test_demo_vga.py": "RTL: board demo, VGA picture",
    "sim/test_top.py": "RTL: DE10-Lite top, UART bridge",
}


def run_pytest(out, jobs):
    env = dict(os.environ, QT_QPA_PLATFORM="offscreen")
    runs = []
    for tag, args, extra in (
            ("full", ["tests", "sim"], {}),
            ("rtl_sweep", ["sim/test_study_rtl.py"],
             {"LQR_SWEEP": "1", "LQR_STUDY_MODES": "nearest,trunc"})):
        xml = out / f"junit_{tag}.xml"
        t0 = time.time()
        p = subprocess.run([sys.executable, "-m", "pytest", *args, "-q", "-n", str(jobs),
                            f"--junitxml={xml}", "-p", "no:cacheprovider"],
                           cwd=ROOT, env={**env, **extra}, capture_output=True, text=True)
        tail = p.stdout.strip().splitlines()[-1] if p.stdout.strip() else p.stderr[-300:]
        runs.append({"tag": tag, "cmd": " ".join(["python -m pytest", *args, "-n", str(jobs)]),
                     "env": extra, "rc": p.returncode, "summary": tail,
                     "wall_s": round(time.time() - t0, 1), "xml": xml.name})
    return runs


def parse_junit(xml):
    root = ET.parse(xml).getroot()
    files = {}
    for tc in root.iter("testcase"):
        cls = tc.get("classname", "")
        fpath = cls.replace(".", "/") + ".py"
        name = tc.get("name")
        st = "passed"
        if tc.find("failure") is not None or tc.find("error") is not None:
            st = "failed"
        elif tc.find("skipped") is not None:
            st = "skipped"
        d = files.setdefault(fpath, {"tests": [], "time": 0.0})
        d["tests"].append((name, st))
        d["time"] += float(tc.get("time", 0))
    return files


# ------------------------------------------------------------------------------ report
def _fmt_e(v):
    if v is None or (isinstance(v, float) and not math.isfinite(v)):
        return "–"
    return f"{v:.2e}"


def _flags(v):
    return ", ".join(nm for b, nm in FLAG_NAMES.items() if v & b) or "none"


def write_report(out, results, runs, sanity, qrows, meta):
    by = {r["name"]: r for r in results}
    L = []
    w = L.append
    n_pass = sum(1 for r in results if r.get("pass"))
    step = [r for r in results if r.get("kind") == "step" and "error" not in r]
    ticks = sum(r["ticks_compared"] for r in step)
    words = sum(r["words_compared"] for r in step)
    exact_cases = sum(1 for r in step if r["bit_exact"] and r["expect"] == "exact")
    w("# Verification evidence")
    w("")
    w("<!-- Generated by scripts/verification_evidence.py. Do not edit by hand: re-run the "
      "script. -->")
    w("")
    w("This report is the proof that each part of the design does what it claims. There is no "
      "FPGA board in this project, so the evidence is of four kinds, each produced by a command "
      "you can re-run:")
    w("")
    w("1. **Bit-exact co-simulation.** The Verilog (`lqr_system`, built with Icarus) and the "
      "integer Python twin run the same case; every tick, all six plant-state words, both "
      "thrust words and `STATUS` are compared. One differing bit fails the case.")
    w("2. **Physics against float.** The same case runs on the float closed loop of the same "
      "plant, so the plots show that the hardware also *flies* correctly, and how far fixed "
      "point is from float.")
    w("3. **Negative controls.** Small faults (one LSB in a constant, or the wrong rounding "
      "mode) are injected on purpose; the checker must catch each one, which shows the comparisons are not vacuous.")
    w("4. **The unit and integration test suite** (pytest + cocotb) and the **Quartus** "
      "compile and timing reports.")
    w("")
    w("## Summary")
    w("")
    w(f"Run: {meta['date']} UTC, commit `{meta['commit']}`, {meta['sim']}, Python "
      f"{meta['python']}, cocotb {meta['cocotb']}. Command: `{meta['cmd']}`.")
    w("")
    w("| Evidence | Result |")
    w("| --- | --- |")
    w(f"| Co-simulation cases (this report) | **{n_pass} / {len(results)} passed** |")
    w(f"| Closed-loop ticks compared RTL vs twin | **{ticks:,}** ticks, **{words:,}** words |")
    w(f"| Cases expected bit-exact that were bit-exact | **{exact_cases} / "
      f"{sum(1 for r in step if r['expect'] == 'exact')}** |")
    negs = [r for r in results if r.get("group") == "negative_control" and r["expect"] == "mismatch"]
    w(f"| Injected faults caught | **{sum(1 for r in negs if r.get('pass'))} / "
      f"{len(negs)}** |")
    for rn in runs:
        w(f"| pytest `{rn['tag']}` ({rn['cmd']}"
          f"{' ' + ' '.join(f'{k}={v}' for k, v in rn['env'].items()) if rn['env'] else ''}) "
          f"| **{rn['summary']}** (exit {rn['rc']}) |")
    cur = [r for r in qrows or [] if r["source"] != "superseded"]
    if cur:
        met = sum(1 for r in cur if float(r["worst_setup_slack"]) >= 0)
        fails = sorted({(("nonlinear" if r["PLANT"] == "1" else "linear"), r["MUL_LAT"])
                        for r in cur if float(r["worst_setup_slack"]) < 0})
        why = ("; failing: " + ", ".join(f"{p} plant at MUL_LAT = {m}" for p, m in fails)
               if fails else "")
        w(f"| Quartus builds of the current RTL meeting 50 MHz (from `docs/results/`, see §9) | "
          f"{met} / {len(cur)}{why} |")
    w("")
    w("The same handshakes and cycle counts, drawn cycle by cycle, are in the [waveforms](../waveforms.md).")
    w("")
    w("Coverage map: which evidence covers which part of the system.")
    w("")
    w("| Part | Co-simulation cases | Unit / integration tests | Other |")
    w("| --- | --- | --- | --- |")
    w("| Fixed-point arithmetic (round, saturate, multiply) | every case (all paths go through "
      "`fxp_round_sat`, `fxp_mul`) | `sim/test_fxp.py`, `tests/test_fixed.py` | negative "
      "control `neg_rtl_truncates` |")
    w("| Q-format selection | word length, rounding groups | `tests/test_formats_k.py` | – |")
    w("| LQR core | all groups; N_MAC/MUL_LAT group | `sim/test_lqr_core.py` | "
      "`neg_twin_gain_lsb` |")
    w("| Linear plant | closed_loop_linear, edge | `sim/test_plant_linear.py`, "
      "`tests/test_plant.py` | – |")
    w("| Nonlinear plant + CORDIC | closed_loop_nonlinear, edge (angle wrap, fold) | "
      "`sim/test_plant_nonlinear.py`, `sim/test_cordic.py`, `tests/test_twin_nl.py` | "
      "RK4 check, `neg_twin_gravity_lsb` |")
    w("| Register file, shadow/COMMIT, STATUS, sequencer | runtime group; bus cross-checks "
      "in every case | `sim/test_lqr_system.py` | – |")
    w("| Tick generator, overrun | `edge_overrun`, `edge_no_overrun` | "
      "`sim/test_lqr_system.py::tick_rate` | – |")
    w("| Board top level, UART bridge, 7-segment | – | `sim/test_top.py` | Quartus |")
    w("| Stand-alone board demo: switch control, VGA picture, PC self-test | – | "
      "`sim/test_demo.py`, `sim/test_demo_vga.py`, `tests/test_demo_flights.py`, "
      "`tests/test_board_link.py`, `tests/test_quartus_demo.py` | "
      "[bring-up guide](../bring_up.md) (not run on a board) |")
    w("| Gains (LQR design) | – | `tests/test_twin.py` | python-control `dlqr`, "
      "MATLAB (`matlab/check_gains.m`) |")
    w("| HMI live mode | – | `tests/test_hmi_engine.py`, `tests/test_hmi_gui.py` | "
      "screenshots |")
    w("| HMI RTL mode | – | `tests/test_rtl_replay.py` | screenshot |")
    w("| Fixed-point studies and paper | word length, rounding groups | `tests/test_study.py`, "
      "`tests/test_fxp_effects.py`, `sim/test_effects_rtl.py`, `tests/test_paper.py` | "
      "[word-length study](../results/fxp_study.md), "
      "[effects study](../results/fxp_effects.md) |")
    w("| Waveform page | – | `tests/test_waveforms.py` | [waveforms](../waveforms.md) |")
    w("| Timing and area | – | `tests/test_quartus_*.py` (scripts only) | Quartus reports |")
    w("")
    w("Pass rule per case: *exact* cases must match on every tick and word, run the requested "
      "number of ticks (`TICK_COUNT`), pass the bus-vs-tap cross-checks, and raise the STATUS "
      "flags the case is built to provoke. *Mismatch* cases (negative controls) pass only if a "
      "difference is found.")
    w("")

    def table(rows, cols):
        w("| " + " | ".join(h for h, _ in cols) + " |")
        w("| " + " | ".join("---" for _ in cols) + " |")
        for r in rows:
            w("| " + " | ".join(str(fn(r)) for _, fn in cols) + " |")
        w("")

    def verdict(r):
        if "error" in r:
            return f"**ERROR** {r['error']}"
        return "✅ pass" if r["pass"] else "❌ **FAIL**"

    def exact_cell(r):
        if "error" in r:
            return "–"
        if r["bit_exact"]:
            return f"bit-exact ({r['ticks_compared']:,} ticks)"
        fm = r["first_mismatch"]
        return f"differs from tick {fm['tick']} ({fm['field']})"

    base_cols = [
        ("Case", lambda r: f"`{r['name']}`"),
        ("What it shows", lambda r: r["what"]),
        ("RTL vs twin", exact_cell),
        ("STATUS flags seen", lambda r: _flags(r.get("flags_seen", 0))),
        ("RMS pos. err vs float (m)", lambda r: _fmt_e(r.get("rms_pos_vs_float"))),
        ("Cycles/tick", lambda r: f"{r['cycles_min']}–{r['cycles_max']}"
         if r.get("cycles_min") != r.get("cycles_max") else f"{r.get('cycles_min')}"),
        ("Verdict", verdict),
    ]

    def group(g):
        return [r for r in results if r.get("group") == g]

    def plots(rows):
        for r in rows:
            if (out / "img" / f"{r['name']}.png").exists():
                w(f"<details><summary><code>{r['name']}</code> plot</summary>\n")
                w(f"![{r['name']}](img/{r['name']}.png)\n")
                w("</details>\n")

    w("## 1. Closed loop, linear plant")
    w("")
    w("Default build (W = 18, both roundings nearest, N_MAC = 2, MUL_LAT = 0). Each plot "
      "has five panels: positions, pitch, thrusts (RTL solid, float dashed, reference dotted), "
      "the largest |RTL − twin| over the six state words in LSB (a flat zero line is the "
      "proof), and the STATUS flags raised on each tick.")
    w("")
    table(group("closed_loop_linear"), base_cols)
    if (out / "img" / "lin_step_xz.png").exists():
        w("![lin_step_xz](img/lin_step_xz.png)")
        w("")
    plots([r for r in group("closed_loop_linear") if r["name"] != "lin_step_xz"])
    w("## 2. Closed loop, nonlinear plant")
    w("")
    w("Nonlinear plant with the CORDIC sin/cos (pipelined), default build N_MAC = 2, "
      "MUL_LAT = 0 (§5 covers the other settings; §9 shows all of them meet 50 MHz). "
      "The controller is the same linear LQR. The plant's tick time depends on how many angle "
      "wraps it needs, so the cycle count is a range.")
    w("")
    table(group("closed_loop_nonlinear"), base_cols)
    if (out / "img" / "nl_large_angle.png").exists():
        w("![nl_large_angle](img/nl_large_angle.png)")
        w("")
    plots([r for r in group("closed_loop_nonlinear") if r["name"] != "nl_large_angle"])

    w("## 3. Word length W = 8 … 24, both plants")
    w("")
    wl = group("word_length")
    wl_ok = [r for r in wl if "error" not in r]
    n_ex = sum(1 for r in wl_ok if r["bit_exact"])
    slopes = []
    for pl, nm_ in (("lin", "linear"), ("non", "nonlinear")):
        pts = [(by[f"wl_{pl}_W{W}"]["W"], by[f"wl_{pl}_W{W}"]["rms_pos_vs_float"])
               for W in range(8, 25) if f"wl_{pl}_W{W}" in by and "error" not in by[f"wl_{pl}_W{W}"]]
        if len(pts) > 2:
            k_ = np.polyfit([p_[0] for p_ in pts], np.log2([p_[1] for p_ in pts]), 1)[0]
            slopes.append(f"{nm_} {2 ** -k_:.2f}×")
    w("The same 1 m / 1 m step at every controller word length the design supports, on both "
      f"plants. The RTL equals the twin in {n_ex} of {len(wl)} builds. A least-squares fit of "
      "log₂(RMS error vs float) against W gives an error reduction per added bit of "
      + " and ".join(slopes) + ".")
    w("")
    w("![word length](img/word_length.png)")
    w("")
    w("![word length traces](img/word_length_traces.png)")
    w("")
    w("| W | Formats (FS, FK, FU) | linear: RTL vs twin | linear: RMS err (m) | "
      "nonlinear: RTL vs twin | nonlinear: RMS err (m) |")
    w("| --- | --- | --- | --- | --- | --- |")
    for W in range(8, 25):
        a, b = by.get(f"wl_lin_W{W}"), by.get(f"wl_non_W{W}")
        if not a or not b or "error" in a or "error" in b:
            continue
        fm = a["formats"]
        w(f"| {W} | {fm['FS']}, {fm['FK']}, {fm['FU']} | {exact_cell(a)} {verdict(a)} | "
          f"{_fmt_e(a['rms_pos_vs_float'])} | {exact_cell(b)} {verdict(b)} | "
          f"{_fmt_e(b['rms_pos_vs_float'])} |")
    w("")

    w("## 4. Rounding modes and plant word length")
    w("")
    rg = [r for r in group("rounding") if "error" not in r]
    ratios = []
    for W in (12, 18):
        a_, b_ = by.get(f"rnd_lin_W{W}_nearest_nearest"), by.get(f"rnd_lin_W{W}_trunc_nearest")
        c_ = by.get(f"rnd_lin_W{W}_nearest_trunc")
        if all(x_ and "error" not in x_ for x_ in (a_, b_, c_)):
            ratios.append(f"W = {W}: controller truncation ×{b_['rms_pos_vs_float'] / a_['rms_pos_vs_float']:.1f}, "
                          f"plant truncation ×{c_['rms_pos_vs_float'] / a_['rms_pos_vs_float']:.2f}")
    w("Controller rounding (`ROUND`) and plant rounding (`PROUND`) are independent build "
      f"parameters, and the plant word length WP is a generator option. {sum(1 for r in rg if r['bit_exact'])} "
      f"of {len(group('rounding'))} builds are bit-exact. Truncation changes the accuracy, "
      "not the agreement: RMS error vs float relative to round-to-nearest on the linear "
      "plant, " + "; ".join(ratios) + ".")
    w("")
    w("![rounding](img/rounding.png)")
    w("")
    table(group("rounding"), [base_cols[0], base_cols[1], base_cols[2], base_cols[4],
                              base_cols[6]])

    w("## 5. Architecture knobs: N_MAC × MUL_LAT")
    w("")
    w("Every combination of multiply-accumulate units (1, 2, 3, 6, 12) and multiplier "
      "pipeline depth (0, 1, 2 for the linear plant; 0, 2 for the nonlinear plant) runs the "
      "same flight. The SHA-256 of the complete RTL trace (all ticks, states, thrusts, STATUS) "
      "is compared inside each plant; equal hashes mean identical numbers. The cycle count "
      "per tick is measured from the `CTRL.STEP` write to `tick_done` and checked against "
      "the `TICK_LATENCY` parameter the RTL reports: the linear plant takes exactly "
      "TICK_LATENCY + 1 cycles; for the nonlinear plant TICK_LATENCY is a worst case that "
      "allows the maximum number of angle-wrap steps, so a tick may take fewer cycles.")
    w("")
    w("![cycles](img/nmac_cycles.png)")
    w("")
    arch = group("nmac_mullat")
    for pl in ("lin", "nl"):
        rows = [r for r in arch if r["name"].startswith(f"arch_{pl}_") and "error" not in r]
        shas = {r["sha256"] for r in rows}
        w(f"**{'Linear' if pl == 'lin' else 'Nonlinear'} plant:** {len(rows)} builds, "
          f"{len(shas)} distinct trace hash{'es' if len(shas) != 1 else ''}"
          f"{' (`' + next(iter(shas))[:16] + '…`)' if len(shas) == 1 else ''}.")
        w("")
    table(arch, [("Case", lambda r: f"`{r['name']}`"),
                 ("N_MAC", lambda r: r["n_mac"]), ("MUL_LAT", lambda r: r["mul_lat"]),
                 ("TICK_LATENCY (RTL param)", lambda r: r["tick_latency_param"]),
                 ("Measured cycles STEP→tick_done", lambda r: f"{r['cycles_min']}–"
                  f"{r['cycles_max']}" if r["cycles_min"] != r["cycles_max"]
                  else r["cycles_min"]),
                 ("Check", lambda r: ("= TICK_LATENCY + 1 ✅" if r["cycles_min"] == r[
                     "cycles_max"] == r["tick_latency_param"] + 1 else "❌") if r["plant"] ==
                  "linear" else ("≤ TICK_LATENCY + 1 (worst case) ✅" if r["cycles_max"] <=
                                 r["tick_latency_param"] + 1 else "❌")),
                 ("Trace SHA-256", lambda r: f"`{r['sha256'][:16]}…`"),
                 ("RTL vs twin", exact_cell), ("Verdict", verdict)])

    w("## 6. Run-time reconfiguration")
    w("")
    w("New references and new gains are written to the shadow registers while the loop runs "
      "and take effect together at the next tick boundary on `COMMIT` (docs/register_map.md). "
      "The retune case loads gains designed with 4× the position weight, as the HMI's Q "
      "sliders do.")
    w("")
    table(group("runtime"), base_cols)
    for nm in ("rt_lin_retune", "rt_non_setpoints"):
        if (out / "img" / f"{nm}.png").exists():
            w(f"![{nm}](img/{nm}.png)")
            w("")
    plots([r for r in group("runtime") if r["name"] not in ("rt_lin_retune", "rt_non_setpoints")])

    w("## 7. Edge and failure cases")
    w("")
    w("Cases built to hit each saturation path, the angle-reduction paths of the nonlinear "
      "plant, a quantization limit cycle and a tick overrun. The RTL must stay bit-exact "
      "*and* raise the STATUS flags the case targets. The flight itself is allowed to fail "
      "here: these cases leave the range the formats were sized for, on purpose.")
    w("")
    st_rows = [r for r in group("edge") if r.get("kind") == "step"]
    table(st_rows, base_cols + [
        ("max |θ| RTL / float (rad)", lambda r: f"{r['max_abs_theta']:.2f} / "
         f"{r['float_max_abs_theta']:.2f}" if "max_abs_theta" in r else "–"),
        ("max |ω| float (rad/s)", lambda r: f"{r['float_max_abs_omega']:.1f}"
         if "float_max_abs_omega" in r else "–"),
        ("Settled at end, RTL / float", lambda r: f"{'yes' if r['rtl_settled'] else 'no'} / "
         f"{'yes' if r['float_settled'] else 'no'}" if "rtl_settled" in r else "–"),
        ("θ − θ_ref RMS, last 1 s (rad)", lambda r: _fmt_e(r.get("ss_theta_rms")))])
    w("*Settled* uses the word-length study's criterion: within 2 cm and 0.02 rad of the "
      "final reference at the last tick. ω is the state the plant format (±16 at WP = 32, "
      "FP = 27) limits first.")
    w("")
    ov = [r for r in group("edge") if r.get("kind") == "run"]
    w("Overrun (free-running `CTRL.RUN`, 3,000 clock cycles):")
    w("")
    table(ov, [("Case", lambda r: f"`{r['name']}`"), ("What it shows", lambda r: r["what"]),
               ("DIV", lambda r: r.get("div")),
               ("TICK_LATENCY", lambda r: r.get("tick_latency_param")),
               ("tick_gen pulses", lambda r: r.get("pulses")),
               ("ticks run (tick_done)", lambda r: r.get("tick_done")),
               ("TICK_COUNT", lambda r: r.get("tick_count")),
               ("STATUS", lambda r: _flags(r.get("status", 0))), ("Verdict", verdict)])
    for nm in ("edge_nl_large_step", "edge_W8_limit_cycle"):
        if (out / "img" / f"{nm}.png").exists():
            w(f"![{nm}](img/{nm}.png)")
            w("")
    plots([r for r in st_rows if r["name"] not in ("edge_nl_large_step", "edge_W8_limit_cycle")])

    w("## 8. Negative controls: can the checker fail?")
    w("")
    w("A comparison that never fails proves nothing. Each case below changes one thing by one "
      "LSB (or flips one build parameter) on *one* side only. The checker must report a "
      "mismatch, and the table shows where it first saw it. The last row is the control for "
      "the controls: a different architecture with the same arithmetic must still match.")
    w("")
    table(group("negative_control"),
          [("Case", lambda r: f"`{r['name']}`"), ("Injected fault", lambda r: r["what"]),
           ("Expected", lambda r: r["expect"]),
           ("First difference", lambda r: (f"tick {r['first_mismatch']['tick']}, "
                                           f"{r['first_mismatch']['field']}: RTL "
                                           f"`{r['first_mismatch']['rtl']}` vs twin "
                                           f"`{r['first_mismatch']['twin']}`")
            if r.get("first_mismatch") else "none (bit-exact)"),
           ("Mismatching ticks (x / u / status)", lambda r: "{x} / {u} / {status}".format(
               **r["mismatches"]) if "mismatches" in r else "–"),
           ("Verdict", verdict)])

    w("## 9. Timing and area (Quartus)")
    w("")
    w("Quartus does not run in this environment; these numbers are parsed from the reports "
      "committed in `docs/results/` (Quartus Prime 25.1std.0 Lite on the owner's PC). "
      "Linear rows: `quartus_sweep.csv`. Nonlinear rows: `quartus_sweep_pipelined.csv`, the "
      "sweep of the pipelined `plant_nonlinear` that is in this RTL (Fmax there is "
      "1000 / (20 − slack), as `quartus_sweep.md` documents). The older nonlinear rows, "
      "compiled before the plant was pipelined, are listed last for comparison only.")
    w("")
    if qrows:
        w("![quartus slack](img/quartus_slack.png)")
        w("")
        w("| Plant | MUL_LAT | Builds | Met 50 MHz | Worst setup slack (ns) | Fmax (MHz) | "
          "LEs |")
        w("| --- | --- | --- | --- | --- | --- | --- |")
        for pl, src in (("0", "main"), ("1", "pipelined"), ("1", "superseded")):
            for ml in ("0", "2"):
                rr = [r for r in qrows if r["PLANT"] == pl and r["MUL_LAT"] == ml
                      and r["source"] == src]
                if not rr:
                    continue
                sl = [float(r["worst_setup_slack"]) for r in rr]
                fm = [r["fmax"] for r in rr if r["fmax"]]
                le = [int(r["logic_elements"]) for r in rr]
                lab = {"main": "linear", "pipelined": "nonlinear (pipelined, current)",
                       "superseded": "nonlinear, before pipelining (superseded)"}[src]
                w(f"| {lab} | {ml} | {len(rr)} | "
                  f"{sum(1 for s in sl if s >= 0)} | {min(sl):+.3f} to {max(sl):+.3f} | "
                  + (f"{min(fm):.2f} to {max(fm):.2f}" if fm else "–") + f" | {min(le):,} to {max(le):,} |")
        w("")
    w("Default build details (W = 18, N_MAC = 2, MUL_LAT = 0, linear): "
      "[quartus_default.md](../results/quartus_default.md); all 48 builds: "
      "[quartus_sweep.md](../results/quartus_sweep.md).")
    w("")

    w("## 10. Models and gains")
    w("")
    w(f"- **Gains.** The design gains (`model.gains.design`, python-control `dlqr`) against a "
      f"direct computation (SciPy `solve_discrete_are`, then K = (R + BᵀPB)⁻¹BᵀPA) on the "
      f"same Ad, Bd, Q, R: max |ΔK| = {sanity['dK_vs_scipy']:.2e} (max |K| = "
      f"{sanity['K_max']:.3f}). python-control uses the same SciPy solver, so this checks the "
      f"wrapper and the gain formula; the solver itself is checked by the Riccati residual, "
      f"{sanity['dare_residual_rel']:.1e} relative to max |P|, and by MATLAB below. Closed-loop spectral radius ρ(Ad − Bd·K) = {sanity['rho']:.10f} < 1 "
      f"(stable). MATLAB `dlqr`: {sanity['matlab']} (result block in `matlab/check_gains.m`, "
      "recorded on the owner's PC; MATLAB does not run here).")
    w("- **Nonlinear plant step vs continuous time.** The plant (float model, twin and RTL "
      "alike) advances with a constant-acceleration step per tick. Against a 20-substep RK4 "
      "integration of the same ODE, in closed loop over 4 s, the largest differences are: "
      + "; ".join(f"{k}: px {v['px']:.1e} m, pz {v['pz']:.1e} m, θ {v['theta']:.1e} rad"
                  for k, v in sanity["rk4_max_abs_diff"].items()) + ".")
    w("")
    w("![plant vs rk4](img/plant_model_vs_rk4.png)")
    w("")

    w("## 11. HMI")
    w("")
    w("The HMI runs on the twin (live mode) and replays a recorded flight through the Verilog "
      "(RTL mode). Its tests are part of the pytest run below (`tests/test_hmi_engine.py`, "
      "`tests/test_hmi_gui.py`, `tests/test_rtl_replay.py`).")
    w("")
    w("![HMI live mode with RTL replay](../img/hmi_live.png)")
    w("")
    w("*Live mode, default build: a step to (1.0, 0.8) m and a thrust kick; magenta dots are "
      "the Verilog replay and the panel reports the tick-by-tick verdict (from the README).*")
    w("")
    hmi = meta.get("hmi")
    if hmi:
        w("Regenerated by this run with `scripts/hmi_evidence_shots.py`, which drives the real "
          "window headless through its widgets (exit code "
          f"{hmi['rc']}). What the HMI printed:")
        w("")
        w("```")
        for ln in hmi["lines"]:
            w(ln)
        w("```")
        w("")
        for p_, cap in (("img/hmi_rtl_trunc.png", "RTL mode: W = 12, truncation in controller "
                         "and plant, the last 5 s replayed through the Verilog with N_MAC = 12, "
                         "MUL_LAT = 2. Verdict at bottom right."),
                        ("img/hmi_refused.png", "Guard rail: a retune with position weight ×100 "
                         "and R ×0.01 is refused (message at bottom right) because the loop "
                         "diverges under the thrust clamp; the gains stay as they were.")):
            if (out / p_).exists():
                w(f"![{cap}]({p_})")
                w("")
                w(f"*{cap}*")
                w("")

    w("## 12. Unit and integration tests")
    w("")
    for rn in runs:
        xml = out / rn["xml"]
        if not xml.exists():
            continue
        files = parse_junit(xml)
        env = " ".join(f"{k}={v}" for k, v in rn["env"].items())
        w(f"### `{(env + ' ') if env else ''}{rn['cmd']}`")
        w("")
        w(f"Result: **{rn['summary']}**, exit code {rn['rc']}, {rn['wall_s']} s wall time. "
          f"JUnit XML: [{rn['xml']}]({rn['xml']}).")
        w("")
        w("| File | Part | Passed | Failed | Skipped |")
        w("| --- | --- | --- | --- | --- |")
        for fp in sorted(files):
            d = files[fp]
            c = {s: sum(1 for _, x in d["tests"] if x == s) for s in ("passed", "failed",
                                                                         "skipped")}
            w(f"| `{fp}` | {COMPONENT.get(fp, '')} | {c['passed']} | {c['failed']} | "
              f"{c['skipped']} |")
        w("")
        for fp in sorted(files):
            names = files[fp]["tests"]
            w(f"<details><summary><code>{fp}</code>: {len(names)} tests</summary>\n")
            for nm, s in names:
                w(f"- {'✅' if s == 'passed' else ('⏭' if s == 'skipped' else '❌')} `{nm}`")
            w("\n</details>\n")

    w("## Reproduce")
    w("")
    w("```bash")
    w("sudo apt install iverilog")
    w("pip install -r requirements.txt -r requirements-hmi.txt -r requirements-study.txt")
    w("python scripts/verification_evidence.py --jobs 4 --pytest --hmi   # this report")
    w("python scripts/verification_evidence.py --jobs 4 --quick      # 1/5 of the ticks, faster")
    w("```")
    w("")
    w("Per-case numbers are in [cases.json](cases.json) (every case, including the raw final "
      "RTL and twin words). Case definitions: `all_cases()` in "
      "[scripts/verification_evidence.py](../../scripts/verification_evidence.py); testbench: "
      "[sim/evidence_tb.py](../../sim/evidence_tb.py).")
    w("")
    (out / "README.md").write_text("\n".join(L))


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--out", default=str(ROOT / "docs" / "verification"))
    ap.add_argument("--work", default=str(ROOT / "build" / "evidence"))
    ap.add_argument("--jobs", type=int, default=os.cpu_count() or 2)
    ap.add_argument("--quick", action="store_true", help="short runs (1/5 of the ticks)")
    ap.add_argument("--pytest", action="store_true", help="also run the pytest suites")
    ap.add_argument("--hmi", action="store_true", help="also take the HMI screenshots")
    ap.add_argument("--only", nargs="*", help="run only these case names / groups")
    a = ap.parse_args(argv)
    out, work = Path(a.out), Path(a.work)
    (out / "img").mkdir(parents=True, exist_ok=True)
    work.mkdir(parents=True, exist_ok=True)
    cs = all_cases(a.quick)
    if a.only:
        cs = [c for c in cs if c["name"] in a.only or c["group"] in a.only]
    t0 = time.time()
    results = []
    ctx = mp.get_context("spawn")
    with ctx.Pool(a.jobs) as pool:
        for r in pool.imap_unordered(_job, [(c, str(work), str(out / "img")) for c in cs]):
            results.append(r)
            print(f"[{len(results)}/{len(cs)}] {r['name']}: "
                  f"{'pass' if r.get('pass') else 'FAIL'} {r.get('error', '')}", flush=True)
    order = {c["name"]: i for i, c in enumerate(cs)}
    results.sort(key=lambda r: order[r["name"]])
    _group_plots(results, work, out / "img")
    qrows = _quartus_plot(out / "img")
    sanity = _sanity(out / "img")
    runs = run_pytest(out, a.jobs) if a.pytest else []
    hmi = None
    if a.hmi:
        p = subprocess.run([sys.executable, str(ROOT / "scripts" / "hmi_evidence_shots.py"),
                            str(out / "img")], cwd=ROOT, capture_output=True, text=True,
                           env=dict(os.environ, QT_QPA_PLATFORM="offscreen"))
        hmi = {"rc": p.returncode,
               "lines": [ln for ln in p.stdout.splitlines() if ":" in ln]}
        print("HMI:", hmi, flush=True)
    for rn in runs:
        print(f"pytest {rn['tag']}: {rn['summary']}", flush=True)
    import cocotb
    meta = {
        "date": datetime.datetime.now(datetime.timezone.utc).strftime("%Y-%m-%d %H:%M"),
        "commit": subprocess.run(["git", "rev-parse", "--short", "HEAD"], cwd=ROOT,
                                 capture_output=True, text=True).stdout.strip(),
        "sim": subprocess.run(["iverilog", "-V"], capture_output=True,
                              text=True).stdout.splitlines()[0].replace("()", "").strip(),
        "python": platform.python_version(), "cocotb": cocotb.__version__,
        "cmd": "python scripts/verification_evidence.py " + " ".join(argv or sys.argv[1:]),
        "wall_s": round(time.time() - t0, 1),
    }
    meta["hmi"] = hmi
    (out / "cases.json").write_text(json.dumps({"meta": meta, "pytest": runs,
                                                "sanity": sanity, "cases": results}, indent=1))
    write_report(out, results, runs, sanity, qrows, meta)
    bad = [r["name"] for r in results if not r.get("pass")]
    bad += [rn["tag"] for rn in runs if rn["rc"] != 0]
    if hmi and hmi["rc"] != 0:
        bad.append("hmi_screenshots")
    print(f"{len(results) - len([b for b in bad if b in order])}/{len(results)} cases passed"
          f" in {meta['wall_s']} s; failures: {bad or 'none'}")
    return 1 if bad else 0


if __name__ == "__main__":
    raise SystemExit(main())

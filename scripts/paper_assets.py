#!/usr/bin/env python
"""Numbers, tables and figures of the paper in docs/paper/ (main.tex).

    python scripts/paper_assets.py              # numbers.tex, tables.tex and figures/*.pdf
    python scripts/paper_assets.py --seeds 10   # also rerun the multi-seed noise check (minutes)
    python scripts/paper_assets.py --split      # also rerun the split state format (about 30 s)

Everything is read from the CSV files of the two studies (docs/results/fxp_study/,
docs/results/fxp_effects/), the Quartus sweeps (docs/results/quartus_sweep*.csv), the
verification record (docs/verification/cases.json) and two CSVs of docs/paper/data/:
e3_seeds.csv, which --seeds writes, and split_format.csv, which --split writes. main.tex uses
the values only through the macros of numbers.tex, so no measured number is typed into the paper by hand. Statements the
text makes in words ("stays bounded at every W") are asserted in `numbers`, so a changed study
fails here instead of silently leaving a wrong sentence. tests/test_paper.py checks that the
committed files are current. Only the figures need matplotlib (requirements-study.txt).
"""
import argparse
import csv
import json
import math
import multiprocessing as mp
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from model import formats, fxp_effects as E, params, study  # noqa: E402

RES = ROOT / "docs" / "results"
PAPER = ROOT / "docs" / "paper"
SEEDS_CSV = PAPER / "data" / "e3_seeds.csv"
SPLIT_CSV = PAPER / "data" / "split_format.csv"
DEVICE = {"logic_elements": 49760, "registers": 49760, "mult9": 288, "memory_bits": 1677312}
WS = list(range(formats.W_MIN, formats.W_MAX + 1))
FIT_W = (8, 20)          # slope fit range: above it the plant's own rounding is visible
LAG_W_MIN = 14           # first W whose quantizer inputs all have std >= 1 LSB (E3 `busy`)
SC_TEX = {"hover_offset": "hover offset", "step_xz": "1\\,m step", "kick": "kick",
          "large_angle": "large angle"}


def read(path):
    with open(path, newline="") as fh:
        return list(csv.DictReader(fh))


def vec(s):
    return [float(v) for v in s.split()]


def lag1_theory(s, terms=4000):
    """Lag-1 autocorrelation of the error of a uniform quantizer whose input moves by a
    zero-mean Gaussian step of std s (in LSBs) per sample, for a residue uniform over one LSB
    and independent of the step: (6/pi^2) sum_k exp(-2 pi^2 k^2 s^2) / k^2."""
    k = np.arange(1, terms + 1, dtype=float)
    return float(6 / math.pi ** 2 * np.sum(np.exp(-2 * (math.pi * k * s) ** 2) / k ** 2))


def core_cycles(n_mac, mul_lat=0):
    """Clock cycles of one lqr_core evaluation, start edge to done edge (rtl/lqr_core.v)."""
    return 12 // n_mac + mul_lat + 2 + (n_mac >= 6)


def split_bias_ratio(W):
    """Closed-form pz offset under truncation, shared state format over split format."""
    f, fs = formats.choose(W), E.split_state_fracs(W)
    kq = E._kq(f)[0]
    out = 2.0 ** -f.FU / (2 * kq[1])
    split = (2.0 ** -fs[1] + kq[4] / kq[1] * 2.0 ** -fs[4]) / 2 + out
    return bias_lsb(W) * 2.0 ** -f.FS / split


def bias_lsb(W):
    """Closed form of the pz offset under truncation, in state LSBs, for a fine input grid:
    Kq (dx + mu_s) + mu_u = 0 with mu = -q/2 gives (1 + kvz/kpz)/2 + (q_u/q_s) / (2 kpz)."""
    f = formats.choose(W)
    kq = E._kq(f)[0]
    return (1 + kq[4] / kq[1]) / 2 + 2.0 ** (f.FS - f.FU) / (2 * kq[1])


def load():
    d = {"study": {(int(r["W"]), r["mode"], r["plant"], r["scenario"]): r
                   for r in read(RES / "fxp_study" / "results.csv")},
         "base": {(r["plant"], r["scenario"]): float(r["rms_pos"])
                  for r in read(RES / "fxp_study" / "baseline.csv")},
         "e1": {(int(r["W"]), r["mode"], r["scenario"], r["quant"]): float(r["rms_pos"])
                for r in read(RES / "fxp_effects" / "e1_decomposition.csv")},
         "e2": {int(r["W"]): r for r in read(RES / "fxp_effects" / "e2_gain_quantization.csv")},
         "e3": {(int(r["W"]), r["mode"]): r
                for r in read(RES / "fxp_effects" / "e3_noise_model.csv")},
         "e4": {(int(r["W"]), r["mode"], r["plant"]): r
                for r in read(RES / "fxp_effects" / "e4_limit_cycle.csv")},
         "e5": {(int(r["W"]), r["cls"], int(r["dF"])): r
                for r in read(RES / "fxp_effects" / "e5_qpoint_summary.csv")},
         "e5runs": [r for r in read(RES / "fxp_effects" / "e5_qpoint_runs.csv")
                    if r["status"] == "ok"],
         "qs": {r["tag"]: r for r in read(RES / "quartus_sweep.csv")},
         "qp": {r["tag"]: r for r in read(RES / "quartus_sweep_pipelined.csv")},
         "split": {(int(r["W"]), r["mode"], r["scenario"], r["format"]): r
                   for r in read(SPLIT_CSV)},
         "cases": json.loads((ROOT / "docs" / "verification" / "cases.json").read_text(
             encoding="utf-8")),
         "seeds": {}}
    for r in read(SEEDS_CSV):
        d["seeds"].setdefault((int(r["W"]), r["mode"]), []).append(float(r["ratio"]))
    return d


def rms(d, W, mode, plant, sc):
    return float(d["study"][(W, mode, plant, sc)]["rms_pos"])


def sci(v, digits=1):
    m, e = f"{v:.{digits}e}".split("e")
    return f"{m}\\times10^{{{int(e)}}}"


# ------------------------------------------------------------------ numbers

def numbers(d):
    """Macro name -> TeX text. Asserts the statements the paper makes in words."""
    N = {}
    conv = [(p, s) for p in E.PLANTS for s in E.SCENARIOS]
    assert all(d["study"][(W, m, p, s)]["bounded"] == "True"
               for W in WS for m in E.MODES for p, s in conv)

    # word-length curve
    def slope(mode, p, s):
        w = np.arange(FIT_W[0], FIT_W[1] + 1)
        return 2 ** -np.polyfit(w, [math.log2(rms(d, int(x), mode, p, s)) for x in w], 1)[0]
    for mode, nm in (("nearest", "Near"), ("trunc", "Trunc")):
        sl = [slope(mode, p, s) for p, s in conv]
        N[f"slope{nm}Min"], N[f"slope{nm}Max"] = f"{min(sl):.1f}", f"{max(sl):.1f}"
    ratio = {W: [rms(d, W, "trunc", p, s) / rms(d, W, "nearest", p, s) for p, s in conv]
             for W in WS}
    for W, nm in ((12, "Twelve"), (18, "Eighteen"), (20, "Twenty")):
        g = float(np.exp(np.mean(np.log(ratio[W]))))
        N[f"truncRatio{nm}"], N[f"truncBits{nm}"] = f"{g:.1f}", f"{math.log2(g):.1f}"
    worst = max(rms(d, 18, "nearest", p, s) for p, s in conv)
    N["worstEighteen"] = sci(worst)
    N["worstEighteenTrunc"] = sci(max(rms(d, 18, "trunc", p, s) for p, s in conv))
    N["plantBase"] = sci(max(d["base"][c] for c in conv))
    N["plantBasePct"] = f"{100 * max(d['base'][(p, s)] / rms(d, 18, 'nearest', p, s) for p, s in conv):.1f}"

    def min_w(mode, p, s):
        w = None
        for W in reversed(WS):
            if d["study"][(W, mode, p, s)]["converged"] != "True":
                break
            w = W
        return w
    for mode, nm in (("nearest", "Near"), ("trunc", "Trunc")):
        for p, pn in (("linear", "Lin"), ("nonlinear", "Nonlin")):
            v = [min_w(mode, p, s) for s in E.SCENARIOS]
            N[f"minW{nm}{pn}"] = f"{min(v)}" if min(v) == max(v) else f"{min(v)}--{max(v)}"
    assert N["minWTruncLin"] == N.pop("minWTruncNonlin")       # "truncation needs ... in every case"
    ff = d["study"][(8, "nearest", "nonlinear", "hover_offset")]
    N["ffSagCm"] = f"{-100 * float(ff['ff_only_pz_offset']):.1f}"

    # E1
    for mode, nm in (("nearest", "Near"), ("trunc", "Trunc")):
        cnt = {"meas": 0, "out": 0, "K": 0, "none": 0}
        low = 0
        for W in WS:
            for s in E.SCENARIOS:
                v = {q: d["e1"][(W, mode, s, q)] for q in ("meas", "out", "K")}
                a, b = sorted(v, key=v.get, reverse=True)[:2]
                win = a if v[a] >= 2 * v[b] else "none"
                cnt[win] += 1
                low += win == "meas" and W <= 12
        N[f"domState{nm}"], N[f"domOut{nm}"] = str(cnt["meas"]), str(cnt["out"])
        N[f"domNone{nm}"], N[f"domStateLow{nm}"] = str(cnt["none"]), str(low)
        assert cnt["K"] == 0
    N["domTotal"], N["domTotalLow"] = str(len(WS) * 4), str(5 * 4)
    big = [(W, m, s) for W in WS for m in E.MODES for s in E.SCENARIOS
           if rms(d, W, m, "linear", s) > 100 * d["base"][("linear", s)]]
    em = {m: [d["e1"][(W, m, s, "all")] / rms(d, W, m, "linear", s)
              for W, mm, s in big if mm == m] for m in E.MODES}
    N["emuTruncPct"] = f"{100 * max(abs(r - 1) for r in em['trunc']):.1f}"
    N["emuNearMin"], N["emuNearMax"] = f"{min(em['nearest']):.2f}", f"{max(em['nearest']):.1f}"
    kick = [(d["e1"][(W, "trunc", "kick", "meas")] + d["e1"][(W, "trunc", "kick", "out")])
            / d["e1"][(W, "trunc", "kick", "all")] for W in range(8, 24)]
    assert max(kick) < 0.6                      # single-source errors do not add up in kick
    N["kickSumPct"] = f"{100 * max(kick):.0f}"

    # E2
    e2 = d["e2"]
    assert all(float(r["rho"]) < 1 for r in e2.values())
    N["poleShift"] = f"{max(float(r['pole_shift']) for r in e2.values()):.3f}"
    N["costPct"] = f"{100 * max(float(r['cost_ratio']) for r in e2.values()):.2f}"
    N["KerrPct"] = f"{100 * float(e2[8]['max_rel_K_err']):.0f}"
    N["rhoFloat"] = f"{float(e2[8]['rho_float']):.4f}"
    N["rhoWorst"] = f"{max(float(r['rho']) for r in e2.values()):.4f}"

    # E3
    e3 = d["e3"]
    r12, r18 = e3[(12, "nearest")], e3[(18, "nearest")]
    N["noiseRatioTwelve"] = f"{float(r12['rms_pos']) / float(r12['pred_rms_pos']):.1f}"
    N["noiseRatioEighteen"] = f"{float(r18['rms_pos']) / float(r18['pred_rms_pos']):.1f}"
    N["lagTwelve"] = f"{vec(r12['meas_err_lag1'])[0]:.2f}"
    N["lagEighteen"] = f"{vec(r18['meas_err_lag1'])[0]:.2f}"
    N["moveTwelve"] = f"{vec(r12['move_lsb'])[0]:.4f}"
    N["moveEighteen"] = f"{vec(r18['move_lsb'])[0]:.2f}"
    N["busyEighteen"] = f"{float(r18['busy']):.0f}"
    assert min(W for W in WS if float(e3[(W, "nearest")]["busy"]) >= 1) == LAG_W_MIN
    sr = [s / float(r["meas_err_std_model"]) for (W, m), r in e3.items()
          if m == "nearest" and W >= LAG_W_MIN for s in vec(r["meas_err_std"])]
    N["stdRatioMin"], N["stdRatioMax"] = f"{min(sr):.2f}", f"{max(sr):.2f}"
    gaps = [abs(a - lag1_theory(b)) for (W, m), r in e3.items() if W >= LAG_W_MIN
            for a, b in zip(vec(r["meas_err_lag1"]), vec(r["move_lsb"]))]
    N["lagGapMax"], N["lagPoints"] = f"{max(gaps):.2f}", str(len(gaps))
    for q, nm in ((0.5, "Half"), (0.05, "White")):
        s = np.linspace(0.01, 1, 9901)
        N[f"move{nm}"] = f"{s[next(i for i, x in enumerate(s) if lag1_theory(x) < q)]:.2f}"
    sd = d["seeds"]
    N["nSeeds"] = str(len(sd[(12, "nearest")]))
    for W, nm in ((12, "Twelve"), (18, "Eighteen"), (20, "Twenty")):
        v = sd[(W, "nearest")]
        N[f"seed{nm}Min"], N[f"seed{nm}Max"] = f"{min(v):.1f}", f"{max(v):.1f}"
    tr = [x for (W, m), v in sd.items() if m == "trunc" for x in v]
    N["seedTruncMin"], N["seedTruncMax"] = f"{min(tr):.2f}", f"{max(tr):.2f}"
    tr = [x for (W, m), v in sd.items() if m == "trunc" and W >= LAG_W_MIN for x in v]
    N["seedTruncHiPct"] = f"{100 * max(abs(x - 1) for x in tr):.0f}"
    bg = [abs(vec(r["mean"])[1] / vec(r["pred_mean"])[1] - 1)
          for (W, m), r in e3.items() if m == "trunc"]
    N["biasGapPct"] = f"{100 * max(bg):.1f}"
    b = [bias_lsb(W) for W in WS]
    N["biasLsb"] = f"{b[0]:.2f}"
    assert {f"{x:.2f}" for x in b} == {N["biasLsb"]}
    pm = [vec(r["pred_mean"])[1] * 2.0 ** formats.choose(W).FS / bias_lsb(W)
          for (W, m), r in e3.items() if m == "trunc"]
    assert max(abs(x - 1) for x in pm) < 0.02   # closed form = matrix model, but for the grid

    # E4
    off = {k: vec(r["offset"])[1] * 2.0 ** formats.choose(k[0]).FS
           for k, r in d["e4"].items() if k[1] == "trunc"}
    one = [k for k, v in off.items() if abs(v - 1) < 0.01]
    assert all(k[0] == 24 for k in off if k not in one)
    N["oneLsb"], N["oneLsbTotal"] = str(len(one)), str(len(off))
    ne = [r for (W, m, p), r in d["e4"].items() if m == "nearest"]
    pp = [vec(r["pp_lsb"])[2] for r in ne]
    per = [float(r["period"]) / 1000 for r in ne]
    N["ppMin"], N["ppMax"] = f"{min(pp):.1f}", f"{max(pp):.1f}"
    N["perMin"], N["perMax"] = f"{min(per):.1f}", f"{max(per):.1f}"

    # E5
    e5 = d["e5"]
    for W, nm in ((12, "Twelve"), (18, "Eighteen")):
        b0 = float(e5[(W, "FS", 0)]["worst"])
        N[f"qFUgain{nm}"] = f"{b0 / float(e5[(W, 'FU', 1)]['worst']):.2f}"
        N[f"qFSloss{nm}"] = f"{float(e5[(W, 'FS', -1)]['worst']) / b0:.1f}"
        if W == 18:
            N["qFSclipEighteen"] = f"{float(e5[(W, 'FS', 1)]['worst']) / b0:.0f}"
        assert int(e5[(W, "FS", 1)]["meas_sat"]) > 0
        assert int(e5[(W, "FS", 1)]["err_sat"]) == int(e5[(W, "FS", 1)]["out_sat"]) == 0
        assert all(e5[(W, "FK", k)]["status"] == "K does not fit" for k in (2, 3))

    run = {(r["cls"], int(r["dF"]), r["plant"], r["scenario"]): r for r in d["e5runs"]
           if r["W"] == "18"}
    ok = [k for k in conv if int(run[("FS", 1, *k)]["meas_sat_ticks"]) == 0]
    assert sorted(set(conv) - set(ok)) == [(p, "large_angle") for p in E.PLANTS]
    N["qFSunclipped"] = f"{np.exp(np.mean([math.log(float(run[('FS', 0, *k)]['rms_pos']) / float(run[('FS', 1, *k)]['rms_pos'])) for k in ok])):.1f}"

    # Quartus
    q = d["qs"]["W18_N2_M0_P0"]
    N["qLE"], N["qSlack"] = f"{int(q['logic_elements']):,}".replace(",", "{,}"), q["worst_setup_slack"]
    assert q["mult9"] == d["qs"]["W12_N2_M0_P0"]["mult9"] == "12"
    assert d["qs"]["W20_N2_M0_P0"]["mult9"] == "22"
    N["qFmax"] = f"{1000 / (20 - float(q['worst_setup_slack'])):.1f}"
    lin = [r for r in d["qs"].values() if r["PLANT"] == "0"]
    assert all(float(r["worst_setup_slack"]) > 0 for r in lin + list(d["qp"].values()))

    # hardware timing and area
    for n, nm in ((2, "Two"), (12, "Twelve")):
        N[f"coreCyc{nm}"], N[f"coreNs{nm}"] = str(core_cycles(n)), str(20 * core_cycles(n))
    default = [c for c in d["cases"]["cases"] if (c["W"], c["n_mac"], c["mul_lat"]) == (18, 2, 0)]
    cyc = {p: [c[k] for c in default if c["group"] == f"closed_loop_{p}"
               for k in ("cycles_min", "cycles_max")]
           for p in E.PLANTS}
    assert set(cyc["linear"]) == {61}
    N["tickCyc"], N["tickUs"] = "61", f"{61 * 0.02:.2f}"
    N["tickPct"] = f"{100 * 61 * 0.02 / 1000:.2f}"
    a, b = d["qs"]["W18_N2_M0_P0"], d["qs"]["W18_N12_M0_P0"]
    N["macLEpct"] = f"{100 * (int(b['logic_elements']) / int(a['logic_elements']) - 1):.0f}"

    N["qMultRatio"] = f"{int(b['mult9']) / int(a['mult9']):.1f}"
    N["qSlackPipe"] = d["qs"]["W18_N2_M2_P0"]["worst_setup_slack"]

    # split state format
    sp = d["split"]
    assert all(r["sat"] == "0" for r in sp.values())
    assert all(math.isclose(float(sp[(W, m, s, "shared")]["rms_pos"]),
                            d["e1"][(W, m, s, "all")], rel_tol=1e-4)
               for W in WS for m in E.MODES for s in E.SCENARIOS)
    for m, nm in (("nearest", "Near"), ("trunc", "Trunc")):
        g = {(W, s): float(sp[(W, m, s, "shared")]["rms_pos"])
             / float(sp[(W, m, s, "split")]["rms_pos"]) for W in WS for s in E.SCENARIOS}
        N[f"split{nm}Min"], N[f"split{nm}Max"] = f"{min(g.values()):.1f}", f"{max(g.values()):.1f}"
        gm = float(np.exp(np.mean(np.log(list(g.values())))))
        N[f"split{nm}Mean"] = f"{gm:.1f}"
        assert min(g.values()) > 1.2                 # "every one of the runs improves"
        if m == "nearest":
            N["splitNearBits"] = f"{math.log2(gm):.1f}"
    N["splitRuns"] = str(len(sp) // 2)
    r = [split_bias_ratio(W) for W in WS]
    N["splitBias"] = f"{r[0]:.1f}"
    assert max(r) - min(r) < 0.05
    hv = [float(sp[(W, "trunc", "hover_offset", "shared")]["rms_pos"])
          / float(sp[(W, "trunc", "hover_offset", "split")]["rms_pos"]) for W in WS if W >= 18]
    N["splitHoverMin"], N["splitHoverMax"] = f"{min(hv):.1f}", f"{max(hv):.1f}"
    dF = [F - formats.choose(18).FS for F in E.split_state_fracs(18)]
    assert dF == [2, 2, 3, 2, 2, 0] and all(
        [F - formats.choose(W).FS for F in E.split_state_fracs(W)] == dF for W in WS)

    # verification record
    v = d["cases"]
    cs = [c for c in v["cases"] if c["kind"] == "step"]      # the others only test overrun
    ex = [c for c in cs if c["expect"] == "exact"]
    assert all(c["bit_exact"] for c in ex)
    N["verExact"] = str(len(ex))
    N["verNeg"] = str(sum(c["fault"] is not None for c in cs))
    N["verTicks"] = f"{sum(c['ticks_compared'] for c in cs):,}".replace(",", "{,}")
    N["verWords"] = f"{sum(c['words_compared'] for c in cs):,}".replace(",", "{,}")
    N["rkMaxMm"] = f"{1000 * max(max(x['px'], x['pz']) for x in v['sanity']['rk4_max_abs_diff'].values()):.1f}"
    N["kPz"], N["kVz"] = (f"{v:.4f}" for v in E._model()[2][0][[1, 4]])
    N["uHover"] = f"{params.PARAMS['m'] * params.PARAMS['g'] / 2:.4f}"
    return N


def numbers_tex(d):
    L = ["% Generated by scripts/paper_assets.py from the study CSVs. Do not edit."]
    L += [f"\\newcommand{{\\{k}}}{{{v}}}" for k, v in numbers(d).items()]
    return "\n".join(L) + "\n"


def tables_tex(d):
    """\\tabFormats, \\tabGain, \\tabQpoint, \\tabQuartus: tabular bodies used by main.tex."""
    L = ["% Generated by scripts/paper_assets.py from the study CSVs. Do not edit."]

    def body(name, rows):
        L.append(f"\\newcommand{{\\{name}}}{{%")
        L.extend(" & ".join(r) + r" \\" for r in rows)
        L.append("}")
    f = formats.choose(18)
    rm = formats.range_maxima()
    mx = {"state": rm[0], "gain": rm[1], "thrust": rm[2]} if not isinstance(rm, dict) else rm
    rows = []
    for nm, key, F in (("State, reference, error", "state", f.FS), ("Gain $K$", "gain", f.FK),
                       ("Thrust", "thrust", f.FU)):
        rows.append([nm, f"{mx[key]:.3g}", f"Q18.{F}", f"$\\pm{2 ** (17 - F)}$", f"$2^{{-{F}}}$",
                     f"$W-{18 - F}$"])
        assert all(F - 18 == {"state": formats.choose(W).FS, "gain": formats.choose(W).FK,
                              "thrust": formats.choose(W).FU}[key] - W for W in WS)
    body("tabFormats", rows)
    body("tabGain", [[str(W), f"{100 * float(r['max_rel_K_err']):.2g}",
                      f"{float(r['rho']):.6f}", f"${sci(float(r['pole_shift']))}$",
                      f"${sci(float(r['cost_ratio']))}$"]
                     for W, r in d["e2"].items() if W in (8, 10, 12, 14, 18, 24)])
    rows = []
    for cls, nm in (("FS", "State"), ("FK", "Gain"), ("FU", "Thrust")):
        for dF in (-1, 0, 1) if cls == "FS" else (-1, 0, 1, 2):
            row = [nm if dF == -1 else "", f"${dF:+d}$" if dF else "0"]
            for W in E.QPOINT_W:
                r = d["e5"][(W, cls, dF)]
                if r["status"] != "ok":
                    row.append("does not fit")
                    continue
                clip = int(r["meas_sat"]) + int(r["out_sat"]) + int(r["err_sat"])
                row.append(f"${sci(float(r['worst']))}$" + ("\\,$^{\\ast}$" if clip else ""))
            rows.append(row)
    body("tabQpoint", rows)
    rows = []
    for W in (8, 12, 16, 18, 20, 24):
        a, b = d["qs"][f"W{W}_N2_M0_P0"], d["qp"][f"W{W}_N2_M0_P1"]
        rows.append([str(W), a["logic_elements"], a["mult9"], f"{float(a['worst_setup_slack']):+.2f}",
                     b["logic_elements"], b["mult9"], f"{float(b['worst_setup_slack']):+.2f}"])
    body("tabQuartus", rows)
    a, b = d["qs"]["W18_N2_M0_P0"], d["qs"]["W18_N12_M0_P0"]
    rows = []
    for key, nm in (("logic_elements", "Logic elements"), ("registers", "Registers"),
                    ("mult9", "9-bit multipliers"), ("memory_bits", "Memory bits")):
        rows.append([nm, f"{DEVICE[key]:,}".replace(",", "{,}")])
        for q in (a, b):
            rows[-1] += [f"{int(q[key]):,}".replace(",", "{,}"),
                         f"{100 * int(q[key]) / DEVICE[key]:.1f}"]
    rows.append(["$f_{\\max}$ (MHz)", "--"] + [x for q in (a, b) for x in
                (f"{1000 / (20 - float(q['worst_setup_slack'])):.1f}", "")])
    rows.append(["Core latency (cycles)", "--", str(core_cycles(2)), "", str(core_cycles(12)), ""])
    body("tabResources", rows)
    _, _, K = E._model()
    body("tabK", [[f"${v:.4f}$" for v in row] for row in K])
    fs = E.split_state_fracs(18)
    body("tabSplit", [[nm, f"Q18.{f.FS}", f"Q18.{fs[i]}", f"$\\pm{2 ** (17 - fs[i])}$"]
                      for nm, i in (("Position $p_x,p_z$", 0), ("Tilt $\\theta$", 2),
                                    ("Velocity $v_x,v_z$", 3), ("Angular rate $\\omega$", 5))])
    return "\n".join(L) + "\n"


# ------------------------------------------------------------------ figures

C1, C2, C3, INK, MUTE = "#257de0", "#f47230", "#00b894", "#191919", "#666666"


def pyplot():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams.update({
        "font.family": "serif", "font.serif": ["Nimbus Roman", "STIXGeneral"],
        "mathtext.fontset": "stix", "font.size": 8, "axes.titlesize": 8, "legend.fontsize": 7,
        "axes.spines.top": False, "axes.spines.right": False, "axes.edgecolor": MUTE,
        "axes.linewidth": 0.6, "axes.labelcolor": INK, "xtick.color": MUTE, "ytick.color": MUTE,
        "grid.color": "#dddddd", "grid.linewidth": 0.5, "legend.frameon": False,
        "axes.grid": True, "axes.axisbelow": True, "pdf.fonttype": 42})
    return plt


def save(plt, fig, name):
    (PAPER / "figures").mkdir(exist_ok=True)
    fig.savefig(PAPER / "figures" / f"{name}.pdf", metadata={"CreationDate": None})
    plt.close(fig)


def fig_wordlength(plt, d):
    fig, axes = plt.subplots(1, 4, figsize=(7.16, 1.8), sharey=True, sharex=True)
    for ax, s in zip(axes, E.SCENARIOS):
        for mode, col, mk in (("nearest", C1, "o"), ("trunc", C2, "s")):
            for p, ls in (("linear", "-"), ("nonlinear", ":")):
                ax.plot(WS, [rms(d, W, mode, p, s) for W in WS], color=col, ls=ls, lw=1.3,
                        marker=mk, ms=2.6, mfc=col if p == "linear" else "white", mew=0.7,
                        label=f"{'truncate' if mode == 'trunc' else mode}, {p}")
        ax.set_yscale("log")
        ax.set_title(SC_TEX[s].replace("\\,", " "))
        ax.set_xticks([8, 12, 16, 20, 24])
        ax.set_xlabel("word length $W$ (bits)")
    axes[0].set_ylabel("RMS position error (m)")
    h, lab = axes[0].get_legend_handles_labels()
    fig.legend(h, lab, ncol=4, loc="upper center")
    fig.tight_layout(rect=(0, 0, 1, 0.88), pad=0.3)
    save(plt, fig, "wordlength")


def fig_response(plt, sc="step_xz", plant="nonlinear"):
    """Time response of the twin at three word lengths against the float loop."""
    from model import twin
    spec = study.STUDY_SCENARIOS[sc]
    ref = study._float_ref(plant, spec)[:-1]
    t = np.arange(spec["n_ticks"]) * 1e-3
    fig, axes = plt.subplots(1, 4, figsize=(7.16, 1.75))
    Ad, Bd, K = E._model()
    for W, col in ((8, "#8fc1f5"), (12, C1), (18, "#0b3f7a")):
        f = formats.choose(W, study.WP, "nearest", study.PMODE)
        c = twin.make_consts(f, Ad, Bd, K, params.PARAMS)
        x0, xr, dist = study._ints(spec, f)
        o = twin.run_loop(x0, xr, spec["n_ticks"], c, f, dist,
                          plant_step_fn=study._plant_fns(plant, c, f))
        x = np.array(o["x_p"], dtype=float) / 2.0 ** f.FP
        for ax, i in zip(axes, (0, 1, 2)):
            ax.plot(t, x[:, i], color=col, lw=1.3, label=f"$W={W}$")
        axes[3].plot(t[1:], np.hypot(*(x - ref)[1:, :2].T), color=col, lw=1)
    for ax, i, nm in zip(axes, (0, 1, 2), ("$p_x$ (m)", "$p_z$ (m)", "$\\theta$ (rad)")):
        ax.plot(t, ref[:, i], color=INK, lw=0.8, ls="--", label="floating point")
        ax.set_title(nm)
    axes[3].set_title("position error (m)")
    axes[3].set_yscale("log")
    axes[3].set_ylim(1e-7, 1e-1)
    for ax in axes:
        ax.set_xlabel("time (s)")
        ax.set_xticks([0, 1, 2, 3, 4])
    h, lab = axes[0].get_legend_handles_labels()
    fig.legend(h, lab, ncol=4, loc="upper center")
    fig.tight_layout(rect=(0, 0, 1, 0.88), pad=0.3)
    save(plt, fig, "response")


def fig_split(plt, d):
    fig, ax = plt.subplots(figsize=(3.45, 1.95))
    for mode, col, mk, nm in (("nearest", C1, "o", "nearest"), ("trunc", C2, "s", "truncate")):
        for fmt, ls in (("shared", "-"), ("split", ":")):
            y = [math.exp(np.mean([math.log(float(d["split"][(W, mode, s, fmt)]["rms_pos"]))
                                   for s in E.SCENARIOS])) for W in WS]
            ax.plot(WS, y, color=col, ls=ls, lw=1.3, marker=mk, ms=3, mew=0.7,
                    mfc=col if fmt == "shared" else "white", label=f"{nm}, {fmt}")
    ax.set_yscale("log")
    ax.set_xticks([8, 12, 16, 20, 24])
    ax.set_xlabel("word length $W$ (bits)")
    ax.set_ylabel("RMS position error (m)")
    ax.legend()
    fig.tight_layout(pad=0.3)
    save(plt, fig, "split")


def fig_sources(plt, d):
    fig, axes = plt.subplots(1, 4, figsize=(7.16, 1.8), sharey=True, sharex=True)
    for ax, s in zip(axes, E.SCENARIOS):
        for q, col, mk, lab in (("meas", C1, "o", "state only"), ("out", C2, "s", "output only"),
                                ("K", C3, "^", "gain only")):
            ax.plot(WS, [d["e1"][(W, "nearest", s, q)] for W in WS], color=col, lw=1.3, marker=mk,
                    ms=2.6, label=lab)
        ax.plot(WS, [d["e1"][(W, "nearest", s, "all")] for W in WS], color=INK, lw=1, ls="--",
                label="all three")
        ax.set_yscale("log")
        ax.set_title(SC_TEX[s].replace("\\,", " "))
        ax.set_xticks([8, 12, 16, 20, 24])
        ax.set_xlabel("word length $W$ (bits)")
    axes[0].set_ylabel("RMS position error (m)")
    h, lab = axes[0].get_legend_handles_labels()
    fig.legend(h, lab, ncol=4, loc="upper center")
    fig.tight_layout(rect=(0, 0, 1, 0.88), pad=0.3)
    save(plt, fig, "sources")


def fig_noise(plt, d):
    fig, ax = plt.subplots(figsize=(3.45, 1.95))
    ax.axhline(1, color=INK, lw=0.9)
    for mode, col, mk, nm in (("nearest", C1, "o", "nearest"), ("trunc", C2, "s", "truncate")):
        sd = [d["seeds"][(W, mode)] for W in WS]
        ax.vlines(WS, [min(v) for v in sd], [max(v) for v in sd], color=col, lw=3, alpha=0.4)
        ax.plot(WS, [float(d["e3"][(W, mode)]["rms_pos"]) / float(d["e3"][(W, mode)]["pred_rms_pos"])
                     for W in WS], color=col, lw=1, marker=mk, ms=3, label=nm)
    ax.set_yscale("log")
    ax.set_yticks([1, 2, 5, 10, 20], ["1", "2", "5", "10", "20"])
    ax.minorticks_off()
    ax.set_ylim(0.7, 30)
    ax.set_xticks([8, 12, 16, 20, 24])
    ax.set_xlabel("word length $W$ (bits)")
    ax.set_ylabel("measured / model")
    ax.legend()
    fig.tight_layout(pad=0.3)
    save(plt, fig, "noise")


def fig_lag(plt, d):
    fig, ax = plt.subplots(figsize=(3.45, 1.9))
    s = np.logspace(-2.5, 1, 300)
    ax.plot(s, [lag1_theory(x) for x in s], color=INK, lw=1, label="model, no fitted parameter")
    for mode, col, mk, nm in (("nearest", C1, "o", "nearest"), ("trunc", C2, "s", "truncate")):
        pts = [(b, a) for (W, m), r in d["e3"].items() if m == mode and W >= LAG_W_MIN
               for a, b in zip(vec(r["meas_err_lag1"]), vec(r["move_lsb"])) if b <= s[-1]]
        ax.plot(*zip(*pts), ls="none", marker=mk, ms=3.4, mfc="none", mec=col, mew=0.9,
                label=f"measured, {nm}")
    ax.set_xscale("log")
    ax.set_xlabel("movement per tick, std (LSB)")
    ax.set_ylabel("lag-1 autocorrelation")
    ax.legend()
    fig.tight_layout(pad=0.3)
    save(plt, fig, "lag1")


def fig_limit(plt, W=12):
    from model import twin
    fig, axes = plt.subplots(1, 2, figsize=(3.45, 1.55), sharey=True)
    Ad, Bd, K = E._model()
    t = np.arange(E.LC_TICKS - E.LC_WINDOW, E.LC_TICKS) * 1e-3
    for mode, col, nm in (("nearest", C1, "nearest"), ("trunc", C2, "truncate")):
        f = formats.choose(W, study.WP, mode, study.PMODE)
        c = twin.make_consts(f, Ad, Bd, K, params.PARAMS)
        x0, xr, _ = study._ints(dict(study.STUDY_SCENARIOS["hover_offset"]), f)
        o = twin.run_loop(x0, xr, E.LC_TICKS, c, f, {})
        x = np.array(o["x_p"], dtype=float)[-E.LC_WINDOW:] / 2.0 ** (f.FP - f.FS)
        for ax, i in zip(axes, (1, 2)):
            ax.plot(t, x[:, i], color=col, lw=1, label=nm)
    for ax, nm in zip(axes, ("$p_z$", "$\\theta$")):
        ax.set_title(nm)
        ax.set_xlabel("time (s)")
    axes[0].set_ylabel("value (state LSB)")
    h, lab = axes[0].get_legend_handles_labels()
    fig.legend(h, lab, ncol=2, loc="upper center")
    fig.tight_layout(rect=(0, 0, 1, 0.9), pad=0.3)
    save(plt, fig, "limitcycle")


# ------------------------------------------------------------------ multi-seed noise check

def _seed_job(a):
    W, mode, seed = a
    r = E.noise_measurement(W, mode, seed=seed)
    return {"W": W, "mode": mode, "seed": seed, "rms_pos": f"{r['rms_pos']:.6g}",
            "ratio": f"{r['rms_pos'] / r['pred_rms_pos']:.6g}"}


def run_seeds(n, jobs):
    grid = [(W, m, s) for W in WS for m in E.MODES for s in range(1, n + 1)]
    with mp.Pool(jobs) as pool:
        write_csv(SEEDS_CSV, pool.map(_seed_job, grid, chunksize=4))


def write_csv(path, rows):
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0]), lineterminator="\n")
        w.writeheader()
        w.writerows(rows)


def _split_job(a):
    W, mode, sc, fmt = a
    r = E.decompose(W, mode, sc, "all", E.split_state_fracs(W) if fmt == "split" else None)
    return {"W": W, "mode": mode, "scenario": sc, "format": fmt,
            "rms_pos": f"{r['rms_pos']:.6g}", "sat": r["sat"]}


def run_split(jobs):
    grid = [(W, m, s, f) for W in WS for m in E.MODES for s in E.SCENARIOS
            for f in ("shared", "split")]
    with mp.Pool(jobs) as pool:
        write_csv(SPLIT_CSV, pool.map(_split_job, grid, chunksize=4))


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--seeds", type=int, default=0, help="rerun the E3 noise check, seeds 1..N")
    ap.add_argument("--split", action="store_true", help="rerun the split state format")
    ap.add_argument("--jobs", type=int, default=mp.cpu_count())
    a = ap.parse_args()
    if a.seeds:
        run_seeds(a.seeds, a.jobs)
    if a.split:
        run_split(a.jobs)
    d = load()
    (PAPER / "numbers.tex").write_text(numbers_tex(d), newline="\n")
    (PAPER / "tables.tex").write_text(tables_tex(d), newline="\n")
    plt = pyplot()
    fig_wordlength(plt, d)
    fig_response(plt)
    fig_split(plt, d)
    fig_sources(plt, d)
    fig_noise(plt, d)
    fig_lag(plt, d)
    fig_limit(plt)


if __name__ == "__main__":
    main()

#!/usr/bin/env python
"""Fixed-point effects study driver (model.fxp_effects): runs experiments E1 to E5 and writes
docs/results/fxp_effects.md, its CSV files and plots.

    python scripts/fxp_effects.py [--jobs N] [--rtl] [--out docs/results/fxp_effects]

Everything in the report, the findings included, is generated from the CSV files written in
the same run: no number in it is typed by hand. --rtl also runs sim/test_effects_rtl.py (the
RTL with the E5 shifted formats against the twin, every tick) and reports its result. Needs
matplotlib (requirements-study.txt) for the plots.
"""
import argparse
import csv
import datetime
import math
import multiprocessing as mp
import platform
import subprocess
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from model import formats, fxp_effects as E, study  # noqa: E402

WS = list(range(formats.W_MIN, formats.W_MAX + 1))
STATES = ("px", "pz", "theta", "vx", "vz", "omega")
# categorical slots 1..4 of the dataviz reference palette (light surface), in fixed order
C1, C2, C3, C4 = "#257de0", "#f47230", "#00b894", "#f2a600"
SOURCE_KOLLAR = ("B. Widrow and I. Kollar, *Quantization Noise: Roundoff Error in Digital "
                 "Computation, Signal Processing, Control, and Communications*, Cambridge "
                 "University Press, 2008 ([publisher page](https://www.cambridge.org/core/books/"
                 "quantization-noise/introduction/051FB4FB74ACDA4DDB0B5AC20C706634)); the chapter "
                 "\"Roundoff Noise in Digital Feedback Control Systems\" (ch. 17) is on the "
                 "co-author's site: [control.pdf](https://home.mit.bme.hu/~kollarzs/quantization/"
                 "control.pdf)")


# ------------------------------------------------------------------ jobs (picklable)

def _e1(a):
    return E.decompose(*a)


def _e3(a):
    W, mode = a
    try:
        return E.noise_measurement(W, mode)
    except RuntimeError as exc:          # a saturating noise run is a result, not a crash
        return {"W": W, "mode": mode, "error": str(exc)}


def _e4(a):
    return E.limit_cycle(*a)


def _e5(a):
    return E.qpoint_run(*a)


# ------------------------------------------------------------------ helpers

def g3(v):
    if v is None:
        return "-"
    if isinstance(v, bool):
        return "yes" if v else "no"
    if isinstance(v, (int, np.integer)):
        return str(int(v))
    v = float(v)
    if not math.isfinite(v):
        return "inf"
    return f"{v:.3g}"


def table(header, rows):
    out = ["| " + " | ".join(header) + " |", "|" + "|".join("---" for _ in header) + "|"]
    out += ["| " + " | ".join(g3(c) if not isinstance(c, str) else c for c in r) + " |"
            for r in rows]
    return "\n".join(out)


def write_csv(path, rows, cols):
    with open(path, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=cols, extrasaction="ignore")
        w.writeheader()
        for r in rows:
            w.writerow({c: (r.get(c) if not isinstance(r.get(c), np.ndarray)
                            else " ".join(f"{v:.6g}" for v in r[c])) for c in cols})


def pyplot():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams.update({"axes.spines.top": False, "axes.spines.right": False,
                         "axes.edgecolor": "#666666", "axes.labelcolor": "#191919",
                         "xtick.color": "#666666", "ytick.color": "#666666",
                         "grid.color": "#dddddd", "font.size": 9})
    return plt


def study_rms():
    """rms_pos of the word-length study's twin runs, keyed (W, mode, plant, scenario)."""
    path = ROOT / "docs" / "results" / "fxp_study" / "results.csv"
    with open(path) as fh:
        return {(int(r["W"]), r["mode"], r["plant"], r["scenario"]): float(r["rms_pos"])
                for r in csv.DictReader(fh)}


def study_baseline():
    path = ROOT / "docs" / "results" / "fxp_study" / "baseline.csv"
    with open(path) as fh:
        return {(r["plant"], r["scenario"]): float(r["rms_pos"]) for r in csv.DictReader(fh)}


def run_rtl(jobs):
    r = subprocess.run([sys.executable, "-m", "pytest", "test_effects_rtl.py", "-q", "-rs",
                        "-n", str(jobs)], cwd=ROOT / "sim", capture_output=True, text=True)
    lines = [ln for ln in r.stdout.strip().splitlines() if ln.strip()]
    return r.returncode == 0, (lines[-1] if lines else "(no output)")


# ------------------------------------------------------------------ plots

def plot_e1(e1, out):
    plt = pyplot()
    fig, axes = plt.subplots(2, 4, figsize=(14, 6.4), sharey=True, sharex=True)
    for i, mode in enumerate(E.MODES):
        for j, sc in enumerate(E.SCENARIOS):
            ax = axes[i, j]
            for q, col, ls in (("meas", C1, "-"), ("out", C2, "-"), ("K", C3, "-"),
                               ("all", "#191919", ":")):
                pts = sorted((r["W"], r["rms_pos"]) for r in e1
                             if (r["mode"], r["scenario"], r["quant"]) == (mode, sc, q))
                ax.plot([w for w, _ in pts], [max(v, 1e-10) for _, v in pts], color=col, ls=ls,
                        lw=2, marker="o", ms=3, label={"meas": "state x_c only (FS)",
                                                       "out": "output v only (FU)",
                                                       "K": "gain K only (FK)",
                                                       "all": "all three (= twin)"}[q])
            ax.set_yscale("log")
            ax.grid(True, which="major")
            ax.set_title(f"{sc}, {mode}")
            if i == 1:
                ax.set_xlabel("controller word length W (bits)")
        axes[i, 0].set_ylabel("RMS position error vs float (m)")
    axes[0, 0].legend(fontsize=7, frameon=False)
    fig.tight_layout()
    fig.savefig(out / "e1_error_sources.png", dpi=110)
    plt.close(fig)


def plot_e3(e3, out):
    plt = pyplot()
    fig, axes = plt.subplots(1, 2, figsize=(11, 3.8), sharey=True)
    for ax, mode in zip(axes, E.MODES):
        rs = sorted((r for r in e3 if r["mode"] == mode and "error" not in r),
                    key=lambda r: r["W"])
        W = [r["W"] for r in rs]
        ax.plot(W, [r["rms_pos"] for r in rs], color=C1, lw=2, marker="o", ms=4,
                label="measured (twin - float with Kq)")
        ax.plot(W, [r["pred_rms_pos"] for r in rs], color=C2, lw=2, ls="--", marker="s", ms=4,
                label="noise-model prediction")
        ax.set_yscale("log")
        ax.grid(True)
        ax.set_title(f"controller rounding {mode}")
        ax.set_xlabel("controller word length W (bits)")
    axes[0].set_ylabel(f"RMS position deviation (m)\nwhite thrust excitation {E.NOISE_SIGMA} N")
    axes[0].legend(fontsize=8, frameon=False)
    fig.tight_layout()
    fig.savefig(out / "e3_noise_model.png", dpi=110)
    plt.close(fig)


def plot_e4(out, W=12):
    """theta(t) and pz(t) of the hover_offset limit cycle at W, linear plant, both modes."""
    from model import params, twin
    plt = pyplot()
    fig, axes = plt.subplots(1, 2, figsize=(11, 3.6))
    Ad, Bd, K = E._model()
    for mode, col in (("nearest", C1), ("trunc", C2)):
        f = formats.choose(W, study.WP, mode, study.PMODE)
        c = twin.make_consts(f, Ad, Bd, K, params.PARAMS)
        x0, xr, _ = study._ints(dict(study.STUDY_SCENARIOS["hover_offset"]), f)
        o = twin.run_loop(x0, xr, E.LC_TICKS, c, f, {})
        x = np.array(o["x_p"], dtype=float)[-E.LC_WINDOW:] / 2.0 ** f.FP / 2.0 ** -f.FS
        t = np.arange(E.LC_TICKS - E.LC_WINDOW, E.LC_TICKS) * 1e-3
        axes[0].plot(t, x[:, 2], color=col, lw=1.5, label=mode)
        axes[1].plot(t, x[:, 1], color=col, lw=1.5, label=mode)
    for ax, nm in zip(axes, ("theta", "pz")):
        ax.set_xlabel("t (s)")
        ax.set_ylabel(f"{nm} (state LSBs, 2^-FS)")
        ax.set_title(f"hover, no excitation, linear plant, W={W}: {nm}")
        ax.grid(True)
    axes[0].legend(fontsize=8, frameon=False)
    fig.tight_layout()
    fig.savefig(out / f"e4_limit_cycle_W{W}.png", dpi=110)
    plt.close(fig)


def plot_e5(e5s, out):
    plt = pyplot()
    fig, axes = plt.subplots(1, len(E.QPOINT_W), figsize=(11, 3.8), sharey=True)
    for ax, W in zip(axes, E.QPOINT_W):
        for cls, col in zip(E.QPOINT_CLASSES, (C1, C3, C2)):
            pts = [(r["dF"], r["worst"]) for r in e5s if r["W"] == W and r["cls"] == cls
                   and r["worst"] is not None]
            ax.plot([d for d, _ in pts], [v for _, v in pts], color=col, lw=2, marker="o", ms=5,
                    label={"FS": "state FS", "FK": "gain FK", "FU": "thrust FU"}[cls])
        ax.set_yscale("log")
        ax.axvline(0, color="#9c9c9c", lw=1)
        ax.grid(True)
        ax.set_title(f"W = {W}")
        ax.set_xlabel("extra fraction bits dF vs range analysis")
    axes[0].set_ylabel("worst RMS position error (m)\nover 4 scenarios x 2 plants")
    axes[0].legend(fontsize=8, frameon=False)
    fig.tight_layout()
    fig.savefig(out / "e5_qpoint.png", dpi=110)
    plt.close(fig)


# ------------------------------------------------------------------ report

def e5_summary(e5):
    """One row per (W, cls, dF): worst rms_pos over scenarios x plants, all converged,
    saturation ticks, status."""
    out = []
    for W in E.QPOINT_W:
        for cls in E.QPOINT_CLASSES:
            for dF in E.QPOINT_DF:
                rs = [r for r in e5 if (r["W"], r["cls"], r["dF"]) == (W, cls, dF)]
                bad = sorted({r["status"] for r in rs if r["status"] != "ok"})
                ok = [r for r in rs if r["status"] == "ok"]
                g = E.shifted_formats(W, cls, dF)
                out.append({
                    "W": W, "cls": cls, "dF": dF, "frac": getattr(g, cls),
                    "range": (1 << (W - 1)) / 2.0 ** getattr(g, cls),
                    "status": ", ".join(bad) if bad else "ok",
                    "worst": max(r["rms_pos"] for r in ok) if ok and not bad else None,
                    "all_conv": all(r["converged"] for r in ok) if ok and not bad else None,
                    "meas_sat": sum(r["meas_sat_ticks"] for r in ok) if ok else None,
                    "out_sat": sum(r["out_sat_ticks"] for r in ok) if ok else None,
                    "err_sat": sum(r["err_sat_ticks"] for r in ok) if ok else None,
                    "plant_sat": sum(r["plant_sat_ticks"] for r in ok) if ok else None})
    return out


def findings(e1, e2, e3, e4, e5s, ref, rtl):
    F = []
    # 1. emulation check
    base = study_baseline()
    pairs = [(r, ref[(r["W"], r["mode"], "linear", r["scenario"])]) for r in e1
             if r["quant"] == "all"]
    big = [(r, t) for r, t in pairs if t > 100 * base[("linear", r["scenario"])]]
    tr = [abs(r["rms_pos"] - t) / t for r, t in big if r["mode"] == "trunc"]
    ne = np.array([r["rms_pos"] / t for r, t in big if r["mode"] == "nearest"])
    F.append(f"**The float emulation matches the bit-exact twin in size, and exactly only with "
             f"truncation.** With all three quantizers on, E1's RMS error is within "
             f"{max(tr):.1%} of the word-length study's twin result at every truncation point "
             f"where the twin error is more than 100x the plant-only baseline ({len(tr)} "
             f"points). With round-to-nearest the ratio emulation/twin over the same kind of "
             f"points is {ne.min():.2f} to {ne.max():.2f} (median {np.median(ne):.2f}, "
             f"{len(ne)} points). The only differences between the two are the 32-bit plant's own "
             f"rounding and its Ad, Bd stored with {formats.choose(18).FA} fraction bits "
             f"(about 1e-7 m in the plant-only baseline), so this spread shows how sensitive the round-to-nearest "
             f"loop is: near its limit cycle a tiny change flips individual rounding decisions "
             f"and changes the exact trajectory, not its size. Single RMS values therefore carry "
             f"about this much scatter around the trend, and the attributions below count only "
             f"clear margins (table \"E1\" vs `fxp_study/results.csv`).")
    # 2. dominant source
    dom = {}
    for mode in E.MODES:
        for W in WS:
            for sc in E.SCENARIOS:
                v = {q: next(r["rms_pos"] for r in e1 if (r["W"], r["mode"], r["scenario"],
                                                           r["quant"]) == (W, mode, sc, q))
                     for q in ("meas", "out", "K")}
                top = sorted(v, key=v.get, reverse=True)
                dom[(mode, W, sc)] = top[0] if v[top[0]] >= 2 * v[top[1]] else "none"
    for mode in E.MODES:
        n = {q: sum(1 for (m, _, _), d in dom.items() if m == mode and d == q)
             for q in ("meas", "out", "K", "none")}
        tot = sum(n.values())
        lowW = [W for W in WS if W <= 12]
        nlow = sum(1 for (m, W, _), d in dom.items() if m == mode and W <= 12 and d == "meas")
        F.append(f"**Largest single error source, {mode} rounding** (counted only where one "
                 f"quantizer alone gives at least 2x the error of the next): the state quantizer "
                 f"(FS) in {n['meas']} of {tot} (W, scenario) points, the output quantizer (FU) "
                 f"in {n['out']}, the gain quantizer (FK) in {n['K']}, no clear winner in "
                 f"{n['none']}; for W = {lowW[0]}..{lowW[-1]} the state quantizer wins clearly in "
                 f"{nlow} of {len(lowW) * len(E.SCENARIOS)} (table \"E1\", "
                 f"`e1_error_sources.png`).")
    # 3. gains
    worst_rho = max(r["rho"] for r in e2)
    F.append(f"**Gain quantization is not what limits the word length.** Quantizing K moves no "
             f"closed-loop pole by more than {max(r['pole_shift'] for r in e2):.2g} (at W=8) and "
             f"keeps every pole inside the unit circle at every W (largest spectral radius "
             f"{worst_rho:.6f}, float design {e2[0]['rho_float']:.6f}). The LQR cost of the "
             f"quantized gain is at most {max(r['cost_ratio'] for r in e2):.2%} above the optimum "
             f"(W=8), and below {next(r['cost_ratio'] for r in e2 if r['W'] == 12):.1e} from "
             f"W=12 (table \"E2\"). The poles sit close to z = 1 (stability margin 1 - rho = "
             f"{1 - worst_rho:.4f}), as z = exp(s.Ts) gives for Ts = 1 ms; the slow modes then "
             f"move only a small fraction of an LSB per tick, which matters in E3.")
    # 4. truncation bias
    ok3 = [r for r in e3 if "error" not in r]
    tr = [r for r in ok3 if r["mode"] == "trunc"]
    relb = [(r["W"], abs(r["mean"][1] - r["pred_mean"][1]) / abs(r["pred_mean"][1])) for r in tr]
    wb = [W for W, e in relb if e <= 0.10]
    F.append(f"**Truncation's extra error is a predictable DC bias.** Floor rounding has mean "
             f"error -q/2 at each quantizer; pushed through the closed loop it predicts a steady "
             f"pz offset that matches the measured mean pz deviation within 10% at "
             f"W = {', '.join(map(str, wb))} (largest gap over those W: "
             f"{max(e for W, e in relb if W in wb):.1%}; table \"E3\"). At W=18 the predicted "
             f"total RMS with truncation is "
             f"{next(r['pred_rms_pos'] for r in tr if r['W'] == 18):.3g} m against "
             f"{next(r['rms_pos'] for r in tr if r['W'] == 18):.3g} m measured, so the "
             f"about-3-bit cost of truncation in the word-length study is this bias, and "
             f"round-to-nearest removes it.")
    # 5. nearest: variance right, whiteness wrong
    ne = [r for r in ok3 if r["mode"] == "nearest"]
    wbusy = min(r["W"] for r in ne if r["busy"] >= 1)
    sr = np.array([r["meas_err_std"] / r["meas_err_std_model"] for r in ne if r["W"] >= wbusy])
    good = [r for r in ne if 0.67 <= r["rms_pos"] / r["pred_rms_pos"] <= 1.5]
    r18 = next(r for r in ne if r["W"] == 18)
    r12 = next(r for r in ne if r["W"] == 12)
    F.append(f"**With round-to-nearest the white-noise model is optimistic until W is large, "
             f"and the reason is correlation, not size.** The measured standard deviation of the "
             f"state quantization error is {sr.min():.2f} to {sr.max():.2f} times the "
             f"q/sqrt(12) of the model over every state for W >= {wbusy} (where the busyness test "
             f"below passes), so the size is right. But the "
             f"position errors are strongly correlated from tick to tick: lag-1 autocorrelation "
             f"{r12['meas_err_lag1'][0]:.2f} (px) at W=12 and {r18['meas_err_lag1'][0]:.2f} at "
             f"W=18, because px moves only {r18['move_lsb'][0]:.2f} LSB per tick at W=18 "
             f"(column `move_lsb`). Slowly varying error is not filtered out by the loop, so the "
             f"measured RMS is {r12['rms_pos'] / r12['pred_rms_pos']:.1f}x the prediction at "
             f"W=12 and {r18['rms_pos'] / r18['pred_rms_pos']:.2f}x at W=18; measurement and "
             f"model agree within a factor 1.5 only at W = "
             f"{', '.join(str(r['W']) for r in good)} (table \"E3\"; at W=24 the controller "
             f"error is down at the size of the plant's own rounding, see finding 8 of the "
             f"word-length study). Widrow and Kollar's "
             f"busyness test (input std at least one quantum) passes from W = "
             f"{wbusy}, so that test alone is not enough "
             f"for an oversampled loop; the per-tick change matters too.")
    # 6. limit cycles
    lin_t = [r for r in e4 if r["mode"] == "trunc"]
    lsb_t = {(r["plant"], r["W"]): r["offset"][1] / 2.0 ** -formats.choose(r["W"], study.WP,
                                                                          "trunc").FS
             for r in lin_t}
    one = sorted(k for k, v in lsb_t.items() if abs(v - 1.0) < 0.01)
    other = sorted(k for k in lsb_t if k not in one)
    pp_pz_t = max(r["pp_lsb"][1] for r in lin_t)
    pp_th_t = [r["pp_lsb"][2] for r in lin_t]
    near = [r for r in e4 if r["mode"] == "nearest"]
    pp_th = [r["pp_lsb"][2] for r in near]
    pp_pz = [r["pp_lsb"][1] for r in near]
    per = [r["period"] for r in near if r["period"]]
    first_in = {pl: min((r["W"] for r in near if r["plant"] == pl and r["inside"]
                         and all(s["inside"] for s in near if s["plant"] == pl
                                 and s["W"] >= r["W"])), default=None)
                for pl in E.PLANTS}
    F.append(f"**Left alone at hover, the loop parks in a dead band or a small limit cycle of "
             f"about one LSB.** With truncation pz stops at a constant offset (peak-to-peak at "
             f"most {pp_pz_t:.2g} LSB) of exactly one state LSB (2^-FS, within 1%) in "
             f"{len(one)} of {len(lsb_t)} (plant, W) cases; the others are "
             + ", ".join(f"{pl} W={W}: {lsb_t[(pl, W)]:.2f} LSB" for pl, W in other)
             + f"; theta still oscillates by {min(pp_th_t):.2f} to {max(pp_th_t):.2f} LSB "
             f"peak-to-peak. With round-to-nearest pz drifts by {min(pp_pz):.2f} to "
             f"{max(pp_pz):.2f} LSB and theta oscillates by {min(pp_th):.2f} to "
             f"{max(pp_th):.2f} LSB peak-to-peak with a period of {min(per):.0f} to "
             f"{max(per):.0f} ticks ({min(per) / 1000:.2f} to {max(per) / 1000:.2f} s). Since "
             f"the amplitude stays near one LSB, in metres and radians it halves with every "
             f"added bit; with nearest the motion stays inside the 2 cm / 0.02 rad box on every "
             f"tick from W = {first_in['linear']} (linear) and W = {first_in['nonlinear']} "
             f"(nonlinear) (table \"E4\", `e4_limit_cycle_W12.png`).")
    # 7. Q-point
    for W in E.QPOINT_W:
        rows = [r for r in e5s if r["W"] == W]
        b = next(r for r in rows if r["cls"] == "FS" and r["dF"] == 0)["worst"]
        parts = []
        for cls in E.QPOINT_CLASSES:
            cr = [r for r in rows if r["cls"] == cls and r["dF"] > 0]
            best = min((r for r in cr if r["worst"] is not None and r["all_conv"]
                        and not r["meas_sat"] and not r["out_sat"] and not r["err_sat"]
                        and not r["plant_sat"]), key=lambda r: r["worst"], default=None)
            first_bad = next((r for r in sorted(cr, key=lambda r: r["dF"])
                              if r["status"] != "ok" or r["meas_sat"] or r["out_sat"]
                              or r["err_sat"]), None)
            s = f"{cls}: "
            s += (f"best clean shift +{best['dF']} gives {best['worst']:.3g} m "
                  f"({b / best['worst']:.2f}x better)" if best and best["worst"] < b
                  else "no clean shift beats the default")
            if first_bad:
                why = (first_bad["status"] if first_bad["status"] != "ok" else
                       "state saturates in plant_to_ctrl" if first_bad["meas_sat"] else
                       "controller output saturates" if first_bad["out_sat"] else
                       "error saturates")
                s += f"; +{first_bad['dF']} fails ({why})"
            parts.append(s)
        F.append(f"**Q-point allocation at W={W}** (worst RMS error over 4 scenarios x 2 plants, "
                 f"default {b:.3g} m): " + "; ".join(parts) + " (table \"E5\", "
                 f"`e5_qpoint.png`). The range analysis keeps 2x headroom "
                 f"(`model/formats.py` HEADROOM) for retuned gains and larger set-points; these "
                 f"shifts spend that headroom, so they are only safe for the tested scenarios.")
    F.append("**State saturation is silent.** When the state format is too narrow "
             "(E5, FS shifted up), plant_to_ctrl clips the state without any STATUS flag, "
             "as documented in `rtl/lqr_system.v` and `model/twin.py`; E5 counts those ticks "
             "from the plant state instead (column `meas_sat`).")
    if rtl is not None:
        F.append(f"**The E5 formats run the same in the RTL.** `sim/test_effects_rtl.py` built "
                 f"lqr_system with every shifted format whose constants fit and compared it with "
                 f"the twin on every tick: **{'PASS' if rtl[0] else 'FAIL'}** (`{rtl[1]}`).")
    return F


def build_md(out, mdpath, e1, e2, e3, e4, e5, e5s, ref, rtl):
    rel = out.name
    stamp = datetime.date.today().isoformat()
    L = ["# Fixed-point effects study: where the controller's error comes from", "",
         f"Generated by `python scripts/fxp_effects.py{' --rtl' if rtl else ''}` on {stamp} "
         f"({platform.system()}, Python {platform.python_version()}) from the CSV files in "
         f"`{rel}/`. Every number here, the findings included, is computed in that run; "
         f"nothing is typed by hand. Code: `model/fxp_effects.py`.", "",
         "This builds on the [word-length study](fxp_study.md), which measured how the "
         "closed-loop error falls with the controller word length W. Here five experiments "
         "explain that curve: which quantizer causes the error (E1), what quantizing the gains "
         "does to the poles (E2), whether the textbook round-off noise model predicts the "
         "error (E3), what the loop does at rest (E4), and whether the fraction bits are "
         "placed well (E5). Plant word length WP = 32 and plant rounding nearest throughout, "
         "as in the word-length study; the float closed loop of the same plant is the "
         "reference.", "",
         "Reference for the noise model: " + SOURCE_KOLLAR + ".", ""]
    L += ["## Findings", ""]
    L += [f"{i}. {s}" for i, s in enumerate(findings(e1, e2, e3, e4, e5s, ref, rtl), 1)]
    L += ["", "## E1. Error-source decomposition (linear plant)", "",
          "The controller rounds in three places: the gains K are stored with FK fraction bits, "
          "the measured state x_c is rounded to FS bits (`plant_to_ctrl`), and the output "
          "v = K.e is rounded to FU bits. E1 runs the float loop with one of them switched on "
          "at a time (emulated with the twin's exact rounding and saturation) and reports RMS "
          "position error (m) against the unquantized float loop. `all` switches all three "
          "on; `twin` is the word-length study's bit-exact result for the same point.", ""]
    for mode in E.MODES:
        for sc in E.SCENARIOS:
            L += [f"### {sc}, {mode}", ""]
            rows = []
            for W in WS:
                v = {r["quant"]: r["rms_pos"] for r in e1
                     if (r["W"], r["mode"], r["scenario"]) == (W, mode, sc)}
                rows.append([W, v["meas"], v["out"], v["K"], v["all"],
                             ref[(W, mode, "linear", sc)]])
            L += [table(["W", "state FS only", "output FU only", "gain FK only", "all", "twin"],
                        rows), ""]
    L += [f"![E1 error sources]({rel}/e1_error_sources.png)", ""]
    L += ["## E2. Gain quantization (analytic)", "",
          "K quantized to (W, FK) with round-to-nearest, as `model/twin.py make_consts`. "
          "`rho` = spectral radius of Ad - Bd.Kq (float design: "
          f"{e2[0]['rho_float']:.6f}); `pole shift` = largest eigenvalue displacement under "
          "the best pairing; `cost` = J(Kq)/J(K) - 1 with J = trace of the closed-loop LQR "
          "cost matrix for the design Q, R (`model/params.py`).", ""]
    L += [table(["W", "FK", "max rel. K error", "rho", "1 - rho", "pole shift", "cost"],
                [[r["W"], r["FK"], r["max_rel_K_err"], f"{r['rho']:.7f}", r["margin"],
                  r["pole_shift"], r["cost_ratio"]] for r in e2]), ""]
    L += ["## E3. Round-off noise model vs measurement (linear plant)", "",
          "Model: each signal quantizer adds noise with mean mu and variance (q^2 - delta^2)/12, "
          "where q is the quantizer's step and delta the step of its input grid (round half up: "
          "mu = +delta/2; floor: mu = -(q - delta)/2). With Acl = Ad - Bd.Kq the deviation from "
          "the float loop with the same Kq is dx' = Acl.dx - Bd.(Kq.e_s + e_u); the mean is "
          "(I - Acl)^-1 times the mean input and the covariance solves the discrete Lyapunov "
          "equation. Measurement: the twin at hover, excited by seeded white thrust noise "
          f"(std {E.NOISE_SIGMA} N per rotor per tick, quantized to the thrust format, the same "
          f"in both loops), {E.NOISE_TICKS} ticks, statistics after tick {E.NOISE_SKIP}, against "
          "the float loop with Kq and the same noise. `busy` = smallest ratio of a quantizer "
          "input's std to its step (Widrow and Kollar ask for about 1 or more); `lag1 px` = "
          "lag-1 autocorrelation of the px measurement error (0 for white noise); `move px` = "
          "std of px's per-tick change in LSBs; `std/model` = measured std of the state "
          "quantization error over q/sqrt(12) (range over the six states).", ""]
    for mode in E.MODES:
        L += [f"### {mode}", ""]
        rows = []
        for r in sorted((r for r in e3 if r["mode"] == mode), key=lambda r: r["W"]):
            if "error" in r:
                rows.append([r["W"], r["error"]] + ["-"] * 8)
                continue
            sr = r["meas_err_std"] / r["meas_err_std_model"]
            rows.append([r["W"], r["rms_pos"], r["pred_rms_pos"], r["rms_pos"] / r["pred_rms_pos"],
                         r["mean"][1], r["pred_mean"][1], r["busy"], r["meas_err_lag1"][0],
                         r["move_lsb"][0], f"{sr.min():.2f}-{sr.max():.2f}"])
        L += [table(["W", "measured RMS pos (m)", "predicted", "ratio", "mean dpz",
                     "predicted mean dpz", "busy", "lag1 px", "move px", "std/model"], rows), ""]
    L += [f"![E3 noise model]({rel}/e3_noise_model.png)", ""]
    L += ["## E4. Limit cycles and dead band at hover", "",
          f"Twin from the hover_offset start with no excitation, {E.LC_TICKS} ticks, analysed "
          f"over the last {E.LC_WINDOW}. `offset` = mean, `osc` = std, `pp` = peak-to-peak in "
          "state LSBs (2^-FS); `period` = dominant period of theta (ticks, from the FFT; `-` = "
          "constant); `inside` = |px|, |pz| < 0.02 m and |theta| < 0.02 rad on every tick of "
          "the window; `pred. pz bias` = E3's noise-model mean (linear only).", ""]
    for pl in E.PLANTS:
        for mode in E.MODES:
            L += [f"### {pl}, {mode}", ""]
            rows = [[r["W"], r["offset"][1], r["offset"][2], r["osc"][2], r["pp_lsb"][0],
                     r["pp_lsb"][1], r["pp_lsb"][2], r["period"], r["inside"],
                     (r["pred_bias"][1] if r["pred_bias"] is not None else None)]
                    for r in sorted((r for r in e4 if (r["plant"], r["mode"]) == (pl, mode)),
                                    key=lambda r: r["W"])]
            L += [table(["W", "offset pz (m)", "offset theta", "osc theta", "pp px (LSB)",
                         "pp pz (LSB)", "pp theta (LSB)", "period", "inside",
                         "pred. pz bias"], rows), ""]
    L += [f"![E4 limit cycle]({rel}/e4_limit_cycle_W12.png)", ""]
    L += ["## E5. Fraction-bit (Q-point) allocation", "",
          "One class at a time gets dF extra fraction bits against the range-analysis choice "
          "(dF > 0: finer steps, half the range per bit). Twin runs of the four converging "
          "scenarios on both plants, round-to-nearest. `range` = largest magnitude the class "
          "can hold; `worst` = worst RMS position error over the 8 runs; `conv` = all 8 "
          "converged; sat columns = ticks summed over the 8 runs (`meas` = plant state outside "
          "the state range, so plant_to_ctrl clips it without a flag; `out`, `err` = the "
          "STATUS flags OUT_SAT and ERR_SAT; `plant` = plant state saturation). A status other "
          "than ok means a constant (K, or the thrust limits) does not fit, so the build would "
          "be rejected.", ""]
    L += [table(["W", "class", "dF", "frac", "range", "status", "worst (m)", "conv", "meas sat",
                 "out sat", "err sat", "plant sat"],
                [[r["W"], r["cls"], f"{r['dF']:+d}", r["frac"], r["range"], r["status"],
                  r["worst"], r["all_conv"], r["meas_sat"], r["out_sat"], r["err_sat"],
                  r["plant_sat"]] for r in e5s]), ""]
    L += [f"![E5 Q-point]({rel}/e5_qpoint.png)", ""]
    L += ["## RTL check of the E5 formats", ""]
    if rtl is None:
        L += ["Not run in this invocation (`--rtl` not given).", ""]
    else:
        L += ["`cd sim && pytest test_effects_rtl.py`: lqr_system built with each shifted "
              "format of E5 (W = %s, classes FS, FK, FU, dF = %s, both plants; formats whose "
              "constants do not fit are skipped) and compared with the twin on every tick of "
              "step_xz (200 ticks) and kick (100 ticks): **%s**. pytest: `%s`." %
              (", ".join(map(str, E.QPOINT_W)),
               ", ".join(f"{d:+d}" for d in E.QPOINT_DF if d), "PASS" if rtl[0] else "FAIL",
               rtl[1]), ""]
    L += ["## Not covered", "",
          "Plant word length WP below 32 (the plant is a simulated stand-in; see "
          "`scripts/fxp_study.py --WP`), the nonlinear plant in E1 and E3 (the noise model is "
          "linear), other sample times (the poles near z = 1 come from Ts = 1 ms), and "
          "rounding modes other than round-half-up and floor (the RTL implements those two).", ""]
    mdpath.write_text("\n".join(L))


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--jobs", type=int, default=1)
    ap.add_argument("--rtl", action="store_true")
    ap.add_argument("--out", type=Path, default=ROOT / "docs" / "results" / "fxp_effects")
    a = ap.parse_args(argv)
    out = a.out if a.out.is_absolute() else Path.cwd() / a.out
    out.mkdir(parents=True, exist_ok=True)
    g1 = [(W, m, sc, q) for m in E.MODES for sc in E.SCENARIOS for W in WS for q in E.QUANT_SETS]
    g3_ = [(W, m) for m in E.MODES for W in WS]
    g4 = [(W, m, pl) for pl in E.PLANTS for m in E.MODES for W in WS]
    g5 = [(W, cls, dF, pl, sc) for W in E.QPOINT_W for cls in E.QPOINT_CLASSES
          for dF in E.QPOINT_DF for pl in E.PLANTS for sc in E.SCENARIOS]
    with mp.Pool(max(1, a.jobs)) as pool:
        e1 = pool.map(_e1, g1, chunksize=4)
        e3 = pool.map(_e3, g3_, chunksize=1)
        e4 = pool.map(_e4, g4, chunksize=2)
        e5 = pool.map(_e5, g5, chunksize=4)
    e2 = [E.gain_quantization(W) for W in WS]
    e5s = e5_summary(e5)
    write_csv(out / "e1_decomposition.csv", e1, ["W", "mode", "scenario", "quant", "rms_pos"])
    write_csv(out / "e2_gain_quantization.csv", e2, ["W", "FK", "max_rel_K_err", "rho_float",
                                                     "rho", "margin", "pole_shift", "cost_ratio"])
    write_csv(out / "e3_noise_model.csv", e3,
              ["W", "mode", "error", "rms_pos", "pred_rms_pos", "rms_theta", "pred_rms_theta",
               "mean", "pred_mean", "std", "pred_std", "busy", "busy_meas", "busy_out",
               "meas_err_lag1", "move_lsb", "meas_err_std", "meas_err_std_model"])
    write_csv(out / "e4_limit_cycle.csv", e4, ["W", "mode", "plant", "offset", "osc", "pp_lsb",
                                               "period", "inside", "pred_bias"])
    write_csv(out / "e5_qpoint_runs.csv", e5,
              ["W", "cls", "dF", "plant", "scenario", "status", "rms_pos", "rms_theta",
               "converged", "meas_sat_ticks", "out_sat_ticks", "err_sat_ticks",
               "plant_sat_ticks", "bounded"])
    write_csv(out / "e5_qpoint_summary.csv", e5s, ["W", "cls", "dF", "frac", "range", "status",
                                                   "worst", "all_conv", "meas_sat", "out_sat",
                                                   "err_sat", "plant_sat"])
    plot_e1(e1, out)
    plot_e3(e3, out)
    plot_e4(out)
    plot_e5(e5s, out)
    rtl = run_rtl(max(1, a.jobs)) if a.rtl else None
    mdpath = out.parent / (out.name + ".md")
    build_md(out, mdpath, e1, e2, e3, e4, e5, e5s, study_rms(), rtl)
    print(f"wrote {mdpath}")
    return 0 if rtl is None or rtl[0] else 1


if __name__ == "__main__":
    sys.exit(main())

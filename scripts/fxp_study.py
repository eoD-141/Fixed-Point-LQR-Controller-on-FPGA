#!/usr/bin/env python
"""Controller word-length study driver (model.study).

    python scripts/fxp_study.py [--W 8 ... 24] [--modes nearest trunc] [--plants linear nonlinear]
                                [--WP 32 ...] [--pmode nearest trunc] [--jobs N] [--rtl]
                                --out docs/results/fxp_study

Every plant setting (WP, pmode) is a separate sweep with its own output folder, so settings
never overwrite each other: the default setting (WP = 32, plant rounding nearest) writes
<out>/ and <out>.md as before; any other writes <out>_WP<WP>_plant-<pmode>/ and
<out>_WP<WP>_plant-<pmode>.md. Inside a folder: results.csv, baseline.csv and *.png; the .md
holds the tables (the findings text is maintained by hand between the FINDINGS markers and is
preserved on re-runs). W values above WP - 2 are skipped for that setting (the plant must be
at least 2 bits wider than the controller). Needs matplotlib (requirements-study.txt) for the
plots.
"""
import argparse
import csv
import multiprocessing as mp
import os
import re
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from model import formats, study  # noqa: E402

COLUMNS = ["W", "mode", "plant", "scenario", "rms_pos", "rms_theta", "max_pos", "max_theta",
           "ss_rms_theta", "converged", "float_converged", "float_max_abs", "flags",
           "plant_sat_ticks", "bounded", "ff_only_pz_offset", "ff_only_converged"]
BASE_COLUMNS = ["plant", "scenario", "rms_pos", "rms_theta", "max_pos", "max_theta",
                "ss_rms_theta", "converged", "float_converged", "float_max_abs", "plant_sat_ticks", "bounded"]
F_BEGIN, F_END = "<!-- FINDINGS-BEGIN -->", "<!-- FINDINGS-END -->"


def _job(args):
    return study.run_one(*args)


def _base_job(args):
    return study.plant_only_baseline(*args)


def setting_out(out: Path, wp: int, pmode: str) -> Path:
    """Output folder of one plant setting (see the module docstring)."""
    if (wp, pmode) == (study.WP, study.PMODE):
        return out
    return out.parent / f"{out.name}_WP{wp}_plant-{pmode}"


def _fmt(v):
    if isinstance(v, bool):
        return "yes" if v else "no"
    if isinstance(v, float):
        return "inf" if v == float("inf") else f"{v:.3g}"
    return str(v)


def _table(header, rows):
    out = ["| " + " | ".join(header) + " |", "|" + "|".join("---" for _ in header) + "|"]
    out += ["| " + " | ".join(_fmt(c) for c in r) + " |" for r in rows]
    return "\n".join(out)


def min_converging(rows, plant, mode, scenario):
    """(lowest W from which every larger tested W converges, lowest single W that converged)."""
    pts = sorted((r["W"], r["converged"]) for r in rows
                 if (r["plant"], r["mode"], r["scenario"]) == (plant, mode, scenario))
    stable = None
    for W, ok in reversed(pts):
        if not ok:
            break
        stable = W
    first = next((W for W, ok in pts if ok), None)
    return stable, first


def float_diverged_pairs(rows):
    """{(plant, scenario): float_max_abs} for pairs whose float reference does not converge."""
    return {(r["plant"], r["scenario"]): r["float_max_abs"] for r in rows
            if not r["float_converged"]}


def always_plant_sat(rows, plant, scenario):
    """True if plant_sat_ticks > 0 at every tested W (and mode) of the pair."""
    pts = [r["plant_sat_ticks"] > 0 for r in rows
           if (r["plant"], r["scenario"]) == (plant, scenario)]
    return bool(pts) and all(pts)


def _pyplot():
    """matplotlib is imported lazily so the report logic runs without it (CI)."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    return plt


def plot_rms(rows, Ws, modes, plants, path):
    plt = _pyplot()
    scs = list(study.STUDY_SCENARIOS)
    fig, axes = plt.subplots(1, len(scs), figsize=(4 * len(scs), 3.8), sharey=True)
    for ax, sc in zip(axes, scs):
        for plant in plants:
            for mode in modes:
                pts = sorted((r["W"], r["rms_pos"]) for r in rows
                             if (r["plant"], r["mode"], r["scenario"]) == (plant, mode, sc)
                             and r["rms_pos"] != float("inf"))
                if pts:  # exact zeros are drawn at the 1e-9 floor
                    ax.plot([w for w, _ in pts], [max(v, 1e-9) for _, v in pts], marker="o",
                            ms=3, ls="-" if plant == "linear" else "--", label=f"{plant}/{mode}")
        ax.set_yscale("log")
        ax.set_title(sc)
        ax.set_xlabel("controller word length W (bits)")
        ax.grid(True, which="both", alpha=0.3)
    axes[0].set_ylabel("RMS position error vs float (m); 0 drawn at 1e-9")
    axes[0].legend(fontsize=7)
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def plot_theta(rows, plants, modes, out, wp=study.WP, pmode=study.PMODE):
    """theta(t) of large_angle, linear vs nonlinear, at W=18 and at the smallest converging W."""
    if "nearest" not in modes:
        return []
    plt = _pyplot()
    cand = [min_converging(rows, p, "nearest", "large_angle")[0] for p in plants]
    cand = [c for c in cand if c is not None]
    Wlo = max(cand) if cand else None  # smallest W at which every plotted plant converges
    made = []
    for tag, W in (("W18", 18), ("Wmin", Wlo)):
        if W is None or (tag == "Wmin" and W == 18) or W > study.max_w(wp):
            continue
        fig, ax = plt.subplots(figsize=(6, 3.6))
        for plant in plants:
            s = study.simulate(W, "nearest", plant, "large_angle", wp, pmode)
            t = [k * 1e-3 for k in range(len(s["x_fx"]))]
            ax.plot(t, s["x_fx"][:, 2], label=f"{plant} fixed")
            ax.plot(t, s["x_fl"][:, 2], ls=":", label=f"{plant} float")
        ax.set_xlabel("t (s)")
        ax.set_ylabel("theta (rad)")
        ax.set_title(f"large_angle, W={W}, nearest")
        ax.set_xlim(0, 1.0)
        ax.grid(True, alpha=0.3)
        ax.legend(fontsize=8)
        fig.tight_layout()
        path = out / f"theta_large_angle_{tag}.png"
        fig.savefig(path, dpi=110)
        plt.close(fig)
        made.append((path.name, W))
    return made


def run_rtl(jobs, wp=study.WP, pmode=study.PMODE, modes=("nearest",)):
    """sim/test_study_rtl.py for one plant setting and the given controller modes."""
    env = dict(os.environ, LQR_SWEEP="1", LQR_STUDY_WP=str(wp), LQR_STUDY_PMODE=pmode,
               LQR_STUDY_MODES=",".join(modes))
    r = subprocess.run([sys.executable, "-m", "pytest", "sim/test_study_rtl.py", "-q", "-n", str(jobs)],
                       cwd=ROOT, env=env, capture_output=True, text=True)
    tail = [ln for ln in r.stdout.strip().splitlines() if ln.strip()][-1:]
    return r.returncode == 0, (tail[0] if tail else "(no output)")


def build_md(rows, base, Ws, modes, plants, plots, rtl, out, mdpath, old_findings,
             wp=study.WP, pmode=study.PMODE):
    scs = list(study.STUDY_SCENARIOS)
    title = "# Controller word-length study (W = %d to %d bits)" % (min(Ws), max(Ws))
    if (wp, pmode) != (study.WP, study.PMODE):
        title += ", plant WP = %d, plant rounding %s" % (wp, pmode)
    L = [title, "",
         "Generated by `python scripts/fxp_study.py` from `%s/results.csv` (%d rows). "
         "Everything outside the findings section is regenerated; numbers there come only from "
         "these tables." % (out.name, len(rows)), "",
         "Setup: controller word length W swept over %s; plant word length WP=%d; plant rounding "
         "%s; controller rounding modes %s; plants %s; %d scenarios x %d ticks (Ts = 1 ms). "
         "Fixed-point runs use the bit-exact twin (`model/twin.py`, `model/twin_nl.py`) and are "
         "compared with the float closed loop of the *same* plant and discretisation. "
         "Errors are fixed minus float physical state, per tick; `rms_pos` is the RMS of "
         "hypot(dpx, dpz) in m, `rms_theta` the RMS of dtheta in rad; `ss_rms_theta` is the "
         "RMS of theta itself (not minus float) over the last %d ticks; `converged` means "
         "settled within %.2f m / %.2f rad at the end of the run (|px-ref|, |pz-ref| < %.2f m "
         "and |theta| < %.2f rad at the final tick, physical ref); it is a settling criterion, "
         "not a stability verdict, and a run that does not converge is called unstable only if "
         "`bounded` is no (plant saturation or a non-finite state). "
         "Scenario values that do not fit a format saturate instead of failing. "
         "Feed-forward note: the linear plant subtracts the hover thrust u_hover, which is "
         "the W-bit quantized feed-forward u_ff, so the quantization of u_ff cancels in the "
         "linear loop; the nonlinear plant compares the absolute thrust with gravity at plant "
         "precision, so the same quantization acts as a thrust bias there. The columns "
         "`ff_only_pz_offset` and `ff_only_converged` in results.csv give the final pz offset "
         "and converged flag of the float loop of that plant with only u_ff quantized to the "
         "W-bit thrust format, to separate this effect from the controller's fixed-point "
         "error when the two plants are compared at small W." %
         (", ".join(map(str, Ws)), wp, pmode, ", ".join(modes), ", ".join(plants), len(scs), study.N_TICKS,
          study.SS_TICKS, study.CONV_POS, study.CONV_THETA, study.CONV_POS, study.CONV_THETA), "",
         "Resource and timing (Quartus) results are not part of this study; they are in "
         "[quartus_sweep.md](quartus_sweep.md), from `scripts/quartus_sweep.py` on the "
         "owner's PC.", ""]
    L += ["## Minimum converging W", "",
          "`stable` = lowest W from which every larger tested W converges; `lowest` = lowest "
          "single tested W that converged (`-` = none).", ""]
    bad = float_diverged_pairs(rows)
    rws = []
    for p in plants:
        for m in modes:
            for sc in scs:
                if (p, sc) in bad:
                    continue
                st, fi = min_converging(rows, p, m, sc)
                rws.append([p, m, sc, st if st is not None else "-", fi if fi is not None else "-",
                            "yes" if always_plant_sat(rows, p, sc) else "no"])
    L += [_table(["plant", "mode", "scenario", "stable", "lowest", "plant sat at every W"], rws), "",
          "`plant sat at every W` = yes: the plant state exceeds its format range "
          "(sized by range analysis on the 1 m scenarios, `model/formats.py` RANGE_SCENARIOS) at "
          "every tested W (plant_sat_ticks > 0 for every W).", ""]
    L += ["## RMS error vs W", "",
          "RMS position error (m) against the float closed loop, one table per scenario "
          "(plot: `%s/rms_pos_vs_W.png`). Further metrics for every point are in results.csv." %
          out.name, ""]
    for sc in scs:
        cols = [(p, m) for p in plants for m in modes]
        cols = [(p, m) for p, m in cols if (p, sc) not in bad]
        if not cols:
            L += [f"### {sc}", "", "No plant with a converging float reference (see the "
                  "float-divergent section below).", ""]
            continue
        hdr = ["W"] + [f"{p}/{m}" for p, m in cols]
        by = {(r["W"], r["plant"], r["mode"]): r["rms_pos"] for r in rows if r["scenario"] == sc}
        L += [f"### {sc}", ""]
        sat = sorted({p for p, _ in cols if always_plant_sat(rows, p, sc)})
        if sat:
            L += ["Note: plant state exceeds the plant format range (plant_sat_ticks > 0 at "
                  "every W) for: %s." % ", ".join(sat), ""]
        L += [_table(hdr, [[W] + [by.get((W, p, m), "-") for p, m in cols] for W in Ws]), ""]
    L += ["## Float reference does not converge", "",
          "For these (plant, scenario) pairs the float closed loop of the same plant does not "
          "converge (same criterion as `converged`), so fixed-vs-float error is not meaningful "
          "and they are excluded from the tables above. Rows stay in results.csv. "
          "`float_max_abs` = max |state| of the float run over all states and ticks.", ""]
    if bad:
        L += [_table(["plant", "scenario", "float_max_abs", "plant sat at every W"],
                     [[p, sc, v, "yes" if always_plant_sat(rows, p, sc) else "no"]
                      for (p, sc), v in sorted(bad.items())]), ""]
    else:
        L += ["None in the tested grid.", ""]
    L += ["![RMS position error vs W](%s/rms_pos_vs_W.png)" % out.name, ""]
    for name, W in plots:
        L += [f"![large_angle theta, W={W}]({out.name}/{name})", ""]
    L += ["## Plant-only baseline", "",
          "Float controller driving the integer plant (WP=%d, plant rounding %s), so the "
          "quantisation of the plant alone; metrics against the float closed loop of the same "
          "plant (thrust rounded to the W=%d thrust format)." % (wp, pmode, study.baseline_w(wp)),
          ""]
    L += [_table(BASE_COLUMNS, [[b[c] for c in BASE_COLUMNS] for b in base]), ""]
    if rtl is not None:
        L += ["## RTL bit-exactness sweep", "",
              "`LQR_SWEEP=1 LQR_STUDY_WP=%d LQR_STUDY_PMODE=%s LQR_STUDY_MODES=%s pytest "
              "sim/test_study_rtl.py`: closed-loop RTL vs twin, every tick, "
              "W = %d..%d x PLANT in (0, 1), WP = %d, controller rounding %s, plant rounding "
              "%s: **%s**. pytest: `%s`." %
              (wp, pmode, ",".join(modes), formats.W_MIN, study.max_w(wp), wp, ", ".join(modes), pmode,
               "PASS" if rtl[0] else "FAIL", rtl[1]), ""]
    else:
        L += ["## RTL bit-exactness sweep", "",
              "Not run in this invocation (`--rtl` not given).", ""]
    L += [F_BEGIN, old_findings or "## Findings\n\n(none written yet)", F_END, ""]
    mdpath.write_text("\n".join(L))


def run_setting(a, wp, pmode, out):
    """One sweep (all W x modes x plants) for the plant setting (wp, pmode) into out/."""
    out.mkdir(parents=True, exist_ok=True)
    mdpath = out.parent / (out.name + ".md")
    Ws = sorted(W for W in set(a.W) if W <= study.max_w(wp))
    skipped = sorted(W for W in set(a.W) if W > study.max_w(wp))
    if skipped:
        print(f"WP={wp}: skipping W={skipped} (the plant needs WP >= W + 2)")
    if not Ws:
        raise SystemExit(f"WP={wp}: no requested W fits (largest allowed W is {study.max_w(wp)})")
    grid = [(W, m, p, s, wp, pmode) for p in a.plants for m in a.modes
            for s in study.STUDY_SCENARIOS for W in Ws]
    bgrid = [(p, s, wp, pmode) for p in a.plants for s in study.STUDY_SCENARIOS]
    with mp.Pool(max(1, a.jobs)) as pool:
        rows = pool.map(_job, grid, chunksize=1)
        base = pool.map(_base_job, bgrid, chunksize=1)
    rows.sort(key=lambda r: (r["plant"], r["mode"], r["scenario"], r["W"]))
    with open(out / "results.csv", "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=COLUMNS)
        w.writeheader()
        w.writerows(rows)
    with open(out / "baseline.csv", "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=BASE_COLUMNS)
        w.writeheader()
        w.writerows([{c: b[c] for c in BASE_COLUMNS} for b in base])
    bad = float_diverged_pairs(rows)
    plot_rms([r for r in rows if (r["plant"], r["scenario"]) not in bad], Ws, a.modes, a.plants,
             out / "rms_pos_vs_W.png")
    plots = plot_theta(rows, a.plants, a.modes, out, wp, pmode)
    rtl = run_rtl(max(1, a.jobs), wp, pmode, a.modes) if a.rtl else None
    old = None
    if mdpath.exists():
        m = re.search(re.escape(F_BEGIN) + r"\n(.*?)\n" + re.escape(F_END), mdpath.read_text(), re.S)
        old = m.group(1) if m else None
    build_md(rows, base, Ws, a.modes, a.plants, plots, rtl, out, mdpath, old, wp, pmode)
    print(f"wrote {out / 'results.csv'} ({len(rows)} rows) and {mdpath}")
    return rtl is None or rtl[0]


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--W", nargs="+", type=int, default=list(range(8, 25)))
    ap.add_argument("--modes", nargs="+", choices=study.MODES, default=list(study.MODES),
                    help="controller rounding modes")
    ap.add_argument("--plants", nargs="+", choices=study.PLANTS, default=list(study.PLANTS))
    ap.add_argument("--WP", nargs="+", type=int, default=[study.WP],
                    help="plant word lengths (one sweep and folder each; default 32)")
    ap.add_argument("--pmode", nargs="+", choices=study.MODES, default=[study.PMODE],
                    help="plant rounding modes (one sweep and folder each; default nearest)")
    ap.add_argument("--jobs", type=int, default=1)
    ap.add_argument("--rtl", action="store_true")
    ap.add_argument("--out", type=Path, required=True)
    a = ap.parse_args(argv)
    out = a.out if a.out.is_absolute() else Path.cwd() / a.out
    for wp in a.WP:
        if not 2 + formats.W_MIN <= wp <= 32:
            ap.error(f"--WP {wp}: must be in {formats.W_MIN + 2}..32")
    ok = True
    for wp in sorted(set(a.WP)):
        for pmode in dict.fromkeys(a.pmode):
            ok &= run_setting(a, wp, pmode, setting_out(out, wp, pmode))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())

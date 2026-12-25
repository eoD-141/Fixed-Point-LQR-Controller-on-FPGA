#!/usr/bin/env python3
"""Simulate the RTL, check its timing and draw the waveforms of docs/waveforms.md.

    python scripts/waveforms.py            # writes docs/waveforms.md and docs/img/waves/*.svg
    python scripts/waveforms.py --check    # simulate and check only, write nothing
    python scripts/waveforms.py --vcd DIR  # also keep the VCD files, for GTKWave or another viewer

The testbenches are in sim/tb_waves.v. Every figure is drawn from the VCD of a simulation of the
RTL in rtl/; nothing is drawn by hand. Needs Icarus, and matplotlib to draw. Before drawing, each figure's numbers (cycle counts, values
against the Python twin) are asserted, and the numbers in the text come from the same VCD.
"""
import argparse
import json
import math
import os
import shutil
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path[:0] = [str(ROOT), str(ROOT / "scripts")]

from model import twin, twin_nl  # noqa: E402
from model import params as P  # noqa: E402
from model.formats import Formats  # noqa: E402
from wavedraw import Digest, Row, Trace, combine, draw, read_vcd  # noqa: E402

CYC = 20_000                                    # ps per clock cycle at 50 MHz
US, MS = 1_000_000, 1_000_000_000               # ps
D = json.loads((ROOT / "sim" / "vectors" / "default.json").read_text())
_f = D["formats"]
F = Formats(**{k: _f[k] for k in ("W", "FS", "FK", "FU", "WP", "FP", "FA", "FB", "mode")},
            pmode=_f.get("pmode", "nearest"))
C = twin.Consts(**{k: D[k] for k in ("K", "Ad", "Bd", "u_ff", "u_hover", "u_min", "u_max")})
NL = twin_nl.make_nl_consts(F, P.PARAMS)

# name -> (top module, its parameters)
RUNS = {
    "tick": ("sys", {"SCN": 0}),
    "tick_fast": ("sys", {"SCN": 0, "N_MAC": 12, "MUL_LAT": 2}),
    "tick_nl": ("sys", {"SCN": 1, "PLANT": 1}),
    "regs": ("sys", {"SCN": 2}),
    "dist": ("sys", {"SCN": 3}),
    "overrun": ("sys", {"SCN": 4, "DIV": 50}),
    "flight": ("sys", {"SCN": 5}),
    "run": ("sys", {"SCN": 6}),
    "round": ("round", {}),
    "uart": ("uart", {}),
    "vga": ("vga", {}),
    "demo": ("demo", {}),
}


# ---------------------------------------------------------------------------- simulation
def simulate(run, work):
    """Run one scenario in `work`/<run> with Icarus; returns the path of its VCD."""
    top, params = RUNS[run]
    d = Path(work) / run
    d.mkdir(parents=True, exist_ok=True)
    top = f"tb_wave_{top}"
    src = [ROOT / "sim" / "tb_waves.v", *sorted((ROOT / "rtl").glob("*.v")),
           *sorted((ROOT / "rtl" / "demo").glob("*.v"))]
    build = ["iverilog", "-g2005", f"-I{ROOT / 'rtl' / 'gen'}", "-s", top, "-o", "sim.vvp",
             *[f"-P{top}.{k}={v}" for k, v in params.items()], *map(str, src)]
    for cmd in (build, ["vvp", "sim.vvp"]):
        r = subprocess.run(cmd, cwd=d, capture_output=True, text=True)
        log = r.stdout + r.stderr
        if r.returncode or "ERROR" in log:
            raise RuntimeError(f"{cmd[0]} failed for {run}:\n{log[-3000:]}")
    return d / "waves.vcd"


class Wave:
    """Signals of one run, by path below the testbench top."""

    def __init__(self, vcd):
        self.s = read_vcd(vcd)
        self.top = min(self.s, key=len).split(".")[0]

    def __getitem__(self, name):
        return self.s[f"{self.top}.{name}"]


def cycles(ta, tb):
    n, r = divmod(tb - ta, CYC)
    assert r == 0, f"{ta} -> {tb} ps is not a whole number of cycles"
    return n


def check(got, want, what):
    if got != want:
        raise AssertionError(f"{what}: simulation gives {got}, expected {want}")
    return got


# ---------------------------------------------------------------------------- value formats
def names(*n):
    return lambda v: n[v] if v < len(n) else "?"


def dec(places, plus=False):
    return lambda v: f"{v:{'+' if plus else ''}.{places}f}"


def hexa(digits):
    return lambda v: f"{v:0{digits}X}"


SEQ = names("IDLE", "CTRL", "CWAIT", "PWAIT")
REG = {0x00: "CTRL", 0x01: "STATUS", 0x20: "XREF0", 0x21: "XREF1", 0x2A: "DIST0", 0x2B: "DIST1",
       0x2C: "COMMIT", 0x3E: "U0", 0x3F: "U1", **{0x10 + i: f"K{i}" for i in range(12)},
       **{0x20 + i: f"XREF{i}" for i in range(6)}, **{0x30 + i: f"X0_{i}" for i in range(6)}}


def reg(v):
    """Register name, or its address where the name does not fit."""
    return (REG[v], f"{v:02X}") if v in REG else f"{v:02X}"


def when(en, tr):
    """tr where en is 1, unknown elsewhere (drawn as an idle line)."""
    ts = sorted(set(en.t) | set(tr.t))
    vs = [tr.at(t) if en.at(t) else None for t in ts]
    return Trace(ts, vs, tr.width)


def words(tr, n, w):
    """Value of a flat vector as n signed words, at any time."""
    return lambda t: [tr.field(i * w, w).at(t) for i in range(n)]


def state(w, t, sig="x"):
    return [w[sig].field(i * F.WP, F.WP).at(t) for i in range(6)]


# ---------------------------------------------------------------------------- figures
# Each figure: name, title, needed runs, function(waves, path or None) -> measured numbers.
FIGS = []


def figure(name, title, *runs):
    def add(fn):
        FIGS.append((name, title, runs, fn))
        return fn
    return add


def tick_edge(w, n=0):
    """The clock edge that accepts tick n (edge A in rtl/lqr_system.v): the state leaves IDLE."""
    return w["u_sys.state"].rises()[n]


@figure("run_mode", "RUN mode at the real sample period: one tick every 1 ms", "run")
def _(title, out, run):
    ticks, busy = run["u_sys.tick"].rises(), run["u_sys.state"].map(lambda v: int(v > 0))
    period = check(cycles(ticks[0], ticks[1]), 50_000, "sample period")
    check(cycles(ticks[1], ticks[2]), 50_000, "sample period")
    work = cycles(busy.rises()[0], busy.falls()[0])
    check(work, 60, "busy cycles per tick")
    t0 = ticks[0] - MS
    if out:
        draw(out, title, [
            Row("tick", run["u_sys.tick"]),
            Row("sequencer busy", busy, hot=True),
            Row("TICK_COUNT", run["tick_count"], "bus"),
            Row("thrust F1 (N)", run["u"].fixed(F.FU, 0, F.W), "bus", dec(4)),
            Row("pitch rate (rad/s)", run["x"].fixed(F.FP, 5 * F.WP, F.WP), "bus", dec(4)),
        ], [(0.5, 3.4)], t0, MS, "time (ms)", [(1, 2, "50,000 cycles = 1 ms"),
                                               (2, 3, "50,000 cycles = 1 ms")], ticks=0.25)
    return dict(period=period, work=work, load=100 * work / period)


@figure("tick_sequence", "One control tick, linear plant (N_MAC = 2, MUL_LAT = 0)", "tick")
def _(title, out, w):
    a = tick_edge(w)
    c = lambda t: cycles(a, t)                                          # noqa: E731
    cs, cd = c(w["u_sys.core_start"].falls()[0]), c(w["u_sys.c_done"].rises()[0])
    ps, pd = c(w["u_sys.plant_start"].falls()[0]), c(w["u_sys.p_done"].rises()[0])
    done = c(w["tick_done"].rises()[0])
    check((cs, cd, ps, pd, done), (1, 9, 10, 59, 60), "tick sequence edges")
    x0 = state(w, a)
    exp = twin.run_loop(x0, [0] * 6, 1, C, F)
    t_end = w["tick_done"].rises()[0]
    check(state(w, t_end), exp["x_p_end"], "state after the tick")
    check([w["u"].field(i * F.W, F.W).at(t_end) for i in (0, 1)], exp["u"][0], "thrusts")
    if out:
        s = "u_sys."
        draw(out, title, [
            Row("clk", w["clk"]),
            Row("we", w["we"]),
            Row("addr", when(w["we"], w["addr"]), "bus", reg),
            Row("Sequencer", kind="head"),
            Row("step pending", w[s + "step_req"]),
            Row("state", w[s + "state"], "bus", SEQ),
            Row("Controller (lqr_core)", kind="head"),
            Row("start", w[s + "core_start"]), Row("busy", w[s + "c_busy"]),
            Row("done", w[s + "c_done"]),
            Row("thrust F1 (N)", w["u"].fixed(F.FU, 0, F.W), "bus", dec(4), hot=True),
            Row("thrust F2 (N)", w["u"].fixed(F.FU, F.W, F.W), "bus", dec(4), hot=True),
            Row("Plant (plant_linear)", kind="head"),
            Row("start", w[s + "plant_start"]), Row("busy", w[s + "p_busy"]),
            Row("done", w[s + "p_done"]),
            Row("pitch (rad)", w["x"].fixed(F.FP, 2 * F.WP, F.WP), "bus", dec(6), hot=True),
            Row("End of tick", kind="head"),
            Row("tick_done", w["tick_done"]),
            Row("TICK_COUNT", w["tick_count"], "bus"),
        ], [(-2, 18), (54, 63)], a, CYC, "clock cycles after the edge that accepts the tick",
            [(0, done, f"tick: {done} cycles"), (cs, cd, f"controller: {cd - cs} cycles"),
             (ps, pd, f"plant: {pd - ps} cycles")], ticks=2)
    return dict(done=done, core=cd - cs, plant=pd - ps)


def _core(w):
    s = "u_sys.u_core."
    e0 = w["u_sys.core_start"].falls()[0]
    lat = cycles(e0, w[s + "done"].rises()[0])
    t = w[s + "done"].rises()[0]
    x_c = twin.plant_to_ctrl(state(w, e0), F)
    u, fl = twin.ctrl_step(x_c, [0] * 6, C, F)
    check([w["u"].field(i * F.W, F.W).at(t) for i in (0, 1)], u, "controller output")
    check(w[s + "flags"].at(t), fl, "controller flags")
    return s, e0, lat, u


def _acc(tr):
    return tr.fixed(F.FK + F.FS)


@figure("lqr_core", "Inside the controller: twelve products on two multipliers", "tick")
def _(title, out, w):
    s, e0, lat, _ = _core(w)
    check(lat, 8, "lqr_core latency")
    if out:
        busy = w[s + "busy"]
        mac = lambda m, x: w[f"{s}g_mac[{m}].{x}"]                       # noqa: E731
        en = w[s + "acc_en"]
        rows = [Row("clk", w["clk"]), Row("start", w["u_sys.core_start"]), Row("busy", busy),
                Row("cnt", when(busy, w[s + "cnt"]), "bus")]
        for m in (0, 1):
            rows += [Row(f"Multiplier {m}: row {m} of K", kind="head"),
                     Row("gain K", when(en, mac(m, "k_op").fixed(F.FK)), "bus", dec(5)),
                     Row("error e", when(en, mac(m, "e_op").fixed(F.FS)), "bus", dec(5)),
                     Row("running sum", when(combine(max, busy, w[s + "done"]),
                                             _acc(mac(m, f"a{m}"))), "bus", dec(5))]
        rows += [Row("Output", kind="head"),
                 Row("K·e, rounded (N)", w[s + "v0_r"].fixed(F.FU), "bus", dec(5)),
                 Row("thrust F1 (N)", w["u"].fixed(F.FU, 0, F.W), "bus", dec(5), hot=True),
                 Row("thrust F2 (N)", w["u"].fixed(F.FU, F.W, F.W), "bus", dec(5), hot=True),
                 Row("done", w[s + "done"])]
        draw(out, title, rows, [(-1, 10)], e0, CYC, "clock cycles after the start edge",
             [(0, 6, "6 products per multiplier"), (6, 7, "round"), (7, 8, "clamp"),
              (0, 8, "8 cycles")], ticks=1)
    return dict(lat=lat)


@figure("lqr_core_nmac12", "The same controller step with N_MAC = 12 and MUL_LAT = 2",
        "tick_fast", "tick")
def _(title, out, w, ref):
    s, e0, lat, u = _core(w)
    check(lat, 6, "lqr_core latency, N_MAC=12, MUL_LAT=2")
    check(u, _core(ref)[3], "N_MAC=12 result vs N_MAC=2")
    if out:
        busy = w[s + "busy"]
        act = combine(max, busy, w[s + "done"])
        m0 = f"{s}g_mac[0]."
        # which cycle the registers hold this step's data (one product per multiplier)
        rows = [Row("clk", w["clk"]), Row("start", w["u_sys.core_start"]), Row("busy", busy),
                Row("cnt", when(busy, w[s + "cnt"]), "bus"),
                Row("Multiplier 0 of 12", kind="head"),
                Row("gain K", when(busy, w[m0 + "k_op"].fixed(F.FK)), "bus", dec(5)),
                Row("error e", when(busy, w[m0 + "e_op"].fixed(F.FS)), "bus", dec(5)),
                Row("product", when(act, w[m0 + "prod"].fixed(F.FK + F.FS)), "bus", dec(5)),
                Row("add enable", w[s + "acc_en"]),
                Row("accumulator", when(act, _acc(w[m0 + "a0"])), "bus", dec(5)),
                Row("Output", kind="head"),
                Row("tree sum, row 0", when(act, _acc(w[s + "sum0_q"])), "bus", dec(5)),
                Row("K·e, rounded (N)", w[s + "v0_r"].fixed(F.FU), "bus", dec(5)),
                Row("thrust F1 (N)", w["u"].fixed(F.FU, 0, F.W), "bus", dec(5), hot=True),
                Row("thrust F2 (N)", w["u"].fixed(F.FU, F.W, F.W), "bus", dec(5), hot=True),
                Row("done", w[s + "done"])]
        draw(out, title, rows, [(-1, 8)], e0, CYC, "clock cycles after the start edge",
             [(0, 2, "multiplier registers"), (2, 3, "accumulate"), (3, 4, "adder tree"),
              (4, 5, "round"), (5, 6, "clamp"), (0, 6, "6 cycles")], ticks=1)
    return dict(lat=lat)


@figure("round_sat", "Round-to-nearest against truncation, and saturation (fxp_round_sat)", "round")
def _(title, out, w):
    from model.fixed import round_shift, saturate
    din = w["din"].field(0, 12)
    n = 0
    for sig, mode in (("near", "nearest"), ("trunc", "trunc")):
        for t, v in zip(din.t, din.v):
            want, sat = saturate(round_shift(v, 4, mode), 6)
            check((w[sig].field(0, 6).at(t), w[sig + "_sat"].at(t)), (want, int(sat)),
                  f"fxp_round_sat({v}, {mode})")
            n += 1
    if out:
        draw(out, title, [
            Row("input (Q12.4)", w["din"].fixed(4, 0, 12), "bus", lambda v: f"{v:g}"),
            Row("Round to nearest", kind="head"),
            Row("output (6-bit)", w["near"].field(0, 6), "bus", hot=True),
            Row("saturated", w["near_sat"]),
            Row("Truncate", kind="head"),
            Row("output (6-bit)", w["trunc"].field(0, 6), "bus", hot=True),
            Row("saturated", w["trunc_sat"]),
        ], [(0, 10)], din.t[1], CYC, "clock cycles", ticks=1)
    return dict(n=n)


@figure("plant_linear", "Linear plant step: 48 products on one 32 x 32 multiplier", "tick")
def _(title, out, w):
    s = "u_sys.g_plant.u_plant."
    e0 = w["u_sys.plant_start"].falls()[0]
    lat = check(cycles(e0, w[s + "done"].rises()[0]), 49, "plant_linear latency")
    if out:
        busy = w[s + "busy"]
        acc = w[s + "acc"].fixed(F.FA + F.FP)
        rd = combine(max, w[s + "row_done"], w[s + "last_done"])
        rows = [Row("clk", w["clk"]), Row("start", w["u_sys.plant_start"]), Row("busy", busy),
                Row("product number", when(busy, w[s + "cnt"].map(lambda v: min(v, 48))), "bus",
                    lambda v: str(v) if v < 48 else "–"),
                Row("matrix row", when(busy, w[s + "cnt"].map(lambda v: v // 8)), "bus",
                    lambda v: "" if v > 5 else f"row {v}: " + ("px", "pz", "pitch", "vx", "vz",
                                                               "pitch rate")[v]),
                Row("row sum", when(busy, acc), "analog"),
                Row("round the row", rd),
                Row("done", w[s + "done"]),
                Row("New state (3 of 6 words)", kind="head")]
        for i, n in ((0, "px (m)"), (2, "pitch (rad)"), (5, "pitch rate (rad/s)")):
            rows.append(Row(n, w["x"].fixed(F.FP, i * F.WP, F.WP), "bus", dec(6), hot=True))
        draw(out, title, rows, [(-1, 18), (39, 53)], e0, CYC, "clock cycles after the start edge",
             [(0, lat, f"{lat} cycles"), (0, 8, "8 products: one row")], ticks=2)
    return dict(lat=lat)


NLS = "u_sys.g_plant.u_plant."


@figure("plant_nonlinear", "Nonlinear plant step from a pitch of 8.5 rad: wrap, fold, CORDIC, "
        "multiply", "tick_nl")
def _(title, out, w):
    s, e0 = NLS, w["u_sys.plant_start"].falls()[0]
    c = lambda t: cycles(e0, t)                                         # noqa: E731
    done = w[s + "done"].rises()[0]
    lat = check(c(done), 1 + NL.NC + 15, "plant_nonlinear step time (one wrap)")
    x0 = state(w, e0)
    u, _ = twin.ctrl_step(twin.plant_to_ctrl(x0, F), [0] * 6, C, F)
    want, _ = twin_nl.nl_plant_step(x0, u, [0, 0], C, NL, F)
    check(state(w, done), want, "nonlinear plant state")
    cor = [c(w[s + "cor_start"].falls()[0]), c(w[s + "cor_done"].rises()[0])]
    check(cor[1] - cor[0], NL.NC, "CORDIC latency")
    ang = w[s + "t_r"].fixed(F.FP)
    if out:
        rows = [Row("clk", w["clk"]), Row("start", w["u_sys.plant_start"]),
                Row("busy", w[s + "busy"]),
                Row("phase", when(w[s + "busy"], w[s + "st"]), "bus",
                    names("", "WRAP", "CORDIC", "MULTIPLY")),
                Row("angle (rad)", when(w[s + "busy"], ang), "bus", dec(4)),
                Row("negate cos", combine(min, w[s + "busy"], w[s + "neg_r"])),
                Row("CORDIC", kind="head"),
                Row("start", w[s + "cor_start"]), Row("done", w[s + "cor_done"]),
                Row("sin", w[s + "sn"].fixed(NL.FC), "bus", dec(6), hot=True),
                Row("cos (folded)", w[s + "cs"].fixed(NL.FC), "bus", dec(6), hot=True),
                Row("Result", kind="head"),
                Row("done", w[s + "done"]),
                Row("pitch (rad)", w["x"].fixed(F.FP, 2 * F.WP, F.WP), "bus", dec(5), hot=True)]
        draw(out, title, rows, [(-1, 44)], e0, CYC, "clock cycles after the start edge",
             [(0, 2, "wrap, fold"), (cor[0], cor[1], "CORDIC: 24 cycles"),
              (cor[1] + 1, lat, "multiply phase: 13 cycles"), (0, lat, f"{lat} cycles")], ticks=2)
    ang_f = ang.at(w[s + "cor_start"].rises()[0])
    return dict(lat=lat, wrapped=ang_f, fold=math.pi - ang_f)


@figure("nonlinear_pipeline", "The nonlinear plant's multiply phase: seven operations through one "
        "multiplier", "tick_nl")
def _(title, out, w):
    s = NLS
    st = w[s + "st"]
    m0 = next(t for t, v in zip(st.t, st.v) if v == 3)
    issues = [cycles(m0, t) for t, v in zip(w[s + "mc"].t, w[s + "mc"].v)
              if t >= m0 and w[s + "issue"].at(t)]
    if m0 not in w[s + "mc"].t:                 # mc was already 0
        issues = sorted({0, *issues})
    check(issues, [0, 1, 4, 5, 6, 8, 9], "issue cycles")
    n = check(cycles(m0, w[s + "done"].rises()[0]), 13, "multiply phase")
    if out:
        op = names("S·Ts/m", "Δω", "Δvx", "Δvz", "px'", "pz'", "pitch'")
        rows = [Row("clk", w["clk"]), Row("multiply cycle", when(w[s + "issue"].map(lambda v: 1),
                                                                 when(st.map(lambda v: int(v == 3)),
                                                                      w[s + "mc"])), "bus"),
                Row("Pipeline stages", kind="head"),
                Row("I: operands", when(w[s + "issue"], w[s + "iss_op"]), "bus", op),
                Row("M: multiply", when(w[s + "v1"], w[s + "t1"]), "bus", op),
                Row("R: round, shift", when(w[s + "v2"], w[s + "t2"]), "bus", op),
                Row("Y: add, saturate", when(w[s + "v3"], w[s + "t3"]), "bus", op),
                Row("Results", kind="head")]
        for sig, n_, d in (("sm_r", "S·Ts/m (m/s)", 5), ("dw_r", "Δω (rad/s)", 5),
                           ("dvx_r", "Δvx (m/s)", 5), ("dvz_r", "Δvz (m/s)", 5)):
            rows.append(Row(n_, w[s + sig].fixed(F.FP), "bus", dec(d)))
        rows += [Row("done", w[s + "done"]),
                 Row("pz (m)", w["x"].fixed(F.FP, F.WP, F.WP), "bus", dec(6), hot=True)]
        draw(out, title, rows, [(-1, 15)], m0, CYC, "clock cycles of the multiply phase",
             [(0, 4, "S·Ts/m ready after 4"), (4, 8, "Δvx ready after 4"), (0, 13, "13 cycles")],
             ticks=1)
    return dict(n=n)


@figure("cordic", "CORDIC converging on sin and cos, one rotation per cycle", "tick_nl")
def _(title, out, w):
    s = NLS + "u_cordic."
    e0 = w[NLS + "cor_start"].falls()[0]
    done = w[s + "done"].rises()[0]
    lat = check(cycles(e0, done), NL.NC, "CORDIC latency")
    z = w[s + "zc"].fixed(NL.FC)
    ang = z.at(e0)
    sn, cs = (w[s + k].fixed(NL.FC).at(done) for k in ("sin", "cos"))
    err = max(abs(sn - math.sin(ang)), abs(cs - math.cos(ang)))
    assert err < 2 ** -22, f"CORDIC error {err}"
    if out:
        act = combine(max, w[s + "busy"], w[s + "done"])
        rows = [Row("clk", w["clk"]), Row("start", w[NLS + "cor_start"]), Row("busy", w[s + "busy"]),
                Row("iteration", when(w[s + "busy"], w[s + "it"]), "bus"),
                Row("angle left", when(act, z), "analog"),
                Row("y -> sin", when(act, w[s + "yc"].fixed(NL.FC)), "analog", hot=True),
                Row("x -> cos", when(act, w[s + "xc"].fixed(NL.FC)), "analog", hot=True),
                Row("done", w[s + "done"]),
                Row("sin", w[s + "sin"].fixed(NL.FC), "bus", dec(4)),
                Row("cos", w[s + "cos"].fixed(NL.FC), "bus", dec(4))]
        draw(out, title, rows, [(-1, 29)], e0, CYC, "clock cycles after the start edge",
             [(0, lat, f"{lat} rotations")], ticks=2)
    return dict(lat=lat, angle=ang, sin=sn, cos=cs, err=err)


@figure("shadow_commit", "A new reference takes effect only at a tick boundary after COMMIT", "regs")
def _(title, out, w):
    s = "u_sys."
    ref = w[s + "xref_flat"].fixed(F.FS, 0, F.W)
    sh = w[s + "u_rf.xref_sh"].fixed(F.FS, 0, F.W)
    wr = sh.t[-1]
    a1, a2 = tick_edge(w, 0), tick_edge(w, 1)
    check((sh.at(wr), ref.at(a1), ref.at(a2 - 1), ref.at(a2)), (0.5, 0.0, 0.0, 0.5),
          "shadow and active reference")
    t0 = w["we"].rises()[0] + CYC // 2                  # first write edge
    d1 = w["tick_done"].rises()[0]
    c = lambda t: cycles(t0, t)                                         # noqa: E731
    pend = w[s + "u_rf.commit_r"]
    check(ref.t[-1], a2, "edge that copies shadow to active")
    if out:
        rd = lambda v: ("0.5 m", "0.5") if v == 0x1000 else f"{v:X}"               # noqa: E731
        bus = combine(max, w["we"], w["re"])
        rows = [Row("clk", w["clk"]), Row("Host bus", kind="head"),
                Row("we", w["we"]), Row("re", w["re"]),
                Row("addr", when(bus, w["addr"]), "bus", reg),
                Row("wdata", when(w["we"], w["wdata"]), "bus", rd),
                Row("rdata", w["rdata"], "bus", rd),
                Row("Register file", kind="head"),
                Row("shadow XREF0 (m)", sh, "bus", dec(1)),
                Row("commit pending", pend),
                Row("tick starts", w[s + "go"]),
                Row("active XREF0 (m)", ref, "bus", dec(1), hot=True),
                Row("Sequencer", kind="head"),
                Row("state", w[s + "state"], "bus", SEQ)]
        draw(out, title, rows, [(-1, 9), (c(d1) - 2, c(a2) + 7)], t0, CYC,
             "clock cycles after the first write",
             [(c(a1), c(d1), "first tick: old reference"),
              (c(pend.rises()[0]), c(a2), "pending")], ticks=2)
    return {}


@figure("disturbance", "A thrust disturbance acts for exactly one tick", "dist")
def _(title, out, w):
    s = "u_sys."
    a1, a2 = tick_edge(w, 0), tick_edge(w, 1)
    d = w[s + "d_flat"].fixed(F.FU, 0, F.W)
    arm = w[s + "u_rf.d_arm"].fixed(F.FU, 0, F.W)
    lsb = 2.0 ** -F.FU
    assert abs(d.at(a1) - 0.1) < lsb and d.at(a2) == 0 and arm.at(a1) == 0
    x = [0] * 6
    ends = w["tick_done"].rises()
    r = twin.run_loop(x, [0] * 6, 2, C, F, {0: [w[s + "d_flat"].field(i * F.W, F.W).at(a1)
                                               for i in (0, 1)]})
    check(state(w, ends[1]), r["x_p_end"], "state after two ticks")
    t0 = w["we"].rises()[0] + CYC // 2
    c = lambda t: cycles(t0, t)                                         # noqa: E731
    if out:
        rows = [Row("clk", w["clk"]), Row("we", w["we"]),
                Row("addr", when(w["we"], w["addr"]), "bus", reg),
                Row("armed, rotor 1 (N)", arm, "bus", dec(1)),
                Row("tick starts", w[s + "go"]),
                Row("in use, rotor 1 (N)", d, "bus", dec(1), hot=True),
                Row("in use, rotor 2 (N)", w[s + "d_flat"].fixed(F.FU, F.W, F.W), "bus", dec(1),
                    hot=True),
                Row("state", w[s + "state"], "bus", SEQ),
                Row("tick_done", w["tick_done"]),
                Row("pitch rate (rad/s)", w["x"].fixed(F.FP, 5 * F.WP, F.WP), "bus", dec(4))]
        e1, e2 = c(ends[0]), c(ends[1])
        draw(out, title, rows, [(-1, 9), (e1 - 3, e1 + 7), (e2 - 3, e2 + 4)], t0, CYC,
             "clock cycles after the first write",
             [(c(a1), e1, "tick with the disturbance"), (c(a2), e2, "tick without it")], ticks=2)
    return dict(rate=w["x"].fixed(F.FP, 5 * F.WP, F.WP).at(ends[0]))


@figure("overrun", "Overrun: a sample period of 50 cycles is too short for a 60-cycle tick",
        "overrun")
def _(title, out, w):
    s = "u_sys."
    ticks = w[s + "tick"].rises()
    ov = w[s + "overrun"].rises()
    n = w["tick_count"].v[-1]
    check((len(ticks), len(ov), n), (4, 2, 2), "ticks, overruns, completed ticks")
    st = w["status"].map(lambda v: v >> 4 & 1)
    check(st.v[-1], 0, "overrun flag after the clear")
    t0 = w["we"].rises()[0] + CYC // 2
    if out:
        rows = [Row("RUN", w[s + "run"]),
                Row("tick", w[s + "tick"]),
                Row("state", w[s + "state"], "bus", SEQ),
                Row("tick_done", w["tick_done"]),
                Row("TICK_COUNT", w["tick_count"], "bus"),
                Row("overrun", w[s + "overrun"], hot=True),
                Row("STATUS bit 4", st, hot=True),
                Row("we", w["we"]),
                Row("addr", when(w["we"], w["addr"]), "bus", reg)]
        c = lambda t: cycles(t0, t)                                     # noqa: E731
        draw(out, title, rows, [(-4, 290)], t0, CYC, "clock cycles after RUN is set",
             [(c(ticks[0]), c(ticks[1]), "50 cycles"),
              (c(tick_edge(w, 1)), c(w["tick_done"].rises()[1]), "60 cycles")], ticks=25)
    return dict(ticks=len(ticks), over=len(ov), done=n)


def _uart(w):
    b = "u_bridge."
    rxv, txs = w[b + "rx_valid"].rises(), w[b + "tx_start"].rises()
    got = [w[b + "rx_data"].at(t) for t in rxv]
    sent = [w[b + "tx_data"].at(t) for t in txs]
    check(got, [0x57, 0x20, 0, 0, 0x10, 0, 0x52, 0x20], "bytes received by the bridge")
    check(sent, [6, 0, 0, 0x10, 0], "bytes sent by the bridge")
    byte = 10 * 434 * CYC
    rx = Trace([0], [None])                         # byte on each line, over its 10 bit times
    tx = Trace([0], [None])
    starts, t = [], 0
    line = w["rx"]
    for v in got:
        t = next(x for x, y in zip(line.t, line.v) if y == 0 and x >= t)
        starts.append(t)
        for tt, vv in ((t, v), (t + byte, None)):
            if rx.t[-1] == tt:
                rx.v[-1] = vv
            else:
                rx.t.append(tt)
                rx.v.append(vv)
        t += byte
    ends = []
    for ts, v in zip(txs, sent):
        ts = next(x for x, y in zip(w["tx"].t, w["tx"].v) if y == 0 and x >= ts)
        for tt, vv in ((ts, v), (ts + byte, None)):
            tx.t.append(tt)
            tx.v.append(vv)
        ends.append(ts + byte)
    return rx, tx, starts, ends


def _ascii(v):
    return {0x57: "'W'", 0x52: "'R'", 0x06: "ACK"}.get(v, f"{v:02X}")


@figure("uart_transactions", "UART bridge: write XREF0 = 0.5 m, then read it back (115200 baud)",
        "uart")
def _(title, out, w):
    rx, tx, starts, ends = _uart(w)
    t0 = starts[0]
    u = lambda t: (t - t0) / US                                         # noqa: E731
    wr, rd = u(ends[0]), u(ends[-1]) - u(starts[6])
    if out:
        rows = [Row("rx (from PC)", w["rx"]), Row("byte", rx, "bus", _ascii),
                Row("tx (to PC)", w["tx"]), Row("byte", tx, "bus", _ascii),
                Row("Register bus", kind="head"),
                Row("we", w["we"], hot=True), Row("re", w["re"], hot=True),
                Row("addr", w["addr"], "bus", reg),
                Row("shadow XREF0 (m)", _held(w), "bus", dec(1))]
        draw(out, title, rows, [(-8, u(ends[-1]) + 25)], t0, US, "time (µs)",
             [(0, wr, f"write: {wr:.0f} µs"),
              (u(starts[6]), u(ends[-1]), f"read: {rd:.0f} µs")], ticks=100)
    return dict(write_us=wr, read_us=rd)


def _held(w):
    """XREF0 as the host reads it: 0, then the value written by the we pulse."""
    t = w["we"].rises()[0] + CYC
    v = w["wdata"].at(t) / (1 << F.FS)
    return Trace([0, t], [0.0, v])


@figure("uart_byte", "One byte on the serial line: 'W' = 0x57, least significant bit first", "uart")
def _(title, out, w):
    b = "u_bridge.u_rx."
    _, _, starts, _ = _uart(w)
    t0 = starts[0]
    # the receiver samples a data bit when its counter reaches 0 in state DATA
    smp = combine(lambda st, cnt: int(st == 2 and cnt == 0), w[b + "state"], w[b + "cnt"])
    bits = [w["rx"].at(t) for t in smp.rises()[:8]]
    check(sum(v << i for i, v in enumerate(bits)), 0x57, "sampled byte")
    first = (smp.rises()[0] - t0) / CYC / 434
    assert 1.45 < first < 1.55, f"first sample at bit time {first}"
    if out:
        wide = Trace([], [])                        # one-cycle pulses, widened to be visible
        for t in smp.rises()[:8]:
            wide.t += [t - 8 * CYC, t + 8 * CYC]
            wide.v += [1, 0]
        wide.t.insert(0, 0)
        wide.v.insert(0, 0)
        v = w[b + "valid"].rises()[0]
        valid = Trace([0, v - 8 * CYC, v + 8 * CYC], [0, 1, 0])
        lab = Trace([0] + [t0 + i * 434 * CYC for i in range(11)], [None, *range(10), None])
        rows = [Row("rx (from PC)", w["rx"], hot=True),
                Row("bit", lab, "bus", lambda i: "start" if i == 0 else "stop" if i == 9
                    else f"d{i - 1} = {0x57 >> (i - 1) & 1}"),
                Row("receiver state", w[b + "state"], "bus", names("IDLE", "START", "DATA", "STOP")),
                Row("sample point *", wide), Row("byte valid *", valid),
                Row("data", w[b + "data"], "bus", hexa(2), hot=True)]
        draw(out, title, rows, [(-0.5, 10.4)], t0, 434 * CYC, "bit times of 434 clock cycles "
             "(8.68 µs)", [(0, 1, "434 cycles")], ticks=1)
    return dict(bit_us=434 * CYC / US)


@figure("vga_line", "VGA: one line, 800 pixels at 25 MHz", "vga")
def _(title, out, w):
    hs = w["hs"]
    i = [t for t in hs.falls() if w["vc"].at(t) == 241][0]
    line = cycles(i, next(t for t in hs.falls() if t > i)) / 2
    pulse = cycles(i, next(t for t in hs.rises() if t > i)) / 2
    check((line, pulse), (800, 96), "line and hsync width in pixels")
    vis = w["hc"].map(lambda v: int(v < 640))
    t0 = [t for t in vis.rises() if t < i][-1]
    delay = cycles(t0, i) - 2 * 656                 # output registers after the counters
    if out:
        rows = _vga_rows(w, vis, "column < 640")
        draw(out, title, rows, [(-20, 820)], t0, 2 * CYC, "pixels (40 ns each)",
             [(0, 640, "640 visible"), ((i - t0) / CYC / 2, (i - t0) / CYC / 2 + 96, "sync 96"),
              (0, 800, "800 pixels = 32 µs")], ticks=80)
    return dict(line=line, pulse=pulse, delay=delay)


def _vga_rows(w, vis, name):
    return [Row(name, vis), Row("HSYNC", w["hs"], hot=True), Row("VSYNC", w["vs"], hot=True),
            Row("red", w["r"], "analog"), Row("green", w["g"], "analog"),
            Row("blue", w["b"], "analog")]


@figure("vga_frame", "VGA: the end of a frame", "vga")
def _(title, out, w):
    vs = w["vs"]
    a = vs.falls()
    frame = cycles(a[0], a[1]) / 1600
    pulse = cycles(a[0], next(t for t in vs.rises() if t > a[0])) / 1600
    check((frame, pulse), (525, 2), "frame and vsync width in lines")
    vis = w["vc"].map(lambda v: int(v < 480))
    t0 = vis.falls()[0]
    if out:
        rows = [Row("line < 480", vis), Row("HSYNC", w["hs"]), Row("VSYNC", vs, hot=True),
                Row("blue", w["b"], "analog")]
        v0 = (a[1] - t0) / CYC / 1600
        draw(out, title, rows, [(-4, 16)], t0, 1600 * CYC, "lines after the last visible line "
             "(32 µs each)", [(v0, v0 + 2, "VSYNC: 2 lines")], ticks=1)
    return dict(frame=frame, hz=1e12 / (a[1] - a[0]))


@figure("vga_setup", "VGA: the picture is prepared once per frame, at the start of blanking", "vga")
def _(title, out, w):
    f0 = w["frame"].rises()[1]
    st = w["setup_step"]
    end = next(t for t, v in zip(st.t, st.v) if t > f0 and v == 0)
    n = cycles(f0, end)
    blank = 45 * 1600                               # 45 blanking lines
    assert n < blank
    if out:
        rows = [Row("frame", w["frame"]),
                Row("step", st, "bus", lambda v: ("", ("wrap", "1"), ("fold", "2"), ("start", "3"),
                                             "CORDIC", ("multiply", "×"), ("add", "+"))[v], hot=True),
                Row("CORDIC busy", w["cordic_busy"])]
        draw(out, title, rows, [(-2, 36)], f0, CYC, "clock cycles after the frame pulse",
             [(0, n, f"{n} cycles")], ticks=2)
    return dict(n=n, share=100 * n / blank)


@figure("demo_target", "Board demo: a switch moves the target, the register writes follow the next "
        "tick", "demo")
def _(title, out, w):
    s = "u_top."
    tgt = w[s + "tgt_px"].fixed(F.FS)
    t_sw = next(t for t, v in zip(tgt.t, tgt.v) if v == 0.75)
    done = [t for t in w[s + "tick_done"].rises() if t > t_sw]
    t0 = done[0]
    gnt = w[s + "d_gnt"]
    clk = [t0 + (k + 0.5) * CYC for k in range(60)]
    seq = [REG[w[s + "d_addr"].at(t)] for t in clk if gnt.at(t)]
    check(seq, ["U0", "U1", *[f"K{i}" for i in range(12)], *[f"XREF{i}" for i in range(6)],
                "COMMIT", "STATUS"], "register accesses after a target change")
    refs = [w[s + "u_sys.xref_flat"].field(0, F.W).at(t) for t in done[1:4]]
    step = refs[1] - refs[0]
    check(step, 12, "reference ramp per tick (LSB)")
    if out:
        c = lambda t: cycles(t0, t)                                     # noqa: E731
        act = w[s + "d_req"]
        rows = [Row("clk", w["clk"]), Row("tick_done", w[s + "tick_done"]),
                Row("Register bus", kind="head"),
                Row("request", act), Row("write", combine(min, act, w[s + "d_wr"])),
                Row("addr", when(act, w[s + "d_addr"]), "bus", reg),
                Row("Reference", kind="head"),
                Row("target px (m)", tgt, "bus", dec(2)),
                Row("active XREF0 (mm)", w[s + "u_sys.xref_flat"].field(0, F.W).map(
                    lambda v: 1000 * v / (1 << F.FS)), "bus", dec(2), hot=True)]
        g = c(next(t for t in w[s + "u_sys.xref_flat"].t if t > t0))
        beg = c(next(t for t in act.rises() if t > t0))
        end = c(next(t for t in act.falls() if t > t0))
        draw(out, title, rows, [(-2, 26), (g - 2, g + 3)], t0, CYC,
             "clock cycles after the end of a tick",
             [(beg, end, "22 register accesses")], ticks=2)
    return dict(ramp_mm=1000 * step / (1 << F.FS))


@figure("demo_kick", "Board demo: a key press becomes a kick of KICK_TICKS ticks (3 here, 20 on the "
        "board)", "demo")
def _(title, out, w):
    s = "u_top."
    kick = w[s + "kick_on"]
    t_key = w["key"].map(lambda v: v >> 1 & 1).falls()[0]
    k0, k1 = kick.rises()[0], kick.falls()[0]
    d = w[s + "u_sys.d_flat"]
    d1 = d.fixed(F.FU, 0, F.W)
    in_use = [d1.at(t) for t in w[s + "u_sys.go"].falls() if k0 < t < k1 + 400 * CYC]
    n = check(sum(v == 0.25 for v in in_use), 3, "ticks with the kick")
    t0 = t_key
    if out:
        x = w[s + "x_flat"]
        rows = [Row("KEY1 (pressed low)", w["key"].map(lambda v: v >> 1 & 1)),
                Row("kick on", kick, hot=True),
                Row("tick_done", w[s + "tick_done"]),
                Row("rotor 1 kick (N)", d1, "bus", lambda v: f"{v:+.2f}" if v else "0", hot=True),
                Row("rotor 2 kick (N)", d.fixed(F.FU, F.W, F.W), "bus",
                    lambda v: f"{v:+.2f}" if v else "0", hot=True),
                Row("pitch rate (rad/s)", x.fixed(F.FP, 5 * F.WP, F.WP), "analog"),
                Row("pitch (rad)", x.fixed(F.FP, 2 * F.WP, F.WP), "analog")]
        draw(out, title, rows, [(-100, 1500)], t0, CYC, "clock cycles after the key press "
             "(tick every 200 cycles here, 50,000 on the board)", ticks=100)
    return dict(n=n)


@figure("flight", "A 5 s flight of the RTL: step to (1 m, 1 m), then a 20 ms roll kick at 3 s",
        "flight")
def _(title, out, w):
    ends = w["tick_done"].rises()
    n = check(len(ends), 5000, "ticks flown")
    x = [w["x"].field(i * F.WP, F.WP) for i in range(6)]
    u = [w["u"].field(i * F.W, F.W) for i in (0, 1)]
    one = 1 << F.FS
    amp = (1 << F.FU) // 10
    kick = {k: [amp, -amp] for k in range(3000, 3020)}
    r = twin.run_loop([0] * 6, [one, one, 0, 0, 0, 0], n, C, F, kick)
    want = [*r["x_p"][1:], r["x_p_end"]]
    for k, t in enumerate(ends):
        got = ([q.at(t) for q in x], [q.at(t) for q in u], w["status"].at(t))
        check(got, (want[k], r["u"][k], r["flags"][k]), f"flight, tick {k}")
    # one sample per tick, on a time axis of 1 ms per tick
    tt = [(k + 1) * MS for k in range(n)]
    samp = lambda tr, frac: Trace([0, *tt], [0.0, *[tr.at(t) / (1 << frac) for t in ends]])  # noqa: E731
    clamp = Trace([0, *tt], [0, *[w["status"].at(t) >> 2 & 1 for t in ends]]).map(lambda v: v)
    if out:
        rows = [Row("px (m)", samp(x[0], F.FP), "analog", hot=True),
                Row("pz (m)", samp(x[1], F.FP), "analog", hot=True),
                Row("pitch (rad)", samp(x[2], F.FP), "analog"),
                Row("F1 (N)", samp(u[0], F.FU), "analog"),
                Row("F2 (N)", samp(u[1], F.FU), "analog"),
                Row("thrust clamp", clamp)]
        draw(out, title, rows, [(0, 5)], 0, 1000 * MS, "flight time (s), one tick per ms",
             ticks=0.5)
    return dict(n=n, clamped=sum(w["status"].at(t) >> 2 & 1 for t in ends))


# ---------------------------------------------------------------------------- report
def report(m):
    """Text of docs/waveforms.md; m = {figure: measured numbers}."""
    titles = {n: t for n, t, _, _ in FIGS}

    def fig(name):
        return f"![{titles[name]}](img/waves/{name}.svg)"

    t, core, fast, nl = m["tick_sequence"], m["lqr_core"], m["lqr_core_nmac12"], m["plant_nonlinear"]
    cor, ov, ua, fl = m["cordic"], m["overrun"], m["uart_transactions"], m["flight"]
    return f"""# Waveforms

<!-- Generated by scripts/waveforms.py. Do not edit by hand: re-run the script. -->

Each picture on this page is drawn from a simulation of the Verilog in [`rtl/`](../rtl/) with Icarus Verilog. The testbenches are in [`sim/tb_waves.v`](../sim/tb_waves.v); each writes a VCD file, and [`scripts/waveforms.py`](../scripts/waveforms.py) reads it, checks it and draws it. Before a picture is drawn, its cycle counts are compared with the documented ones, and its arithmetic results with the Python twin or the exact rule; a difference stops the script. The {len(FIGS)} pictures and the numbers in the text come from the same run.

```bash
python scripts/waveforms.py              # redraw this page
python scripts/waveforms.py --vcd waves  # also keep the VCD files, to open in a waveform viewer
```

**How to read them.** The clock is 50 MHz, so one cycle is 20 ns. Registers change on rising edges; the testbench changes its inputs half a cycle earlier, on falling edges. Values are shown in physical units, converted from the fixed-point words. A thin line in place of a value means "not in use" and a grey band "not set yet". A double slash on the time axis is a cut. Orange rows are the ones to look at, and orange arrows are measured intervals. A register address appears as its name, or as its hex number where the name does not fit ([register map](register_map.md)). `CTRL` as an address is the control register; `CTRL` as a sequencer state is the one-cycle controller start.

| Part | Waveforms |
| --- | --- |
| Whole system | [RUN mode](#run-mode) · [one tick](#one-control-tick) · [a 5 s flight](#a-flight) |
| Controller | [default build](#controller-n_mac--2) · [12 multipliers](#controller-n_mac--12) · [rounding and saturation](#rounding-and-saturation) |
| Plants | [linear](#linear-plant) · [nonlinear](#nonlinear-plant) · [its pipeline](#nonlinear-plant-pipeline) · [CORDIC](#cordic) |
| Registers | [COMMIT](#shadow-registers-and-commit) · [disturbance](#disturbance) · [overrun](#overrun) |
| UART | [one byte](#uart-one-byte) · [write and read](#uart-write-and-read) |
| Board demo | [target switch](#demo-target-switch) · [kick](#demo-kick) · [VGA line](#vga-line) · [VGA frame](#vga-frame) · [VGA set-up](#vga-set-up) |

## Whole system

### RUN mode

{fig("run_mode")}

With `CTRL.RUN` set, `tick_gen` starts a tick every {m["run_mode"]["period"]:,} cycles. The sequencer is busy for {m["run_mode"]["work"]} of them, {m["run_mode"]["load"]:.2f} % of the time, so at this scale a whole tick is a single thin line. The next picture opens one up.

### One control tick

{fig("tick_sequence")}

The host writes `STEP`. The sequencer starts the controller, waits for its `done`, starts the plant with the new thrusts, and waits again. The controller takes {t["core"]} cycles and the plant {t["plant"]}; with three hand-over cycles the tick ends {t["done"]} cycles after it was accepted, which is `TICK_LATENCY` in [`rtl/lqr_system.v`](../rtl/lqr_system.v). The bus write that requests the step adds one more cycle, hence the 61 cycles quoted elsewhere. Thrusts and state equal the twin's.

### A flight

{fig("flight")}

{fl["n"]:,} ticks of the closed loop (linear plant), one sample per tick, at 1 ms of flight time each. The reference jumps to (1 m, 1 m) at the start and the thrust clamp is active for the first part of the climb ({fl["clamped"]} ticks). At 3 s a ±0.1 N push lasts 20 ticks. State, thrusts and flags equal the twin's on every tick. Comparisons with the float loop are in the [verification report](verification/README.md).

## Controller

### Controller, N_MAC = 2

{fig("lqr_core")}

`lqr_core` computes `u = u_ff − K·e`. Each multiplier handles one row of `K`: one product per cycle, added at the end of that cycle, so the running sum is one cycle behind. The sum is exact; it is rounded once, and the result is subtracted from the hover thrust and clamped. Latency: {core["lat"]} cycles.

### Controller, N_MAC = 12

{fig("lqr_core_nmac12")}

The same input with twelve multipliers, each with an input and an output register. All products are ready together, and an adder tree with its own register sums them. Latency: {fast["lat"]} cycles instead of {core["lat"]}, and exactly the same thrusts, because the sum is exact in both.

### Rounding and saturation

{fig("round_sat")}

`fxp_round_sat` on a word small enough to check by hand: 4 fraction bits are removed and the result must fit 6 bits (−32 to 31). Truncation always rounds down, so −2.25 becomes −3; that is the bias measured in the [fixed-point effects study](results/fxp_effects.md). Round-to-nearest sends ties up: 2.5 gives 3 and −2.5 gives −2. An input of 31.5 rounds to 32, which does not fit, so nearest saturates there and truncation does not.

## Plants

### Linear plant

{fig("plant_linear")}

`plant_linear` issues 48 products on one multiplier: six for `Ad` and two for `Bd` in each of the six rows. Each finished row is rounded one cycle after its last product. All six state words change together at the end, because every row needs the old state. Latency: {m["plant_linear"]["lat"]} cycles.

### Nonlinear plant

{fig("plant_nonlinear")}

`plant_nonlinear` first brings the angle into the range of the CORDIC. Here the pitch starts at 8.5 rad: one step of 2π gives {nl["wrapped"]:.4f} rad, and since that is above π/2 it is folded to {nl["fold"]:.4f} rad and the cosine is negated later. The step takes {nl["lat"]} cycles: one per wrap, 24 for the CORDIC and 15 for the rest. With another angle the number of wraps, and so the time, can differ.

### Nonlinear plant, pipeline

{fig("nonlinear_pipeline")}

The last {m["nonlinear_pipeline"]["n"]} cycles of the same step. Seven operations share one multiplier through four stages, so a result can be used four cycles after its operation was issued. The gaps are waits for such results: `Δvx` and `Δvz` need the thrust term `S·Ts/m`, and the new `px` needs `Δvx`. This is the pipeline that made the nonlinear plant meet 50 MHz ([rationale, ADR-5](DESIGN_RATIONALE.md#adr-5-multiplier-pipelining-mul_lat-and-timing-closure-at-50-mhz)).

### CORDIC

{fig("cordic")}

One rotation per cycle, {cor["lat"]} in total. Each rotation reduces the angle that is left, and `x` and `y` approach cos and sin of the input ({cor["angle"]:.4f} rad, from the step above). The result is within {_sci(cor["err"])} of the exact values.

## Registers

### Shadow registers and COMMIT

{fig("shadow_commit")}

The reference is written and reads back at once, but that is the shadow copy. The first tick still uses the old value. After `COMMIT` the new value is pending (bit 4 of `CTRL`, so `CTRL` reads hex 10), and it becomes active on the edge that accepts the next tick. A tick never sees a half-written set.

### Disturbance

{fig("disturbance")}

`DIST` is armed by the write, moves to the plant at the next tick and is cleared for the one after. The pitch rate jumps to {m["disturbance"]["rate"]:.4f} rad/s in the first tick; in the second only the controller acts.

### Overrun

{fig("overrun")}

A deliberate mistake: a sample period of 50 cycles, shorter than a tick. Of {ov["ticks"]} tick pulses, {ov["over"]} arrive while a tick is running. They are dropped and set `STATUS` bit 4, which stays set until the host clears it by writing a 1. The {ov["done"]} accepted ticks finish normally.

## UART

### UART, one byte

{fig("uart_byte")}

The receiver finds the start bit, checks it again at its middle, then samples every 434 cycles ({m["uart_byte"]["bit_us"]:.2f} µs), in the middle of each bit. Rows with an asterisk are one-cycle pulses, drawn wider to be visible. At bit time 10 the next byte begins.

### UART, write and read

{fig("uart_transactions")}

A write is six bytes and is answered with one (`ACK` = 06): {ua["write_us"]:.0f} µs. A read is two bytes and is answered with four: {ua["read_us"]:.0f} µs. The register bus itself is used for one cycle each time (`we`, `re`).

## Board demo

These come from the stand-alone demo ([guide](bring_up.md)), which has not run on a board.

### Demo, target switch

{fig("demo_target")}

After a switch changed the target, `demo_ctrl` waits for the end of a tick, then makes 22 register accesses in 22 cycles: read both thrusts for the display, write the gains and the reference, `COMMIT` (2C) and clear `STATUS` (01). The active reference does not jump to 0.75 m; it moves {m["demo_target"]["ramp_mm"]:.2f} mm per tick (1.5 mm rounded down to the format).

### Demo, kick

{fig("demo_kick")}

The key is debounced, then the push is written again after every tick, because a disturbance lasts one tick only. The pitch rate rises during the kick and the controller brings it down afterwards. Tick period, debounce time and kick length are shortened here.

### VGA line

{fig("vga_line")}

{m["vga_line"]["line"]:.0f} pixels per line, with a sync pulse of {m["vga_line"]["pulse"]:.0f}. The top row is the internal column counter; sync and colours leave the chip {m["vga_line"]["delay"] // 2} pixels later, all by the same amount. The small steps are the grid. The large ones are, from left to right, the target cross at the origin and the drone.

### VGA frame

{fig("vga_frame")}

{m["vga_frame"]["frame"]:.0f} lines per frame, {m["vga_frame"]["hz"]:.1f} frames per second. After the last visible line the colours stay black; the vertical sync starts 10 lines later and lasts 2.

### VGA set-up

{fig("vga_setup")}

At the start of blanking `demo_vga` takes a snapshot of the state, computes sin and cos of the pitch with its own CORDIC, and prepares the rotation for the whole frame. That takes {m["vga_setup"]["n"]} cycles, {m["vga_setup"]["share"]:.2f} % of the blanking time.
"""


def _sci(v):
    e = math.floor(math.log10(v))
    sup = str(e).translate(str.maketrans("-0123456789", "⁻⁰¹²³⁴⁵⁶⁷⁸⁹"))
    return f"{v / 10 ** e:.1f} × 10{sup}"


# ---------------------------------------------------------------------------- main
def measure(img=None, vcd=None, digests=None):
    """Run every scenario and assert every figure's numbers. Draws into img, keeps the VCD files
    in vcd and fills digests with {figure: hash of its data}, if given. Returns {figure: numbers}."""
    res = {}
    with tempfile.TemporaryDirectory(prefix="waves_") as work:
        with ThreadPoolExecutor(max_workers=os.cpu_count()) as pool:
            vcds = dict(zip(RUNS, pool.map(lambda r: simulate(r, work), RUNS)))
        if vcd:
            Path(vcd).mkdir(parents=True, exist_ok=True)
            for r, p in vcds.items():
                shutil.copy(p, Path(vcd) / f"{r}.vcd")
        waves = {r: Wave(p) for r, p in vcds.items()}
        for name, title, runs, fn in FIGS:
            out = Path(img) / f"{name}.svg" if img else None if digests is None else Digest()
            res[name] = fn(title, out, *[waves[r] for r in runs])
            if digests is not None:
                digests[name] = out.value
    return res


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--check", action="store_true", help="simulate and check only, write nothing")
    ap.add_argument("--vcd", type=Path, help="folder to keep the VCD files in")
    ap.add_argument("--out", type=Path, default=ROOT / "docs", help="docs folder to write")
    a = ap.parse_args(argv)
    img = None if a.check else a.out / "img" / "waves"
    if img:
        img.mkdir(parents=True, exist_ok=True)
    m = measure(img, a.vcd)
    if img:
        (a.out / "waveforms.md").write_text(report(m), encoding="utf-8", newline="\n")
    print(f"{len(FIGS)} waveforms checked" + ("" if a.check else f", written to {a.out}"))


if __name__ == "__main__":
    main()

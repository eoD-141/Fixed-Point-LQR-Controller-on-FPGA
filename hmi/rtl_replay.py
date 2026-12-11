"""Replay recorded flight segments through the Verilog (lqr_system) with cocotb.

A *job* is a self-contained directory: job.json (formats, constants, start state, per-tick
events) and lqr_params.vh (the formats and reset constants of that segment). run_job builds
lqr_system for it and runs the cocotb test hmi/rtl_tb.py, which drives the host bus as a real
host would and writes result.json. compare() checks the result against the twin tick by tick.

    python -m hmi.rtl_replay JOB_DIR      # used by the HMI in a QProcess; prints
                                          # "PROGRESS k n" lines and "DONE result.json"
"""
import dataclasses
import json
import os
import sys
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from hmi.engine import TS, Segment, replay_segment
from model import twin
from model.formats import Formats
from model.gen_params import render_vh

ROOT = Path(__file__).resolve().parent.parent
BUILD_ROOT = ROOT / "build" / "hmi_rtl"
SRC = ["rtl/fxp_round_sat.v", "rtl/fxp_mul.v", "rtl/lqr_core.v", "rtl/plant_linear.v",
       "rtl/tick_gen.v", "rtl/regfile.v", "rtl/lqr_system.v"]
N_MAC_CHOICES = (1, 2, 3, 6)
MUL_LAT_CHOICES = (0, 1, 2)


# ------------------------------------------------------------------ segments -> jobs
def slice_segment(seg: Segment, start: int, n: int) -> Segment:
    """Ticks start..start+n-1 of seg as a segment of their own (tick 0 = seg's tick start)."""
    if not 0 <= start < seg.n_ticks or n < 1:
        raise ValueError(f"slice {start}+{n} outside a segment of {seg.n_ticks} ticks")
    n = min(n, seg.n_ticks - start)
    K = seg.consts.K
    for k in sorted(seg.events):
        if k > start:
            break
        K = seg.events[k].get("K", K)
    sl = slice(start, start + n)
    return Segment(
        fmt=seg.fmt, consts=dataclasses.replace(seg.consts, K=K), x0_p=list(seg.x_p[start]),
        x_ref0=list(seg.x_ref[start]), start_tick=seg.start_tick + start,
        events={k - start: v for k, v in seg.events.items() if start <= k < start + n},
        x_p=seg.x_p[sl], u=seg.u[sl], flags=seg.flags[sl], x_float=seg.x_float[sl],
        d=seg.d[sl], x_ref=seg.x_ref[sl])


def last_window(seg: Segment, seconds: float) -> Segment:
    """The last `seconds` of seg (all of it if shorter)."""
    n = min(seg.n_ticks, max(1, round(seconds / TS)))
    return slice_segment(seg, seg.n_ticks - n, n)


def write_job(seg: Segment, job_dir, n_mac: int = 2, mul_lat: int = 0) -> Path:
    if n_mac not in N_MAC_CHOICES or mul_lat not in MUL_LAT_CHOICES:
        raise ValueError(f"N_MAC must be one of {N_MAC_CHOICES}, MUL_LAT one of {MUL_LAT_CHOICES}")
    job_dir = Path(job_dir)
    job_dir.mkdir(parents=True, exist_ok=True)
    job = {
        "formats": dataclasses.asdict(seg.fmt),
        "consts": dataclasses.asdict(seg.consts),
        "x0_p": seg.x0_p, "x_ref0": seg.x_ref0,
        "events": {str(k): v for k, v in sorted(seg.events.items())},
        "n_ticks": seg.n_ticks, "start_tick": seg.start_tick,
        "n_mac": n_mac, "mul_lat": mul_lat,
    }
    (job_dir / "job.json").write_text(json.dumps(job))
    (job_dir / "lqr_params.vh").write_text(render_vh(seg.fmt, seg.consts))
    return job_dir


def load_job(job_dir) -> dict:
    job = json.loads((Path(job_dir) / "job.json").read_text())
    job["events"] = {int(k): v for k, v in job["events"].items()}
    return job


def job_segment(job: dict) -> Segment:
    """The (unrecorded) segment a job describes; replay_segment(job_segment(j), n) is the twin
    side of the comparison."""
    s = Segment(fmt=Formats(**job["formats"]), consts=twin.Consts(**job["consts"]),
                x0_p=job["x0_p"], x_ref0=job["x_ref0"], start_tick=job["start_tick"],
                events=job["events"])
    return s


# ------------------------------------------------------------------------- running
def run_job(job_dir, sim: str = None) -> dict:
    """Build lqr_system for the job and run hmi/rtl_tb.py; returns result.json's contents."""
    from cocotb_tools.runner import get_runner
    job_dir = Path(job_dir).resolve()
    job = load_job(job_dir)
    W = job["formats"]["W"]
    runner = get_runner(sim or os.getenv("SIM", "icarus"))
    build = job_dir / "sim_build"
    runner.build(sources=[str(ROOT / s) for s in SRC], hdl_toplevel="lqr_system",
                 parameters={"W": W, "N_MAC": job["n_mac"], "MUL_LAT": job["mul_lat"],
                             "DIV": 50000},
                 includes=[str(job_dir), str(ROOT / "rtl" / "gen")], build_dir=str(build),
                 always=True, build_args=["-g2005"], timescale=("1ns", "1ps"))
    # the runner exports this process's sys.path as the simulator's PYTHONPATH
    for p in (str(ROOT / "sim"), str(ROOT)):
        if p not in sys.path:
            sys.path.insert(0, p)
    pypath = [str(ROOT), str(ROOT / "sim")] + ([os.environ["PYTHONPATH"]]
                                              if os.environ.get("PYTHONPATH") else [])
    runner.test(hdl_toplevel="lqr_system", test_module="hmi.rtl_tb", test_dir=str(job_dir),
                build_dir=str(build), results_xml=str(build / "results.xml"),
                extra_env={"HMI_RTL_JOB": str(job_dir), "PYTHONPATH": os.pathsep.join(pypath)})
    res = job_dir / "result.json"
    if not res.exists():
        raise RuntimeError(f"the RTL run wrote no result (see {build / 'results.xml'})")
    return json.loads(res.read_text())


# ------------------------------------------------------------------------ checking
@dataclass(frozen=True)
class Verdict:
    ok: bool
    n: int                     # ticks compared
    first_tick: int = None     # first mismatching tick (offset in the job), or None
    field: str = None          # "x", "u" or "status"
    detail: str = ""


def compare(seg: Segment, result: dict, n_expected: int = None) -> Verdict:
    """RTL result vs the twin replay of seg, tick by tick (state after the tick, u, flags).
    n_expected defaults to seg.n_ticks (pass it for a job_segment, which records no ticks)."""
    n = len(result["u"])
    want_n = seg.n_ticks if n_expected is None else n_expected
    if n != want_n or len(result["x"]) != n or len(result["status"]) != n:
        return Verdict(False, n, 0, "length", f"RTL returned {n} ticks, expected {want_n}")
    exp = replay_segment(seg, n)
    for k in range(n):
        x_after = exp["x_p"][k + 1] if k + 1 < n else exp["x_p_end"]
        for name, got, want in (("x", result["x"][k], x_after), ("u", result["u"][k], exp["u"][k]),
                                ("status", result["status"][k], exp["flags"][k])):
            if got != want:
                return Verdict(False, n, k, name, f"tick {k}: RTL {name}={got}, twin {want}")
    return Verdict(True, n)


def to_physical(seg: Segment, result: dict) -> dict:
    """RTL traces in physical units for LivePlots.set_overlay (x is the state after each tick)."""
    f = seg.fmt
    n = len(result["u"])
    return {"t": (seg.start_tick + 1 + np.arange(n)) * TS,
            "x": np.array(result["x"], float).reshape(n, 6) * 2.0 ** -f.FP,
            "u": np.array(result["u"], float).reshape(n, 2) * 2.0 ** -f.FU}


def main(argv=None) -> int:
    argv = sys.argv[1:] if argv is None else argv
    if len(argv) != 1:
        print("usage: python -m hmi.rtl_replay JOB_DIR", file=sys.stderr)
        return 2
    run_job(argv[0])
    print(f"DONE {Path(argv[0]).resolve() / 'result.json'}", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

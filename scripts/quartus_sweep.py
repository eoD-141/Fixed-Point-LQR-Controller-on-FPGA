"""Quartus configuration sweep: compile the DE10-Lite project for a grid of (W, N_MAC, PLANT).

    python scripts/quartus_sweep.py --W 8 12 16 18 20 24 --nmac 2 12 --plant 0 1 [--mul-lat 0]
                                    [--quartus-bin PATH] [--dry-run]

For every configuration the quartus/ directory is copied to build/quartus_sweep/<tag>/, the
parameter header is regenerated into <tag>/gen/ (the qsf SEARCH_PATH points there), the qsf is
rewritten (absolute paths to the repo's rtl/ files, set_parameter lines for N_MAC, MUL_LAT,
PLANT), `quartus_sh -t build.tcl` is run, and the fit/sta summaries are parsed into one row of
docs/results/quartus_sweep.csv. --dry-run prepares the directories and prints the commands
without running Quartus or touching the CSV. quartus_sh is taken from --quartus-bin (the
executable or its directory) or from PATH.
"""
import argparse
import csv
import itertools
import os
import re
import shlex
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from model import gen_params  # noqa: E402

BUILD_DIR = ROOT / "build" / "quartus_sweep"
CSV_PATH = ROOT / "docs" / "results" / "quartus_sweep.csv"
COLUMNS = ["tag", "W", "N_MAC", "MUL_LAT", "PLANT", "status", "logic_elements", "registers",
           "mult9", "memory_bits", "worst_setup_slack", "setup_slack_by_clock_corner"]
NUM = r"-?[\d,]*\.?\d+"


def _int(text):
    return int(text.replace(",", ""))


def _first_int(text, label):
    m = re.search(r"^\s*" + re.escape(label) + r"\s*:\s*(\d[\d,]*)", text, re.M)
    return _int(m.group(1)) if m else None


def parse_fit_summary(text: str) -> dict:
    """Fields of lqr_fpga.fit.summary; a field that is absent or unparsable is None."""
    regs = _first_int(text, "Total registers")
    if regs is None:  # some Quartus versions list only the dedicated-register line
        regs = _first_int(text, "Dedicated logic registers")
    return {"logic_elements": _first_int(text, "Total logic elements"),
            "registers": regs,
            "mult9": _first_int(text, "Embedded Multiplier 9-bit elements"),
            "memory_bits": _first_int(text, "Total memory bits")}


def parse_sta_summary(text: str) -> dict:
    """Setup slack (ns) per "<corner model> / <clock>" from lqr_fpga.sta.summary.

    Blocks are `Type : <corner> Model Setup '<clock>'` followed by `Slack : <ns>`; hold blocks
    and blocks without a parsable slack are skipped.
    """
    out = {}
    for block in re.split(r"\n\s*\n", text):
        t = re.search(r"^Type\s*:\s*(.+?)\s+Setup\s+'([^']+)'", block, re.M)
        s = re.search(r"^Slack\s*:\s*(" + NUM + r")\s*$", block, re.M)
        if t and s:
            out[f"{t.group(1)} / {t.group(2)}"] = float(s.group(1).replace(",", ""))
    return out


def worst_slack(slacks: dict):
    return min(slacks.values()) if slacks else None


def rewrite_qsf(text: str, rtl_dir: Path, gen_dir: Path, params: dict) -> str:
    """Make a copy of lqr_fpga.qsf work from another directory and append parameter overrides."""
    def q(p):
        s = Path(p).as_posix()
        return f'"{s}"' if " " in s else s

    text = re.sub(r"^(set_global_assignment -name VERILOG_FILE )\.\./rtl/(\S+)",
                  lambda m: m.group(1) + q(Path(rtl_dir).resolve() / m.group(2)), text, flags=re.M)
    text = re.sub(r"^(set_global_assignment -name SEARCH_PATH )\S+",
                  lambda m: m.group(1) + q(Path(gen_dir).resolve()), text, flags=re.M)
    lines = ["", "# Sweep parameter overrides (added by scripts/quartus_sweep.py)"]
    lines += [f"set_parameter -name {k} {v}" for k, v in params.items()]
    return text.rstrip("\n") + "\n" + "\n".join(lines) + "\n"


def find_quartus_sh(quartus_bin):
    """Path of quartus_sh from --quartus-bin (file or directory) or PATH; None if not on PATH."""
    if quartus_bin:
        p = Path(quartus_bin)
        found = str(p) if p.is_file() else shutil.which("quartus_sh", path=str(p))
        if not found:
            sys.exit(f"quartus_sh not found at --quartus-bin {quartus_bin}")
        return found
    return shutil.which("quartus_sh")


def tag_for(W, nmac, mul_lat, plant):
    return f"W{W}_N{nmac}_M{mul_lat}_P{plant}"


def prepare(W, nmac, mul_lat, plant, build_dir: Path) -> Path:
    """Create build_dir/<tag>/ with the quartus/ copy, its gen/lqr_params.vh and rewritten qsf."""
    d = Path(build_dir) / tag_for(W, nmac, mul_lat, plant)
    if d.exists():
        shutil.rmtree(d)
    shutil.copytree(ROOT / "quartus", d, ignore=shutil.ignore_patterns(
        "db", "incremental_db", "output_files", "*.rpt", "*.summary", "*.qws"))
    gen = d / "gen"
    gen.mkdir()
    gen_params.main(W=W, out_vh=gen / "lqr_params.vh", out_json=gen / "default.json")
    qsf = d / "lqr_fpga.qsf"
    qsf.write_text(rewrite_qsf(qsf.read_text(), ROOT / "rtl", gen,
                               {"N_MAC": nmac, "MUL_LAT": mul_lat, "PLANT": plant}))
    return d


def make_row(W, nmac, mul_lat, plant, status, fit: dict, sta: dict) -> dict:
    row = {"tag": tag_for(W, nmac, mul_lat, plant), "W": W, "N_MAC": nmac, "MUL_LAT": mul_lat,
           "PLANT": plant, "status": status, **fit,
           "worst_setup_slack": worst_slack(sta),
           "setup_slack_by_clock_corner": "; ".join(f"{k}={v}" for k, v in sorted(sta.items()))}
    return {k: ("" if v is None else v) for k, v in row.items()}


def append_csv(path: Path, row: dict):
    path = Path(path)
    new = not path.exists()
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "a", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=COLUMNS)
        if new:
            w.writeheader()
        w.writerow(row)


def _read(p: Path):
    return p.read_text(errors="replace") if p.is_file() else ""


def shell_quote(args) -> str:
    """Command line for printing, quoted so it can be pasted into a shell (cmd.exe on Windows)."""
    if os.name == "nt":
        return subprocess.list2cmdline([str(a) for a in args])
    return " ".join(shlex.quote(str(a)) for a in args)


def run_one(quartus_sh, d: Path):
    """Run the compile in d; returns (status, fit dict, sta dict).

    A Quartus that cannot be started (OSError, e.g. a missing binary) or that fails in the
    subprocess machinery is reported as status "launch_failed(<error>)", not raised, so one bad
    configuration does not abort the sweep.
    """
    try:
        with open(d / "quartus.log", "w") as log:
            rc = subprocess.run([quartus_sh, "-t", "build.tcl"], cwd=d, stdout=log,
                                stderr=subprocess.STDOUT).returncode
    except (OSError, subprocess.SubprocessError) as e:
        return f"launch_failed({type(e).__name__}: {e})".replace("\n", " "), \
            parse_fit_summary(""), {}
    out = d / "output_files"
    fit = parse_fit_summary(_read(out / "lqr_fpga.fit.summary"))
    sta = parse_sta_summary(_read(out / "lqr_fpga.sta.summary"))
    if rc != 0:
        status = f"quartus_failed({rc})"
    elif not sta and all(v is None for v in fit.values()):
        status = "no_reports"
    else:
        status = "ok"
    return status, fit, sta


def cli(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--W", type=int, nargs="+", default=[8, 12, 16, 18, 20, 24])
    ap.add_argument("--nmac", type=int, nargs="+", default=[2, 12])
    ap.add_argument("--plant", type=int, nargs="+", default=[0, 1], choices=[0, 1])
    ap.add_argument("--mul-lat", type=int, nargs="+", default=[0])
    ap.add_argument("--quartus-bin", help="quartus_sh executable or the directory containing it "
                                          "(default: quartus_sh on PATH)")
    ap.add_argument("--build-dir", type=Path, default=BUILD_DIR)
    ap.add_argument("--csv", type=Path, default=CSV_PATH)
    ap.add_argument("--dry-run", action="store_true",
                    help="prepare the directories and print the commands; do not run Quartus")
    a = ap.parse_args(argv)
    qsh = find_quartus_sh(a.quartus_bin)
    if qsh is None and not a.dry_run:
        sys.exit("quartus_sh not found: put it on PATH or pass --quartus-bin")
    configs = list(itertools.product(a.W, a.nmac, a.mul_lat, a.plant))
    for i, (W, nmac, ml, plant) in enumerate(configs, 1):
        print(f"[{i}/{len(configs)}] {tag_for(W, nmac, ml, plant)}")
        try:
            d = prepare(W, nmac, ml, plant, a.build_dir)
        except OSError as e:
            if a.dry_run:
                raise
            status, fit, sta = f"prepare_failed({type(e).__name__}: {e})", parse_fit_summary(""), {}
        else:
            print(f"  (cd {shell_quote([d])} && "
                  f"{shell_quote([qsh or 'quartus_sh', '-t', 'build.tcl'])})")
            if a.dry_run:
                continue
            status, fit, sta = run_one(qsh, d)
        append_csv(a.csv, make_row(W, nmac, ml, plant, status, fit, sta))
        print(f"  {status}  fit={fit}  worst setup slack={worst_slack(sta)}")
    return 0


if __name__ == "__main__":
    sys.exit(cli())

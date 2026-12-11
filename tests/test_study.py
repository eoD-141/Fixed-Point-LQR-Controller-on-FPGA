"""Tests for model.study and scripts/fxp_study.py (controller word-length study)."""
import csv
import math
import subprocess
import sys
from pathlib import Path

from model import study

ROOT = Path(__file__).resolve().parent.parent
METRICS = ("rms_pos", "rms_theta", "max_pos", "max_theta", "ss_rms_theta")
KEYS = {"W", "mode", "plant", "scenario", *METRICS, "converged", "flags", "plant_sat_ticks"}


def test_scenarios_defined():
    assert set(study.STUDY_SCENARIOS) == {"hover_offset", "step_xz", "kick", "large_angle",
                                          "large_step"}
    assert all(sc["n_ticks"] == 4000 for sc in study.STUDY_SCENARIOS.values())


def test_run_one_keys_and_types():
    r = study.run_one(18, "nearest", "linear", "step_xz")
    assert set(r) == KEYS
    assert (r["W"], r["mode"], r["plant"], r["scenario"]) == (18, "nearest", "linear", "step_xz")
    for k in METRICS:
        assert type(r[k]) is float and math.isfinite(r[k]) and r[k] >= 0
    assert type(r["converged"]) is bool and r["converged"]
    assert type(r["flags"]) is int and type(r["plant_sat_ticks"]) is int


def test_error_decreases_with_W():
    e = [study.run_one(W, "nearest", "linear", "step_xz")["rms_pos"] for W in (10, 16, 22)]
    assert e[0] > e[1] > e[2], e


def test_study_handles_divergence():
    r = study.run_one(8, "nearest", "linear", "large_step")
    assert set(r) == KEYS
    for k in METRICS:
        assert type(r[k]) is float and (math.isfinite(r[k]) or r[k] == math.inf), (k, r[k])
    assert type(r["converged"]) is bool


def test_plant_only_baseline():
    b = study.plant_only_baseline("linear", "step_xz")
    assert type(b["rms_pos"]) is float and b["rms_pos"] < 1e-3 and b["converged"] is True
    bn = study.plant_only_baseline("nonlinear", "kick")
    assert set(bn) >= {"plant", "scenario", *METRICS, "converged", "plant_sat_ticks"}


def test_cli_small_grid(tmp_path):
    out = tmp_path / "fxp_study"
    r = subprocess.run([sys.executable, str(ROOT / "scripts" / "fxp_study.py"), "--W", "12", "18",
                        "--plants", "linear", "--modes", "nearest", "--jobs", "2",
                        "--out", str(out)], capture_output=True, text=True, cwd=ROOT)
    assert r.returncode == 0, r.stderr
    with open(out / "results.csv", newline="") as fh:
        rows = list(csv.DictReader(fh))
    assert len(rows) == 1 * 2 * 5
    assert {row["scenario"] for row in rows} == set(study.STUDY_SCENARIOS)
    md = (tmp_path / "fxp_study.md").read_text()
    assert "Minimum converging W" in md and "Plant-only baseline" in md
    assert "scripts/quartus_sweep.py" in md
    assert (out / "rms_pos_vs_W.png").is_file()

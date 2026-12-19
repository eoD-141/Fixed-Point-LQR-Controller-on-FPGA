"""Tests for model.study and scripts/fxp_study.py (controller word-length study)."""
import csv
import math
import subprocess
import sys
from pathlib import Path

import pytest

from model import study

ROOT = Path(__file__).resolve().parent.parent
METRICS = ("rms_pos", "rms_theta", "max_pos", "max_theta", "ss_rms_theta")
KEYS = {"W", "mode", "plant", "scenario", *METRICS, "converged", "float_converged",
        "float_max_abs", "flags", "plant_sat_ticks", "bounded", "ff_only_pz_offset",
        "ff_only_converged"}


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
    pytest.importorskip("matplotlib")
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


def test_plant_setting_changes_result_and_defaults_unchanged():
    """wp / pmode reach the plant: the defaults reproduce the old call, a truncating or
    narrower plant changes the error, and W must stay at most wp - 2."""
    base = study.run_one(18, "nearest", "linear", "hover_offset")
    assert study.run_one(18, "nearest", "linear", "hover_offset", 32, "nearest") == base
    trunc = study.run_one(18, "nearest", "linear", "hover_offset", 32, "trunc")
    narrow = study.run_one(18, "nearest", "linear", "hover_offset", 20, "nearest")
    assert trunc["rms_pos"] != base["rms_pos"] and narrow["rms_pos"] != base["rms_pos"]
    assert study.max_w(20) == 18 and study.max_w(32) == 24 and study.baseline_w(24) == 22
    b = study.plant_only_baseline("linear", "step_xz", 24, "trunc")
    assert b["converged"] is True
    with pytest.raises(ValueError):
        study.simulate(20, "nearest", "linear", "kick", wp=20)


def test_cli_one_folder_per_plant_setting(tmp_path):
    """Each (WP, pmode) gets its own folder and report; the default keeps <out>; W > WP - 2
    is skipped for that setting only."""
    pytest.importorskip("matplotlib")
    out = tmp_path / "fxp_study"
    r = subprocess.run([sys.executable, str(ROOT / "scripts" / "fxp_study.py"), "--W", "12", "20",
                        "--plants", "linear", "--modes", "nearest", "--WP", "20", "32",
                        "--pmode", "nearest", "trunc", "--jobs", "2", "--out", str(out)],
                       capture_output=True, text=True, cwd=ROOT)
    assert r.returncode == 0, r.stderr
    want = {(32, "nearest"): (out, 2), (32, "trunc"): (tmp_path / "fxp_study_WP32_plant-trunc", 2),
            (20, "nearest"): (tmp_path / "fxp_study_WP20_plant-nearest", 1),
            (20, "trunc"): (tmp_path / "fxp_study_WP20_plant-trunc", 1)}
    for (wp, pm), (d, nW) in want.items():
        with open(d / "results.csv", newline="") as fh:
            rows = list(csv.DictReader(fh))
        assert len(rows) == nW * 5, d
        md = (d.parent / (d.name + ".md")).read_text()
        assert f"plant word length WP={wp}; plant rounding {pm};" in md
        assert f"(WP={wp}, plant rounding {pm})" in md
    assert "skipping W=[20]" in r.stdout
    a = (out / "results.csv").read_text()
    assert a != (tmp_path / "fxp_study_WP32_plant-trunc" / "results.csv").read_text()


def test_float_converged_flag():
    ok = study.run_one(18, "nearest", "linear", "step_xz")
    assert ok["float_converged"] is True and 0 < ok["float_max_abs"] < 16
    bad = study.run_one(18, "nearest", "nonlinear", "large_step")
    assert bad["float_converged"] is False and bad["float_max_abs"] > 16
    b = study.plant_only_baseline("nonlinear", "large_step")
    assert b["float_converged"] is False and b["float_max_abs"] == bad["float_max_abs"]


def test_cli_float_divergent_section(tmp_path):
    pytest.importorskip("matplotlib")
    out = tmp_path / "fxp_study"
    r = subprocess.run([sys.executable, str(ROOT / "scripts" / "fxp_study.py"), "--W", "18",
                        "--plants", "nonlinear", "--modes", "nearest", "--jobs", "2",
                        "--out", str(out)], capture_output=True, text=True, cwd=ROOT)
    assert r.returncode == 0, r.stderr
    md = (tmp_path / "fxp_study.md").read_text()
    head = "## Float reference does not converge"
    assert head in md
    sec = md.split(head)[1].split("\n## ")[0]
    assert "large_step" in sec and "float_max_abs" in sec
    mc = md.split("## Minimum converging W")[1].split("\n## ")[0]
    assert "large_step" not in mc and "step_xz" in mc


def test_ff_quant_only_separates_feedforward_effect():
    lin = study.ff_quant_only(8, "linear", "hover_offset")
    nl = study.ff_quant_only(8, "nonlinear", "hover_offset")
    assert abs(lin["pz_offset"]) < 1e-4 and lin["converged"] is True
    assert abs(nl["pz_offset"]) > abs(lin["pz_offset"]) and abs(nl["pz_offset"]) > 0.01
    assert nl["converged"] is False
    hi = study.ff_quant_only(24, "nonlinear", "hover_offset")
    assert abs(hi["pz_offset"]) < 1e-4 and hi["converged"] is True


def test_bounded_flag():
    ok = study.run_one(18, "nearest", "linear", "step_xz")
    assert ok["bounded"] is True
    lo = study.run_one(8, "nearest", "linear", "hover_offset")
    assert lo["bounded"] is True  # offset / limit cycle: not converged is not unstable


def test_report_logic_without_matplotlib(tmp_path, monkeypatch):
    """Importing scripts/fxp_study.py and building the report must not need matplotlib."""
    monkeypatch.setitem(sys.modules, "matplotlib", None)  # any import of it now raises
    monkeypatch.syspath_prepend(str(ROOT / "scripts"))
    import fxp_study
    rows = [study.run_one(W, "nearest", "linear", sc) for W in (12, 18)
            for sc in study.STUDY_SCENARIOS]
    assert fxp_study.min_converging(rows, "linear", "nearest", "step_xz")[0] is not None
    assert fxp_study.float_diverged_pairs(rows) == {}
    base = [study.plant_only_baseline("linear", sc) for sc in study.STUDY_SCENARIOS]
    out = tmp_path / "fxp_study"
    out.mkdir()
    md = tmp_path / "fxp_study.md"
    fxp_study.build_md(rows, base, [12, 18], ["nearest"], ["linear"], [], None, out, md,
                       "## Findings\n\nkept")
    txt = md.read_text()
    assert "settled within 0.02 m / 0.02 rad at the end of the run" in txt
    assert "quantization of u_ff cancels" in txt and "ff_only_pz_offset" in txt
    assert "kept" in txt and "Minimum converging W" in txt

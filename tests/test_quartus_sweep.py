"""Tests for scripts/quartus_sweep.py (no Quartus needed: parsers and --dry-run only)."""
import csv
import os
import re
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "scripts"))
import quartus_sweep as qs  # noqa: E402


def qpath(p):
    """A path as rewrite_qsf writes it: resolved, forward slashes, quoted if it has a space."""
    s = Path(p).resolve().as_posix()
    return f'"{s}"' if " " in s else s


# HAND-WRITTEN fixtures in the documented Quartus .summary layout ("Label : value" lines).
# They are NOT output of a real Quartus run; the numbers are made up.
FIT = """\
Fitter Status : Successful - Thu Dec 11 10:00:00 2026
Quartus Prime Version : 20.1.1 Build 720 11/11/2020 SJ Lite Edition
Revision Name : lqr_fpga
Top-level Entity Name : de10lite_top
Family : MAX 10
Device : 10M50DAF484C7G
Timing Models : Final
Total logic elements : 1,234 / 49,760 ( 2 % )
    Total combinational functions : 1,100 / 49,760 ( 2 % )
    Dedicated logic registers : 567 / 49,760 ( 1 % )
Total registers : 567
Total pins : 86 / 360 ( 24 % )
Total virtual pins : 0
Total memory bits : 2,048 / 1,677,312 ( < 1 % )
Embedded Multiplier 9-bit elements : 12 / 288 ( 4 % )
Total PLLs : 0 / 4 ( 0 % )
"""

STA = """\
Type  : Slow 1200mV 85C Model Setup 'MAX10_CLK1_50'
Slack : -0.123
TNS   : -1.500

Type  : Slow 1200mV 85C Model Hold 'MAX10_CLK1_50'
Slack : 0.310
TNS   : 0.000

Type  : Slow 1200mV 0C Model Setup 'MAX10_CLK1_50'
Slack : 1.042
TNS   : 0.000

Type  : Fast 1200mV 0C Model Setup 'MAX10_CLK1_50'
Slack : 5.250
TNS   : 0.000
"""


def test_parse_fit_summary():
    d = qs.parse_fit_summary(FIT)
    assert d == {"logic_elements": 1234, "registers": 567, "mult9": 12, "memory_bits": 2048}


def test_parse_fit_summary_registers_fallback_and_missing():
    d = qs.parse_fit_summary("Total logic elements : 10 / 100 ( 10 % )\n"
                             "    Dedicated logic registers : 7 / 100 ( 7 % )\n")
    assert d == {"logic_elements": 10, "registers": 7, "mult9": None, "memory_bits": None}
    assert qs.parse_fit_summary("") == {"logic_elements": None, "registers": None,
                                        "mult9": None, "memory_bits": None}


def test_parse_sta_summary():
    d = qs.parse_sta_summary(STA)
    assert d == {"Slow 1200mV 85C Model / MAX10_CLK1_50": -0.123,
                 "Slow 1200mV 0C Model / MAX10_CLK1_50": 1.042,
                 "Fast 1200mV 0C Model / MAX10_CLK1_50": 5.25}
    assert qs.worst_slack(d) == -0.123
    assert qs.parse_sta_summary("") == {} and qs.worst_slack({}) is None


def test_parse_sta_tolerates_missing_slack():
    assert qs.parse_sta_summary("Type : Slow 1200mV 85C Model Setup 'clk'\nTNS : 0\n") == {}


def test_rewrite_qsf_absolute_paths(tmp_path):
    src = (ROOT / "quartus" / "lqr_fpga.qsf").read_text()
    gen = tmp_path / "gen"
    out = qs.rewrite_qsf(src, ROOT / "rtl", gen, {"N_MAC": 12, "MUL_LAT": 0, "PLANT": 1})
    assert "../rtl" not in out.replace("# ", "")
    # Paths that contain a space (e.g. a Windows user folder) are written in double quotes.
    files = [f.strip('"') for f in re.findall(r'VERILOG_FILE ("[^"]+"|\S+)', out)]
    assert len(files) == len(re.findall(r"VERILOG_FILE", src))
    assert all(Path(f).is_absolute() and Path(f).is_file() for f in files)
    assert f"SEARCH_PATH {qpath(gen)}" in out
    for n, v in (("N_MAC", 12), ("MUL_LAT", 0), ("PLANT", 1)):
        assert f"set_parameter -name {n} {v}" in out


def test_rewrite_qsf_quotes_paths_with_spaces(tmp_path):
    src = (ROOT / "quartus" / "lqr_fpga.qsf").read_text()
    rtl, gen = tmp_path / "a b" / "rtl", tmp_path / "a b" / "gen"
    rtl.mkdir(parents=True)
    out = qs.rewrite_qsf(src, rtl, gen, {"N_MAC": 2, "MUL_LAT": 0, "PLANT": 0})
    files = re.findall(r"VERILOG_FILE (.+)", out)
    assert len(files) == len(re.findall(r"VERILOG_FILE", src))
    assert all(f.startswith(f'"{rtl.as_posix()}/') and f.endswith('"') for f in files)
    assert f'SEARCH_PATH "{gen.as_posix()}"' in out


def test_shell_quote_roundtrip_with_spaces():
    if sys.platform == "win32":
        pytest.skip("POSIX quoting")
    import shlex
    args = ["/x y/quartus_sh", "-t", "build.tcl"]
    assert shlex.split(qs.shell_quote(args)) == args


def test_run_one_missing_binary_is_a_status(tmp_path):
    status, fit, sta = qs.run_one(str(tmp_path / "no_such_quartus"), tmp_path)
    assert status.startswith("launch_failed(") and "\n" not in status
    assert sta == {} and all(v is None for v in fit.values())


def test_sweep_continues_after_launch_failure(tmp_path, monkeypatch):
    monkeypatch.setattr(qs, "find_quartus_sh", lambda _b: str(tmp_path / "no_such_quartus"))
    csv_path = tmp_path / "r.csv"
    rc = qs.cli(["--W", "12", "18", "--nmac", "2", "--plant", "0", "--build-dir",
                 str(tmp_path / "b"), "--csv", str(csv_path)])
    assert rc == 0
    rows = list(csv.DictReader(csv_path.open()))
    assert [r["W"] for r in rows] == ["12", "18"]
    assert all(r["status"].startswith("launch_failed(") for r in rows)
    assert all(r["logic_elements"] == "" and r["worst_setup_slack"] == "" for r in rows)


def run_cli(tmp_path, *extra):
    return subprocess.run([sys.executable, str(ROOT / "scripts" / "quartus_sweep.py"),
                           "--dry-run", "--build-dir", str(tmp_path / "b"),
                           "--csv", str(tmp_path / "r.csv"), *extra],
                          capture_output=True, text=True, cwd=ROOT)


def test_dry_run_command_quoted_for_spaces(tmp_path):
    if sys.platform == "win32":
        pytest.skip("POSIX quoting")
    r = subprocess.run([sys.executable, str(ROOT / "scripts" / "quartus_sweep.py"), "--dry-run",
                        "--W", "18", "--nmac", "2", "--plant", "0", "--build-dir",
                        str(tmp_path / "a b"), "--csv", str(tmp_path / "r.csv")],
                       capture_output=True, text=True, cwd=ROOT)
    assert r.returncode == 0, r.stderr
    assert f"cd '{tmp_path / 'a b' / 'W18_N2_M0_P0'}' &&" in r.stdout


def test_dry_run_two_configs(tmp_path):
    r = run_cli(tmp_path, "--W", "12", "18", "--nmac", "2", "--plant", "0")
    assert r.returncode == 0, r.stderr
    cmds = [l for l in r.stdout.splitlines() if "quartus_sh" in l and "build.tcl" in l]
    assert len(cmds) == 2
    for W in (12, 18):
        d = next(tmp_path.glob(f"b/W{W}_*"))
        vh = (d / "gen" / "lqr_params.vh").read_text()
        assert f"`define LQR_W {W}\n" in vh
        qsf = (d / "lqr_fpga.qsf").read_text()
        assert "set_parameter -name N_MAC 2" in qsf and "set_parameter -name PLANT 0" in qsf
        assert f"SEARCH_PATH {qpath((d / 'gen').resolve())}" in qsf
    assert not (tmp_path / "r.csv").exists()


def test_dry_run_full_default_grid_count(tmp_path):
    r = run_cli(tmp_path)
    assert r.returncode == 0, r.stderr
    assert len([l for l in r.stdout.splitlines() if "build.tcl" in l]) == 6 * 2 * 2


def test_append_csv_roundtrip(tmp_path):
    p = tmp_path / "x.csv"
    row = qs.make_row(18, 2, 0, 0, "ok", qs.parse_fit_summary(FIT), qs.parse_sta_summary(STA))
    qs.append_csv(p, row)
    qs.append_csv(p, qs.make_row(8, 2, 0, 0, "no_reports", qs.parse_fit_summary(""), {}))
    rows = list(csv.DictReader(p.open()))
    assert len(rows) == 2 and rows[0]["logic_elements"] == "1234"
    assert rows[0]["worst_setup_slack"] == "-0.123"
    assert rows[1]["logic_elements"] == "" and rows[1]["worst_setup_slack"] == ""


def test_quartus_bin_resolution(tmp_path, monkeypatch):
    # shutil.which only finds executables with a PATHEXT extension on Windows.
    exe = tmp_path / ("quartus_sh.exe" if sys.platform == "win32" else "quartus_sh")
    exe.write_text("")
    exe.chmod(0o755)
    same = os.path.normcase  # which() may return quartus_sh.EXE on Windows
    assert same(qs.find_quartus_sh(str(tmp_path))) == same(str(exe))
    assert same(qs.find_quartus_sh(str(exe))) == same(str(exe))
    monkeypatch.setenv("PATH", "")
    assert qs.find_quartus_sh(None) is None
    with pytest.raises(SystemExit):
        qs.find_quartus_sh(str(tmp_path / "nope"))

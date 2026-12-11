"""Consistency checks for the Quartus project (no Quartus needed)."""
import re
import shutil
import subprocess
from collections import defaultdict
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parent.parent
QDIR = ROOT / "quartus"
QSF = QDIR / "lqr_fpga.qsf"
TOP = ROOT / "rtl" / "de10lite_top.v"


def top_port_bits():
    """Expand the port list of de10lite_top into individual bit names."""
    text = TOP.read_text()
    header = text[text.index("module de10lite_top"):]
    header = header[header.index(") ("):header.index(");")]
    bits = []
    for m in re.finditer(r"(input|output|inout)\s*(?:\[(\d+):(\d+)\])?\s*(\w+)", header):
        _, hi, lo, name = m.groups()
        if hi is None:
            bits.append(name)
        else:
            bits += [f"{name}[{i}]" for i in range(int(lo), int(hi) + 1)]
    return bits


def qsf_lines():
    return [l.strip() for l in QSF.read_text().splitlines() if not l.strip().startswith("#")]


def test_ports_parsed():
    bits = top_port_bits()
    assert len(bits) == 1 + 2 + 10 + 10 + 48 + 36


def test_pins_and_io_standards_exactly_once():
    pins, stds = defaultdict(list), defaultdict(list)
    for l in qsf_lines():
        m = re.match(r"set_location_assignment PIN_(\w+) -to (\S+)$", l)
        if m:
            pins[m.group(2)].append(m.group(1))
        m = re.match(r'set_instance_assignment -name IO_STANDARD "([^"]+)" -to (\S+)$', l)
        if m:
            stds[m.group(2)].append(m.group(1))
    bits = top_port_bits()
    assert sorted(pins) == sorted(bits)
    assert sorted(stds) == sorted(bits)
    assert all(len(v) == 1 for v in pins.values())
    assert all(len(v) == 1 for v in stds.values())
    all_pins = [v[0] for v in pins.values()]
    assert len(all_pins) == len(set(all_pins)), "two signals share a pin"


def test_known_pins():
    text = QSF.read_text()
    for pin, sig in [("P11", "MAX10_CLK1_50"), ("B8", "KEY[0]"), ("C10", "SW[0]"),
                     ("A8", "LEDR[0]"), ("C14", "HEX0[0]"), ("V10", "GPIO[0]"), ("W10", "GPIO[1]")]:
        assert f"set_location_assignment PIN_{pin} -to {sig}\n" in text


def test_device_and_settings():
    text = QSF.read_text()
    assert 'FAMILY "MAX 10"' in text
    assert "DEVICE 10M50DAF484C7G" in text
    assert "TOP_LEVEL_ENTITY de10lite_top" in text
    assert "SEARCH_PATH ../rtl/gen" in text
    assert "PROJECT_OUTPUT_DIRECTORY output_files" in text
    assert "SDC_FILE lqr_fpga.sdc" in text
    assert (QDIR / "lqr_fpga.sdc").exists() and (QDIR / "lqr_fpga.qpf").exists()


def listed_files():
    return [QDIR / m.group(1) for l in qsf_lines()
            for m in [re.match(r"set_global_assignment -name VERILOG_FILE (\S+)$", l)] if m]


def test_listed_files_exist_and_complete():
    files = listed_files()
    assert files and all(f.exists() for f in files)
    assert not any("sim" in f.parts for f in [f.resolve() for f in files])
    # every rtl/*.v is needed by the top, so all must be listed
    assert {f.resolve() for f in files} == {p.resolve() for p in (ROOT / "rtl").glob("*.v")}


def test_top_exposes_fallback_parameters():
    text = TOP.read_text()
    assert "parameter N_MAC" in text and "parameter MUL_LAT" in text
    assert ".MUL_LAT(MUL_LAT)" in text


@pytest.mark.skipif(shutil.which("iverilog") is None, reason="iverilog not installed")
@pytest.mark.parametrize("extra", [[], ["-Pde10lite_top.MUL_LAT=1"], ["-Pde10lite_top.MUL_LAT=2"]])
def test_iverilog_elaborates(extra, tmp_path):
    files = [str(f) for f in listed_files()]
    cmd = ["iverilog", "-g2005", "-s", "de10lite_top", "-I", str(QDIR / "../rtl/gen"),
           *extra, "-o", str(tmp_path / "t.vvp"), *files]
    r = subprocess.run(cmd, capture_output=True, text=True)
    assert r.returncode == 0, r.stderr

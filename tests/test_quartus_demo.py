"""Consistency checks for the demo's Quartus project (no Quartus needed)."""
import re
import shutil
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parent.parent
QDIR = ROOT / "quartus"
TOP = ROOT / "rtl" / "demo" / "de10lite_demo_top.v"

# DE10-Lite User Manual (October 2018), Table 3-11
VGA_PINS = {"VGA_R": "AA1 V1 Y2 Y1", "VGA_G": "W1 T2 R2 R1", "VGA_B": "P1 T1 P4 N2",
            "VGA_HS": "N3", "VGA_VS": "N1"}


def lines(name):
    return [l.strip() for l in (QDIR / name).read_text().splitlines() if not l.strip().startswith("#")]


def assignments(name):
    pins, stds = [], []
    for l in lines(name):
        if m := re.match(r"set_location_assignment PIN_(\w+) -to (\S+)$", l):
            pins.append((m.group(2), m.group(1)))
        if m := re.match(r'set_instance_assignment -name IO_STANDARD "([^"]+)" -to (\S+)$', l):
            stds.append((m.group(2), m.group(1)))
    assert len(dict(pins)) == len(pins) and len(dict(stds)) == len(stds), "assigned twice"
    return dict(pins), dict(stds)


def port_bits():
    text = TOP.read_text()
    header = text[text.index("module de10lite_demo_top"):]
    header = header[header.index(") ("):header.index(");")]
    bits = []
    for hi, lo, name in re.findall(r"(?:input|output|inout)\s*(?:\[(\d+):(\d+)\])?\s*(\w+)", header):
        bits += [name] if hi == "" else [f"{name}[{i}]" for i in range(int(lo), int(hi) + 1)]
    return bits


def test_every_port_has_one_pin_and_standard():
    pins, stds = assignments("lqr_demo.qsf")
    bits = port_bits()
    assert len(bits) == 1 + 2 + 10 + 10 + 48 + 14 + 36
    assert sorted(pins) == sorted(bits) and sorted(stds) == sorted(bits)
    assert len(set(pins.values())) == len(pins), "two signals share a pin"


def test_shared_pins_equal_the_main_project():
    pins, stds = assignments("lqr_demo.qsf")
    base_pins, base_stds = assignments("lqr_fpga.qsf")
    assert {k: v for k, v in pins.items() if not k.startswith("VGA")} == base_pins
    assert {k: v for k, v in stds.items() if not k.startswith("VGA")} == base_stds


def test_vga_pins():
    pins, stds = assignments("lqr_demo.qsf")
    for name, want in VGA_PINS.items():
        want = want.split()
        got = [pins[name]] if len(want) == 1 else [pins[f"{name}[{i}]"] for i in range(4)]
        assert got == want
    assert all(v == "3.3-V LVTTL" for k, v in stds.items() if k.startswith("VGA"))


def files():
    return [QDIR / l.split()[-1] for l in lines("lqr_demo.qsf") if "-name VERILOG_FILE" in l]


def test_files_and_settings():
    want = {p.resolve() for p in (*ROOT.glob("rtl/*.v"), *ROOT.glob("rtl/demo/*.v"))
            if p.name != "de10lite_top.v"}
    assert {f.resolve() for f in files()} == want
    text = "\n".join(lines("lqr_demo.qsf"))
    for s in ("DEVICE 10M50DAF484C7G", "TOP_LEVEL_ENTITY de10lite_demo_top", "SDC_FILE lqr_demo.sdc",
              'RESERVE_ALL_UNUSED_PINS_WEAK_PULLUP "AS INPUT TRI-STATED WITH WEAK PULL-UP"',
              'INTERNAL_FLASH_UPDATE_MODE "SINGLE COMP IMAGE"'):
        assert s in text
    assert (QDIR / "lqr_demo.sdc").exists() and (QDIR / "lqr_demo.qpf").exists()


@pytest.mark.skipif(shutil.which("iverilog") is None, reason="iverilog not installed")
def test_iverilog_elaborates(tmp_path):
    r = subprocess.run(["iverilog", "-g2005", "-s", "de10lite_demo_top", "-I", str(ROOT / "rtl/gen"),
                        "-o", str(tmp_path / "t.vvp"), *map(str, files())], capture_output=True, text=True)
    assert r.returncode == 0, r.stderr

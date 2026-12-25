"""The evidence runner (scripts/verification_evidence.py) itself: a bit-exact case passes, and
an injected 1-LSB fault on the twin side is caught. Short runs (RTL via cocotb + Icarus)."""
import importlib.util
import shutil
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parent.parent

pytestmark = pytest.mark.skipif(shutil.which("iverilog") is None, reason="needs Icarus Verilog")


def _ev():
    spec = importlib.util.spec_from_file_location(
        "verification_evidence", ROOT / "scripts" / "verification_evidence.py")
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


@pytest.mark.parametrize("plant", ["linear", "nonlinear"])
def test_exact_case_passes(tmp_path, plant):
    ev = _ev()
    c = ev.case(f"t_exact_{plant}", "t", "step", plant=plant, x_ref=[1, 1, 0, 0, 0, 0],
                n_ticks=120, events={60: {"x_ref": [0.5, 0, 0, 0, 0, 0]},
                                     61: {"dist": [0.1, -0.1]}})
    r = ev.run_case(c, tmp_path, tmp_path / "img")
    assert r["pass"] and r["bit_exact"] and r["tick_count"] == 120 and r["bus_checks"] >= 1
    assert r["cycles_max"] <= r["tick_latency_param"] + 1


def test_injected_fault_is_caught(tmp_path):
    ev = _ev()
    c = ev.case("t_fault", "t", "fault", x_ref=[1, 1, 0, 0, 0, 0], n_ticks=60,
                expect="mismatch", fault={"twin_k_lsb": [0, 0]})
    r = ev.run_case(c, tmp_path, tmp_path / "img")
    assert not r["bit_exact"] and r["pass"] and r["first_mismatch"] is not None


def test_overrun_case(tmp_path):
    ev = _ev()
    c = ev.case("t_overrun", "t", "overrun", kind="run", div=20, n_cycles=600,
                expect_flags=16)
    r = ev.run_case(c, tmp_path, tmp_path / "img")
    assert r["pass"] and r["status"] & 16 and r["tick_done"] < r["pulses"]


def test_every_test_file_has_a_name_in_the_report():
    """The per-file table names each test file; a new file must be added to COMPONENT."""
    files = {f"{d}/{p.name}" for d in ("tests", "sim") for p in (ROOT / d).glob("test_*.py")}
    assert files == set(_ev().COMPONENT)

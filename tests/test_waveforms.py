"""docs/waveforms.md and its pictures match what the RTL does now (scripts/waveforms.py).

Simulates every scenario (which also asserts the documented cycle counts and compares results with
the twin), then compares the text and the data behind each picture with the committed files."""
import re
import shutil
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "scripts"))

import waveforms  # noqa: E402
from wavedraw import Trace, combine, read_vcd  # noqa: E402

RERUN = "out of date: run python scripts/waveforms.py"


@pytest.mark.skipif(shutil.which("iverilog") is None, reason="needs Icarus Verilog")
def test_page_and_pictures_are_current():
    digests = {}
    text = waveforms.report(waveforms.measure(digests=digests))
    assert (ROOT / "docs" / "waveforms.md").read_text(encoding="utf-8") == text, RERUN
    img = ROOT / "docs" / "img" / "waves"
    assert {p.stem for p in img.glob("*.svg")} == set(digests)
    for name, d in digests.items():
        assert f"data sha256 {d}" in (img / f"{name}.svg").read_text(encoding="utf-8"), \
            f"{name}.svg {RERUN}"


def test_every_picture_is_used_and_exists():
    used = set()
    for md in [ROOT / "README.md", *(ROOT / "docs").glob("*.md")]:
        for path in re.findall(r"\(([^()\s]*img/waves/[^()\s]+\.svg)\)", md.read_text(encoding="utf-8")):
            assert (md.parent / path).is_file(), f"{md.name}: {path}"
            used.add(Path(path).stem)
    assert used == {name for name, *_ in waveforms.FIGS}


def test_vcd_reader(tmp_path):
    p = tmp_path / "t.vcd"
    p.write_text("$timescale\n\t1ps\n$end\n$scope module tb $end\n$var reg 4 ! d [3:0] $end\n"
                 "$var wire 1 \" en $end\n$upscope $end\n$enddefinitions $end\n"
                 "#0\nbx !\n0\"\n#10\nb1 !\nb1100 !\n#20\n1\"\n#30\nb11 !\n")
    s = read_vcd(p)
    d, en = s["tb.d"], s["tb.en"]
    assert (d.t, d.v) == ([0, 10, 30], [None, 12, 3])       # the last value of a time step wins
    assert d.fixed(1).v == [None, -2.0, 1.5]                # signed Q4.1
    assert (d.at(9), d.at(10), d.at(29)) == (None, 12, 12)
    assert en.rises() == [20] and en.falls() == []
    assert combine(lambda a, b: a * b, d, en).v == [None, 0, 12, 3]
    assert Trace([0, 5], [1, 1]).map(lambda v: v).t == [0]

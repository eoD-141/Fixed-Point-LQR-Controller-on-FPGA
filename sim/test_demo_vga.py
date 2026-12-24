"""demo_vga: every pixel of a frame equals the reference picture, and the sync timing is the
640x480 timing of the DE10-Lite manual (tables 3-9, 3-10)."""
import math
import shutil
import subprocess
import sys

import numpy as np
import pytest

from conftest import ROOT
sys.path.insert(0, str(ROOT / "scripts"))
import board_link  # noqa: E402
import demo_picture  # noqa: E402

f, c = board_link.default_setup()
Q = lambda v, frac: round(v * 2 ** frac)  # noqa: E731

# px, pz, theta, F1, F2, target x, target z, kick, controller off
CASES = {
    "hover": (0, 0, 0, 0.132, 0.132, 0, 0, 0, 0),
    "tilted": (-0.4137, 0.2911, -0.43, 0.31, 0.02, 0.75, 0.5, 1, 0),
    "upside_down": (0.6, -0.8, 2.9, 0.0, 0.319, -0.75, -0.5, 0, 1),
    "many_turns": (1.9, 1.2, -14.2, 0.2, 0.1, 0, 0.5, 0, 0),
    "at_the_edge": (-2.45, -1.8, 1.571, 0.1, 0.2, -0.75, 0, 0, 0),
    "outside": (7.0, -15.99, 15.9, 0.0, 0.0, 0.75, 0, 0, 1),
}
PATH = [(1.2 * math.cos(t / 40), 0.9 * math.sin(t / 25)) for t in range(300)] + [(3.0, 0), (0, -2)]


def flat(vals, w):
    return "%x" % sum((v & ((1 << w) - 1)) << (i * w) for i, v in enumerate(vals))


@pytest.fixture(scope="module")
def vvp(tmp_path_factory):
    if shutil.which("iverilog") is None:
        pytest.skip("iverilog not installed")
    out = tmp_path_factory.mktemp("vga") / "tb.vvp"
    src = [ROOT / "sim/tb_demo_vga.v", ROOT / "rtl/demo/demo_vga.v", ROOT / "rtl/cordic_sincos.v"]
    subprocess.run(["iverilog", "-g2005", "-I", str(ROOT / "rtl/gen"), "-s", "tb_demo_vga",
                    "-o", str(out), *map(str, src)], check=True)
    return out


def rtl_frame(vvp, tmp, x, u, xref, path, kick, off):
    """Simulate one frame; returns (525x800 colours, hs, vs) starting at the vertical blanking."""
    (tmp / "path.hex").write_text("\n".join(flat(p, f.WP) for p in path))
    subprocess.run(["vvp", str(vvp), f"+out={tmp / 'frame.txt'}", f"+path={tmp / 'path.hex'}",
                    f"+npath={len(path)}", f"+x={flat(x, f.WP)}", f"+u={flat(u, f.W)}",
                    f"+rx={flat(xref[:1], f.W)}", f"+rz={flat(xref[1:2], f.W)}",
                    f"+kick={kick}", f"+off={off}"], check=True, stdout=subprocess.DEVNULL)
    lines = (tmp / "frame.txt").read_text().split()
    assert len(lines) == 800 * 525
    a = np.array([(int(s[:3], 16), int(s[3]), int(s[4])) for s in lines])
    return a[:, 0], a[:, 1], a[:, 2]


@pytest.mark.parametrize("name", CASES)
def test_frame_equals_reference(name, vvp, tmp_path):
    px, pz, th, f1, f2, tx, tz, kick, off = CASES[name]
    x = [Q(px, f.FP), Q(pz, f.FP), Q(th, f.FP), 0, 0, 0]
    u, xref = [Q(f1, f.FU), Q(f2, f.FU)], [Q(tx, f.FS), Q(tz, f.FS)]
    path = [(Q(a, f.FP), Q(b, f.FP)) for a, b in PATH]
    rgb, hs, vs = rtl_frame(vvp, tmp_path, x, u, xref, path, kick, off)

    # sync: one 96-pixel low pulse per 800-pixel line; one 2-line low pulse per 525-line frame
    fall = np.flatnonzero((hs == 0) & (np.roll(hs, 1) == 1))
    assert len(fall) == 525 and set(np.diff(fall)) == {800} and (hs == 0).sum() == 525 * 96
    assert (vs == 0).sum() == 2 * 800
    vfall = np.flatnonzero((vs == 0) & (np.roll(vs, 1) == 1))
    assert len(vfall) == 1
    # visible area relative to the syncs: 48 pixels after hsync ends, 33 lines after vsync ends
    first = (vfall[0] + (2 + 33) * 800 + 0) % (800 * 525)       # start of visible line 0
    assert (fall[0] - first) % 800 == 640 + 16
    order = (first + np.arange(800 * 525)) % (800 * 525)
    img = rgb[order].reshape(525, 800)
    assert not img[480:].any() and not img[:, 640:].any(), "video must be black while blanked"

    ref = demo_picture.render(x, u, xref, f, path, kick, off)
    bad = np.argwhere(img[:480, :640] != ref)
    assert len(bad) == 0, f"{len(bad)} pixels differ, first (y, x) = {bad[:3].tolist()}"

"""Pictures of the DE10-Lite demo's monitor for docs/bring_up.md: twin flights, drawn by the
Verilog (rtl/demo/demo_vga.v in Icarus), one simulated VGA frame each.

    python scripts/demo_screenshots.py        # writes docs/img/demo_vga_*.png
"""
import subprocess
import sys
import tempfile
from pathlib import Path

import matplotlib.image
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path[:0] = [str(ROOT), str(ROOT / "sim"), str(ROOT / "scripts")]
import board_link  # noqa: E402
import demo_picture  # noqa: E402
from model import twin, twin_nl  # noqa: E402
from model.params import PARAMS  # noqa: E402

f, c = board_link.default_setup()
NL = twin_nl.make_nl_consts(f, PARAMS)
RAMP = (3 << (f.FS - 1)) // 1000            # demo_ctrl RAMP: the reference moves 1.5 mm per tick


def fly(x0, target, ticks, kick=None, controller=True):
    cc = c if controller else twin.Consts(**{**c.__dict__, "K": [[0] * 6] * 2})
    xref = [round(v * 2 ** f.FS) for v in target] + [0] * 4
    ref = [round(v * 2 ** f.FS) for v in x0[:2]]
    d = [round(v * 2 ** f.FU) for v in kick] if kick else [0, 0]
    x, path = [round(v * 2 ** f.FP) for v in x0], []
    for k in range(ticks):
        ref = [r + max(-RAMP, min(RAMP, g - r)) for r, g in zip(ref, xref)]
        path.append(x[:2])
        u, _ = twin.ctrl_step(twin.plant_to_ctrl(x, f), ref + [0] * 4, cc, f)
        x, _ = twin_nl.nl_plant_step(x, u, d if k < 20 else [0, 0], cc, NL, f)
    return dict(x=x, u=u, xref=xref, path=path[-1000:])


SHOTS = {
    # 0.5 s into the move from target (-0.75, -0.5) to (+0.75, +0.5)
    "flight": dict(fly([-0.75, -0.5, 0, 0, 0, 0], [0.75, 0.5], 500), kick=0, off=0),
    # SW[9] up, then a roll kick: 0.5 s later the drone is falling
    "controller_off": dict(fly([0, 0, 0, 0, 0, 0], [0, 0], 500, (0.25, -0.25), False), kick=0, off=1),
}


def main():
    from test_demo_vga import rtl_frame
    with tempfile.TemporaryDirectory() as d:
        d = Path(d)
        subprocess.run(["iverilog", "-g2005", "-I", str(ROOT / "rtl/gen"), "-s", "tb_demo_vga", "-o",
                        str(d / "tb.vvp"), *(str(ROOT / p) for p in (
                            "sim/tb_demo_vga.v", "rtl/demo/demo_vga.v", "rtl/cordic_sincos.v"))], check=True)
        for name, s in SHOTS.items():
            rgb, _, vs = rtl_frame(d / "tb.vvp", d, s["x"], s["u"], s["xref"], s["path"], s["kick"], s["off"])
            fall = np.flatnonzero((vs == 0) & (np.roll(vs, 1) == 1))[0]
            img = rgb[(fall + 35 * 800 + np.arange(800 * 525)) % (800 * 525)].reshape(525, 800)[:480, :640]
            out = ROOT / "docs" / "img" / f"demo_vga_{name}.png"
            matplotlib.image.imsave(out, demo_picture.to_rgb8(img))
            print(out.relative_to(ROOT), [round(v / 2 ** f.FP, 2) for v in s["x"][:3]])


if __name__ == "__main__":
    main()

"""The demo's switch targets and kicks fly well: 60 random sequences of both on the bit-exact
nonlinear twin end on the last target (docs/bring_up.md, step 4).

This is a regression check, not a proof. LQR is designed on the linearised drone, and new
commands in the middle of a steep turn can still tip it over: 2 of 1000 such random sequences did
with targets alone, and 2 of 1000 (other seeds) with 20-tick kicks as well. With 40-tick kicks
it was 8 of 600, which is why a kick lasts 20."""
import random
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "scripts"))
import board_link  # noqa: E402
from model import twin, twin_nl  # noqa: E402
from model.params import PARAMS  # noqa: E402

f, c = board_link.default_setup()
NL = twin_nl.make_nl_consts(f, PARAMS)
KICKS = [None, (0.25, -0.25), (-0.25, -0.25)]          # rtl/demo/demo_ctrl.v


def leg(x, target, ticks, kick):
    xref = [round(v * 2 ** f.FS) for v in target] + [0] * 4
    dist = {i: [round(v * 2 ** f.FU) for v in kick] for i in range(20)} if kick else {}
    return twin.run_loop(x, xref, ticks, c, f, dist,
                         lambda x, u, d: twin_nl.nl_plant_step(x, u, d, c, NL, f))["x_p_end"]


@pytest.mark.parametrize("group", range(4))
def test_random_switch_sequences_end_on_target(group):
    for seed in range(group * 15, group * 15 + 15):
        r, x = random.Random(seed), [0] * 6
        for i in range(8):
            target = (r.choice([-0.75, 0, 0.75]), r.choice([-0.5, 0, 0.5]))
            x = leg(x, target, 4000 if i == 7 else r.randint(50, 1500), r.choice(KICKS))
        err = [x[0] / 2 ** f.FP - target[0], x[1] / 2 ** f.FP - target[1], x[2] / 2 ** f.FP]
        assert max(map(abs, err)) < 2e-4, (seed, err)

"""The demo's switch targets and kicks are safe in any order (docs/bring_up.md, step 4).

rtl/demo/demo_ctrl.v moves the reference to a new target at 1.5 m/s. When it jumped instead,
random sequences of switch changes and kicks sometimes lost the drone: a jump of up to 1.5 m
asks for a tilt near 1 rad, and the LQR, designed on the linearised drone, cannot always recover
from a new command in such a turn. Flights run on the bit-exact nonlinear twin."""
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
KICK_TICKS = 20
RAMP = (3 << (f.FS - 1)) // 1000                       # demo_ctrl RAMP: 1.5 mm per tick


def sequence(seed):
    """8 random (target, ticks, kick) legs; the last one is long enough to settle."""
    r = random.Random(seed)
    return [((r.choice([-0.75, 0, 0.75]), r.choice([-0.5, 0, 0.5])),
             5000 if i == 7 else r.randint(50, 1500), r.choice(KICKS)) for i in range(8)]


def fly(legs, ramp=RAMP):
    """Returns (largest position error at the end in m, largest |theta| in rad)."""
    x, ref, tilt = [0] * 6, [0, 0], 0
    for target, ticks, kick in legs:
        goal = [round(v * 2 ** f.FS) for v in target]
        d = [round(v * 2 ** f.FU) for v in kick] if kick else [0, 0]
        for k in range(ticks):
            ref = goal if ramp is None else [r + max(-ramp, min(ramp, g - r)) for r, g in zip(ref, goal)]
            u, _ = twin.ctrl_step(twin.plant_to_ctrl(x, f), ref + [0] * 4, c, f)
            x, _ = twin_nl.nl_plant_step(x, u, d if k < KICK_TICKS else [0, 0], c, NL, f)
            tilt = max(tilt, abs(x[2]))
    return max(abs(x[i] / 2 ** f.FP - target[i]) for i in range(2)), tilt / 2 ** f.FP


@pytest.mark.parametrize("group", range(4))
def test_random_switch_sequences_end_on_target(group):
    for seed in range(group * 10, group * 10 + 10):
        err, tilt = fly(sequence(seed))
        assert err < 1e-3 and tilt < 0.8, (seed, err, tilt)


@pytest.mark.parametrize("seed", [759, 831])
def test_the_ramp_is_what_saves_the_drone(seed):
    """Two sequences that lose the drone when the reference jumps, and not with the ramp."""
    err, tilt = fly(sequence(seed), ramp=None)
    assert err > 1 and tilt > 3
    err, tilt = fly(sequence(seed))
    assert err < 1e-3 and tilt < 0.8

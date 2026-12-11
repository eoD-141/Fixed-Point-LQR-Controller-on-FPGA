"""Tests for the fixed-point formats, the bit-exact integer twin and the generator."""
import dataclasses
import json
import re

import numpy as np
import pytest

from model import formats, gains, gen_params, params, plant, twin
from model.fixed import QFormat, quantize

P = params.PARAMS
N = 5000  # 5 s at Ts = 1 ms
STEP_REF = np.array([1.0, 1.0, 0.0, 0.0, 0.0, 0.0])
UFF = P["m"] * P["g"] / 2


def _float_model():
    A, B = plant.continuous(P)
    Ad, Bd = plant.discretize(A, B, P["Ts"])
    K = gains.design(Ad, Bd, params.Q_DEFAULT, params.R_DEFAULT)
    return Ad, Bd, K


AD, BD, K = _float_model()


def _float_step():
    return plant.simulate_float(AD, BD, K, np.zeros(6), STEP_REF, N, UFF, 0.0, P["F_max"])["x"]


def _twin_states(r, f):
    """(n+1, 6) float array of plant states from a run_loop result."""
    xs = np.array(r["x_p"] + [r["x_p_end"]], dtype=float)
    return xs * 2.0 ** -f.FP


def _twin_step(W):
    f = formats.choose(W)
    c = twin.make_consts(f, AD, BD, K, P)
    x_ref = [quantize(v, QFormat(f.W, f.FS))[0] for v in STEP_REF]
    r = twin.run_loop([0] * 6, x_ref, N, c, f)
    return _twin_states(r, f)


def _rms_pos_theta(x, x_float):
    e = (x - x_float)[:, :3]
    return float(np.sqrt(np.mean(e ** 2)))


# --- formats ----------------------------------------------------------------

@pytest.mark.parametrize("W", [8, 12, 18, 24])
def test_formats_fit(W):
    f = formats.choose(W)
    assert f.W == W and f.WP == 32 and f.WP > f.W and f.mode == "nearest"
    fracs = [f.FS, f.FK, f.FU, f.FP, f.FA, f.FB]
    assert all(isinstance(v, int) and v >= 0 for v in fracs)
    assert f.FB + f.FU <= f.FA + f.FP          # plant input shift >= 0
    assert f.FP >= f.FS                        # plant_to_ctrl shift >= 0
    assert f.FK + f.FS - f.FU >= 0             # controller output shift >= 0
    # Range analysis: largest seen value (with 2x headroom) fits each signal format.
    m = formats.range_maxima()
    assert 2 * m["state"] * 2 ** f.FS <= 2 ** (W - 1) - 1
    assert 2 * m["state"] * 2 ** f.FP <= 2 ** (f.WP - 1) - 1
    assert 2 * m["thrust"] * 2 ** f.FU <= 2 ** (W - 1) - 1
    assert 2 * m["gain"] * 2 ** f.FK <= 2 ** (W - 1) - 1
    # ...and is tight: one more fraction bit would not fit.
    assert 2 * m["state"] * 2 ** (f.FS + 1) > 2 ** (W - 1) - 1
    assert 2 * m["thrust"] * 2 ** (f.FU + 1) > 2 ** (W - 1) - 1


def test_formats_match_rtl_plan_shifts():
    # The RTL unit tests (Task 4) use round/sat stages (IN_W, SHIFT, OUT_W) =
    # (39, 14, 18), (19, 4, 8), (51, 20, 24): SHIFT = FK + FS - FU.
    for W, shift in ((18, 14), (8, 4), (24, 20)):
        f = formats.choose(W)
        assert f.FK + f.FS - f.FU == shift


def test_formats_reject_bad_widths():
    with pytest.raises(ValueError):
        formats.choose(7)
    with pytest.raises(ValueError):
        formats.choose(25)
    with pytest.raises(ValueError):
        formats.choose(18, WP=18)


@pytest.mark.parametrize("W,WP", [(18, 19), (8, 9), (24, 25), (18, 33), (12, 34), (24, 40)])
def test_formats_reject_wp_out_of_range(W, WP):
    """WP must satisfy W + 2 <= WP <= 32 (32 = bus width, docs/register_map.md)."""
    with pytest.raises(ValueError, match="WP"):
        formats.choose(W, WP=WP)


@pytest.mark.parametrize("W,WP", [(8, 10), (18, 20), (24, 26), (24, 32)])
def test_formats_accept_wp_boundaries(W, WP):
    f = formats.choose(W, WP=WP)
    assert f.W == W and f.WP == WP


# --- twin arithmetic, hand-checked --------------------------------------------

def _tiny():
    f = formats.Formats(W=8, FS=4, FK=6, FU=4, WP=12, FP=6, FA=8, FB=8, mode="nearest")
    c = twin.Consts(K=[[32, 0, 0, 0, 0, 0], [0, -64, 0, 0, 0, 0]],   # 0.5, -1.0
                    Ad=[[256 if i == j else 0 for j in range(6)] for i in range(6)],
                    Bd=[[0, 0] for _ in range(6)],
                    u_ff=[16, 16], u_hover=[16, 16], u_min=0, u_max=40)
    return f, c


def test_ctrl_step_hand_example():
    f, c = _tiny()
    # e0 = 1.5 - 0.25 = 1.25 (20 in frac 4); acc0 = 32*20 = 640 (frac 10)
    # v0 = round_shift(640, 6) = 10 -> u0 = 16 - 10 = 6
    # e1 = 0.5 (8); acc1 = -64*8 = -512 -> v1 = -8 -> u1 = 24
    u, flags = twin.ctrl_step([24, 8, 0, 0, 0, 0], [4, 0, 0, 0, 0, 0], c, f)
    assert u == [6, 24] and flags == 0


def test_ctrl_step_rounds_half_up_and_flags():
    f, c = _tiny()
    # e0 = 1 (frac 4) -> acc0 = 32 -> v0 = round_shift(32, 6) = 1 (half rounds up)
    u, flags = twin.ctrl_step([1, 0, 0, 0, 0, 0], [0] * 6, c, f)
    assert u == [15, 16] and flags == 0
    # error saturation: -128 - 127 saturates to -128; e1 large -> u1 clamps at u_max
    u, flags = twin.ctrl_step([-128, 100, 0, 0, 0, 0], [127, 0, 0, 0, 0, 0], c, f)
    assert flags & twin.FLAG_ERR_SAT
    # acc0 = 32*-128 = -4096 -> v0 = -64; u0 = 16+64 = 80 -> clamp to 40
    # acc1 = -64*100 = -6400 -> v1 = -100; u1 = 116 -> clamp to 40
    assert u == [40, 40] and flags & twin.FLAG_CLAMP
    # output saturation: K0 = 127/64, e0 = 127 -> acc0 = 16129 -> v0 = 252 -> sat to 127;
    # u0 = 16 - 127 = -111 -> clamp to u_min = 0
    c2 = dataclasses.replace(c, K=[[127, 0, 0, 0, 0, 0], [0] * 6])
    u, flags = twin.ctrl_step([127, 0, 0, 0, 0, 0], [0] * 6, c2, f)
    assert u[0] == 0 and flags & twin.FLAG_OUT_SAT and flags & twin.FLAG_CLAMP


def test_ctrl_step_trunc_mode():
    f, c = _tiny()
    ft = dataclasses.replace(f, mode="trunc")
    # acc0 = 32 -> trunc shift 6 -> 0
    assert twin.ctrl_step([1, 0, 0, 0, 0, 0], [0] * 6, c, ft)[0] == [16, 16]


def test_plant_step_hand_example():
    f, c = _tiny()
    c = dataclasses.replace(c, Bd=[[0, 0], [0, 0], [0, 0], [0, 0], [128, 128], [64, -64]])
    # du = u - u_hover + d = [20-16+1, 16-16+0] = [5, 0] (frac 4)
    # shift = FA+FP-FB-FU = 8+6-8-4 = 2
    # x4: Ad*x = 256*3 = 768; Bd*du = 128*5 << 2 = 2560 -> 3328 >> 8 (round) = 13
    # x5: 64*5 << 2 = 1280 -> 1280 + 128 = 1408 >> 8 = 5
    x, sat = twin.plant_step([0, 0, 0, 0, 3, 0], [20, 16], [1, 0], c, f)
    assert x == [0, 0, 0, 0, 13, 5] and sat is False
    # saturation to WP = 12 bits
    x, sat = twin.plant_step([2047, 0, 0, 0, 0, 0], [16, 16], [0, 0],
                             dataclasses.replace(c, Ad=[[512] + [0] * 5] + c.Ad[1:]), f)
    assert x[0] == 2047 and sat is True


def test_plant_to_ctrl():
    f, _ = _tiny()
    # FP - FS = 2: 6 -> 1.5 -> rounds to 2; -6 -> -1.5 -> -1 (half toward +inf)
    assert twin.plant_to_ctrl([6, -6, 4, 0, 2047, -2048], f) == [2, -1, 1, 0, 127, -128]


def test_run_loop_records_and_dist():
    f = formats.choose(18)
    c = twin.make_consts(f, AD, BD, K, P)
    r0 = twin.run_loop([0] * 6, [0] * 6, 5, c, f)
    assert set(r0) >= {"x_p", "x_c", "u", "flags", "x_p_end"}
    assert len(r0["x_p"]) == len(r0["x_c"]) == len(r0["u"]) == len(r0["flags"]) == 5
    assert r0["x_p"][0] == [0] * 6 and r0["u"][0] == c.u_ff and r0["x_p_end"] == [0] * 6
    d = quantize(0.05, QFormat(f.W, f.FU))[0]
    r1 = twin.run_loop([0] * 6, [0] * 6, 5, c, f, dist={2: [d, -d]})
    assert r1["x_p"][2] == [0] * 6 and r1["x_p"][3] != [0] * 6   # applied at tick 2 only
    # manual replay of the documented per-tick order
    x_p = [0] * 6
    for k in range(5):
        x_c = twin.plant_to_ctrl(x_p, f)
        u, fl = twin.ctrl_step(x_c, [0] * 6, c, f)
        x_new, s = twin.plant_step(x_p, u, [d, -d] if k == 2 else [0, 0], c, f)
        assert (r1["x_p"][k], r1["x_c"][k], r1["u"][k]) == (x_p, x_c, u)
        assert r1["flags"][k] == fl | (twin.FLAG_PLANT_SAT if s else 0)
        x_p = x_new
    assert r1["x_p_end"] == x_p


def test_make_consts_hover():
    f = formats.choose(18)
    c = twin.make_consts(f, AD, BD, K, P)
    q = QFormat(f.W, f.FU)
    assert c.u_ff == c.u_hover == [quantize(UFF, q)[0]] * 2
    assert c.u_min == 0 and c.u_max == quantize(P["F_max"], q)[0]
    assert c.K[0][0] == quantize(K[0, 0], QFormat(f.W, f.FK))[0]
    assert c.Ad[0][0] == 1 << f.FA
    assert c.Bd[5][0] == quantize(BD[5, 0], QFormat(f.WP, f.FB))[0]


# --- closed-loop accuracy -----------------------------------------------------

def test_twin_tracks_float():
    xf = _float_step()
    xt = _twin_step(18)
    err = np.abs(xt - xf).max(axis=0)
    assert err[0] < 0.01 and err[1] < 0.01 and err[2] < 0.01, err


def test_twin_word_length_monotone():
    xf = _float_step()
    e12, e18, e24 = (_rms_pos_theta(_twin_step(W), xf) for W in (12, 18, 24))
    assert e12 >= e18 >= e24, (e12, e18, e24)


def test_plant_error_below_controller_error():
    """Float controller + integer plant vs all-float: plant arithmetic alone (WP=32)."""
    xf = _float_step()
    f = formats.choose(18)
    c = twin.make_consts(f, AD, BD, K, P)
    # Feed the plant u with as many fraction bits as its input shift allows (shift 0),
    # so only the plant's own quantization (Ad, Bd, state rounding) remains. Such u
    # words need more than W bits, so the synthetic format also widens W (it only bounds
    # the u/d range check in plant_step).
    fh = dataclasses.replace(f, FU=f.FA + f.FP - f.FB, W=f.WP - 1)
    hover = int(np.floor(UFF * 2 ** fh.FU + 0.5))
    ch = dataclasses.replace(c, u_hover=[hover, hover])
    x_p = [0] * 6
    xs = [x_p]
    for _ in range(N):
        x = np.array(x_p, float) * 2.0 ** -f.FP
        u = np.clip(UFF - K @ (x - STEP_REF), 0.0, P["F_max"])
        u_int = [int(np.floor(v * 2 ** fh.FU + 0.5)) for v in u]
        x_p, _sat = twin.plant_step(x_p, u_int, [0, 0], ch, fh)
        xs.append(x_p)
    x_hyb = np.array(xs, float) * 2.0 ** -f.FP
    e_plant = _rms_pos_theta(x_hyb, xf)
    e_ctrl = _rms_pos_theta(_twin_step(18), xf)
    assert e_plant < 0.1 * e_ctrl, (e_plant, e_ctrl)


# --- generator ----------------------------------------------------------------

def test_generator_roundtrip(tmp_path):
    vh, js = tmp_path / "lqr_params.vh", tmp_path / "default.json"
    gen_params.main(W=18, WP=32, out_vh=str(vh), out_json=str(js))
    text = vh.read_text()
    assert re.search(r"^`define LQR_W 18$", text, re.M)
    f = formats.choose(18)
    c = twin.make_consts(f, AD, BD, K, P)
    data = json.loads(js.read_text())
    assert data["K"] == c.K
    assert data["u_hover"] == c.u_hover and data["Ad"] == c.Ad and data["Bd"] == c.Bd
    for name in ("FS", "FK", "FU", "WP", "FP", "FA", "FB"):
        assert re.search(rf"^`define LQR_{name} {getattr(f, name)}$", text, re.M)

    def vec(name, width):
        m = re.search(rf"^`define LQR_{name} (\d+)'h([0-9a-f_]+)$", text, re.M)
        assert m, name
        n, val = int(m.group(1)), int(m.group(2).replace("_", ""), 16)
        assert n % width == 0
        return [((val >> (i * width)) & ((1 << width) - 1)) for i in range(n // width)]

    def signed(v, w):
        return v - (1 << w) if v >> (w - 1) else v

    k_flat = [signed(v, f.W) for v in vec("K_RESET", f.W)]
    assert k_flat == c.K[0] + c.K[1]          # row-major, element 0 in LSBs
    assert [signed(v, f.W) for v in vec("UHOVER", f.W)] == c.u_hover
    assert [signed(v, f.W) for v in vec("UFF", f.W)] == c.u_ff
    assert [signed(v, f.W) for v in vec("UMIN", f.W)] == [c.u_min]
    assert [signed(v, f.W) for v in vec("UMAX", f.W)] == [c.u_max]
    assert [signed(v, f.WP) for v in vec("AD", f.WP)] == sum(c.Ad, [])
    assert [signed(v, f.WP) for v in vec("BD", f.WP)] == sum(c.Bd, [])


def test_generator_other_width(tmp_path):
    vh, js = tmp_path / "p.vh", tmp_path / "p.json"
    gen_params.main(W=8, out_vh=str(vh), out_json=str(js))
    assert re.search(r"^`define LQR_W 8$", vh.read_text(), re.M)
    assert json.loads(js.read_text())["formats"]["W"] == 8


# --- input hardening ----------------------------------------------------------

def test_twin_coerces_numpy_ints():
    """numpy int64 inputs give the same result as Python ints (no int64 wrap)."""
    # Twin-only format, wider than the hardware allows (choose() caps WP at the 32-bit bus);
    # these are the fractions choose(24, WP=34) used to give. Ad_ij * x_p_j ~ 2^65 here.
    f = formats.Formats(W=24, FS=19, FK=23, FU=22, WP=34, FP=29, FA=32, FB=32, mode="nearest")
    c = twin.make_consts(f, AD, BD, K, P)
    big = (1 << (f.WP - 1)) - 1            # Ad_ij * x_p_j ~ 2^65 overflows int64
    x_p = [big] * 6
    u, d = [c.u_max, c.u_min], [3, -3]
    assert twin.plant_step(np.array(x_p, dtype=np.int64), np.array(u, dtype=np.int64),
                           np.array(d, dtype=np.int64), c, f) == twin.plant_step(x_p, u, d, c, f)
    x_c = twin.plant_to_ctrl(x_p, f)
    assert twin.plant_to_ctrl(np.array(x_p, dtype=np.int64), f) == x_c
    assert all(type(v) is int for v in x_c)
    hi = (1 << (f.W - 1)) - 1
    xc, xr = [hi, -hi - 1, 5, -5, hi, 0], [-hi - 1, hi, 0, 0, 0, hi]
    got = twin.ctrl_step(np.array(xc, dtype=np.int64), np.array(xr, dtype=np.int64), c, f)
    assert got == twin.ctrl_step(xc, xr, c, f)
    assert all(type(v) is int for v in got[0]) and type(got[1]) is int


def test_twin_rejects_out_of_range_inputs():
    f = formats.choose(18)
    c = twin.make_consts(f, AD, BD, K, P)
    over, over_p = 1 << (f.W - 1), 1 << (f.WP - 1)
    z6 = [0] * 6
    with pytest.raises(ValueError):
        twin.ctrl_step([over, 0, 0, 0, 0, 0], z6, c, f)
    with pytest.raises(ValueError):
        twin.ctrl_step(z6, [0, 0, -over - 1, 0, 0, 0], c, f)
    with pytest.raises(ValueError):
        twin.plant_step([over_p, 0, 0, 0, 0, 0], c.u_ff, [0, 0], c, f)
    with pytest.raises(ValueError):
        twin.plant_step(z6, [over, 0], [0, 0], c, f)
    with pytest.raises(ValueError):
        twin.plant_step(z6, c.u_ff, [0, -over - 1], c, f)
    with pytest.raises(ValueError):
        twin.plant_to_ctrl([0, 0, 0, 0, 0, -over_p - 1], f)
    # limits themselves are accepted
    twin.ctrl_step([over - 1] * 6, [-over] * 6, c, f)
    twin.plant_to_ctrl([over_p - 1] * 6, f)


def test_mode_pmode_independent():
    import random
    f = formats.choose(18)
    c = twin.make_consts(f, AD, BD, K, P)
    ft = dataclasses.replace(f, mode="trunc")
    fp = dataclasses.replace(f, pmode="trunc")
    rng = random.Random(1)
    differs = False
    for _ in range(50):
        x = [rng.randint(-(1 << 24), 1 << 24) for _ in range(6)]
        u = [rng.randint(0, c.u_max) for _ in range(2)]
        d = [rng.randint(-500, 500) for _ in range(2)]
        ref = twin.plant_step(x, u, d, c, f)
        assert twin.plant_step(x, u, d, c, ft) == ref          # controller mode: no effect
        differs |= twin.plant_step(x, u, d, c, fp) != ref      # plant mode: effect
    assert differs


def test_choose_pmode():
    f, ft = formats.choose(18), formats.choose(18, pmode="trunc")
    assert ft.pmode == "trunc" and f.pmode == "nearest"
    assert dataclasses.replace(ft, pmode="nearest") == f
    with pytest.raises(ValueError):
        formats.choose(18, pmode="bogus")

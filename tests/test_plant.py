import numpy as np
from model import params, plant, gains

P = params.PARAMS


def _K():
    A, B = plant.continuous(P)
    Ad, Bd = plant.discretize(A, B, P["Ts"])
    return Ad, Bd, gains.design(Ad, Bd, params.Q_DEFAULT, params.R_DEFAULT)


def test_hover_equilibrium():
    f = plant.nonlinear_deriv(np.zeros(6), [P["m"] * P["g"] / 2] * 2, P)
    assert np.allclose(f, 0, atol=1e-12)


def test_linear_matches_nonlinear_small_angle():
    A, B = plant.continuous(P)
    x = np.array([0, 0, 0.01, 0, 0, 0.0])
    dF = np.array([0.004, -0.004])  # differential only: sum stays at m*g
    nl = plant.nonlinear_deriv(x, np.array([P["m"] * P["g"] / 2] * 2) + dF, P)
    lin = A @ x + B @ dF
    assert abs(nl[3] - lin[3]) <= 1e-3 * abs(lin[3])          # x accel
    assert abs(nl[5] - lin[5]) <= 1e-3 * abs(lin[5])          # theta accel
    assert abs(nl[4] - lin[4]) <= 1e-3 * P["g"]               # z accel (lin = 0)
    assert np.allclose(nl[:3], lin[:3])


def test_closed_loop_stable():
    Ad, Bd, K = _K()
    assert K.shape == (2, 6)
    assert np.all(np.abs(np.linalg.eigvals(Ad - Bd @ K)) < 1)


def test_step_settles():
    Ad, Bd, K = _K()
    uff = np.array([P["m"] * P["g"] / 2] * 2)
    r = plant.simulate_float(Ad, Bd, K, np.zeros(6), np.array([1, 1, 0, 0, 0, 0.0]),
                             5000, uff, 0.0, P["F_max"])
    x, u = r["x"], r["u"]
    assert x.shape == (5001, 6) and u.shape == (5000, 2)
    assert abs(x[-1, 0] - 1) < 0.02 and abs(x[-1, 1] - 1) < 0.02
    assert u.min() >= 0 and u.max() <= P["F_max"]

"""Planar quadrotor plant (float). States [px, pz, theta, vx, vz, omega]."""
import numpy as np
from scipy.signal import cont2discrete


def continuous(p):
    """Linearized about hover, deviation thrusts dF1, dF2 as inputs."""
    A = np.zeros((6, 6))
    A[0, 3] = A[1, 4] = A[2, 5] = 1.0
    A[3, 2] = -p["g"]
    B = np.zeros((6, 2))
    B[4, :] = 1.0 / p["m"]
    B[5, 0] = p["L"] / p["I"]
    B[5, 1] = -p["L"] / p["I"]
    return A, B


def discretize(A, B, Ts):
    Ad, Bd, *_ = cont2discrete((A, B, np.eye(6), np.zeros((6, 2))), Ts, method="zoh")
    return Ad, Bd


def nonlinear_deriv(x, u, p):
    """x' for absolute thrusts u = [F1, F2]."""
    x = np.asarray(x, float)
    F1, F2 = float(u[0]), float(u[1])
    th = x[2]
    S = F1 + F2
    return np.array([
        x[3], x[4], x[5],
        -S * np.sin(th) / p["m"],
        S * np.cos(th) / p["m"] - p["g"],
        p["L"] * (F1 - F2) / p["I"],
    ])


def simulate_float(Ad, Bd, K, x0, x_ref, n, u_ff, u_min, u_max, d=None):
    """Discrete linear closed loop: u = clamp(u_ff - K(x-x_ref)); plant input u-u_ff(+d[k])."""
    x_ref = np.asarray(x_ref, float)
    u_ff = np.broadcast_to(np.asarray(u_ff, float), (2,))
    u_min = np.broadcast_to(np.asarray(u_min, float), (2,))
    u_max = np.broadcast_to(np.asarray(u_max, float), (2,))
    x = np.zeros((n + 1, 6))
    u = np.zeros((n, 2))
    x[0] = x0
    for k in range(n):
        u[k] = np.clip(u_ff - K @ (x[k] - x_ref), u_min, u_max)
        din = u[k] - u_ff
        if d is not None:
            din = din + d[k]
        x[k + 1] = Ad @ x[k] + Bd @ din
    return {"x": x, "u": u}

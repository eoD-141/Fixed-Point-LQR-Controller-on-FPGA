"""Float nonlinear planar quadrotor, one tick at a time (absolute thrusts).

State [px, pz, theta, vx, vz, omega]; input F = [F1, F2] in newtons (hover
thrust per rotor is m*g/2; the disturbance d of the closed loop is added to F).

step_float is the reference for the integer twin: thrusts are held over Ts and
the acceleration is evaluated at the start of the tick (constant-acceleration
step):  dv = Ts*a;  p' = p + Ts*(v + dv/2);  v' = v + dv.
theta'' is exactly constant over a tick, so (theta, omega) are exact; at
theta = 0 it equals the ZOH linear plant's z and theta chains.

test_large_angle_recovers uses theta0 = 1.0 rad (the LQR gains still recover
from 57 degrees; no reduction was needed).
"""
import numpy as np

from model.params import PARAMS
from model.plant import nonlinear_deriv


def step_float(x, F, p=PARAMS):
    """One Ts tick, constant-acceleration step."""
    x = np.asarray(x, float)
    Ts = p["Ts"]
    a = nonlinear_deriv(x, F, p)[3:]
    dv = Ts * a
    out = np.empty(6)
    out[:3] = x[:3] + Ts * (x[3:] + dv / 2)
    out[3:] = x[3:] + dv
    return out


def step_rk4(x, F, p=PARAMS, substeps=20):
    """Continuous-time truth: RK4 over Ts with thrusts held constant."""
    x = np.asarray(x, float)
    h = p["Ts"] / substeps
    for _ in range(substeps):
        k1 = nonlinear_deriv(x, F, p)
        k2 = nonlinear_deriv(x + h / 2 * k1, F, p)
        k3 = nonlinear_deriv(x + h / 2 * k2, F, p)
        k4 = nonlinear_deriv(x + h * k3, F, p)
        x = x + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
    return x


def simulate_float_nl(K, x0, x_ref, n, u_ff, u_min, u_max, d=None, p=PARAMS, stepper=step_float):
    """Closed loop u = clip(u_ff - K(x-x_ref)); plant gets u + d[k]."""
    x_ref = np.asarray(x_ref, float)
    u_ff = np.broadcast_to(np.asarray(u_ff, float), (2,))
    u_min = np.broadcast_to(np.asarray(u_min, float), (2,))
    u_max = np.broadcast_to(np.asarray(u_max, float), (2,))
    x = np.zeros((n + 1, 6))
    u = np.zeros((n, 2))
    x[0] = x0
    for k in range(n):
        u[k] = np.clip(u_ff - K @ (x[k] - x_ref), u_min, u_max)
        F = u[k] if d is None else u[k] + d[k]
        x[k + 1] = stepper(x[k], F, p)
    return {"x": x, "u": u}

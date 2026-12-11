"""Closed-loop scenarios for the nonlinear plant (lqr_system PLANT=1).

SCENARIOS_NL has the same schema and units as sim/scenarios.SCENARIOS (metres, radians, m/s,
rad/s, newtons; `scenarios.to_ints` converts them). The controller is the same linear LQR, so
these probe how it copes with the nonlinear plant:

    nl_hover           origin, zero reference: stays at the origin (absolute thrust = hover)
    nl_step_x          1 m step in px (tilt up to ~0.64 rad, brief thrust clamp)
    nl_large_angle     theta0 = 1.0 rad (the largest start angle Task 4 found recoverable)
    nl_large_step      3 m step in px: thrust clamps for most of the run, theta peaks near
                       1.9 rad (past pi/2, so the CORDIC fold-and-negate path is exercised)
    nl_freefall_kick   d = -F_max on both rotors for 20 ms (absolute F = u + d goes negative:
                       free fall), then the controller recovers

Sizes are a few hundred ticks (Ts = 1 ms) to keep the RTL suite fast; the tests compare RTL
with the twin tick by tick, they do not require the runs to converge.
"""
from model.params import PARAMS

_FMAX = PARAMS["F_max"]

SCENARIOS_NL = {
    "nl_hover": {"x0": [0.0] * 6, "x_ref": [0.0] * 6, "n_ticks": 100, "dist": {}},
    "nl_step_x": {"x0": [0.0] * 6, "x_ref": [1.0, 0.0, 0.0, 0.0, 0.0, 0.0], "n_ticks": 300,
                  "dist": {}},
    "nl_large_angle": {"x0": [0.0, 0.0, 1.0, 0.0, 0.0, 0.0], "x_ref": [0.0] * 6,
                       "n_ticks": 300, "dist": {}},
    "nl_large_step": {"x0": [0.0] * 6, "x_ref": [3.0, 0.0, 0.0, 0.0, 0.0, 0.0], "n_ticks": 400,
                      "dist": {}},
    "nl_freefall_kick": {"x0": [0.0] * 6, "x_ref": [0.0] * 6, "n_ticks": 300,
                         "dist": {k: [-_FMAX, -_FMAX] for k in range(20)}},
}

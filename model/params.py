"""Physical parameters of the planar quadrotor (Crazyflie 2.x class, 27 g nano quad).

See SOURCE (URL actually opened) and the per-value provenance notes below.
"""
import numpy as np

SOURCE = "https://arxiv.org/pdf/2404.07837"

# Values and provenance
# -----------------------------------------------------------------------------
# Primary reference: J. Foerster, "System Identification of the Crazyflie 2.0
# Nano Quadrocopter", ETH Zurich bachelor thesis, 2015
# (http://hdl.handle.net/20.500.11850/214143). The thesis PDF host was NOT
# reachable from the build container (network policy), so the thesis numbers
# below were taken from sources I could open that quote it:
#
#  * m = 0.027 kg and Ixx = 1.66e-5 kg m^2 (Foerster row, Table II) : arXiv
#    2404.07837, "Data-Driven System Identification of Quadrotors"
#    (SOURCE above), which tabulates Crazyflie literature values and
#    attributes Ixx=1.660e-05, Iyy=1.670e-05, Izz=2.930e-05, mass 2.700e-02
#    to Foerster's thesis.
#  * Thrust fit (Foerster Eq., quoted in bitcraze/crazyflie-simulation issue
#    #60, https://www.github.com/bitcraze/crazyflie-simulation/issues/60):
#        thrust_per_motor[N] = 2.130295e-11*cmd^2 + 1.032633e-6*cmd + 5.484560e-4
#    with cmd the 16-bit motor command (0..65535). Evaluated at cmd=65535 this
#    gives 0.15971 N per motor.
#  * Geometry: Bitcraze Crazyflie 2.1 datasheet
#    (https://www.bitcraze.io/documentation/hardware/crazyflie_2_1/crazyflie_2_1-datasheet.pdf)
#    gives motor-to-motor size 92x92 mm. ASSUMPTION (not verifiable from the
#    opened pages): this is the diagonal motor-to-motor distance, i.e. arm
#    length 46 mm with motors in an X layout at 45 deg to the body axes.
#
# Mapping to the planar (x-z) model:
#  * m  = 0.027 kg (Foerster).
#  * I  = Ixx = 1.66e-5 kg m^2: moment of inertia about the body x (roll)
#    axis, which is the axis the planar model rotates about.
#  * Rotor 1 / rotor 2 = the two motors on each side of the roll axis; each
#    planar "rotor" is therefore a pair of motors. L is the lateral lever arm
#    of each pair: 0.046 m * sin(45 deg) = 0.03253 m.
#  * F_max = 2 motors * 0.15971 N = 0.31943 N per planar rotor (derived from
#    the thrust fit at full command). Hover per rotor = m*g/2 = 0.1324 N, so
#    max thrust/weight = 2.4.
#  * g = 9.81 m/s^2: standard gravity g_n = 9.80665 m/s^2 (980.665 cm/s^2, conventional
#    value fixed by the 3rd CGPM, 1901, Declaration 2:
#    https://www.bipm.org/committees/cg/cgpm/3-1901/resolution-2), rounded to 3 significant
#    digits (+0.034 %). 9.81 is kept because every generated constant derives from it.
#    Ts = 1 ms (design choice, spec section 5).
_m = 0.027
_Ixx = 1.66e-5
_arm = 0.046
_cmd_max = 65535.0
_f_motor_max = 2.130295e-11 * _cmd_max**2 + 1.032633e-6 * _cmd_max + 5.484560e-4

PARAMS = {
    "m": _m,
    "I": _Ixx,
    "L": _arm * np.sin(np.pi / 4),
    "g": 9.81,
    "F_max": 2.0 * _f_motor_max,
    "Ts": 0.001,
}

# Bryson's rule: Q_ii = 1/x_max_i^2, R_jj = 1/u_max_j^2.
# Chosen maximum acceptable deviations (documented design choices):
#   px, pz      0.20 m
#   theta       0.35 rad  (~20 deg)
#   vx, vz      0.50 m/s
#   omega       3.0 rad/s
#   delta F     0.10 N  (about 75 % of hover thrust per rotor)
_X_MAX = np.array([0.20, 0.20, 0.35, 0.50, 0.50, 3.0])
_U_MAX = np.array([0.10, 0.10])
Q_DEFAULT = np.diag(1.0 / _X_MAX**2)
R_DEFAULT = np.diag(1.0 / _U_MAX**2)

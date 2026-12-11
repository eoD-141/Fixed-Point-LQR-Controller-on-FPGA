"""Physical parameters of the planar quadrotor (Crazyflie 2.x class, 27 g nano quad).

SOURCE is the secondary table this model was first built from; it is kept because the generated\nvectors record it. The primary source for each value is in the provenance notes below.
"""
import numpy as np

SOURCE = "https://arxiv.org/pdf/2404.07837"

# Values and provenance (primary sources checked 2026-12-11)
# -----------------------------------------------------------------------------
# Primary reference: J. Foerster, "System Identification of the Crazyflie 2.0
# Nano Quadrocopter", ETH Zurich bachelor thesis, 2015
# (http://hdl.handle.net/20.500.11850/214143, DOI 10.3929/ethz-b-000214143),
# read from the ETH Research Collection full text. Earlier versions of this
# file quoted it second-hand via arXiv 2404.07837 Table II.
#
#  * Ixx = 1.66e-5 kg m^2. Foerster Appendix A ("Overview Results") gives the
#    inertia matrix (eq. 2.18) with diagonal Ixx = 16.571710e-6,
#    Iyy = 16.655602e-6, Izz = 29.261652e-6 kg m^2 and products of inertia
#    0.83e-6, 0.72e-6, 1.80e-6 kg m^2 (ignored in the planar model). 1.66e-5 is
#    Ixx rounded to 3 significant digits (+0.17 %).
#  * m = 0.027 kg. Bitcraze Crazyflie 2.0 datasheet Rev 2
#    (https://www.bitcraze.io/documentation/hardware/crazyflie_2_0/crazyflie_2_0-datasheet.pdf),
#    "Takeoff weight: 27g". NOTE: arXiv 2404.07837 attributes 0.027 kg to
#    Foerster, but Foerster Appendix A states "m = 28.0 g" for his unit
#    (+3.7 %). The Crazyflie 2.1 datasheet Rev 3 gives 29 g. 27 g is kept; the
#    LQR design tolerates this spread, and every generated constant derives
#    from it.
#  * Thrust fit, Foerster eq. (3.3), confirmed in the thesis text:
#        thrust_per_motor[N] = 2.130295e-11*cmd^2 + 1.032633e-6*cmd + 5.484560e-4
#    with cmd the 16-bit motor command (0..65535). Evaluated at cmd=65535 this
#    gives 0.15971 N per motor.
#  * Arm length 46 mm, centre of mass to motor axis. Greiff, "Modelling and
#    Control of the Crazyflie Quadrotor for Aggressive and Autonomous Flight by
#    Optical Flow Driven State Estimation", Lund MSc thesis 2017: "each motor
#    axis is l [m] from the centre of mass" (sec. 2) and "l = 0.046 [m]"
#    (App. A.1), with roll torque k*l*(...)/sqrt(2) in the cross configuration
#    (eq. 2.9), i.e. the same L = l*sin(45 deg) used below. Consistent with the
#    Bitcraze 2.0/2.1 datasheets: "92x92x29mm (motor-to-motor and including
#    motor mount feet)", and the 2.1 mechanical drawing, whose bare PCB
#    measures 80.0 mm tip to tip on the diagonal and 56.65 mm between adjacent
#    arm tips (80.0/sqrt(2) = 56.6), so the 92 mm figure is a diagonal.
#
# Mapping to the planar (x-z) model:
#  * m  = 0.027 kg (Bitcraze Crazyflie 2.0 datasheet takeoff weight).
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

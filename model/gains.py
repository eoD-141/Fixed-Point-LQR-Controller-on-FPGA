"""Discrete LQR gain design (float)."""
import control
import numpy as np


def design(Ad, Bd, Q, R):
    K, _S, _E = control.dlqr(Ad, Bd, Q, R)
    return np.asarray(K)

"""
system_model.py
===============
Builds the state-space representation and all four transfer functions
for the two-tank system.

State vector  x = [h1, h2]
Input         u = q_in
Outputs       y = [q_out, q1, h1, h2]   (index 0-3)

Dynamics
--------
  dh1/dt = -h1/(A1*R1)  +  h2/(A1*R1)  +  q_in/A1
  dh2/dt =  h1/(A2*R1)  -  h2*(1/(A2*R1) + 1/(A2*R2))

Output equations
----------------
  q_out = h2 / R2
  q1    = (h1 - h2) / R1  =  h1/R1 - h2/R1
  h1    = h1
  h2    = h2
"""

import numpy as np
from scipy import signal
from config import TANK1_AREA as A1, TANK2_AREA as A2, \
                   VALVE1_RES as R1, VALVE2_RES as R2


# ── Build matrices once at import time ────────────────────────────────────────
def _build_state_space():
    F = np.array([
        [-1/(A1*R1),  1/(A1*R1)],
        [ 1/(A2*R1), -(1/(A2*R1) + 1/(A2*R2))]
    ])                                          # system  (2×2)

    G = np.array([[1/A1],
                  [0   ]])                      # input   (2×1)

    H = np.array([
        [0,     1/R2],     # q_out
        [1/R1, -1/R1],     # q1
        [1,     0   ],     # h1
        [0,     1   ],     # h2
    ])                                          # output  (4×2)

    J = np.zeros((4, 1))                        # feedthrough

    return signal.StateSpace(F, G, H, J)


STATE_SPACE = _build_state_space()

# Denominator shared by all TFs:  A1*A2*R1*R2·s² + (A2*R2 + A1*R2 + A1*R1)·s + 1
DENOM = np.array([
    A1*A2*R1*R2,
    A2*R2 + A1*R2 + A1*R1,
    1.0
])


# ── Transfer functions built directly from analytical formulas ────────────────
# All share denominator: A1*A2*R1*R2 s² + (A2*R2+A1*R2+A1*R1) s + 1

# H2(s)/Qin(s) = R2 / den
TF_H2 = signal.TransferFunction(
    [R2],
    DENOM
)

# H1(s)/Qin(s) = (A2*R1*R2 s + R1+R2) / den
TF_H1 = signal.TransferFunction(
    [A2*R1*R2, R1+R2],
    DENOM
)

# Q1(s)/Qin(s) = (A2*R2 s + 1) / den   [using q1=(h1-h2)/R1]
TF_Q1 = signal.TransferFunction(
    [A2*R2, 1.0],
    DENOM
)

# Qout(s)/Qin(s) = H2/R2 => same numerator as H2/R2
TF_QOUT = signal.TransferFunction(
    [1.0],
    DENOM
)


def poles_of_h2():
    """Return poles of H2/Qin."""
    return np.roots(np.atleast_1d(TF_H2.den))


def natural_freq_and_damping(den_coeffs=None):
    """
    For a 2nd-order denominator  a·s² + b·s + c  return (wn, zeta).
    Uses DENOM by default.
    """
    if den_coeffs is None:
        den_coeffs = DENOM
    a, b, c = den_coeffs
    wn   = np.sqrt(c / a)
    zeta = b / (2 * a * wn)
    return wn, zeta


def closed_loop_h2(Kp: float) -> signal.TransferFunction:
    """
    Unity-feedback closed-loop for H2 with proportional gain Kp.
    CL = Kp·G_H2 / (1 + Kp·G_H2)
    Numerator  = Kp * num_g
    Denominator = den_g + Kp * num_g  (padded to same length)
    """
    num_g = np.atleast_1d(TF_H2.num).copy()
    den_g = np.atleast_1d(TF_H2.den).copy()

    cl_num = Kp * num_g
    cl_den = den_g.copy()
    pad = len(cl_den) - len(cl_num)
    cl_den[pad:] += cl_num
    return signal.TransferFunction(cl_num, cl_den)


def closed_loop_pid(Kp: float, Ki: float, Kd: float) -> signal.TransferFunction:
    """
    PID: C(s) = (Kd s² + Kp s + Ki) / s
    Closed-loop with unity feedback around H2.
    """
    num_g = np.atleast_1d(TF_H2.num).copy()
    den_g = np.atleast_1d(TF_H2.den).copy()

    c_num = np.array([Kd, Kp, Ki])
    c_den = np.array([1.0, 0.0])          # s

    ol_num = np.polymul(c_num, num_g)
    ol_den = np.polymul(c_den, den_g)

    length = max(len(ol_den), len(ol_num))
    cl_den = np.zeros(length)
    cl_den[length - len(ol_den):] += ol_den
    cl_den[length - len(ol_num):] += ol_num

    return signal.TransferFunction(ol_num, cl_den)


def closed_loop_h1_with_proportional(Kp: float = 1.0) -> signal.TransferFunction:
    """
    H1 closed-loop response when using P controller on H2.
    Analytical result:
       H1/Hd = (A2*R1*R2·s + R1+R2) / (DENOM[0]·s² + DENOM[1]·s + 1 + R2*Kp)
    """
    num = np.array([A2*R1*R2, R1+R2])
    den = np.array([DENOM[0], DENOM[1], 1 + R2*Kp])
    return signal.TransferFunction(num, den)


def routh_hurwitz_pid(Kp, Ki, Kd):
    """
    Check Routh-Hurwitz condition for PID closed-loop.
    3rd-order denominator: 360 s³ + (62+4Kd) s² + (1+4Kp) s + 4Ki
    Condition: (62+4Kd)*(1+4Kp) > 360*4*Ki
    Returns (lhs, rhs, is_stable)
    """
    lhs = (DENOM[1] + R2*Kd) * (1 + R2*Kp)
    rhs = DENOM[0] * R2 * Ki
    return lhs, rhs, lhs > rhs

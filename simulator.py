"""
simulator.py
============
Wraps scipy.signal.lsim and provides transient-response metrics
(rise time, peak time, overshoot, settling time, ess).
"""

import numpy as np
from scipy import signal


def run_lsim(tf_system, t_span, u_values):
    """
    Simulate an LTI system with an arbitrary input signal.

    Parameters
    ----------
    tf_system : scipy.signal.TransferFunction
    t_span    : 1-D array of time points
    u_values  : 1-D array of input values (same length as t_span)

    Returns
    -------
    t_out : time array
    y_out : output array
    """
    _, y_out, _ = signal.lsim(tf_system, u_values, t_span)
    return t_span, y_out


def step_response(tf_system, t_span, amplitude=1.0):
    """Convenience wrapper: step input of given amplitude."""
    u = amplitude * np.ones_like(t_span)
    return run_lsim(tf_system, t_span, u)

def transient_metrics(t_arr, y_arr, setpoint, settling_band=0.02):
    y_final = y_arr[-1]
    ess = abs(setpoint - y_final)

    peak_idx  = int(np.argmax(y_arr))
    peak_val  = y_arr[peak_idx]
    peak_time = t_arr[peak_idx]
    overshoot = max(0.0, (peak_val - y_final) / abs(y_final) * 100) if y_final != 0 else 0.0

    # back-calculate wn and zeta from the actual simulated response
    # tp = pi/wd  =>  wd = pi/tp
    wd = np.pi / peak_time if peak_time > 0 else np.nan

    # Mp fraction (not percent)
    mp_frac = (peak_val - y_final) / abs(y_final) if y_final != 0 else 0.0
    mp_frac = max(mp_frac, 1e-9)

    # from Mp = exp(-zeta*pi / sqrt(1-zeta^2))
    # ln(Mp) = -zeta*pi / sqrt(1-zeta^2)
    # solving: zeta = |ln(Mp)| / sqrt(pi^2 + ln(Mp)^2)
    ln_mp = np.log(mp_frac)
    zeta  = abs(ln_mp) / np.sqrt(np.pi**2 + ln_mp**2)

    # wn = wd / sqrt(1 - zeta^2)
    wn = wd / np.sqrt(max(1 - zeta**2, 1e-12))

    # tr = (pi - arccos(zeta)) / wd
    rise_time = (np.pi - np.arccos(zeta)) / wd if not np.isnan(wd) else np.nan

    # ts = 4 / (zeta * wn)  -- 2% criterion
    settling_time = 4.0 / (zeta * wn) if (zeta > 0 and wn > 0) else np.nan

    return {
        "rise_time"     : rise_time,
        "peak_time"     : peak_time,
        "peak_value"    : peak_val,
        "overshoot_pct" : overshoot,
        "settling_time" : settling_time,
        "ess"           : ess,
    }


def simulate_mimo_openloop(state_space, t_span, u_values):
    """
    Simulate a MIMO state-space system (scipy StateSpace).
    Returns t_out, y_matrix where y_matrix[:, k] is the k-th output.
    """
    t_out, y_out, _ = signal.lsim(state_space, u_values, t_span)
    return t_out, y_out

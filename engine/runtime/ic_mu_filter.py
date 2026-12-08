"""Causal iC-MU FILT5 angle-filter equivalent for the unwrapped magnetic encoder.

iC-Haus iC-MU Series Rev B1, Figure 34 (page 42) reports phase latency versus
magnetic sine frequency, not versus the trajectory oscillation frequency. The
knots below are digitised from that figure. The chip's internal coefficients and
transient response are unpublished. This one-pole equivalent reproduces the
specified steady angular lag on a constant-speed shaft, including at sub-tick
latencies. Its response during acceleration is a model assumption.
"""
import math

import numpy as np
from numba import njit


# Omit repeated points on the horizontal plateau and the PDF path end-cap.
_FREQUENCY_HZ = np.array([
    9.98855, 12.5813, 15.8470, 19.9322, 25.1060, 31.6228, 39.7747, 50.0990,
    63.0127, 79.3690, 99.9709, 125.742, 158.381, 199.492, 250.914, 316.044,
    398.080, 500.699, 630.666, 793.243, 999.146, 1258.50, 1582.89, 1993.76,
    2511.29, 3158.66, 3978.55, 5011.27, 6303.11, 7939.21, 10000.0,
])
_LATENCY_S = 1e-6 * np.array([
    655.66834, 646.28210, 595.12908, 537.96634, 478.33779, 420.95457, 367.41676,
    317.40546, 273.06454, 232.99691, 197.98419, 167.89203, 141.49257, 118.75561,
    99.66987, 83.13792, 69.34807, 57.72545, 47.85390, 39.67046, 32.81821,
    27.09387, 22.32214, 18.39034, 15.12038, 12.43155, 10.19991, 8.36887,
    6.85246, 5.59917, 4.58462,
])
_LOG_FREQUENCY = np.log(_FREQUENCY_HZ)
_LOG_LATENCY = np.log(_LATENCY_S)


@njit(cache=True, nogil=True)
def filt5_phase_latency_s(frequency_hz):
    """Typical latency from the datasheet's log-log axes; hold the endpoints."""
    if frequency_hz <= _FREQUENCY_HZ[0]:
        return _LATENCY_S[0]
    if frequency_hz >= _FREQUENCY_HZ[-1]:
        return _LATENCY_S[-1]
    x = math.log(frequency_hz)
    lo = 0
    hi = _LOG_FREQUENCY.size - 1
    while hi - lo > 1:
        mid = (lo + hi) >> 1
        if _LOG_FREQUENCY[mid] <= x:
            lo = mid
        else:
            hi = mid
    frac = (x - _LOG_FREQUENCY[lo]) / (_LOG_FREQUENCY[hi] - _LOG_FREQUENCY[lo])
    return math.exp(_LOG_LATENCY[lo] + frac * (_LOG_LATENCY[hi] - _LOG_LATENCY[lo]))


@njit(cache=True, nogil=True)
def ic_mu_filt5(theta_rad, prev_theta_rad, prev_filtered_rad, Ts, mpc):
    """Advance one angle sample before quantisation. Seed both histories at startup angle."""
    sine_frequency = abs(theta_rad - prev_theta_rad) * mpc / (2.0 * math.pi * Ts)
    latency = filt5_phase_latency_s(sine_frequency)
    # For a ramp theta[k]=theta[0]+k*d, the stationary error of this recurrence
    # equals d*latency/Ts. A time-shift of the trace would not filter its noise.
    gain = Ts / (Ts + latency)
    return prev_filtered_rad + gain * (theta_rad - prev_filtered_rad)

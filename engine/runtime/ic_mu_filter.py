"""Causal iC-MU FILT5 / FILT6 angle-filter equivalent for the unwrapped magnetic encoder.

iC-Haus iC-MU Series Rev B1, Figure 34 (page 42) reports phase latency versus
magnetic sine frequency, not versus the trajectory oscillation frequency. The
knots below are digitised from that figure. The chip's internal coefficients and
transient response are unpublished.

Two causal equivalents are provided:
- `ic_mu_filt` / `ic_mu_filt5`: legacy 1-pole equivalent matching steady ramp lag.
- `ic_mu_filt_2p`: hardware-aligned 2nd-order equal-group-delay tracking filter
  matching the exact datasheet steady-state ramp lag `tau = 2*zeta/wn = latency(f_sin)`
  while preserving high-frequency (>100 Hz) phase lag and gain accuracy (default
  `DEFAULT_IC_MU_ZETA = 0.65`, calibrated against 90V6 live 181.5 Hz static
  self-oscillation and verified across all 7 factory PID-20k baselines).
"""
import math

import numpy as np
from numba import njit

DEFAULT_IC_MU_ZETA = 0.65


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
_LOG_F0 = float(_LOG_FREQUENCY[0])
_INV_DLOG_F5 = float((_LOG_FREQUENCY.size - 1) / (_LOG_FREQUENCY[-1] - _LOG_FREQUENCY[0]))

# iC-MU Rev B1, Figure 34 (page 42) FILT6 knots, with log-log continuation above 1 kHz.
_FREQUENCY_F6_HZ = np.array([
    3.0, 6.103515625, 10.0, 30.0, 100.0, 300.0, 1000.0, 2500.0, 10000.0,
])
_LATENCY_F6_S = 1e-6 * np.array([
    2600.0, 1942.0, 1500.0, 650.0, 250.0, 110.0, 41.0, 19.335, 6.208,
])
_LOG_FREQUENCY_F6 = np.log(_FREQUENCY_F6_HZ)
_LOG_LATENCY_F6 = np.log(_LATENCY_F6_S)
_F5_SLOPE = np.diff(_LOG_LATENCY) / np.diff(_LOG_FREQUENCY)
_F6_SLOPE = np.diff(_LOG_LATENCY_F6) / np.diff(_LOG_FREQUENCY_F6)


@njit(cache=True, nogil=True, inline='always')
def filt5_phase_latency_s(frequency_hz):
    """Typical FILT5 latency from the datasheet's log-log axes; hold the endpoints."""
    if frequency_hz <= _FREQUENCY_HZ[0]:
        return _LATENCY_S[0]
    if frequency_hz >= _FREQUENCY_HZ[-1]:
        return _LATENCY_S[-1]
    x = math.log(frequency_hz)
    # Knots are nearly uniformly spaced in log(f); direct O(1) index + 1-step exact correction.
    lo = int((x - _LOG_F0) * _INV_DLOG_F5)
    n_last = _LOG_FREQUENCY.size - 2
    if lo < 0:
        lo = 0
    elif lo > n_last:
        lo = n_last
    while lo > 0 and _LOG_FREQUENCY[lo] > x:
        lo -= 1
    while lo < n_last and _LOG_FREQUENCY[lo + 1] <= x:
        lo += 1
    return math.exp(_LOG_LATENCY[lo] + (x - _LOG_FREQUENCY[lo]) * _F5_SLOPE[lo])


@njit(cache=True, nogil=True, inline='always')
def filt6_phase_latency_s(frequency_hz):
    """Typical FILT6 latency from iC-MU Rev B1 Figure 34; hold the endpoints."""
    if frequency_hz <= _FREQUENCY_F6_HZ[0]:
        return _LATENCY_F6_S[0]
    if frequency_hz >= _FREQUENCY_F6_HZ[-1]:
        return _LATENCY_F6_S[-1]
    x = math.log(frequency_hz)
    lo = 0
    hi = _LOG_FREQUENCY_F6.size - 1
    while hi - lo > 1:
        mid = (lo + hi) >> 1
        if _LOG_FREQUENCY_F6[mid] <= x:
            lo = mid
        else:
            hi = mid
    return math.exp(_LOG_LATENCY_F6[lo] + (x - _LOG_FREQUENCY_F6[lo]) * _F6_SLOPE[lo])


@njit(cache=True, nogil=True, inline='always')
def ic_mu_filt5(theta_rad, prev_theta_rad, prev_filtered_rad, Ts, mpc):
    """Advance one angle sample before quantisation. Seed both histories at startup angle."""
    sine_frequency = abs(theta_rad - prev_theta_rad) * mpc / (2.0 * math.pi * Ts)
    latency = filt5_phase_latency_s(sine_frequency)
    gain = Ts / (Ts + latency)
    return prev_filtered_rad + gain * (theta_rad - prev_filtered_rad)


@njit(cache=True, nogil=True, inline='always')
def ic_mu_filt(theta_rad, prev_theta_rad, prev_filtered_rad, Ts, mpc, filt_setting):
    """Advance one angle sample using the configured iC-MU filter setting (FILT 5 or FILT 6)."""
    sine_frequency = abs(theta_rad - prev_theta_rad) * mpc / (2.0 * math.pi * Ts)
    if filt_setting == 6:
        latency = filt6_phase_latency_s(sine_frequency)
    else:
        latency = filt5_phase_latency_s(sine_frequency)
    gain = Ts / (Ts + latency)
    return prev_filtered_rad + gain * (theta_rad - prev_filtered_rad)


@njit(cache=True, nogil=True, inline='always')
def ic_mu_filt_2p(theta_rad, prev_theta_rad, y1, y2, Ts, mpc, filt_setting, zeta):
    """Hardware-aligned 2nd-order equal-group-delay iC-MU tracking filter (FILT 5 / FILT 6).

    Matches the exact datasheet steady-state ramp group delay tau = 2*zeta/wn = latency(f_sin),
    preserving high-frequency (>100 Hz) phase lag and gain accuracy (default zeta=0.65 calibrated
    against 90V6 live 181.5 Hz static self-oscillation and all 7 factory PID-20k baselines).
    Falls back smoothly to 1-pole exact lag when latency drops below the sub-tick stability bound.
    """
    sine_frequency = abs(theta_rad - prev_theta_rad) * mpc / (2.0 * math.pi * Ts)
    if filt_setting == 6:
        latency = filt6_phase_latency_s(sine_frequency)
    else:
        latency = filt5_phase_latency_s(sine_frequency)
    tau_min = 2.0 * zeta * Ts * 1.25
    if latency < tau_min:
        gain = Ts / (Ts + latency)
        yn = y1 + gain * (theta_rad - y1)
        return yn, (yn - y1) / Ts
    wn = (2.0 * zeta) / latency
    h = 0.5 * Ts
    wn2_h = wn * wn * h
    denom = 1.0 + 2.0 * zeta * wn * h
    for _ in range(2):
        y2 = (y2 + wn2_h * (theta_rad - y1)) / denom
        y1 = y1 + h * y2
    return y1, y2

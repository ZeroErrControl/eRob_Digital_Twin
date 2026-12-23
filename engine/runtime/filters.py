"""Shared ZOH filter discretization with a bounded cache of fixed coefficients.

Each public call returns independent arrays; only the matrix exponential is
cached, so changing filter settings or sampling periods selects new coefficients.
"""
from functools import lru_cache

import numpy as np
from scipy.linalg import expm

from .ic_mu_filter import DEFAULT_IC_MU_ZETA


def paired_encoder_filter_config(enc):
    """Return (motor_mpc, load_mpc, motor_filt, load_filt) for configured iC-MU FILT5/FILT6 sensors."""
    config = getattr(enc, "encoder_filter", None)
    if config is None:
        return 0, 0, 5, 5
    fields = config if isinstance(config, dict) else vars(config)
    motor_filt, load_filt = fields["motor_filt"], fields["load_filt"]
    if motor_filt not in (5, 6) or load_filt not in (5, 6):
        raise ValueError("The installed iC-MU observation model implements FILT 5 or FILT 6 on each sensor")
    periods = fields["motor_mpc"], fields["load_mpc"]
    if any(v != int(v) or v <= 0 for v in periods):
        raise ValueError("Encoder MPC must be a positive integer number of periods per revolution")
    return int(periods[0]), int(periods[1]), int(motor_filt), int(load_filt)


def paired_encoder_filter_zeta(enc, default: float = DEFAULT_IC_MU_ZETA) -> float:
    """Return the damping ratio zeta for the 2nd-order iC-MU tracking filter (0.0 selects legacy 1-pole).

    When `enc.encoder_filter` is configured:
    - `order == 1` selects legacy 1-pole (`0.0`);
    - an explicit `zeta` field (`>= 0.0`) takes precedence;
    - otherwise defaults to `DEFAULT_IC_MU_ZETA` (0.65, hardware-aligned 2nd-order model).
    """
    config = getattr(enc, "encoder_filter", None)
    if config is None:
        return 0.0
    fields = config if isinstance(config, dict) else vars(config)
    order = fields.get("order", None)
    if order is not None:
        if order not in (1, 2):
            raise ValueError("Encoder filter order must be 1 (legacy 1-pole) or 2 (2nd-order tracking filter)")
        if order == 1:
            return 0.0
    if "zeta" in fields and fields["zeta"] is not None:
        zeta = float(fields["zeta"])
        if zeta < 0.0 or not np.isfinite(zeta):
            raise ValueError("Encoder filter zeta must be finite and >= 0.0")
        return zeta
    return float(default)


def paired_encoder_filter_mpc(enc):
    """Return the magnetic periods/rev of the two configured iC-MU sensors."""
    motor_mpc, load_mpc, _, _ = paired_encoder_filter_config(enc)
    return motor_mpc, load_mpc


def _zoh_matrix(A: np.ndarray, B: np.ndarray, Ts: float) -> np.ndarray:
    A = np.asarray(A, dtype=np.float64)
    B = np.asarray(B, dtype=np.float64)
    n = A.shape[0]
    m = B.shape[1]
    M = np.block([
        [A, B],
        [np.zeros((m, n), dtype=np.float64), np.zeros((m, m), dtype=np.float64)],
    ])
    return expm(M * Ts)


def c2d_zoh(A: np.ndarray, B: np.ndarray, Ts: float) -> tuple[np.ndarray, np.ndarray]:
    n, m = np.shape(A)[0], np.shape(B)[1]
    Md = _zoh_matrix(A, B, Ts)
    return Md[:n, :n], Md[:n, n:n + m]


@lru_cache(maxsize=128)
def _lpf2_matrix(fc: float, zeta: float, Ts: float) -> np.ndarray:
    if fc <= 0:
        raise ValueError("fc must be > 0")
    if zeta <= 0:
        raise ValueError("zeta must be > 0")
    a = 4.0 * zeta**2 - 2.0
    r2 = (2.0 - 4.0 * zeta**2 + np.sqrt(a**2 + 4.0)) / 2.0
    r = np.sqrt(r2)
    wn = 2.0 * np.pi * fc / r
    Ac = np.array([[0.0, 1.0], [-wn**2, -2.0 * zeta * wn]], dtype=np.float64)
    Bc = np.array([[0.0], [wn**2]], dtype=np.float64)
    return _zoh_matrix(Ac, Bc, Ts)


def lpf2_zoh(fc: float, zeta: float, Ts: float) -> tuple[np.ndarray, np.ndarray, np.ndarray, float]:
    Md = _lpf2_matrix(fc, zeta, Ts).copy()
    return Md[:2, :2], Md[:2, 2], np.array([1.0, 0.0], dtype=np.float64), 0.0


def velocity_loop_filter(coeff_q16, fc, zeta, sample_s):
    """Use the installed biquad at 20 kHz, or the model's continuous filter."""
    if coeff_q16 is None:
        return lpf2_zoh(fc, zeta, sample_s)
    if not np.isclose(sample_s, 1 / 20000, rtol=0, atol=1e-12):
        raise ValueError("Installed velocity filters require the 20 kHz servo rate")
    b0, b1, b2, a1, a2 = np.asarray(coeff_q16, dtype=np.float64) / 65536
    # Transposed direct form II. Output for tick k includes the current input.
    return (np.array([[-a1, 1.0], [-a2, 0.0]]),
            np.array([b1 - a1*b0, b2 - a2*b0]), np.array([1.0, 0.0]), b0)

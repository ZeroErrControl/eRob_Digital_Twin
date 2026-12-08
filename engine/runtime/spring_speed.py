"""Measured speed-conditioned gain for the transmission elastic backbone."""

import numpy as np
from numba import njit


def prepare_spring_speed_gain(spring):
    """Convert the calibration's load-encoder speed units to physical rad/s."""
    curve = getattr(spring, "speed_gain", None)
    if curve is None:
        curve = default_spring_speed_gain()
    if not curve.enable:
        return np.empty(0, dtype=np.float64), np.empty(0, dtype=np.float64)
    speeds = np.asarray(curve.speed_count_s, dtype=np.float64)
    gains = np.asarray(curve.gain, dtype=np.float64)
    counts_per_rev = float(curve.encoder_counts_per_rev)
    if (speeds.ndim != 1 or gains.ndim != 1 or speeds.size < 2
            or speeds.size != gains.size or not np.all(np.isfinite(speeds))
            or not np.all(np.isfinite(gains)) or speeds[0] < 0.0
            or np.any(np.diff(speeds) <= 0.0) or np.any(gains <= 0.0)
            or not np.isfinite(counts_per_rev) or counts_per_rev <= 0.0):
        raise ValueError("spring.speed_gain requires increasing nonnegative speeds, positive gains and encoder_counts_per_rev")
    return speeds * (2.0 * np.pi / counts_per_rev), gains


@njit(cache=True)
def spring_speed_gain_nb(omega_load, speed_nodes_rad_s, gains):
    """Interpolate on absolute physical load speed; hold both endpoint gains."""
    if speed_nodes_rad_s.size == 0:
        return 1.0
    speed = abs(omega_load)
    if speed <= speed_nodes_rad_s[0]:
        return gains[0]
    for i in range(1, speed_nodes_rad_s.size):
        if speed <= speed_nodes_rad_s[i]:
            fraction = ((speed - speed_nodes_rad_s[i - 1])
                        / (speed_nodes_rad_s[i] - speed_nodes_rad_s[i - 1]))
            return gains[i - 1] + fraction * (gains[i] - gains[i - 1])
    return gains[-1]


def default_spring_speed_gain():
    """Return a fresh copy of the default speed-dependent stiffness curve."""
    from types import SimpleNamespace

    return SimpleNamespace(
        enable=True,
        encoder_counts_per_rev=524288,
        speed_count_s=np.array([
            10000., 30000., 50000., 70000., 100000., 110000.,
            120000., 130000., 140000., 150000., 160000., 170000.,
        ]),
        gain=np.array([
            1., 1.00561, 1.01485, 1.02144, 1.02994, 1.04056,
            1.04843, 1.05367, 1.05747, 1.06046, 1.06576, 1.06555,
        ]),
    )

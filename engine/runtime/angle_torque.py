"""Position-dependent external resistance at the physical output flange (SI)."""
from dataclasses import dataclass
from math import isfinite


@dataclass(frozen=True)
class AngleTorqueSource:
    """bias_nm + amplitude_nm * sin(actual_flange_angle_rad + phase_rad), once per turn."""

    bias_nm: float
    amplitude_nm: float
    phase_rad: float = 0.

    def __post_init__(self):
        if not all(map(isfinite, (self.bias_nm, self.amplitude_nm, self.phase_rad))):
            raise ValueError("AngleTorqueSource requires finite torque and phase")

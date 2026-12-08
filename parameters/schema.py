"""Product-level parameter contracts."""

from __future__ import annotations

from dataclasses import dataclass
from types import SimpleNamespace

import numpy as np


@dataclass(frozen=True)
class ControllerParameters:
    """Controller gains in upper-computer input units.

    Conversion to the numerical model's internal units is deliberately kept
    inside the runtime API.  Callers and the GUI always read and write the same
    units used by the upper computer.
    """

    current_kp: float
    current_ki: float
    velocity_kp: float
    velocity_ki: float
    position_kp: float


def _controller_vector_for_runtime(
    controller: ControllerParameters,
    parameters: SimpleNamespace,
    control_mode: int,
) -> np.ndarray:
    """Convert upper-computer gains to the internal numerical-model units."""
    values = np.asarray(
        [
            controller.current_kp * float(parameters.phys.Vdc) / 5000.0,
            controller.current_ki * 0.001,
            controller.velocity_kp / (np.pi * 1000.0),
            controller.velocity_ki,
            controller.position_kp / float(parameters.phys.Nkin),
        ],
        dtype=np.float64,
    )
    required = {1: 5, 2: 4, 3: 2}
    try:
        return values[: required[int(control_mode)]].copy()
    except KeyError as exc:
        raise ValueError("control_mode must be 1 (position), 2 (velocity), or 3 (current)") from exc


@dataclass(frozen=True)
class OperatingCondition:
    additional_load_inertia_kg_m2: float = 0.0
    gravity_torque_amplitude_nm: float = 0.0
    initial_load_angle_rad: float = 0.0
    elastic_load_inertia_kg_m2: float = 0.0
    elastic_load_stiffness_nm_per_rad: float = 0.0
    elastic_load_damping_nm_s_per_rad: float = 0.0
    temperature_c: float | None = None

    def __post_init__(self) -> None:
        if self.additional_load_inertia_kg_m2 < 0.0:
            raise ValueError("additional_load_inertia_kg_m2 must be non-negative")
        if self.elastic_load_inertia_kg_m2 < 0.0:
            raise ValueError("elastic_load_inertia_kg_m2 must be non-negative")
        if self.elastic_load_inertia_kg_m2 > 0.0:
            if self.elastic_load_stiffness_nm_per_rad <= 0.0:
                raise ValueError("elastic_load_stiffness_nm_per_rad must be positive")
            if self.elastic_load_damping_nm_s_per_rad < 0.0:
                raise ValueError("elastic_load_damping_nm_s_per_rad must be non-negative")
        if self.temperature_c is not None and not np.isfinite(self.temperature_c):
            raise ValueError("temperature_c must be finite")


@dataclass(frozen=True)
class ParameterSet:
    model_id: str
    display_name: str
    runtime_id: str
    schema_version: int
    parameter_set_version: int
    output_contract_version: int
    default_output_profile: str
    parameters: SimpleNamespace
    controller: ControllerParameters
    missing_fields: tuple[str, ...] = ()
    configuration_blockers: tuple[str, ...] = ()

    @property
    def runnable(self) -> bool:
        return not (self.missing_fields or self.configuration_blockers)

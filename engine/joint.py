"""Run one physical joint on its fixed-rate servo clock with ideal external load or fixture."""

from __future__ import annotations

from dataclasses import dataclass
import os
from pathlib import Path
import sys
from typing import Any, Mapping

sys.modules.setdefault("_wmi", None)
os.environ.setdefault("NUMBA_CACHE_DIR", str(Path(__file__).resolve().parents[1] / ".cache" / "armnb"))

import numpy as np

from .runtime.angle_torque import AngleTorqueSource

from parameters import (
    ControllerParameters,
    OperatingCondition,
    available_parameter_sets,
    _controller_vector_for_runtime,
    load_parameter_set,
    make_parameters,
)
from .runtime import (
    CORE_RUNTIME_FIELDS,
    EfficiencySummary,
    compute_efficiency_summary,
    joint_servo_loop_hms_two_inertia_numba,
)


@dataclass(frozen=True)
class SimulationResult:
    time_s: np.ndarray
    output: np.ndarray
    debug: dict[str, np.ndarray]
    model_id: str
    runtime_id: str = "two_inertia_hms_v1"
    efficiency: EfficiencySummary | None = None


def _solver_time_axis(time_s: np.ndarray, sample_period_s: float) -> np.ndarray:
    """Build the fixed-step solver grid inside the requested time range."""
    origin = float(time_s[0])
    duration = float(time_s[-1] - origin)
    step_ratio = duration / sample_period_s
    nearest_step = int(round(step_ratio))
    tolerance = 1.0e-10 * max(1.0, abs(step_ratio))
    last_step = (
        nearest_step
        if abs(step_ratio - nearest_step) <= tolerance
        else int(np.floor(step_ratio))
    )
    return origin + sample_period_s * np.arange(last_step + 1, dtype=np.float64)


def _validated_time_series(
    values: np.ndarray,
    time_s: np.ndarray,
    *,
    name: str,
) -> np.ndarray:
    array = np.asarray(values, dtype=np.float64).reshape(-1)
    if array.size != time_s.size:
        raise ValueError(f"{name} must match time_s")
    if not np.all(np.isfinite(array)):
        raise ValueError(f"{name} must contain only finite values")
    return array


def _piecewise_linear_integral(
    time_s: np.ndarray,
    values: np.ndarray,
    query_time_s: np.ndarray,
) -> np.ndarray:
    interval = np.diff(time_s)
    cumulative = np.empty(time_s.size, dtype=np.float64)
    cumulative[0] = 0.0
    cumulative[1:] = np.cumsum(0.5 * (values[:-1] + values[1:]) * interval)

    query = np.asarray(query_time_s, dtype=np.float64)
    integral = np.empty(query.shape, dtype=np.float64)
    before = query <= time_s[0]
    after = query >= time_s[-1]
    inside = ~(before | after)
    integral[before] = (query[before] - time_s[0]) * values[0]
    integral[after] = cumulative[-1] + (query[after] - time_s[-1]) * values[-1]
    if np.any(inside):
        active_query = query[inside]
        index = np.searchsorted(time_s, active_query, side="right") - 1
        offset = active_query - time_s[index]
        slope = (values[index + 1] - values[index]) / interval[index]
        integral[inside] = (
            cumulative[index]
            + values[index] * offset
            + 0.5 * slope * offset * offset
        )
    return integral


def _project_to_solver_steps(
    values: np.ndarray,
    request_time_s: np.ndarray,
    solver_time_s: np.ndarray,
    *,
    name: str,
) -> np.ndarray:
    """Sample a command request at fixed controller/solver boundaries."""
    requested = _validated_time_series(values, request_time_s, name=name)
    return np.interp(solver_time_s, request_time_s, requested)


def _project_interval_average_to_solver_steps(
    values: np.ndarray,
    request_time_s: np.ndarray,
    solver_time_s: np.ndarray,
    *,
    name: str,
) -> np.ndarray:
    """Project a continuous request as bounded fixed-step interval averages.

    Element ``k`` acts over ``[solver_time_s[k], solver_time_s[k + 1])``.
    An average of a piecewise-linear signal stays inside the signal's value
    envelope, preserves sub-step pulse area, and affects the state at the pulse
    interval's ending boundary.
    """
    requested = _validated_time_series(values, request_time_s, name=name)
    boundary_values = np.interp(solver_time_s, request_time_s, requested)
    if solver_time_s.size < 2:
        return boundary_values

    request_integral = _piecewise_linear_integral(
        request_time_s,
        requested,
        solver_time_s,
    )
    interval_average = np.diff(request_integral) / np.diff(solver_time_s)

    runtime_values = np.empty(solver_time_s.size, dtype=np.float64)
    runtime_values[:-1] = interval_average
    runtime_values[-1] = boundary_values[-1]

    return runtime_values


def _snap_to_solver_boundaries(
    time_s: np.ndarray,
    solver_time_s: np.ndarray,
) -> np.ndarray:
    """Remove representational drift around fixed solver boundaries."""
    values = np.asarray(time_s, dtype=np.float64)
    if solver_time_s.size < 2:
        return values.copy()
    solver_period_s = float(solver_time_s[1] - solver_time_s[0])
    ratio = (values - solver_time_s[0]) / solver_period_s
    nearest = np.rint(ratio)
    boundary = solver_time_s[0] + nearest * solver_period_s
    tolerance = max(
        8.0 * np.finfo(np.float64).eps,
        8.0e-6 * solver_period_s,
    )
    snapped = values.copy()
    mask = (
        (nearest >= 0.0)
        & (nearest <= solver_time_s.size - 1)
        & (np.abs(values - boundary) <= tolerance)
    )
    snapped[mask] = boundary[mask]
    if snapped.size > 1 and np.any(np.diff(snapped) <= 0.0):
        return values.copy()
    return snapped


def default_controller(model_id: str) -> ControllerParameters:
    """Return controller defaults in upper-computer input units."""
    return load_parameter_set(model_id).controller


def simulate(
    reference: np.ndarray,
    time_s: np.ndarray,
    *,
    model_id: str,
    control_mode: int,
    controller: ControllerParameters | None = None,
    condition: OperatingCondition | None = None,
    installed_joint: Mapping[str, Any] | None = None,
    external_load_torque_nm: np.ndarray | float | AngleTorqueSource | None = None,
    random_seed: int | None = 0,
    current_feedforward_target: np.ndarray | None = None,
    order2_feedforward_coefficients_a: np.ndarray | None = None,
    order2_feedforward_max_a: float = 0.0,
    order2_feedforward_fade_s: float = 0.0,
    capture_fields: tuple[str, ...] = (),
) -> SimulationResult:
    """Run the complete two-inertia digital twin.

    ``reference`` and ``time_s`` define the input curve. Results use the fixed
    solver grid defined by the selected parameter set.
    installed_joint accepts one axis row from the installed arm profile. It
    selects its mechanical calibration, current sampling and board speed filters.
    Position mode uses its servo gains when no explicit controller is supplied.
    """
    time_s = np.asarray(time_s, dtype=np.float64).reshape(-1)
    if control_mode not in (1, 2, 3):
        raise ValueError("control_mode must be 1 (position), 2 (velocity), or 3 (current)")
    reference = np.asarray(reference, dtype=np.float64).reshape(-1)
    if reference.shape[0] != time_s.size:
        raise ValueError("reference and time_s must have equal length")
    if time_s.size < 2:
        raise ValueError("at least two time samples are required")
    if not np.all(np.isfinite(reference)):
        raise ValueError("reference must contain only finite values")
    if not np.all(np.isfinite(time_s)):
        raise ValueError("time_s must contain only finite values")
    if not np.all(np.diff(time_s) > 0.0):
        raise ValueError("time_s must be strictly increasing")

    time_origin_s = float(time_s[0])
    request_time_s = time_s - time_origin_s

    parameters = make_parameters(model_id, condition=condition, installed_joint=installed_joint)
    solver_period_s = 1.0 / float(parameters.sim.Fs)
    solver_time_s = _solver_time_axis(request_time_s, solver_period_s)
    request_time_s = _snap_to_solver_boundaries(request_time_s, solver_time_s)
    solver_time_s = _solver_time_axis(request_time_s, solver_period_s)
    solver_reference = _project_to_solver_steps(
        reference, request_time_s, solver_time_s, name="reference",
    )
    selected_controller = controller or default_controller(model_id)
    if installed_joint is not None and "csp_servo" in installed_joint and controller is None and int(control_mode)==1:
        from parameters.installed import board_controller
        selected_controller = board_controller(selected_controller, installed_joint["csp_servo"])
    opti = _controller_vector_for_runtime(
        selected_controller,
        parameters,
        control_mode,
    )

    if isinstance(external_load_torque_nm, AngleTorqueSource):
        tau_ext = external_load_torque_nm
    elif external_load_torque_nm is None or np.ndim(external_load_torque_nm) == 0:
        tau_ext = 0.0 if external_load_torque_nm is None else float(external_load_torque_nm)
    else:
        requested_tau_ext = np.asarray(external_load_torque_nm, dtype=np.float64).reshape(-1)
        if requested_tau_ext.size != time_s.size:
            raise ValueError("external_load_torque_nm must be scalar or match time_s")
        tau_ext = _project_interval_average_to_solver_steps(
            requested_tau_ext, request_time_s, solver_time_s, name="external_load_torque_nm",
        )
    solver_feedforward = None
    if current_feedforward_target is not None:
        solver_feedforward = _project_to_solver_steps(
            current_feedforward_target,
            request_time_s,
            solver_time_s,
            name="current_feedforward_target",
        )

    rng = np.random.default_rng(random_seed)
    requested_fields = tuple(capture_fields)
    eff_extra = ("v_q_delay", "alpha_l", "tau_f_l")
    internal_capture = tuple(dict.fromkeys((*requested_fields, *eff_extra)))
    runtime_result = joint_servo_loop_hms_two_inertia_numba(
        solver_reference,
        solver_time_s,
        opti,
        parameters,
        ctrl_mode=int(control_mode),
        rng=rng,
        iq_ff_target=solver_feedforward,
        o2ff_coefficients_A=order2_feedforward_coefficients_a,
        o2ff_max_A=float(order2_feedforward_max_a),
        o2ff_fade_s=float(order2_feedforward_fade_s),
        tau_ext_l=tau_ext,
        capture_fields=internal_capture,
    )
    j_add = float(condition.additional_load_inertia_kg_m2) if condition is not None else 0.0
    has_eff_inputs = (
        all(k in runtime_result.histories for k in ("iq", "omega_m", "omega_l", "tau_em"))
        and ("v_q_delay" in runtime_result.histories or "v_q_sat" in runtime_result.histories)
    )
    eff = (
        compute_efficiency_summary(
            solver_time_s,
            runtime_result.histories,
            parameters,
            additional_load_inertia_kg_m2=j_add,
        )
        if has_eff_inputs
        else None
    )
    exposed_keys = set(CORE_RUNTIME_FIELDS) | {"tau_ext_l"} | set(requested_fields)
    return SimulationResult(
        time_s=time_origin_s + solver_time_s,
        output=np.asarray(runtime_result.response),
        debug={
            name: np.asarray(values)
            for name, values in runtime_result.histories.items()
            if name in exposed_keys
        },
        model_id=model_id,
        efficiency=eff,
    )

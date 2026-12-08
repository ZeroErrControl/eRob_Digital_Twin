"""Single registry and package-local loader for all product parameter sets."""

from __future__ import annotations

import copy
import json
from pathlib import Path
from types import SimpleNamespace
from typing import Any, Mapping

import numpy as np

from .schema import ControllerParameters, OperatingCondition, ParameterSet


def _decode(value: Any) -> Any:
    if isinstance(value, dict):
        if set(value) == {"__float__"}:
            token = value["__float__"]
            return {"inf": np.inf, "-inf": -np.inf, "nan": np.nan}[token]
        return SimpleNamespace(**{key: _decode(item) for key, item in value.items()})
    if isinstance(value, list):
        return np.asarray(value)
    return value


def available_parameter_sets(*, runnable_only: bool = False) -> tuple[str, ...]:
    root = Path(__file__).resolve().parent / "models"
    models = tuple(sorted(item.name.removesuffix(".json") for item in root.iterdir() if item.name.endswith(".json")))
    if runnable_only:
        return tuple(model for model in models if load_parameter_set(model).runnable)
    return models


def _missing_fields(value: Any, path: str) -> tuple[str, ...]:
    if value is None:
        return (path,)
    if isinstance(value, dict):
        if value.get("enable") is False:
            return ()
        active_items = value.items()
        if path == "parameters.obs":
            active_items = (
                (key, item)
                for key, item in active_items
                if not any(key.startswith(prefix) and value.get(prefix + "enable") is False
                           for prefix in ("menc_o1_", "menc_o2_", "menc_o16_"))
            )
        return tuple(field for key, item in active_items for field in _missing_fields(item, f"{path}.{key}"))
    if isinstance(value, list):
        return tuple(field for index, item in enumerate(value) for field in _missing_fields(item, f"{path}[{index}]"))
    return ()


def _resolve_spring_aliases(spring):
    """Return the ten signed PWL inputs and compatibility values that follow from them."""
    if spring.get("type") not in ("asym_pwl3", "asymmetric_pwl3", "pwl3_asym"):
        return spring
    result = spring.copy()
    threshold_names = ("h1_positive", "h1_negative", "h2_positive", "h2_negative")
    if all(result.get(key) is None for key in threshold_names) and all(
        result.get(key) is not None for key in ("h1", "h2")
    ):
        for name in threshold_names:
            result[name] = result[name[:2]]
    for stem in ("k1", "k2", "k3", "h1", "h2"):
        for side in ("positive", "negative"):
            result.setdefault(f"{stem}_{side}", None)
    for alias, stem in (("k1", "k1"), ("k0", "k3"), ("h1", "h1"), ("h2", "h2"), ("h0", "h2")):
        if result.get(alias) is None:
            positive, negative = result[f"{stem}_positive"], result[f"{stem}_negative"]
            if positive is not None and negative is not None:
                result[alias] = 0.5 * (positive + negative)
            else:
                result.pop(alias, None)
    return result


def _parameter_set_from_document(document: dict[str, Any]) -> ParameterSet:
    if int(document["schema_version"]) != 2:
        raise ValueError(f"unsupported parameter schema: {document['schema_version']}")
    controller = ControllerParameters(**document["controller"])
    source = document["parameters"]
    trans = {**source["trans"], "spring": _resolve_spring_aliases(source["trans"]["spring"])}
    source = {**source, "trans": trans}
    blockers = []
    series = source.get("order2_flex_series", {})
    if source["sim"].get("mechanics_solver", "coaxial") == "coaxial" and series.get("enable"):
        if not series.get("incremental_about_quasistatic"):
            blockers.append("coaxial_requires_incremental_flexspline")
        elif not source.get("order2_mesh_energy", {}).get("enable"):
            blockers.append("incremental_flexspline_requires_mesh_energy")
    parameters = _decode(source)
    return ParameterSet(
        model_id=document["model_id"],
        display_name=document["display_name"],
        runtime_id=document["runtime_id"],
        schema_version=int(document["schema_version"]),
        parameter_set_version=int(document["parameter_set_version"]),
        output_contract_version=int(document["output_contract_version"]),
        default_output_profile=document["default_output_profile"],
        parameters=parameters,
        controller=controller,
        missing_fields=(
            _missing_fields(document["controller"], "controller")
            + _missing_fields(source, "parameters")
        ),
        configuration_blockers=tuple(blockers),
    )


def load_parameter_set(model_id: str) -> ParameterSet:
    """Load one independent parameter set from this installed package."""
    if model_id not in available_parameter_sets():
        raise KeyError(f"unknown model_id {model_id!r}; available={available_parameter_sets()}")
    resource = Path(__file__).resolve().parent / "models" / f"{model_id}.json"
    document = json.loads(resource.read_text(encoding="utf-8"))
    return _parameter_set_from_document(document)


def load_parameter_set_file(path: str | Path) -> ParameterSet:
    """Load a schema-v2 parameter set directly from a JSON file."""
    document = json.loads(Path(path).read_text(encoding="utf-8-sig"))
    return _parameter_set_from_document(document)


def make_parameters(
    model_id: str,
    *,
    condition: OperatingCondition | None = None,
    installed_joint: Mapping[str, Any] | None = None,
) -> SimpleNamespace:
    """Create a fresh parameter set, optionally calibrated to one installed arm axis."""
    bundle = load_parameter_set(model_id)
    if not bundle.runnable:
        reasons = (*bundle.missing_fields, *bundle.configuration_blockers)
        raise ValueError(f"{model_id} requires: {', '.join(reasons)}")
    if bundle.runtime_id != "two_inertia_hms_v1":
        raise ValueError(f"incompatible runtime_id: {bundle.runtime_id}")
    result = copy.deepcopy(bundle.parameters)
    active = condition or OperatingCondition()
    result.phys.Jl = (
        float(result.phys.Jl) + float(active.additional_load_inertia_kg_m2)
    )
    result.phys.TauG = float(active.gravity_torque_amplitude_nm)
    result.phys.theta_l0 = float(active.initial_load_angle_rad)
    result.trend = SimpleNamespace(
        fixture_inertia=float(active.elastic_load_inertia_kg_m2),
        fixture_stiffness=float(active.elastic_load_stiffness_nm_per_rad),
        fixture_damping=float(active.elastic_load_damping_nm_s_per_rad),
    )
    if installed_joint is not None:
        from .installed import apply_axis, apply_board_filters
        apply_axis(
            result, model_id, installed_joint,
            mechanical_low_orders=True,
            operating_temp_c=active.temperature_c,
        )
        if "csp_servo" in installed_joint:
            apply_board_filters(result, installed_joint["csp_servo"])
    elif hasattr(result, "thermal_compensation_candidate"):
        from .installed import apply_thermal_compensation_candidate
        apply_thermal_compensation_candidate(
            result, vars(result.thermal_compensation_candidate), temperature_c=active.temperature_c
        )
    return result

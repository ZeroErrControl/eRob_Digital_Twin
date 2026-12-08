"""Interval energy-integrated electromechanical efficiency calculation for single-joint simulations.

Physical definition:
- Electrical input power (W):
    P_in_elec(t) = c_3ph * v_q_delay(t) * i_q(t)
  where c_3ph = Kt_eff / (pole_pairs * psi_f) is the exact three-phase dq reciprocity
  factor ensuring c_3ph * v_bemf(t) * i_q(t) == tau_em(t) * omega_m(t). This captures
  electromagnetic shaft power + stator winding copper loss (c_3ph * R * i_q^2) +
  inductive magnetic energy rate, excluding unmodeled core/iron loss and inverter
  switching loss.
- Useful external mechanical output power (W):
    P_out_mech(t) = tau_out_useful(t) * omega_l(t)
  strictly excluding internal module output-side seal/bearing/grease friction (tau_f_l):
    * Rigid external load (fixture_J <= 0): tau_out_useful = tau_ext_l + tau_g_l + J_add * alpha_l
    * Elastic external fixture (fixture_J > 0): tau_out_useful = tau_tr_l - tau_f_l - J_l_bare * alpha_l
- Interval scalar efficiency:
    * overall_efficiency = E_out_mech / E_in_elec over the simulation interval
    * driving_efficiency = E_out_drive / E_in_elec_drive on active driving samples (P_out > 0, P_in > 0)
    * mechanical_efficiency = E_out_drive / E_em_drive (drivetrain-only reference)
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Mapping

import numpy as np

from .two_inertia import effective_motor_kt


@dataclass(frozen=True)
class EfficiencySummary:
    """Interval energy-integrated efficiency from motor electrical input to useful mechanical output."""

    overall_efficiency: float | None
    driving_efficiency: float | None
    mechanical_efficiency: float | None
    electrical_input_energy_j: float
    mechanical_output_energy_j: float
    copper_loss_energy_j: float
    electromagnetic_energy_j: float
    electrical_power_scale: float


def _trapz(values: np.ndarray, dt: np.ndarray) -> float:
    if values.size < 2 or dt.size == 0:
        return 0.0
    return float(np.sum(0.5 * (values[:-1] + values[1:]) * dt))


def compute_efficiency_summary(
    time_s: np.ndarray,
    histories: Mapping[str, np.ndarray],
    parameters: Any,
    *,
    additional_load_inertia_kg_m2: float = 0.0,
) -> EfficiencySummary:
    """Compute interval energy-integrated electromechanical efficiency from simulation histories."""
    t = np.asarray(time_s, dtype=np.float64).reshape(-1)
    dt = np.diff(t) if t.size >= 2 else np.empty(0, dtype=np.float64)

    phys = parameters.phys
    kt_eff = float(effective_motor_kt(phys))
    ke = float(phys.pole_pairs) * float(phys.psi_f)
    c_3ph = kt_eff / ke if ke > 1.0e-12 else 1.0
    r_ohm = float(phys.R)

    iq = np.asarray(histories["iq"], dtype=np.float64)
    v_q = np.asarray(
        histories["v_q_delay"] if "v_q_delay" in histories else histories["v_q_sat"],
        dtype=np.float64,
    )
    omega_m = np.asarray(histories["omega_m"], dtype=np.float64)
    omega_l = np.asarray(histories["omega_l"], dtype=np.float64)
    tau_em = np.asarray(histories["tau_em"], dtype=np.float64)

    p_in_elec = c_3ph * v_q * iq
    p_cu = c_3ph * r_ohm * (iq * iq)
    p_em = tau_em * omega_m

    j_add = max(0.0, float(additional_load_inertia_kg_m2))
    trend = getattr(parameters, "trend", None)
    fixture_j = float(getattr(trend, "fixture_inertia", 0.0)) if trend is not None else 0.0

    if "alpha_l" in histories:
        alpha_l = np.asarray(histories["alpha_l"], dtype=np.float64)
    elif t.size >= 2:
        alpha_l = np.gradient(omega_l, t)
    else:
        alpha_l = np.zeros_like(omega_l)

    if fixture_j > 0.0 and "tau_tr_l" in histories and "tau_f_l" in histories:
        jl_bare = max(0.0, float(phys.Jl) - j_add)
        tau_out_useful = (
            np.asarray(histories["tau_tr_l"], dtype=np.float64)
            - np.asarray(histories["tau_f_l"], dtype=np.float64)
            - jl_bare * alpha_l
        )
    else:
        tau_ext = (
            np.asarray(histories["tau_ext_l"], dtype=np.float64)
            if "tau_ext_l" in histories
            else np.zeros_like(omega_l)
        )
        tau_g = (
            np.asarray(histories["tau_g_l"], dtype=np.float64)
            if "tau_g_l" in histories
            else np.zeros_like(omega_l)
        )
        tau_out_useful = tau_ext + tau_g + j_add * alpha_l

    p_out_mech = tau_out_useful * omega_l

    e_in_elec = _trapz(np.maximum(p_in_elec, 0.0), dt)
    e_out_mech = _trapz(np.maximum(p_out_mech, 0.0), dt)
    e_cu = _trapz(p_cu, dt)
    e_em = _trapz(np.maximum(p_em, 0.0), dt)

    eps_e = 1.0e-9
    overall_eff = (
        float(np.clip(e_out_mech / e_in_elec, 0.0, 1.0))
        if e_in_elec > eps_e
        else None
    )

    drv_mask = (p_out_mech > 1.0e-6) & (p_in_elec > 1.0e-6)
    e_out_drv = _trapz(np.where(drv_mask, p_out_mech, 0.0), dt)
    e_in_drv = _trapz(np.where(drv_mask, p_in_elec, 0.0), dt)
    e_em_drv = _trapz(np.where(drv_mask, np.maximum(p_em, 0.0), 0.0), dt)

    if e_in_drv > eps_e:
        driving_eff = float(np.clip(e_out_drv / e_in_drv, 0.0, 1.0))
    elif e_in_elec > eps_e:
        driving_eff = 0.0
    else:
        driving_eff = None

    if e_em_drv > eps_e:
        mech_eff = float(np.clip(e_out_drv / e_em_drv, 0.0, 1.0))
    elif e_em > eps_e:
        mech_eff = 0.0
    else:
        mech_eff = None

    return EfficiencySummary(
        overall_efficiency=overall_eff,
        driving_efficiency=driving_eff,
        mechanical_efficiency=mech_eff,
        electrical_input_energy_j=e_in_elec,
        mechanical_output_energy_j=e_out_mech,
        copper_loss_energy_j=e_cu,
        electromagnetic_energy_j=e_em,
        electrical_power_scale=c_3ph,
    )

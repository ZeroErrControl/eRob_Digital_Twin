"""Unified pure-mechanistic harmonic transmission & mesh constitutive dynamics (zero neural network).

Purpose:
- Provide a single unified, model-agnostic, strictly passive/dissipative Numba implementation
  shared identically by both the single-module loop (`two_inertia.py` / research kernel) and
  the six-axis coupled flexible-Newton kernel (`csp_replay_kernel.py`).
- All 44 module models and all installed axes share the exact same equation structure; only
  parameter values differ. Uncalibrated / disabled mechanisms default explicitly to zero.

Physical mechanisms & passivity guarantees (all evaluated natively at 20 kHz servo rate):
1. Conserved wave-generator O2 + O4 geometric kinematic completion (`t_kin`, N*m):
   `t_kin = -k1 * ((1 - w) * e_o2(phi) + e_o4(phi))` outside open backlash, `0` inside backlash.
2. Multi-branch Generalized Maxwell viscoelastic stress relaxation (`tau_relax`, N*m, M_rel = 2 extra branches
   supplementing `P.trans.relaxation`, giving a 3-timescale fast/medium/slow Prony spectrum):
   `s_m[k] = exp(-Ts / tau_m) * s_m[k-1] + g_m * (delta_eff[k] - delta_eff[k-1])`, `k_r >= 0, tau_m > 0`.
3. Zero-DC-bias Port-Hamiltonian internal dynamic compliance (`tau_comp`, N*m, M_cmp = 2 modes for
   housing/support & flexspline/bearing compliance):
   `H_c = 0.5 * j_c * v_c^2 + 0.5 * k_c * (delta_eff - q_c)^2 >= 0`,
   Backward-Euler step `j_c * dv_c/Ts + c_c * v_c + k_c * (q_c - delta_eff) = 0`,
   `tau_comp = sum_c k_c * (delta_eff - q_c)` (`0` at DC / static equilibrium, passive dissipation `c_c * v_c^2 >= 0`).
4. Four-quadrant load-dependent harmonic tooth & wave-generator mesh friction (`tau_mesh_m`, motor N*m):
   `F_n = sqrt(tau_tr^2 + tau_preload^2)`,
   `mu_eff = mu_sym + mu_quad * tanh((tau_tr * omega_m / N) / power_scale_W)`, with `mu_sym >= |mu_quad| >= 0`,
   `tau_mesh_m = (F_n / N) * mu_eff * tanh(omega_m / omega_mesh_rad_s)` (`tau_mesh_m * omega_m >= 0` in all 4 quadrants).
"""
from __future__ import annotations

import math
from types import SimpleNamespace
from typing import Any, Mapping, Sequence

import numpy as np
from numba import njit

N_RELAX_EXTRA = 2
N_COMP_MODES = 2
# State per axis: [has_prev, prev_delta_eff, s_rel0, s_rel1, q_cmp0, v_cmp0, q_cmp1, v_cmp1]
HARMONIC_MECH_STATE_DIM = 2 + N_RELAX_EXTRA + 2 * N_COMP_MODES  # 8 floats
# Packed scalar parameter vector per axis (19 floats):
#   [0..1]   : o4_sin_rad, o4_cos_rad
#   [2]      : active_flag (0.0 or 1.0 for dynamic/mesh extensions)
#   [3..6]   : rel_decay0, rel_gain0, rel_decay1, rel_gain1
#   [7..12]  : cmp0_j, cmp0_c, cmp0_k, cmp1_j, cmp1_c, cmp1_k
#   [13..17] : mesh_mu_sym, mesh_mu_quad, mesh_preload_Nm, mesh_speed_rad_s, mesh_power_W
#   [18]     : ts_sec
HARMONIC_MECH_SCALAR_LEN = 19


def _get(obj: Any, key: str, default: Any = None) -> Any:
    if obj is None:
        return default
    if isinstance(obj, Mapping):
        return obj.get(key, default)
    return getattr(obj, key, default)


def disabled_harmonic_mechanics_dict() -> dict[str, Any]:
    """Canonical zero-parameter record for additional harmonic transmission & mesh mechanics."""
    return {
        "enable": False,
        "relaxation_branches": [],
        "compliance_modes": [],
        "mesh_quadrant_loss": {
            "mu_sym": 0.0,
            "mu_quad": 0.0,
            "preload_Nm": 0.0,
            "speed_eps_rad_s": 3.0,
            "power_scale_W": 5.0,
        },
    }


def harmonic_mechanics_namespace_from_dict(data: Mapping[str, Any] | None) -> SimpleNamespace:
    """Convert a JSON/dict `harmonic_mechanics` block to a SimpleNamespace."""
    if not data or not bool(data.get("enable", False)):
        return SimpleNamespace(enable=False)
    rel_list = []
    for item in data.get("relaxation_branches", ()):
        rel_list.append(SimpleNamespace(
            tau_s=float(item["tau_s"]),
            stiffness_Nm_per_rad=float(item["stiffness_Nm_per_rad"]),
        ))
    cmp_list = []
    for item in data.get("compliance_modes", ()):
        cmp_list.append(SimpleNamespace(
            freq_hz=float(item["freq_hz"]),
            zeta=float(item["zeta"]),
            stiffness_Nm_per_rad=float(item["stiffness_Nm_per_rad"]),
        ))
    mq = data.get("mesh_quadrant_loss") or {}
    mesh_ns = SimpleNamespace(
        mu_sym=float(mq.get("mu_sym", 0.0)),
        mu_quad=float(mq.get("mu_quad", 0.0)),
        preload_Nm=float(mq.get("preload_Nm", 0.0)),
        speed_eps_rad_s=float(mq.get("speed_eps_rad_s", 3.0)),
        power_scale_W=float(mq.get("power_scale_W", 5.0)),
    )
    return SimpleNamespace(
        enable=True,
        relaxation_branches=rel_list,
        compliance_modes=cmp_list,
        mesh_quadrant_loss=mesh_ns,
    )


def unpack_single_axis_harmonic_mechanics(spec: Any, fs: float = 20000.0) -> np.ndarray:
    """Validate passivity/dissipation bounds and pack one axis's 17 core floats (indices 2..18)."""
    ts = 1.0 / float(fs)
    out = np.zeros(17, dtype=np.float64)
    out[14] = 3.0   # default mesh_speed_rad_s
    out[15] = 5.0   # default mesh_power_W
    out[16] = ts
    if spec is None or not bool(_get(spec, "enable", False)):
        return out

    active = False
    raw_rel = _get(spec, "relaxation_branches", None)
    rel_branches = () if raw_rel is None else list(raw_rel)
    if len(rel_branches) > N_RELAX_EXTRA:
        raise ValueError(f"harmonic_mechanics supports at most {N_RELAX_EXTRA} extra relaxation branches")
    for idx, br in enumerate(rel_branches):
        tau_s = float(_get(br, "tau_s", 0.0))
        k_nm = float(_get(br, "stiffness_Nm_per_rad", 0.0))
        if not (math.isfinite(tau_s) and math.isfinite(k_nm)) or tau_s < 0.0 or k_nm < 0.0:
            raise ValueError("relaxation branch tau_s and stiffness_Nm_per_rad must be finite and >= 0")
        if tau_s > 0.0 and k_nm > 0.0:
            ticks = tau_s / ts
            decay = math.exp(-1.0 / ticks)
            gain = k_nm * ticks * (-math.expm1(-1.0 / ticks))
            out[1 + 2 * idx] = decay
            out[2 + 2 * idx] = gain
            active = True

    raw_cmp = _get(spec, "compliance_modes", None)
    cmp_modes = () if raw_cmp is None else list(raw_cmp)
    if len(cmp_modes) > N_COMP_MODES:
        raise ValueError(f"harmonic_mechanics supports at most {N_COMP_MODES} dynamic compliance modes")
    for idx, md in enumerate(cmp_modes):
        f_hz = float(_get(md, "freq_hz", 15.0))
        zeta = float(_get(md, "zeta", 0.35))
        k_nm = float(_get(md, "stiffness_Nm_per_rad", 0.0))
        if not (math.isfinite(f_hz) and math.isfinite(zeta) and math.isfinite(k_nm)):
            raise ValueError("compliance mode parameters must be finite")
        if f_hz <= 0.0 or zeta <= 0.0 or k_nm < 0.0:
            raise ValueError("compliance mode requires freq_hz > 0, zeta > 0, stiffness_Nm_per_rad >= 0")
        if k_nm > 0.0:
            wn = 2.0 * math.pi * f_hz
            j_c = k_nm / (wn * wn)
            c_c = 2.0 * zeta * k_nm / wn
            base = 5 + 3 * idx
            out[base] = j_c
            out[base + 1] = c_c
            out[base + 2] = k_nm
            active = True

    mq = _get(spec, "mesh_quadrant_loss", None)
    if mq is not None:
        mu_sym = float(_get(mq, "mu_sym", 0.0))
        mu_quad = float(_get(mq, "mu_quad", 0.0))
        preload = float(_get(mq, "preload_Nm", 0.0))
        spd_eps = float(_get(mq, "speed_eps_rad_s", 3.0))
        pwr_sc = float(_get(mq, "power_scale_W", 5.0))
        if not all(math.isfinite(v) for v in (mu_sym, mu_quad, preload, spd_eps, pwr_sc)):
            raise ValueError("mesh_quadrant_loss parameters must be finite")
        if mu_sym < 0.0 or abs(mu_quad) > mu_sym + 1e-12:
            raise ValueError(f"Passivity violation: require mu_sym >= |mu_quad| >= 0, got mu_sym={mu_sym}, mu_quad={mu_quad}")
        if preload < 0.0 or spd_eps <= 0.0 or pwr_sc <= 0.0:
            raise ValueError("mesh_quadrant_loss requires preload_Nm >= 0, speed_eps_rad_s > 0, power_scale_W > 0")
        out[11] = mu_sym
        out[12] = mu_quad
        out[13] = preload
        out[14] = spd_eps
        out[15] = pwr_sc
        if mu_sym > 0.0:
            active = True

    out[0] = 1.0 if active else 0.0
    return out


def pack_harmonic_mechanics_scalars(P: Any, fs: float = 20000.0) -> np.ndarray:
    """Pack O4 wave-generator harmonics + single-axis `harmonic_mechanics` into 19 floats."""
    mesh = getattr(P, "order2_mesh_energy", None)
    if mesh is not None and bool(getattr(mesh, "enable", False)):
        o4_sin = float(getattr(mesh, "rest_error_o4_sin_rad", 0.0))
        o4_cos = float(getattr(mesh, "rest_error_o4_cos_rad", 0.0))
    else:
        o4_sin = 0.0
        o4_cos = 0.0
    core = unpack_single_axis_harmonic_mechanics(getattr(P, "harmonic_mechanics", None), fs=fs)
    out = np.empty(HARMONIC_MECH_SCALAR_LEN, dtype=np.float64)
    out[0] = o4_sin
    out[1] = o4_cos
    out[2:] = core
    return out


def pack_six_axis_harmonic_mechanics(specs: Sequence[Any], fs: float = 20000.0) -> tuple[int, np.ndarray]:
    """Pack six per-axis `harmonic_mechanics` specs into `(any_enabled, params_6x17)`."""
    if len(specs) != 6:
        raise ValueError("pack_six_axis_harmonic_mechanics requires 6 axis specs")
    rows = np.ascontiguousarray(np.stack([unpack_single_axis_harmonic_mechanics(s, fs=fs) for s in specs], axis=0))
    any_enabled = int(np.any(rows[:, 0] != 0.0))
    return any_enabled, rows


@njit(cache=True, nogil=True)
def geometric_harmonic_torque(
    delta_h: float,
    half_gap: float,
    k1_pos: float,
    k1_neg: float,
    h1_pos: float,
    h1_neg: float,
    theta_m: float,
    theta_l: float,
    relative_phase: int,
    o2_a: float,
    o2_b: float,
    o4_a: float,
    o4_b: float,
) -> float:
    """Continuous kinematic tooth-contact torque evaluated around the unloaded flank curve (N*m)."""
    phi = 2.0 * (theta_m - theta_l) if relative_phase != 0 else 2.0 * theta_m
    e_mesh = (
        o2_a * np.sin(phi) + o2_b * np.cos(phi)
        + o4_a * np.sin(2.0 * phi) + o4_b * np.cos(2.0 * phi)
    )
    delta_kin = delta_h - e_mesh
    if half_gap > 0.0 and abs(delta_kin) <= half_gap:
        return 0.0
    if delta_kin >= 0.0:
        delta_el = delta_kin - half_gap if half_gap > 0.0 else delta_kin
        return k1_pos * delta_el
    delta_el = delta_kin + half_gap if half_gap > 0.0 else delta_kin
    return k1_neg * delta_el


@njit(cache=True, nogil=True)
def step_harmonic_mechanics_axis(
    state,
    delta_h: float,
    half_gap: float,
    omega_m: float,
    tau_tr_main_l: float,
    ratio: float,
    params,
) -> tuple[float, float]:
    """Advance one axis's 20 kHz conserved viscoelastic/compliance port & 4-quadrant mesh loss.

    Updates `state` (length 8) in place and returns `(tau_port_l, tau_mesh_m)` in N*m:
    - `tau_port_l`: conserved output-referred internal transmission torque (`+tau_port_l` on load,
      `-tau_port_l / ratio` on motor).
    - `tau_mesh_m`: strictly dissipative motor-shaft mesh friction torque resisting `omega_m`
      (`-tau_mesh_m` on motor drive / `+tau_mesh_m` on motor bias).
    """
    if params[0] == 0.0:
        return 0.0, 0.0

    engaged = not (half_gap > 0.0 and abs(delta_h) <= half_gap)
    if engaged:
        if half_gap > 0.0:
            delta_eff = delta_h - half_gap if delta_h > 0.0 else delta_h + half_gap
        else:
            delta_eff = delta_h
    else:
        delta_eff = 0.0

    ts = params[16]
    if state[0] == 0.0:
        state[0] = 1.0
        state[1] = delta_eff
        state[2] = 0.0
        state[3] = 0.0
        state[4] = delta_eff
        state[5] = 0.0
        state[6] = delta_eff
        state[7] = 0.0

    ddelta = delta_eff - state[1]
    state[1] = delta_eff

    # 1. Extra Generalized Maxwell viscoelastic relaxation branches
    tau_rel = 0.0
    for m in range(2):
        decay = params[1 + 2 * m]
        gain = params[2 + 2 * m]
        if gain > 0.0:
            sm = decay * state[2 + m] + (gain * ddelta if engaged else 0.0)
            state[2 + m] = sm
            if engaged:
                tau_rel += sm

    # 2. Zero-DC-bias Port-Hamiltonian dynamic internal compliance modes
    tau_cmp = 0.0
    for c in range(2):
        base = 5 + 3 * c
        j_c = params[base]
        c_c = params[base + 1]
        k_c = params[base + 2]
        if k_c > 0.0 and j_c > 0.0:
            q_prev = state[4 + 2 * c]
            v_prev = state[5 + 2 * c]
            denom = j_c / ts + c_c + k_c * ts
            v_new = ((j_c / ts) * v_prev + k_c * (delta_eff - q_prev)) / denom
            q_new = q_prev + ts * v_new
            state[4 + 2 * c] = q_new
            state[5 + 2 * c] = v_new
            if engaged:
                tau_cmp += k_c * (delta_eff - q_new)

    tau_port_l = tau_rel + tau_cmp

    # 3. Four-quadrant load-dependent harmonic tooth/wave-generator mesh friction
    mu_sym = params[11]
    tau_mesh_m = 0.0
    if mu_sym > 0.0 and (engaged or params[13] > 0.0):
        mu_quad = params[12]
        preload = params[13]
        spd_eps = params[14]
        pwr_sc = params[15]
        tau_tot = tau_tr_main_l + tau_port_l if engaged else 0.0
        fn = np.sqrt(tau_tot * tau_tot + preload * preload)
        p_mech = tau_tot * (omega_m / ratio)
        mu_eff = mu_sym + mu_quad * np.tanh(p_mech / pwr_sc)
        tau_mesh_m = (fn / abs(ratio)) * mu_eff * np.tanh(omega_m / spd_eps)

    return tau_port_l, tau_mesh_m


@njit(cache=True, nogil=True)
def step_harmonic_mechanics_six(
    hm_state,
    ports,
    ratios,
    hm_params,
    hm_out,
):
    """Advance all six axes' 20 kHz harmonic mechanics from sampled `ports`."""
    for j in range(6):
        t_port, t_mesh_m = step_harmonic_mechanics_axis(
            hm_state[j],
            ports[j, 48],
            ports[j, 49],
            ports[j, 0],
            ports[j, 28],
            ratios[j],
            hm_params[j],
        )
        hm_out[j, 0] = t_port
        hm_out[j, 1] = t_mesh_m

"""Map an installed joint to the physical, measurement, harmonic-mechanics and controller parameters used by both runtimes."""
from dataclasses import replace
from types import SimpleNamespace

import numpy as np

from engine.runtime.harmonic_mechanics import harmonic_mechanics_namespace_from_dict


def apply_structural_stiffness(arm, structural_cfg):
    """Scale the 22 structural flex stiffness diagonal/blocks and optional Rayleigh damping time."""
    if not structural_cfg:
        return
    if "damping_time_s" in structural_cfg:
        arm.damping_time_s = float(structural_cfg["damping_time_s"])
    f110 = float(structural_cfg.get("flange_110_scale", 1.0))
    f70 = float(structural_cfg.get("flange_70_scale", 1.0))
    l2 = float(structural_cfg.get("link2_scale", 1.0))
    l3 = float(structural_cfg.get("link3_scale", 1.0))
    if f110 == 1.0 and f70 == 1.0 and l2 == 1.0 and l3 == 1.0:
        return
    scales = np.ones(len(arm.flex_names), dtype=np.float64)
    for idx, name in enumerate(arm.flex_names):
        s = str(name)
        if s.startswith(("J1_", "J2_", "J3_")):
            scales[idx] = f110
        elif s.startswith(("J4_", "J5_", "J6_")):
            scales[idx] = f70
        elif s.startswith("link2_"):
            scales[idx] = l2
        elif s.startswith("link3_"):
            scales[idx] = l3
    rt = np.sqrt(scales)
    arm.stiffness = (arm.stiffness * rt[:, None]) * rt[None, :]


def apply_thermal_compensation_candidate(p, tc_cfg, temperature_c=None):
    """Apply optional per-unit candidate single-parameter rheological temperature scaling.

    Lifecycle status: candidate (`enable` defaults to False; per-unit independent, not forced
    across same-model units). Scales BOTH input-side (high-speed) and output-side (low-speed)
    lubricant rheological damping (`Bm`, `Bl`, `fric.m.low_speed_boost`, `fric.l.low_speed_boost`)
    by `exp(-gamma_eta_per_K * (T - t_ref_C))` and reversible PM flux `current_to_torque_gain_scale`
    by `1 + alpha_kt_per_K * (T - t_ref_C)`.
    """
    if not tc_cfg or not bool(tc_cfg.get("enable", False)):
        return
    t_op = temperature_c if temperature_c is not None else tc_cfg.get("operating_temp_C")
    if t_op is None:
        return
    t_val = float(t_op)
    t_ref = float(tc_cfg.get("t_ref_C", 25.0))
    gamma_eta = float(tc_cfg.get("gamma_eta_per_K", 0.0))
    alpha_kt = float(tc_cfg.get("alpha_kt_per_K", -0.0011))
    if not (np.isfinite(t_val) and np.isfinite(t_ref) and np.isfinite(gamma_eta) and np.isfinite(alpha_kt)):
        raise ValueError("thermal_compensation_candidate parameters and temperature must be finite")
    if gamma_eta < 0.0:
        raise ValueError("gamma_eta_per_K must be >= 0")
    dt_k = t_val - t_ref
    phi_eta = float(np.exp(-gamma_eta * dt_k))
    kt_factor = 1.0 + alpha_kt * dt_k
    if kt_factor <= 0.0:
        raise ValueError("thermal_compensation_candidate produced non-positive Kt scale")
    p.phys.Bm *= phi_eta
    p.phys.Bl *= phi_eta
    p.fric.m.low_speed_boost *= phi_eta
    p.fric.l.low_speed_boost *= phi_eta
    p.phys.current_to_torque_gain_scale = float(getattr(p.phys, "current_to_torque_gain_scale", 1.0)) * kt_factor


def apply_axis(p, model, mount, *, mechanical_low_orders, operating_temp_c=None):
    """Apply the installed mechanical, dual-end rheology and harmonic-mechanics calibration once."""
    if mount["model_id"] != model:
        raise ValueError(f'Installed axis needs {mount["model_id"]}, received {model}')
    if "transmission_relaxation" in mount:
        p.trans.relaxation = SimpleNamespace(**mount["transmission_relaxation"])
    if "encoder_filter" in mount:
        p.enc.encoder_filter = SimpleNamespace(**mount["encoder_filter"])

    spring = p.trans.spring
    if "transmission_stiffness_scale" in mount:
        s = float(mount["transmission_stiffness_scale"])
        for key in ("k1_positive", "k1_negative", "k2_positive", "k2_negative",
                    "k3_positive", "k3_negative", "k0", "k1"):
            setattr(spring, key, getattr(spring, key) * s)
    if "k_pos_scale" in mount:
        s = float(mount["k_pos_scale"])
        for key in ("k1_positive", "k2_positive", "k3_positive"):
            setattr(spring, key, getattr(spring, key) * s)
    if "k_neg_scale" in mount:
        s = float(mount["k_neg_scale"])
        for key in ("k1_negative", "k2_negative", "k3_negative"):
            setattr(spring, key, getattr(spring, key) * s)
    if "k_high_pos_scale" in mount:
        s = float(mount["k_high_pos_scale"])
        spring.k2_positive *= s
        spring.k3_positive *= s
    if "k_high_neg_scale" in mount:
        s = float(mount["k_high_neg_scale"])
        spring.k2_negative *= s
        spring.k3_negative *= s
    if any(k in mount for k in ("k_pos_scale", "k_neg_scale", "k_high_pos_scale", "k_high_neg_scale")):
        spring.k1 = 0.5 * (spring.k1_positive + spring.k1_negative)
        spring.k0 = 0.5 * (spring.k3_positive + spring.k3_negative)
    if "h1_scale" in mount:
        s = float(mount["h1_scale"])
        spring.h1_positive *= s
        spring.h1_negative *= s
        spring.h1 *= s
        spring.h2_positive = max(spring.h2_positive, spring.h1_positive + 1e-4)
        spring.h2_negative = max(spring.h2_negative, spring.h1_negative + 1e-4)
        spring.h2 = 0.5 * (spring.h2_positive + spring.h2_negative)

    if "backlash_arcsec" in mount:
        p.trans.backlash.total_gap_rad = float(np.deg2rad(float(mount["backlash_arcsec"]) / 3600.0))

    mesh = p.order2_mesh_energy
    mesh.rest_error_amp_rad = float(mount["rest_error_amp_rad"])
    mesh.rest_error_phase_rad = float(mount["rest_error_phase_rad"])
    if "rest_error_o4_sin_rad" in mount:
        mesh.rest_error_o4_sin_rad = float(mount["rest_error_o4_sin_rad"])
    if "rest_error_o4_cos_rad" in mount:
        mesh.rest_error_o4_cos_rad = float(mount["rest_error_o4_cos_rad"])
    if "rest_error_abs_sin_rad_per_Nm" in mount:
        mesh.rest_error_abs_sin_rad_per_Nm = float(mount["rest_error_abs_sin_rad_per_Nm"])
    if "rest_error_abs_cos_rad_per_Nm" in mount:
        mesh.rest_error_abs_cos_rad_per_Nm = float(mount["rest_error_abs_cos_rad_per_Nm"])
    if "stiffness_mod_depth" in mount:
        mesh.stiffness_mod_depth = float(mount["stiffness_mod_depth"])
    if "stiffness_phase_rad" in mount:
        mesh.stiffness_phase_rad = float(mount["stiffness_phase_rad"])
    if "mesh_damping_Nm_s_per_rad" in mount:
        mesh.damping_Nm_s_per_rad = float(mount["mesh_damping_Nm_s_per_rad"])
    if "bulk_damping_Nm_s_per_rad" in mount:
        mesh.bulk_damping_Nm_s_per_rad = float(mount["bulk_damping_Nm_s_per_rad"])

    if "flex_series_k_scale" in mount:
        s = float(mount["flex_series_k_scale"])
        p.order2_flex_series.stiffness_pos_Nm_per_rad *= s
        p.order2_flex_series.stiffness_neg_Nm_per_rad *= s
    if "flex_series_c_scale" in mount:
        s = float(mount["flex_series_c_scale"])
        p.order2_flex_series.damping_pos_Nm_s_per_rad *= s
        p.order2_flex_series.damping_neg_Nm_s_per_rad *= s

    if "hms_multi_W_Nm" in mount:
        hms = p.trans.hms
        w_arr = np.asarray(mount["hms_multi_W_Nm"], dtype=np.float64).reshape(-1)
        r_arcsec = np.asarray(mount.get("hms_multi_r_arcsec", np.full_like(w_arr, 12.0)), dtype=np.float64).reshape(-1)
        if w_arr.size != r_arcsec.size or np.any(w_arr < 0.0) or np.any(r_arcsec <= 0.0):
            raise ValueError("hms_multi_W_Nm (>=0) and hms_multi_r_arcsec (>0) must have matching lengths")
        if np.any(w_arr > 0.0):
            keep = w_arr > 0.0
            w_use = w_arr[keep]
            r_rad = np.deg2rad(r_arcsec[keep] / 3600.0)
            hms.enable = True
            hms.W = w_use
            hms.r = r_rad
            hms.j = w_use / r_rad
        else:
            hms.enable = False
    elif "hms_stiffness_scale" in mount or "hms_capacity_scale" in mount:
        hms = p.trans.hms
        hms.j = hms.j * float(mount.get("hms_stiffness_scale", 1.0))
        capacity_scale = float(mount.get("hms_capacity_scale", 1.0))
        hms.W = hms.W * capacity_scale
        hms.r = hms.W / hms.j
        if capacity_scale == 0.0:
            hms.enable = False
    if "rest_error_sliding_phase" in mount:
        mesh.rest_error_sliding_phase = SimpleNamespace(**mount["rest_error_sliding_phase"])
    if mechanical_low_orders:
        p.obs.menc_o1_enable = False
        p.obs.menc_o2_enable = False
        p.obs.menc_o16_enable = False
        p.obs.load_o1_sin_rad = p.obs.load_o1_cos_rad = 0.0
    if "current_sampling_sincos_A" in mount:
        a, b = mount["current_sampling_sincos_A"]
        p.obs.current_sampling = SimpleNamespace(
            enable=bool(a or b), error_sin_A=a, error_cos_A=b, electrical_zero_rad=0.0
        )
    if "motor_encoder_o2_sincos_rad" in mount:
        p.obs.menc_o2_enable = True
        p.obs.menc_o2_sin_rad, p.obs.menc_o2_cos_rad = mount["motor_encoder_o2_sincos_rad"]
    if "load_encoder_o1_sincos_rad" in mount:
        p.obs.load_o1_sin_rad, p.obs.load_o1_cos_rad = mount["load_encoder_o1_sincos_rad"]
    if "motor_encoder_o1_sincos_rad" in mount:
        p.obs.menc_o1_enable = True
        p.obs.menc_o1_sin_rad, p.obs.menc_o1_cos_rad = mount["motor_encoder_o1_sincos_rad"]

    in_visc_scale = float(mount.get("input_viscous_scale", mount.get("motor_viscosity_scale", 1.0)))
    if not np.isfinite(in_visc_scale) or in_visc_scale < 0.0:
        raise ValueError("input_viscous_scale must be >= 0")
    p.phys.Bm *= in_visc_scale
    if "output_viscous_Nms_per_rad" in mount:
        out_bl = float(mount["output_viscous_Nms_per_rad"])
        if not np.isfinite(out_bl) or out_bl < 0.0:
            raise ValueError("output_viscous_Nms_per_rad must be >= 0")
        p.phys.Bl = out_bl
    elif "load_viscous_delta_Nms_per_rad" in mount:
        p.phys.Bl += float(mount["load_viscous_delta_Nms_per_rad"])
    if "current_to_torque_gain_scale" in mount:
        p.phys.current_to_torque_gain_scale = mount["current_to_torque_gain_scale"]
    p.phys.Jm *= mount.get("rotor_inertia_scale", 1.0)
    for suffix in ("m", "l"):
        if f"friction_{suffix}_scale" in mount:
            friction = getattr(p.fric, suffix)
            scale = mount[f"friction_{suffix}_scale"]
            friction.Tc *= scale
            friction.Ts *= scale
            friction.low_speed_boost *= scale
    if "motor_w_eps_rad_s" in mount:
        p.fric.m.w_eps = float(mount["motor_w_eps_rad_s"])
    n_abs = abs(float(p.phys.Nkin))
    if "input_grease_thixotropic_Nm" in mount:
        in_thix = float(mount["input_grease_thixotropic_Nm"])
        in_knee = float(mount.get("input_grease_knee_rad_s", 0.35 * n_abs))
        if not (np.isfinite(in_thix) and np.isfinite(in_knee)) or in_thix < 0.0 or in_knee <= 0.0:
            raise ValueError("input_grease_thixotropic_Nm must be >= 0 and input_grease_knee_rad_s > 0")
        p.fric.m.low_speed_boost = in_thix
        p.fric.m.low_speed_w_eps = in_knee
        p.fric.m.low_speed_ws = 1.0e12
        p.fric.m.low_speed_p = 1.0
    elif "grease_thixotropic_out_Nm" in mount:
        thix_nm = float(mount["grease_thixotropic_out_Nm"])
        knee_out = float(mount.get("grease_knee_out_rad_s", 0.35))
        if thix_nm < 0.0 or knee_out <= 0.0:
            raise ValueError("grease_thixotropic_out_Nm must be >= 0 and grease_knee_out_rad_s > 0")
        p.fric.m.low_speed_boost = thix_nm / n_abs
        p.fric.m.low_speed_w_eps = knee_out * n_abs
        p.fric.m.low_speed_ws = 1.0e12
        p.fric.m.low_speed_p = 1.0
    if "output_grease_thixotropic_Nm" in mount:
        out_thix = float(mount["output_grease_thixotropic_Nm"])
        out_knee = float(mount.get("output_grease_knee_rad_s", 0.35))
        if not (np.isfinite(out_thix) and np.isfinite(out_knee)) or out_thix < 0.0 or out_knee <= 0.0:
            raise ValueError("output_grease_thixotropic_Nm must be >= 0 and output_grease_knee_rad_s > 0")
        p.fric.l.low_speed_boost = out_thix
        p.fric.l.low_speed_w_eps = out_knee
        p.fric.l.low_speed_ws = 1.0e12
        p.fric.l.low_speed_p = 1.0
    if "harmonic_mechanics" in mount:
        p.harmonic_mechanics = harmonic_mechanics_namespace_from_dict(mount["harmonic_mechanics"])
    if "thermal_compensation_candidate" in mount:
        tc_dict = dict(mount["thermal_compensation_candidate"])
        p.thermal_compensation_candidate = SimpleNamespace(**tc_dict)
        apply_thermal_compensation_candidate(p, tc_dict, temperature_c=operating_temp_c)


def apply_board_filters(p, registers):
    """Bind speed feedback and PI output filters using their native Q16 coefficients."""
    if "VelFilt:1" in registers:
        p.filt.velocity_feedback_q16 = [registers[f"VelFilt:{k}"] for k in range(1, 6)]
    if "VelFilt:6" in registers:
        p.filt.velocity_pi_output_q16 = [registers[f"VelFilt:{k}"] for k in range(6, 11)]


def board_controller(controller, registers):
    """Convert the five installed servo-register gains to a controller bundle."""
    return replace(
        controller,
        position_kp=registers["PosGain:1"],
        velocity_kp=registers["VelGain:1"],
        velocity_ki=registers["VelKi:1"],
        current_kp=registers["CurrGain"],
        current_ki=registers["CurrKi"],
    )

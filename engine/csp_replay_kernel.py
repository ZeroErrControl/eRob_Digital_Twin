"""Advance the six position servos with the unified pure-mechanistic solver between Newton evaluations.

Purpose:
- Provide both the exact legacy `advance_ticks` kernel and the compact fused zero-allocation
  `advance_ticks_fast` multi-rate replay kernel.
- `advance_ticks_fast` unpacks compact 2D servo/transmission state (`bank._fast_pack`, 18 arrays)
  and compact coupled-mechanics scratch (`make_compact_coupled_scratch`, 14 arrays) once per
  spatial stride, eliminating per-tick Numba NRT overhead and minimizing LLVM register pressure.
- Uses SIMD-vectorized dense `displacement_transfer` + linear bias-slope transfer
  (`_condense_into_extrap`), warm-started direct 1-step exact Newton with the exact algebraic
  residual identity `r_1 = f_1 - f_0 - slope * step` (O(12) verify instead of 12x12 matvec),
  and causal first-order linear bias extrapolation between Newton evaluations.
"""
import numpy as np
from numba import njit

from .arm_servo_ports import _prepare_six, _prepare_six_parallel, _commit_six
from .runtime import two_inertia as servo
from .runtime.backlash_equivalent import backlash_deflection, recontact_data
from .runtime.coupled_mechanics import (
    _advance_condensed,
    _condense,
    _condense_alt_13,
    _condense_into_extrap,
    _flank,
    _modal_row,
    _presliding_torque,
    _smooth_friction_2d,
    _smooth_friction_2d_split,
    _solve_shafts_compact,
    apply_transmission_memory,
    make_compact_coupled_scratch,
    pack_sparse_stiffness,
    stress_torque,
)
from .runtime.fast_core import (
    EPS as _FC_EPS,
    _mround,
    _obs_o16,
    _spring_tau_pot_inline,
    _ss_gain_2d,
    _stribeck,
    _sum_hd_2d,
    is_v4_std_pack,
)
from .runtime.harmonic_mechanics import (
    HARMONIC_MECH_STATE_DIM,
    geometric_harmonic_torque,
    step_harmonic_mechanics_six,
)
from .runtime.ic_mu_filter import ic_mu_filt, ic_mu_filt5

# Default multi-rate adaptive Newton coupling settings (calibrated against 20 kHz every_tick).
# Stride = 40 ticks (2.00 ms, 500 Hz real Newton) + causal FOH linear bias extrapolation (alpha=1.0)
# yields ~0.40 um TCP RMS vs 20 kHz every_tick while cutting Newton calls by ~35x.
ADAPTIVE_DEFAULT_STRIDE = 40
ADAPTIVE_DEFAULT_BIAS_EXTRAP = 1.0
ADAPTIVE_GUARD_Q = 0.004       # rad (~0.23 deg)
ADAPTIVE_GUARD_VM = 15.0       # rad/s
ADAPTIVE_GUARD_VL = 0.15       # rad/s (~8.6 deg/s)
ADAPTIVE_GUARD_FLEX_Q = 1.5e-4 # rad
ADAPTIVE_GUARD_FLEX_V = 0.15   # rad/s


@njit(cache=True)
def advance_ticks(
    first, stop, hold, fs, substeps, sign, kt, ratios, limits, initialize, targets,
    noise, signals, arguments, states, hms, ports, saturated, mass, bias,
    gravity, flex_q, flex_v, stiffness, flex_force, steps, work, peaks, events,
    boundaries, intervals, closures, hold_peak, hold_speed, residual_max, parallel_servo,
    stop_before, adaptive_reference, snapshot_samples, transmission_memory,
    damping_time, geom_o2_a, geom_o2_b, geom_o4_a, geom_o4_b, geom_rel_phase,
    use_hm, hm_params, hm_state, hm_out,
):
    """Legacy fallback kernel: advance encoder observations, servos, harmonics, and contacts."""
    initial = np.empty(len(bias))
    acceleration = np.empty_like(initial)
    applied = np.empty_like(initial)
    standard = _condense(mass, bias, 12, flex_q, stiffness, (1.0 / fs) / substeps, damping_time)
    adaptive = stop - first > 1
    reference_q = states[:, servo.S_THETA_L]
    reference_vm = states[:, servo.S_OMEGA_M]
    reference_vl = states[:, servo.S_OMEGA_L]
    reference_flex, reference_flex_v = flex_q, flex_v
    if adaptive_reference is not None:
        reference_q, reference_vm, reference_vl, reference_flex, reference_flex_v = adaptive_reference
    elif adaptive:
        reference_q, reference_vm, reference_vl = reference_q.copy(), reference_vm.copy(), reference_vl.copy()
        reference_flex, reference_flex_v = flex_q.copy(), flex_v.copy()
    has_geom = False
    for j in range(6):
        if geom_o2_a[j] != 0.0 or geom_o2_b[j] != 0.0 or geom_o4_a[j] != 0.0 or geom_o4_b[j] != 0.0:
            has_geom = True
            break

    for sample in range(first, stop if stop_before < 0 else min(stop, stop_before)):
        k = sample - hold
        for j in range(6):
            signals[j, 0, 0] = targets[sample, j]
            if targets.shape[1] == 12:
                signals[j, 1, 0] = targets[sample, j + 6]
            signals[j, 4, 0] = noise[sample, j, 0]
            signals[j, 5, 0] = noise[sample, j, 1]
            ports[j, 25] = gravity[6 + j]
            initial[j] = states[j, servo.S_OMEGA_M]
            initial[6 + j] = states[j, servo.S_OMEGA_L]
            if k >= 0:
                boundaries[0][k, j] = sign[j] * states[j, servo.S_THETA_L]
                boundaries[1][k, j] = sign[j] * initial[6 + j]
                boundaries[2][k, j] = states[j, servo.S_THETA_M]
                boundaries[3][k, j] = initial[j]
        initial[12:] = flex_v
        has_extra = (
            transmission_memory is not None
            or use_hm != 0
        )
        tick_bias = bias.copy() if has_extra else bias
        if transmission_memory is not None:
            apply_transmission_memory(
                tick_bias, states[:, servo.S_THETA_M], states[:, servo.S_THETA_L], transmission_memory
            )
        if k >= 0:
            boundaries[4][k] = flex_q
            boundaries[5][k] = flex_v
        prev_flex_q = flex_q.copy() if damping_time != 0.0 else flex_q

        if parallel_servo is None:
            _prepare_six(arguments, ports, initialize, saturated)
        else:
            _prepare_six_parallel(arguments, ports, initialize, saturated)
        initialize = 0
        if ports.shape[1] >= 62:
            for j in range(6):
                if ports[j, 60] < 0.0 and k >= -fs // 10:
                    ports[j, 60] = 1.0
                if ports[j, 60] > 0.0:
                    ports[j, 24] = 0.0
                    ports[j, 44:46] = 0.0
                    saturated[j] = False
        if use_hm != 0:
            step_harmonic_mechanics_six(hm_state, ports, ratios, hm_params, hm_out)
            for j in range(6):
                t_port = hm_out[j, 0]
                t_mesh_m = hm_out[j, 1]
                if t_port != 0.0 or t_mesh_m != 0.0:
                    tick_bias[j] += t_port / ratios[j] + t_mesh_m
                    tick_bias[6 + j] -= t_port
        _advance_condensed(
            ports, mass, tick_bias, 1.0 / fs, substeps, steps, work, peaks,
            flex_q, flex_v, stiffness, flex_force, events, damping_time, standard,
        )
        _commit_six(states, hms, ports, steps, float(fs), events[:, 0])
        if snapshot_samples is not None:
            slot = k % len(snapshot_samples)
            for j in range(6):
                snapshot_samples[slot, j, 0] = ports[j, 46]
                snapshot_samples[slot, j, 1] = ports[j, 47]
                snapshot_samples[slot, j, 2] = ports[j, 44]
        for j in range(6):
            relaxation_torque = 0.0 if transmission_memory is None else transmission_memory[j, 4]
            extra_tr = hm_out[j, 0] if use_hm != 0 else 0.0
            torque = sign[j] * (work[j, 1] + relaxation_torque + extra_tr)
            current = 0.0 if ports.shape[1] >= 62 and ports[j, 60] > 0.0 else states[j, servo.S_IQ_PREV]
            if k < 0:
                hold_peak[j] = max(hold_peak[j], abs(torque))
                if k == -1:
                    hold_speed[j] = steps[j, 3]
            else:
                (mean_torque, last_torque, peak_torque, iq, iq_sampled, iq_command,
                 current_clipped, voltage_clipped, motor_encoder, load_encoder, sides,
                 first_closure, peak_offset) = intervals
                mean_torque[k, j] = torque
                last_torque[k, j] = sign[j] * (steps[j, 7] + relaxation_torque + extra_tr)
                peak = 0.0
                for sub in range(substeps):
                    peak = max(peak, abs(peaks[sub, j] + relaxation_torque + extra_tr))
                peak_torque[k, j] = peak
                iq[k, j] = current
                iq_sampled[k, j] = ports[j, 44]
                iq_command[k, j] = ports[j, 45]
                current_clipped[k, j] = abs(ports[j, 45]) > limits[j]
                voltage_clipped[k, j] = saturated[j]
                motor_encoder[k, j] = ports[j, 46]
                load_encoder[k, j] = ports[j, 47]
                sides[k, j] = steps[j, 6]
                closures[k, j] = events[j, 0]
                first_closure[k, j] = events[j, 1]
                peak_offset[k, j] = events[j, 2]
            applied[j] = kt[j] * current - work[j, 0] - work[j, 2]
            if ports.shape[1] >= 62:
                applied[j] += ports[j, 61]
            applied[j + 6] = work[j, 1] - work[j, 3] + ports[j, 26]
            acceleration[j] = (steps[j, 0] - initial[j]) * fs
            acceleration[6 + j] = (steps[j, 3] - initial[6 + j]) * fs
        if damping_time != 0.0:
            applied[12:] = flex_force - (damping_time * fs) * (stiffness @ (flex_q - prev_flex_q))
        else:
            applied[12:] = flex_force
        acceleration[12:] = (flex_v - initial[12:]) * fs
        residual = mass @ acceleration + tick_bias - applied
        for j in range(len(bias)):
            residual_max[j] = np.maximum(residual_max[j], abs(residual[j]))
        if adaptive and sample + 1 < stop:
            refresh = sample + 1 == hold
            for j in range(6):
                if (events[j, 0] or abs(states[j, servo.S_THETA_L] - reference_q[j]) > 0.00015
                        or abs(steps[j, 0] - reference_vm[j]) > 1.0
                        or abs(steps[j, 3] - reference_vl[j]) > 0.01):
                    refresh = True
            for j in range(len(flex_q)):
                if abs(flex_q[j] - reference_flex[j]) > 2e-6 or abs(flex_v[j] - reference_flex_v[j]) > 0.008:
                    refresh = True
            if refresh:
                return sample + 1, True
    end = stop if stop_before < 0 else min(stop, stop_before)
    return end, end == stop


@njit(cache=True, fastmath={"contract"})
def advance_ticks_fast(
    first, stop, hold, fs, substeps, sign, kt, ratios, limits, initialize, targets, noise,
    fast_pack, compact_scratch, ports, saturated, mass,
    spatial_vecs, spatial_origin, bias_extrap_alpha,
    flex_q, flex_v, stiffness, k_starts, k_cols, k_vals, flex_force,
    steps, work, peaks, events,
    boundaries, intervals, closures, hold_peak, hold_speed, residual_max,
    stop_before, ref_ax, ref_fl, adaptive_flag,
    snapshot_samples, transmission_memory, damping_time,
    use_hm, hm_params, hm_state, hm_out,
    check_residual_all, guard_q, guard_vm, guard_vl, guard_flex_q, guard_flex_v,
):
    """Compact zero-allocation fused 20 kHz servo + 40 kHz coupled mechanics multi-tick kernel.

    spatial_vecs: (9, n_tot) rows:
      0=bias_base, 1=bias_slope, 2=grav_base, 3=grav_slope,
      4=tick_bias, 5=initial_buf, 6=accel_buf, 7=applied_buf, 8=prev_flex_pad
    ref_ax: (3, 6) rows: 0=ref_q, 1=ref_vm, 2=ref_vl
    ref_fl: (2, fc) rows: 0=ref_flex, 1=ref_flex_v
    """
    (
        scalars_6, flags_6, curr_samp_6, backlash_6,
        hms_jw_6, hms_n_6, hms_z_6,
        hd_6, hd_n_6,
        flt_6,
        ss_ng_6, ss_n_6,
        values_6, idx_6, buf_i_6, buf_w_6, buf_th_6,
        aux_6,
    ) = fast_pack

    (
        sh_buf, ax_buf, fl_buf, dyn_mask, mat_pair,
        locked_rows, locked_rhs,
        std_inertia_rate, std_coupling, std_vel_tr, std_disp_tr,
        _chol_f, _cond_rhs, _flags_c,
        _alt_ir, _alt_cp, _alt_vt,
    ) = compact_scratch

    (b_q, b_qd, b_alpha, b_vm, b_fq, b_fv) = boundaries
    (mean_torque, last_torque, peak_torque, iq_out, iq_sampled, iq_command,
     current_clipped, voltage_clipped, motor_encoder, load_encoder, sides_out,
     first_closure, peak_offset) = intervals

    matrix = mat_pair[0]
    factor = mat_pair[1]

    n = 6
    shafts = 12
    fc = len(flex_q)
    n_tot = spatial_vecs.shape[1]
    dt = 1.0 / fs
    base_h = dt / substeps
    inv_dt = float(fs)
    has_vel_ff = targets.shape[1] == 12
    has_mem = transmission_memory is not None
    brakes = ports.shape[1] >= 62
    has_dyn_cols = ports.shape[1] >= 54
    has_side_col = ports.shape[1] >= 55
    has_presliding_col = ports.shape[1] >= 60
    has_iqcmd_col = ports.shape[1] > 55
    has_damping = damping_time != 0.0
    do_extrap = bias_extrap_alpha != 0.0

    # Populate constant port columns once per stride
    for ax in range(6):
        ports[ax, 4] = scalars_6[ax, 10]
        ports[ax, 5] = scalars_6[ax, 11]
        ports[ax, 6] = scalars_6[ax, 23]
        ports[ax, 7] = scalars_6[ax, 24]
        ports[ax, 8] = scalars_6[ax, 25]
        ports[ax, 9] = scalars_6[ax, 26]
        ports[ax, 10] = scalars_6[ax, 27]
        ports[ax, 11] = scalars_6[ax, 46]
        ports[ax, 12] = scalars_6[ax, 47]
        ports[ax, 13] = scalars_6[ax, 48]
        ports[ax, 14] = scalars_6[ax, 49]
        ports[ax, 15] = scalars_6[ax, 28]
        ports[ax, 16] = scalars_6[ax, 29]
        ports[ax, 17] = scalars_6[ax, 30]
        ports[ax, 18] = scalars_6[ax, 31]
        ports[ax, 19] = scalars_6[ax, 32]
        ports[ax, 20] = scalars_6[ax, 50]
        ports[ax, 21] = scalars_6[ax, 51]
        ports[ax, 22] = scalars_6[ax, 52]
        ports[ax, 23] = scalars_6[ax, 53]
        ports[ax, 35] = scalars_6[ax, 149]
        ports[ax, 38] = scalars_6[ax, 121]
        ports[ax, 39] = scalars_6[ax, 122]
        ports[ax, 42] = scalars_6[ax, 6]

    end_tick = stop if stop_before < 0 else (stop if stop < stop_before else stop_before)

    for sample in range(first, end_tick):
        k = sample - hold
        do_res = check_residual_all or (sample == spatial_origin)
        alpha_dt = bias_extrap_alpha * float(sample - spatial_origin) if do_extrap else 0.0

        # ---- 1. Boundary recording + extrapolated bias + relaxation ----
        if do_extrap and alpha_dt != 0.0:
            for i in range(n_tot):
                spatial_vecs[4, i] = spatial_vecs[0, i] + alpha_dt * spatial_vecs[1, i]
        else:
            for i in range(n_tot):
                spatial_vecs[4, i] = spatial_vecs[0, i]

        for j in range(6):
            vm_j = values_6[j, servo.S_OMEGA_M]
            vl_j = values_6[j, servo.S_OMEGA_L]
            if do_res:
                spatial_vecs[5, j] = vm_j
                spatial_vecs[5, 6 + j] = vl_j
            if k >= 0:
                b_q[k, j] = sign[j] * values_6[j, servo.S_THETA_L]
                b_qd[k, j] = sign[j] * vl_j
                b_alpha[k, j] = values_6[j, servo.S_THETA_M]
                b_vm[k, j] = vm_j
            if has_mem:
                m_ratio = transmission_memory[j, 0]
                if m_ratio != 0.0:
                    twist_m = values_6[j, servo.S_THETA_M] / m_ratio - values_6[j, servo.S_THETA_L]
                    m_trq = stress_torque(
                        twist_m,
                        transmission_memory[j, 3],
                        transmission_memory[j, 4],
                        transmission_memory[j, 1],
                        transmission_memory[j, 2],
                    )
                    transmission_memory[j, 3] = twist_m
                    transmission_memory[j, 4] = m_trq
                    spatial_vecs[4, j] += m_trq / m_ratio
                    spatial_vecs[4, 6 + j] -= m_trq

        if do_res:
            for i in range(fc):
                spatial_vecs[5, 12 + i] = flex_v[i]
        if k >= 0:
            for i in range(fc):
                b_fq[k, i] = flex_q[i]
                b_fv[k, i] = flex_v[i]
        if has_damping and do_res:
            for i in range(fc):
                spatial_vecs[8, i] = flex_q[i]

        # ---- 2. Inlined 6-Axis 20 kHz Servo + Transmission Constitutive Step ----
        for ax in range(6):
            Ts = scalars_6[ax, 0]
            Kp_i = scalars_6[ax, 1]
            Ki_i = scalars_6[ax, 2]
            Kp_w = scalars_6[ax, 3]
            Ki_w = scalars_6[ax, 4]
            Kp_theta = scalars_6[ax, 5]
            Nkin = scalars_6[ax, 6]
            Bl = scalars_6[ax, 11]
            Kt_ax = scalars_6[ax, 12]
            pole_pairs = scalars_6[ax, 13]
            psi_f = scalars_6[ax, 14]
            Vmax = scalars_6[ax, 15]
            tol_v = scalars_6[ax, 16]
            uImax = scalars_6[ax, 17]
            iWmax = scalars_6[ax, 18]
            IqMax = scalars_6[ax, 19]

            ctrl_mode = flags_6[ax, 0]
            ffcur_en = flags_6[ax, 1] != 0
            hd_en = flags_6[ax, 2] != 0
            hd_prop = flags_6[ax, 3] != 0
            nd_i = flags_6[ax, 4]
            nd_w = flags_6[ax, 5]
            nd_th = flags_6[ax, 6]
            load_o16_en = flags_6[ax, 14] != 0
            o2m_en = flags_6[ax, 20] != 0
            o2m_local_hms = flags_6[ax, 22] != 0
            o2m_bb_rest = flags_6[ax, 23] != 0
            fs_en = flags_6[ax, 28] != 0
            fs_inc = flags_6[ax, 29] != 0
            fs_rel_ph = flags_6[ax, 30] != 0
            o2m_rel_ph = flags_6[ax, 31] != 0
            spring_model = flags_6[ax, 32]
            fs_env_en = flags_6[ax, 33] != 0
            hms_en = flags_6[ax, 34] != 0

            backlash_enabled = backlash_6[ax, 0] != 0.0 and backlash_6[ax, 1] > 0.0
            backlash_half_gap = 0.5 * backlash_6[ax, 1]

            theta_ref_k = targets[sample, ax]
            omega_ref_k = targets[sample, ax + 6] if has_vel_ff else 0.0
            noise_m_k = noise[sample, ax, 0]
            noise_l_k = noise[sample, ax, 1]
            tau_g_l_k = spatial_vecs[2, 6 + ax] + (alpha_dt * spatial_vecs[3, 6 + ax] if do_extrap else 0.0)
            nhms = hms_n_6[ax]

            if initialize != 0:
                theta_l = scalars_6[ax, 43]
                theta_m = Nkin * theta_l
                omega_m = 0.0
                omega_l = 0.0
                delta_h_prev = theta_m / Nkin - theta_l
                hms_coord_prev = delta_h_prev
                tau_app_init = tau_g_l_k
                if o2m_local_hms:
                    ml_i = abs(tau_app_init + (aux_6[ax, 4] - 1.0) * tau_g_l_k)
                    ms_i = scalars_6[ax, 113] * aux_6[ax, 5] + ml_i * scalars_6[ax, 144]
                    mc_i = scalars_6[ax, 113] * aux_6[ax, 6] + ml_i * scalars_6[ax, 145]
                    hms_coord_prev -= ms_i * np.sin(2.0 * theta_m) + mc_i * np.cos(2.0 * theta_m)
                em_i = 0.0
                if flags_6[ax, 8] != 0:
                    em_i += scalars_6[ax, 54] * np.sin(theta_m) + scalars_6[ax, 55] * np.cos(theta_m)
                if flags_6[ax, 24] != 0:
                    em_i += scalars_6[ax, 128] * np.sin(2.0 * theta_m) + scalars_6[ax, 129] * np.cos(2.0 * theta_m)
                if flags_6[ax, 9] != 0:
                    em_i += _obs_o16(
                        theta_m, theta_l, omega_m, Nkin, scalars_6[ax, 38],
                        scalars_6[ax, 56], scalars_6[ax, 57], scalars_6[ax, 58], scalars_6[ax, 59], scalars_6[ax, 60],
                        scalars_6[ax, 61], scalars_6[ax, 62], tau_app_init,
                        scalars_6[ax, 185], scalars_6[ax, 186], scalars_6[ax, 187], scalars_6[ax, 188],
                    )
                m_in_i = theta_m + em_i
                l_in_i = theta_l + scalars_6[ax, 219] * np.sin(theta_l) + scalars_6[ax, 220] * np.cos(theta_l)
                th_m_meas_i = _mround(m_in_i / scalars_6[ax, 37]) * scalars_6[ax, 37]
                th_l_meas_i = _mround(l_in_i / scalars_6[ax, 38]) * scalars_6[ax, 38]
                for di in range(nd_th + 1):
                    buf_th_6[ax, di] = th_l_meas_i
                sv0 = 0.0; sv1 = 0.0
                sv2 = m_in_i; sv3 = m_in_i; sv4 = l_in_i; sv5 = l_in_i; sv6 = th_m_meas_i
                sv7 = 0.0; sv8 = 0.0; sv9 = 0.0; sv10 = 0.0; sv11 = 0.0; sv12 = 0.0
                sv13 = theta_ref_k; sv14 = 0.0; sv15 = theta_ref_k
                sv16 = 0.0; sv17 = 0.0
                sv18 = theta_ref_k if ffcur_en else 0.0
                sv19 = sv18; sv20 = 0.0; sv21 = 0.0
                si0 = 0; si1 = 0; si2 = 0; sample_index = 0
                for bi in range(buf_i_6.shape[1]):
                    buf_i_6[ax, bi] = 0.0
                for bw in range(buf_w_6.shape[1]):
                    buf_w_6[ax, bw] = 0.0
                for hi in range(nhms):
                    hms_z_6[ax, hi] = 0.0
                x_fs = 0.0; w_fs = 0.0
                if fs_en and fs_inc:
                    fp_i = 0.5 * (1.0 + np.tanh(tau_app_init / scalars_6[ax, 154]))
                    x_fs = tau_app_init / ((1.0 - fp_i) * scalars_6[ax, 150] + fp_i * scalars_6[ax, 152])
                tau_tr_main_prev = tau_app_init
                env_nm = abs(tau_tr_main_prev)
                backlash_gap = 0.0; backlash_gap_rate = 0.0; backlash_side_prev = 0.0
            else:
                sv0 = values_6[ax, servo.S_E_REP_M]
                sv1 = values_6[ax, servo.S_E_REP_L]
                sv2 = values_6[ax, servo.S_ENCODER_FILTER]
                sv3 = values_6[ax, servo.S_ENCODER_FILTER + 1]
                sv4 = values_6[ax, servo.S_ENCODER_FILTER + 2]
                sv5 = values_6[ax, servo.S_ENCODER_FILTER + 3]
                sv6 = values_6[ax, servo.S_THETA_M_MEAS_PREV]
                sv7 = values_6[ax, servo.S_XFB0]
                sv8 = values_6[ax, servo.S_XFB1]
                sv9 = values_6[ax, servo.S_XOUT0]
                sv10 = values_6[ax, servo.S_XOUT1]
                sv11 = values_6[ax, servo.S_XFF0]
                sv12 = values_6[ax, servo.S_XFF1]
                sv13 = values_6[ax, servo.S_XPOSFF0]
                sv14 = values_6[ax, servo.S_XPOSFF1]
                sv15 = values_6[ax, servo.S_THETA_REF_PREV]
                sv16 = values_6[ax, servo.S_I_W]
                sv17 = values_6[ax, servo.S_I_I]
                sv18 = values_6[ax, servo.S_THETA_REF_FF_PREV]
                sv19 = values_6[ax, servo.S_THETA_REF_FF_PREVPREV]
                sv20 = values_6[ax, servo.S_IQ_PREV]
                sv21 = values_6[ax, servo.S_OMEGA_REF_PREV_FOR_DBG]
                theta_m = values_6[ax, servo.S_THETA_M]
                omega_m = values_6[ax, servo.S_OMEGA_M]
                theta_l = values_6[ax, servo.S_THETA_L]
                omega_l = values_6[ax, servo.S_OMEGA_L]
                hms_coord_prev = values_6[ax, servo.S_HMS_COORDINATE_PREV]
                x_fs = values_6[ax, servo.S_X_FLEX_SERIES_L]
                w_fs = values_6[ax, servo.S_OMEGA_X_FLEX_SERIES_L]
                env_nm = values_6[ax, servo.S_FLEX_SERIES_LOAD_ENVELOPE_NM] if fs_en else abs(values_6[ax, servo.S_TAU_TR_MAIN_PREV_L])
                tau_tr_main_prev = values_6[ax, servo.S_TAU_TR_MAIN_PREV_L]
                backlash_gap = values_6[ax, servo.S_BACKLASH_GAP]
                backlash_gap_rate = values_6[ax, servo.S_BACKLASH_GAP_RATE]
                backlash_side_prev = values_6[ax, servo.S_BACKLASH_CONTACT_SIDE]
                si0 = idx_6[ax, servo.SI_WI]
                si1 = idx_6[ax, servo.SI_WW]
                si2 = idx_6[ax, servo.SI_WTH]
                sample_index = idx_6[ax, servo.SI_SAMPLE_INDEX]

            inv_N = 1.0 / Nkin
            ss_gain = _ss_gain_2d(omega_l, ss_ng_6, ax, ss_n_6[ax])
            trans_defl = theta_m * inv_N - theta_l
            trans_defl_rate = omega_m * inv_N - omega_l
            z_src = (env_nm - scalars_6[ax, 213]) / scalars_6[ax, 214]
            src_rec_q = 1.0 if z_src > 19.5 else (0.0 if z_src < -19.5 else 0.5 * (1.0 + np.tanh(z_src)))
            tau_app_k = tau_g_l_k
            tau_fl_pre = _stribeck(
                omega_l, scalars_6[ax, 28], scalars_6[ax, 29], scalars_6[ax, 30], scalars_6[ax, 31], scalars_6[ax, 32],
                scalars_6[ax, 50], scalars_6[ax, 51], scalars_6[ax, 52], scalars_6[ax, 53],
            )
            tau_load_f_pre = tau_fl_pre + Bl * omega_l

            delta_h_k = trans_defl
            delta_h_dot_k = trans_defl_rate
            contact_delta_k = delta_h_k
            backlash_side = 2.0
            if backlash_enabled and not (o2m_en and o2m_bb_rest):
                delta_h_k, delta_h_dot_k, backlash_gap, backlash_gap_rate, backlash_side = backlash_deflection(
                    delta_h_k, delta_h_dot_k, backlash_half_gap
                )

            o2m_scale = 1.0
            tau_o2m_cfg_m = 0.0
            tau_o2m_cfg_l = 0.0
            tau_o2_hms_cfg_m = 0.0
            tau_o2m_loss_m = 0.0
            o2m_defl_rate = 0.0
            mesh_defl = delta_h_k
            dmesh_rest_dm = 0.0
            tau_o2m_damp_l = 0.0
            tau_o2m_damp_cfg_m = 0.0
            tau_o2m_damp_cfg_l = 0.0
            tau_o2m_bulk_l = 0.0
            a_m = inv_N
            a_l = -1.0
            fs_stiff = 0.0
            fs_damp = 0.0
            x_fs_qs = 0.0
            fs_force_drive = 0.0
            d_fs_force_dm = 0.0

            if o2m_en:
                mesh_ph = 2.0 * (theta_m - theta_l) if o2m_rel_ph else (2.0 * theta_m)
                mesh_spd = (omega_m - omega_l) if o2m_rel_ph else omega_m
                ml_abs = abs(tau_tr_main_prev + (aux_6[ax, 4] - 1.0) * tau_g_l_k)
                if scalars_6[ax, 221] != 0.0 or scalars_6[ax, 222] != 0.0:
                    amp_sl = scalars_6[ax, 221] if mesh_spd > 0.0 else scalars_6[ax, 222]
                    z_sl = mesh_spd / scalars_6[ax, 223]
                    th_sl = 1.0 if z_sl > 19.5 else (-1.0 if z_sl < -19.5 else np.tanh(z_sl))
                    rest_ph = scalars_6[ax, 114] + amp_sl * (th_sl * th_sl)
                    rc_val = np.cos(rest_ph)
                    rs_val = np.sin(rest_ph)
                else:
                    rc_val = aux_6[ax, 5]
                    rs_val = aux_6[ax, 6]
                mr_sin = scalars_6[ax, 113] * rc_val + ml_abs * scalars_6[ax, 144]
                mr_cos = scalars_6[ax, 113] * rs_val + ml_abs * scalars_6[ax, 145]
                s_mp = np.sin(mesh_ph)
                c_mp = np.cos(mesh_ph)
                o2m_rest = mr_sin * s_mp + mr_cos * c_mp
                dmesh_rest_dm = 2.0 * (mr_sin * c_mp - mr_cos * s_mp)
                o4s = aux_6[ax, 2]
                o4c = aux_6[ax, 3]
                if o4s != 0.0 or o4c != 0.0:
                    s_o4 = 2.0 * s_mp * c_mp
                    c_o4 = c_mp * c_mp - s_mp * s_mp
                    o2m_rest += o4s * s_o4 + o4c * c_o4
                    dmesh_rest_dm += 4.0 * (o4s * c_o4 - o4c * s_o4)
                a_m = inv_N - dmesh_rest_dm
                if o2m_rel_ph:
                    a_l = -1.0 + dmesh_rest_dm

                if fs_en:
                    st_tau = tau_tr_main_prev
                    env_q = 1.0
                    if fs_env_en:
                        t_abs = abs(st_tau)
                        e_alpha = aux_6[ax, 9] if t_abs >= env_nm else aux_6[ax, 10]
                        env_nm += e_alpha * (t_abs - env_nm)
                        z_rq = (env_nm - scalars_6[ax, 200]) / scalars_6[ax, 201]
                        rq = 1.0 if z_rq > 19.5 else (0.0 if z_rq < -19.5 else 0.5 * (1.0 + np.tanh(z_rq)))
                        env_q = scalars_6[ax, 199] + (1.0 - scalars_6[ax, 199]) * rq
                    z_sf = st_tau / scalars_6[ax, 154]
                    side_fs = 1.0 if z_sf > 19.5 else (-1.0 if z_sf < -19.5 else np.tanh(z_sf))
                    pw = 0.5 * (1.0 + side_fs)
                    nw = 1.0 - pw
                    fs_stiff = nw * scalars_6[ax, 150] + pw * scalars_6[ax, 152]
                    fs_damp = nw * scalars_6[ax, 151] + pw * scalars_6[ax, 153]
                    if scalars_6[ax, 170] != 1.0:
                        nf = 1.0 + (scalars_6[ax, 170] - 1.0) * (1.0 - abs(side_fs))
                        fs_stiff *= nf
                        fs_damp *= np.sqrt(nf)
                    if scalars_6[ax, 171] != 0.0:
                        u_ff = abs(st_tau) / scalars_6[ax, 172]
                        ff_v = 1.0 + scalars_6[ax, 171] * np.exp(-(u_ff * u_ff))
                        fs_stiff *= ff_v * ff_v
                        fs_damp *= ff_v
                    f_sin = nw * scalars_6[ax, 160] + pw * scalars_6[ax, 162]
                    f_cos = nw * scalars_6[ax, 161] + pw * scalars_6[ax, 163]
                    ds_fs = 0.0
                    if (scalars_6[ax, 164] != 0.0 or scalars_6[ax, 165] != 0.0
                            or scalars_6[ax, 166] != 0.0 or scalars_6[ax, 167] != 0.0
                            or scalars_6[ax, 181] != 0.0 or scalars_6[ax, 182] != 0.0
                            or scalars_6[ax, 183] != 0.0 or scalars_6[ax, 184] != 0.0):
                        z_ds = omega_l / scalars_6[ax, 169]
                        ds_fs = 1.0 if z_ds > 19.5 else (-1.0 if z_ds < -19.5 else np.tanh(z_ds))
                        f_sin += ds_fs * (nw * scalars_6[ax, 164] + pw * scalars_6[ax, 166])
                        f_cos += ds_fs * (nw * scalars_6[ax, 165] + pw * scalars_6[ax, 167])
                    ls_v = (nw * scalars_6[ax, 177] + pw * scalars_6[ax, 179]) + ds_fs * (nw * scalars_6[ax, 181] + pw * scalars_6[ax, 183])
                    lc_v = (nw * scalars_6[ax, 178] + pw * scalars_6[ax, 180]) + ds_fs * (nw * scalars_6[ax, 182] + pw * scalars_6[ax, 184])
                    if ls_v != 0.0 or lc_v != 0.0:
                        z_lt = (abs(st_tau) - scalars_6[ax, 175]) / scalars_6[ax, 176]
                        lt_v = 1.0 if z_lt > 19.5 else (0.0 if z_lt < -19.5 else 0.5 * (1.0 + np.tanh(z_lt)))
                    else:
                        lt_v = 0.0
                    if fs_env_en:
                        f_sin = (1.0 - env_q) * scalars_6[ax, 204] + env_q * f_sin + lt_v * ls_v
                        f_cos = (1.0 - env_q) * scalars_6[ax, 205] + env_q * f_cos + lt_v * lc_v
                    else:
                        f_sin += lt_v * ls_v
                        f_cos += lt_v * lc_v
                    if scalars_6[ax, 168] != 1.0:
                        stl = abs(np.sin(theta_l))
                        align_fs = scalars_6[ax, 168] + (1.0 - scalars_6[ax, 168]) * (stl * stl if scalars_6[ax, 159] == 2.0 else (stl ** scalars_6[ax, 159]))
                    else:
                        align_fs = 1.0
                    tabs = abs(st_tau)
                    ov = tabs - scalars_6[ax, 174]
                    etau = (scalars_6[ax, 174] + ov / (1.0 + ov / scalars_6[ax, 173])) if ov > 0.0 else tabs
                    sc_fs = etau * align_fs
                    if fs_rel_ph == o2m_rel_ph:
                        sp_f, cp_f = s_mp, c_mp
                    else:
                        fph = 2.0 * (theta_m - theta_l) if fs_rel_ph else mesh_ph
                        sp_f = np.sin(fph)
                        cp_f = np.cos(fph)
                    if fs_inc:
                        x_fs_qs = (tau_app_k + tau_load_f_pre) / fs_stiff
                        fs_force_drive = sc_fs * (f_sin * sp_f + f_cos * cp_f)
                        d_fs_force_dm = 2.0 * sc_fs * (f_sin * cp_f - f_cos * sp_f)
                    else:
                        s_sin_v = nw * scalars_6[ax, 155] + pw * scalars_6[ax, 157]
                        s_cos_v = nw * scalars_6[ax, 156] + pw * scalars_6[ax, 158]
                        x0_fs = sc_fs * (s_sin_v * sp_f + s_cos_v * cp_f)
                        dx0_fs = 2.0 * sc_fs * (s_sin_v * cp_f - s_cos_v * sp_f)
                        fspd = (omega_m - omega_l) if fs_rel_ph else omega_m
                        tau_fs_int = fs_stiff * (x_fs - x0_fs) + fs_damp * (w_fs - dx0_fs * fspd)
                        tau_o2m_cfg_m += -tau_fs_int * dx0_fs

                s115 = scalars_6[ax, 115]
                if s115 != 0.0:
                    s_kph = s_mp * aux_6[ax, 7] + c_mp * aux_6[ax, 8]
                    c_kph = c_mp * aux_6[ax, 7] - s_mp * aux_6[ax, 8]
                    o2m_scale = 1.0 + s115 * s_kph
                    dk_dm = 2.0 * s115 * c_kph
                else:
                    dk_dm = 0.0

                if o2m_bb_rest:
                    contact_delta_k = delta_h_k - o2m_rest
                    contact_delta_dot_k = delta_h_dot_k - dmesh_rest_dm * mesh_spd
                    if backlash_enabled:
                        mesh_defl, o2m_defl_rate, backlash_gap, backlash_gap_rate, backlash_side = backlash_deflection(
                            contact_delta_k, contact_delta_dot_k, backlash_half_gap
                        )
                        delta_h_k = 0.0 if backlash_side == 0.0 else (mesh_defl + o2m_rest)
                        delta_h_dot_k = 0.0 if backlash_side == 0.0 else delta_h_dot_k
                    else:
                        mesh_defl = contact_delta_k
                        o2m_defl_rate = contact_delta_dot_k
                else:
                    mesh_defl = delta_h_k - o2m_rest
                    o2m_defl_rate = delta_h_dot_k - dmesh_rest_dm * mesh_spd
                if fs_en:
                    mesh_defl -= x_fs
                    o2m_defl_rate -= w_fs
                bb_defl = mesh_defl if o2m_bb_rest else (delta_h_k - x_fs)
                base_tau_raw, base_pot_raw = _spring_tau_pot_inline(
                    bb_defl, spring_model, scalars_6[ax, 20], scalars_6[ax, 21], scalars_6[ax, 22],
                    scalars_6[ax, 189], scalars_6[ax, 190], scalars_6[ax, 191], scalars_6[ax, 192],
                    scalars_6[ax, 193], scalars_6[ax, 194], scalars_6[ax, 215], scalars_6[ax, 216],
                    scalars_6[ax, 217], scalars_6[ax, 218], dk_dm != 0.0,
                )
                base_tau = ss_gain * base_tau_raw
                tau_tb_k = o2m_scale * base_tau
                if dk_dm != 0.0:
                    tau_o2m_cfg_m += dk_dm * (ss_gain * base_pot_raw)
                if o2m_bb_rest:
                    tau_o2m_cfg_m -= tau_tb_k * dmesh_rest_dm
                if fs_en and fs_inc:
                    tau_o2m_cfg_m -= x_fs * d_fs_force_dm
                if scalars_6[ax, 121] > 0.0:
                    tau_o2m_damp_l = scalars_6[ax, 121] * o2m_defl_rate
                    tau_o2m_damp_cfg_m = -tau_o2m_damp_l * dmesh_rest_dm
                if scalars_6[ax, 122] > 0.0:
                    tau_o2m_bulk_l = scalars_6[ax, 122] * delta_h_dot_k
            else:
                base_tau_raw, _ = _spring_tau_pot_inline(
                    delta_h_k, spring_model, scalars_6[ax, 20], scalars_6[ax, 21], scalars_6[ax, 22],
                    scalars_6[ax, 189], scalars_6[ax, 190], scalars_6[ax, 191], scalars_6[ax, 192],
                    scalars_6[ax, 193], scalars_6[ax, 194], scalars_6[ax, 215], scalars_6[ax, 216],
                    scalars_6[ax, 217], scalars_6[ax, 218], False,
                )
                tau_tb_k = ss_gain * base_tau_raw

            hms_coord = mesh_defl if o2m_local_hms else (delta_h_k - x_fs)
            tau_th_k = 0.0
            q_hms_drive = 0.0
            q_hms_ev = 0.0
            if hms_en:
                dhms = hms_coord - hms_coord_prev
                ev_sum = 0.0
                drv_sum = 0.0
                drv_cnt = 0
                for hi in range(nhms):
                    zi = hms_z_6[ax, hi] + hms_jw_6[ax, 0, hi] * dhms
                    wi_lim = hms_jw_6[ax, 1, hi]
                    if zi > wi_lim:
                        zi = wi_lim
                        ev_sum += 1.0
                    elif zi < -wi_lim:
                        zi = -wi_lim
                        ev_sum += 1.0
                    hms_z_6[ax, hi] = zi
                    tau_th_k += zi
                    if wi_lim > _FC_EPS:
                        fi = abs(zi) / wi_lim
                        drv_sum += 1.0 if fi > 1.0 else fi
                        drv_cnt += 1
                if o2m_local_hms:
                    tau_o2_hms_cfg_m = -tau_th_k * dmesh_rest_dm
                q_hms_drive = (drv_sum / drv_cnt) if drv_cnt > 0 else 0.0
                q_hms_ev = (ev_sum / nhms) if nhms > 0 else 0.0

            if o2m_rel_ph:
                tau_o2m_cfg_l = tau_o2m_cfg_m
                tau_o2m_damp_cfg_l = tau_o2m_damp_cfg_m

            tau_tr_main = tau_tb_k + tau_th_k + tau_o2m_damp_l + tau_o2m_bulk_l + tau_o2m_cfg_l + tau_o2m_damp_cfg_l
            if o2m_en and scalars_6[ax, 117] > 0.0:
                o2m_loss_ratio = scalars_6[ax, 117] + scalars_6[ax, 118] * np.sin(2.0 * theta_m + scalars_6[ax, 119])
                o2m_normal_load = np.sqrt(tau_tr_main * tau_tr_main + scalars_6[ax, 120] * scalars_6[ax, 120])
                ds_m = 1.0 if omega_m > _FC_EPS else (-1.0 if omega_m < -_FC_EPS else 0.0)
                tau_o2m_loss_m = ds_m * o2m_loss_ratio * o2m_normal_load * inv_N

            tau_hd_res_l = 0.0
            tau_hd_res_m = 0.0
            if hd_en:
                th_hl = theta_l if flags_6[ax, 10] == 1 else (delta_h_k if flags_6[ax, 10] == 2 else theta_m)
                th_hbl = theta_l if flags_6[ax, 11] == 1 else (delta_h_k if flags_6[ax, 11] == 2 else theta_m)
                th_hm = theta_l if flags_6[ax, 12] == 1 else (delta_h_k if flags_6[ax, 12] == 2 else theta_m)
                th_hbm = theta_l if flags_6[ax, 13] == 1 else (delta_h_k if flags_6[ax, 13] == 2 else theta_m)
                if hd_prop and hd_n_6[ax, 0] > 0:
                    tau_hd_res_l += abs(tau_tr_main) * _sum_hd_2d(hd_6, ax, 0, hd_n_6[ax, 0], th_hl)
                if hd_n_6[ax, 1] > 0:
                    tau_hd_res_l += _sum_hd_2d(hd_6, ax, 3, hd_n_6[ax, 1], th_hbl)
                if hd_prop and hd_n_6[ax, 2] > 0:
                    tau_hd_res_m += abs(tau_tr_main * inv_N) * _sum_hd_2d(hd_6, ax, 6, hd_n_6[ax, 2], th_hm)
                if hd_n_6[ax, 3] > 0:
                    tau_hd_res_m += _sum_hd_2d(hd_6, ax, 9, hd_n_6[ax, 3], th_hbm)

            tau_tr_l_k = tau_tr_main + tau_hd_res_l
            m_cfg_fac = (1.0 - inv_N) if o2m_rel_ph else 1.0
            tau_tr_m_k = (
                tau_tr_main * inv_N + tau_hd_res_m + m_cfg_fac * tau_o2m_cfg_m
                + tau_o2_hms_cfg_m + m_cfg_fac * tau_o2m_damp_cfg_m + tau_o2m_loss_m
            )

            tau_o16_l = 0.0
            if load_o16_en:
                tau_o16_src = abs(tau_g_l_k) if flags_6[ax, 16] == 1 else (abs(tau_load_f_pre) if flags_6[ax, 16] == 2 else abs(tau_app_k + tau_load_f_pre))
                th_o16 = theta_l if flags_6[ax, 15] == 1 else (delta_h_k if flags_6[ax, 15] == 2 else theta_m)
                tau_o16_l = tau_o16_src * scalars_6[ax, 63] * np.sin(16.0 * th_o16 + scalars_6[ax, 64])

            if backlash_enabled and backlash_side == 0.0:
                tau_tb_k = 0.0
                tau_th_k = 0.0
                tau_tr_l_k = 0.0
                tau_tr_m_k = 0.0
                tau_o2m_cfg_m = 0.0
                fs_force_drive = 0.0
                for hi in range(nhms):
                    hms_z_6[ax, hi] = 0.0
                q_hms_drive = 0.0
                q_hms_ev = 0.0

            # 3-Loop FOC / PID / iC-MU
            e_rep_m = scalars_6[ax, 41] * sv0 + aux_6[ax, 0] * noise_m_k
            if e_rep_m > scalars_6[ax, 39]:
                e_rep_m = scalars_6[ax, 39]
            elif e_rep_m < -scalars_6[ax, 39]:
                e_rep_m = -scalars_6[ax, 39]
            e_rep_l = scalars_6[ax, 42] * sv1 + aux_6[ax, 1] * noise_l_k
            if e_rep_l > scalars_6[ax, 40]:
                e_rep_l = scalars_6[ax, 40]
            elif e_rep_l < -scalars_6[ax, 40]:
                e_rep_l = -scalars_6[ax, 40]
            sv0 = e_rep_m
            sv1 = e_rep_l

            m_in = theta_m + e_rep_m
            if flags_6[ax, 8] != 0:
                m_in += scalars_6[ax, 54] * np.sin(theta_m) + scalars_6[ax, 55] * np.cos(theta_m)
            if flags_6[ax, 24] != 0:
                m_in += scalars_6[ax, 128] * np.sin(2.0 * theta_m) + scalars_6[ax, 129] * np.cos(2.0 * theta_m)
            if flags_6[ax, 9] != 0:
                m_in += _obs_o16(
                    theta_m, theta_l, omega_m, Nkin, scalars_6[ax, 38],
                    scalars_6[ax, 56], scalars_6[ax, 57], scalars_6[ax, 58], scalars_6[ax, 59], scalars_6[ax, 60],
                    scalars_6[ax, 61], scalars_6[ax, 62], tau_app_k + tau_load_f_pre,
                    scalars_6[ax, 185], scalars_6[ax, 186], scalars_6[ax, 187], scalars_6[ax, 188],
                )
            l_in = theta_l + e_rep_l
            if scalars_6[ax, 219] != 0.0 or scalars_6[ax, 220] != 0.0:
                l_in += scalars_6[ax, 219] * np.sin(theta_l) + scalars_6[ax, 220] * np.cos(theta_l)
            if flags_6[ax, 35]:
                m_fc = flags_6[ax, 37] if flags_6.shape[1] > 37 else 5
                l_fc = flags_6[ax, 38] if flags_6.shape[1] > 38 else 5
                m_flt = ic_mu_filt(m_in, sv2, sv3, Ts, flags_6[ax, 35], m_fc)
                l_flt = ic_mu_filt(l_in, sv4, sv5, Ts, flags_6[ax, 36], l_fc)
            else:
                m_flt = m_in
                l_flt = l_in
            sv2 = m_in; sv3 = m_flt; sv4 = l_in; sv5 = l_flt
            th_m_meas = _mround(m_flt / scalars_6[ax, 37]) * scalars_6[ax, 37]
            th_l_meas = _mround(l_flt / scalars_6[ax, 38]) * scalars_6[ax, 38]

            if nd_th > 0:
                buf_th_6[ax, si2] = th_l_meas
                rr = si2 + 1
                if rr >= nd_th + 1:
                    rr = 0
                th_meas = buf_th_6[ax, rr]
                si2 = rr
            else:
                th_meas = th_l_meas

            wm_raw = 0.0 if sample_index == 0 else (th_m_meas - sv6) / Ts
            sv6 = th_m_meas

            if nd_w > 0:
                buf_w_6[ax, si1] = wm_raw
                rr = si1 + 1
                if rr >= nd_w + 1:
                    rr = 0
                w_meas = buf_w_6[ax, rr]
                si1 = rr
            else:
                w_meas = wm_raw

            w_fb = flt_6[ax, 0, 6] * sv7 + flt_6[ax, 0, 7] * sv8 + flt_6[ax, 0, 8] * w_meas + scalars_6[ax, 33]
            n_sv7 = flt_6[ax, 0, 0] * sv7 + flt_6[ax, 0, 1] * sv8 + flt_6[ax, 0, 4] * w_meas
            sv8 = flt_6[ax, 0, 2] * sv7 + flt_6[ax, 0, 3] * sv8 + flt_6[ax, 0, 5] * w_meas
            sv7 = n_sv7

            w_ref_m = 0.0
            if ctrl_mode == 1:
                w_p = Kp_theta * (theta_ref_k - th_meas)
                w_ff_raw = 0.0 if sample_index == 0 else (theta_ref_k - sv15) / Ts
                sv15 = theta_ref_k
                w_ff_f = flt_6[ax, 2, 6] * sv11 + flt_6[ax, 2, 7] * sv12 + flt_6[ax, 2, 8] * w_ff_raw
                n_sv11 = flt_6[ax, 2, 0] * sv11 + flt_6[ax, 2, 1] * sv12 + flt_6[ax, 2, 4] * w_ff_raw
                sv12 = flt_6[ax, 2, 2] * sv11 + flt_6[ax, 2, 3] * sv12 + flt_6[ax, 2, 5] * w_ff_raw
                sv11 = n_sv11
                w_ref_m = Nkin * (w_p + scalars_6[ax, 34] * w_ff_f + omega_ref_k)
            elif ctrl_mode == 2:
                w_ref_m = Nkin * omega_ref_k

            if ctrl_mode == 1 or ctrl_mode == 2:
                e_w = w_ref_m - w_fb
                if Ki_w != 0.0:
                    sv16 += e_w * Ki_w * Ts * Kp_w
                    if np.isfinite(iWmax):
                        if sv16 > iWmax:
                            sv16 = iWmax
                        elif sv16 < -iWmax:
                            sv16 = -iWmax
                else:
                    sv16 = 0.0
                iq_pi = sv16 + e_w * Kp_w
                iq_cmd_f = flt_6[ax, 1, 6] * sv9 + flt_6[ax, 1, 7] * sv10 + flt_6[ax, 1, 8] * iq_pi
                n_sv9 = flt_6[ax, 1, 0] * sv9 + flt_6[ax, 1, 1] * sv10 + flt_6[ax, 1, 4] * iq_pi
                sv10 = flt_6[ax, 1, 2] * sv9 + flt_6[ax, 1, 3] * sv10 + flt_6[ax, 1, 5] * iq_pi
                sv9 = n_sv9
                iq_ff_v = 0.0
                iq_ff_a = 0.0
                if ctrl_mode == 1 and ffcur_en:
                    th_ff_f = flt_6[ax, 3, 6] * sv13 + flt_6[ax, 3, 7] * sv14 + flt_6[ax, 3, 8] * theta_ref_k
                    n_sv13 = flt_6[ax, 3, 0] * sv13 + flt_6[ax, 3, 1] * sv14 + flt_6[ax, 3, 4] * theta_ref_k
                    sv14 = flt_6[ax, 3, 2] * sv13 + flt_6[ax, 3, 3] * sv14 + flt_6[ax, 3, 5] * theta_ref_k
                    sv13 = n_sv13
                    iq_ff_v = scalars_6[ax, 44] * (th_ff_f - sv18)
                    iq_ff_a = scalars_6[ax, 45] * (th_ff_f - 2.0 * sv18 + sv19)
                    sv19 = sv18
                    sv18 = th_ff_f
                iq_pre = iq_cmd_f + iq_ff_v + iq_ff_a
                iq_cmd = iq_pre
                if np.isfinite(IqMax):
                    if iq_cmd > IqMax:
                        iq_cmd = IqMax
                    elif iq_cmd < -IqMax:
                        iq_cmd = -IqMax
            else:
                sv16 = 0.0
                iq_pre = 0.0
                iq_cmd = 0.0

            iq_true = sv20
            if curr_samp_6[ax, 0] != 0.0:
                th_e = pole_pairs * theta_m + curr_samp_6[ax, 3]
                iq_meas = iq_true + curr_samp_6[ax, 1] * np.sin(th_e) + curr_samp_6[ax, 2] * np.cos(th_e)
            else:
                iq_meas = iq_true
            e_i = iq_cmd - iq_meas
            if Ki_i != 0.0:
                sv17 += e_i * Ki_i
                if np.isfinite(uImax):
                    Iimax = uImax / (Kp_i if Kp_i > _FC_EPS else _FC_EPS)
                    if sv17 > Iimax:
                        sv17 = Iimax
                    elif sv17 < -Iimax:
                        sv17 = -Iimax
            else:
                sv17 = 0.0
            u_qp = (sv17 + e_i) * Kp_i
            v_sat = Vmax if u_qp > Vmax else (-Vmax if u_qp < -Vmax else u_qp)
            saturated[ax] = abs(u_qp - v_sat) > tol_v

            if nd_i > 0:
                buf_i_6[ax, si0] = v_sat
                rr = si0 + 1
                if rr >= nd_i + 1:
                    rr = 0
                v_del = buf_i_6[ax, rr]
                si0 = rr
            else:
                v_del = v_sat

            iq_k = scalars_6[ax, 35] * iq_true + scalars_6[ax, 36] * (v_del - pole_pairs * omega_m * psi_f)
            sv20 = iq_k
            sv21 = w_ref_m
            tau_em = Kt_ax * iq_k

            md_m_res = scalars_6[ax, 121] * o2m_defl_rate * a_m + scalars_6[ax, 122] * trans_defl_rate * inv_N
            md_l_drv = -scalars_6[ax, 121] * o2m_defl_rate * a_l + scalars_6[ax, 122] * trans_defl_rate
            if backlash_enabled and backlash_side == 0.0:
                md_m_res = 0.0
                md_l_drv = 0.0
            port_static_m = tau_tr_m_k - md_m_res
            port_static_l = tau_tr_l_k - md_l_drv

            contact = recontact_data(
                contact_delta_k, backlash_half_gap if backlash_enabled else 0.0,
                ss_gain * o2m_scale, scalars_6[ax, 189], scalars_6[ax, 190],
                scalars_6[ax, 215], scalars_6[ax, 217], backlash_side_prev,
            )

            ports[ax, 0] = omega_m
            ports[ax, 1] = omega_l
            ports[ax, 2] = x_fs
            ports[ax, 3] = w_fs
            ports[ax, 24] = tau_em
            ports[ax, 25] = tau_app_k
            ports[ax, 26] = tau_o16_l
            ports[ax, 27] = port_static_m
            ports[ax, 28] = port_static_l
            ports[ax, 29] = tau_tb_k * inv_N + tau_o2m_cfg_m
            ports[ax, 30] = tau_tb_k + tau_o2m_cfg_l
            ports[ax, 31] = tau_tb_k
            ports[ax, 32] = tau_th_k
            ports[ax, 33] = fs_force_drive
            ports[ax, 34] = tau_app_k + tau_load_f_pre
            ports[ax, 36] = fs_stiff
            ports[ax, 37] = fs_damp
            ports[ax, 40] = a_m
            ports[ax, 41] = a_l
            ports[ax, 43] = backlash_side
            ports[ax, 44] = iq_meas
            ports[ax, 45] = iq_pre
            ports[ax, 46] = th_m_meas
            ports[ax, 47] = th_l_meas
            ports[ax, 48] = contact[0]
            ports[ax, 49] = contact[1]
            ports[ax, 50] = contact[2]
            ports[ax, 51] = contact[3]
            ports[ax, 52] = contact[4]
            ports[ax, 53] = contact[5]
            ports[ax, 54] = contact[6]
            if has_iqcmd_col:
                ports[ax, 55] = iq_cmd

            tau_tr_main_prev_next = tau_tr_l_k
            if backlash_enabled:
                if backlash_side == 0.0:
                    for hi in range(nhms):
                        hms_z_6[ax, hi] = 0.0
                    q_hms_drive = 0.0
                    q_hms_ev = 0.0
                    tau_tr_main_prev_next = 0.0
                backlash_side_prev = backlash_side

            values_6[ax, servo.S_E_REP_M] = sv0
            values_6[ax, servo.S_E_REP_L] = sv1
            values_6[ax, servo.S_ENCODER_FILTER] = sv2
            values_6[ax, servo.S_ENCODER_FILTER + 1] = sv3
            values_6[ax, servo.S_ENCODER_FILTER + 2] = sv4
            values_6[ax, servo.S_ENCODER_FILTER + 3] = sv5
            values_6[ax, servo.S_THETA_M_MEAS_PREV] = sv6
            values_6[ax, servo.S_XFB0] = sv7
            values_6[ax, servo.S_XFB1] = sv8
            values_6[ax, servo.S_XOUT0] = sv9
            values_6[ax, servo.S_XOUT1] = sv10
            values_6[ax, servo.S_XFF0] = sv11
            values_6[ax, servo.S_XFF1] = sv12
            values_6[ax, servo.S_XPOSFF0] = sv13
            values_6[ax, servo.S_XPOSFF1] = sv14
            values_6[ax, servo.S_THETA_REF_PREV] = sv15
            values_6[ax, servo.S_I_W] = sv16
            values_6[ax, servo.S_I_I] = sv17
            values_6[ax, servo.S_THETA_REF_FF_PREV] = sv18
            values_6[ax, servo.S_THETA_REF_FF_PREVPREV] = sv19
            values_6[ax, servo.S_IQ_PREV] = sv20
            values_6[ax, servo.S_OMEGA_REF_PREV_FOR_DBG] = sv21
            values_6[ax, servo.S_THETA_M] = theta_m
            values_6[ax, servo.S_OMEGA_M] = omega_m
            values_6[ax, servo.S_THETA_L] = theta_l
            values_6[ax, servo.S_OMEGA_L] = omega_l
            values_6[ax, servo.S_DELTA_H_PREV] = trans_defl
            if hms_en:
                values_6[ax, servo.S_HMS_COORDINATE_PREV] = hms_coord
                values_6[ax, servo.S_Q_HMS_DRIVE] = q_hms_drive
                values_6[ax, servo.S_Q_HMS_EVENT_DRIVE] = q_hms_ev
            values_6[ax, servo.S_ALPHA_L_PREV] = 0.0
            values_6[ax, servo.S_X_FLEX_SERIES_L] = x_fs
            values_6[ax, servo.S_OMEGA_X_FLEX_SERIES_L] = w_fs
            values_6[ax, servo.S_X_FLEX_SERIES_QS_PREV_L] = x_fs_qs
            values_6[ax, servo.S_TAU_TR_MAIN_PREV_L] = tau_tr_main_prev_next
            values_6[ax, servo.S_FLEX_SERIES_LOAD_ENVELOPE_NM] = env_nm
            values_6[ax, servo.S_SOURCE_RECRUITMENT_Q_PREV] = src_rec_q
            values_6[ax, servo.S_TRANSMISSION_DEFLECTION_L] = trans_defl
            values_6[ax, servo.S_TRANSMISSION_DEFLECTION_RATE_L] = trans_defl_rate
            values_6[ax, servo.S_BACKLASH_GAP] = backlash_gap
            values_6[ax, servo.S_BACKLASH_GAP_RATE] = backlash_gap_rate
            values_6[ax, servo.S_BACKLASH_CONTACT_SIDE] = backlash_side_prev
            idx_6[ax, servo.SI_WI] = si0
            idx_6[ax, servo.SI_WW] = si1
            idx_6[ax, servo.SI_WTH] = si2
            idx_6[ax, servo.SI_SAMPLE_INDEX] = sample_index + 1

        initialize = 0

        if brakes:
            for j in range(6):
                if ports[j, 60] < 0.0 and k >= -fs // 10:
                    ports[j, 60] = 1.0
                if ports[j, 60] > 0.0:
                    ports[j, 24] = 0.0
                    ports[j, 44] = 0.0
                    ports[j, 45] = 0.0
                    saturated[j] = False

        # ---- 3. Inlined 6-Axis Harmonic Mechanics ----
        if use_hm != 0:
            for j in range(6):
                if hm_params[j, 0] == 0.0:
                    hm_out[j, 0] = 0.0
                    hm_out[j, 1] = 0.0
                    continue
                dh_hm = ports[j, 48]
                hg_hm = ports[j, 49]
                eng_hm = not (hg_hm > 0.0 and abs(dh_hm) <= hg_hm)
                if eng_hm:
                    if hg_hm > 0.0:
                        deff_hm = dh_hm - hg_hm if dh_hm > 0.0 else dh_hm + hg_hm
                    else:
                        deff_hm = dh_hm
                else:
                    deff_hm = 0.0
                ts_hm = hm_params[j, 16]
                if hm_state[j, 0] == 0.0:
                    hm_state[j, 0] = 1.0
                    hm_state[j, 1] = deff_hm
                    hm_state[j, 2] = 0.0
                    hm_state[j, 3] = 0.0
                    hm_state[j, 4] = deff_hm
                    hm_state[j, 5] = 0.0
                    hm_state[j, 6] = deff_hm
                    hm_state[j, 7] = 0.0
                dd_hm = deff_hm - hm_state[j, 1]
                hm_state[j, 1] = deff_hm
                t_rel_hm = 0.0
                for m_idx in range(2):
                    g_hm = hm_params[j, 2 + 2 * m_idx]
                    if g_hm > 0.0:
                        sm_hm = hm_params[j, 1 + 2 * m_idx] * hm_state[j, 2 + m_idx] + (g_hm * dd_hm if eng_hm else 0.0)
                        hm_state[j, 2 + m_idx] = sm_hm
                        if eng_hm:
                            t_rel_hm += sm_hm
                t_cmp_hm = 0.0
                for c_idx in range(2):
                    cb = 5 + 3 * c_idx
                    jc_hm = hm_params[j, cb]
                    cc_hm = hm_params[j, cb + 1]
                    kc_hm = hm_params[j, cb + 2]
                    if kc_hm > 0.0 and jc_hm > 0.0:
                        qp_hm = hm_state[j, 4 + 2 * c_idx]
                        vp_hm = hm_state[j, 5 + 2 * c_idx]
                        vn_hm = ((jc_hm / ts_hm) * vp_hm + kc_hm * (deff_hm - qp_hm)) / (jc_hm / ts_hm + cc_hm + kc_hm * ts_hm)
                        qn_hm = qp_hm + ts_hm * vn_hm
                        hm_state[j, 4 + 2 * c_idx] = qn_hm
                        hm_state[j, 5 + 2 * c_idx] = vn_hm
                        if eng_hm:
                            t_cmp_hm += kc_hm * (deff_hm - qn_hm)
                t_port = t_rel_hm + t_cmp_hm
                mu_sym = hm_params[j, 11]
                t_mesh_m = 0.0
                if mu_sym > 0.0 and (eng_hm or hm_params[j, 13] > 0.0):
                    mu_quad = hm_params[j, 12]
                    preload = hm_params[j, 13]
                    tau_tot = ports[j, 28] + t_port if eng_hm else 0.0
                    fn_hm = np.sqrt(tau_tot * tau_tot + preload * preload)
                    p_mech = tau_tot * (ports[j, 0] / ratios[j])
                    z_pm = p_mech / hm_params[j, 15]
                    th_pm = 1.0 if z_pm > 19.5 else (-1.0 if z_pm < -19.5 else np.tanh(z_pm))
                    mu_eff = mu_sym + mu_quad * th_pm
                    z_om = ports[j, 0] / hm_params[j, 14]
                    th_om = 1.0 if z_om > 19.5 else (-1.0 if z_om < -19.5 else np.tanh(z_om))
                    t_mesh_m = (fn_hm / abs(ratios[j])) * mu_eff * th_om
                hm_out[j, 0] = t_port
                hm_out[j, 1] = t_mesh_m
                if t_port != 0.0 or t_mesh_m != 0.0:
                    spatial_vecs[4, j] += t_port / ratios[j] + t_mesh_m
                    spatial_vecs[4, 6 + j] -= t_port

        # ---- 4. Inlined 40 kHz Coupled Shaft + Structural Mechanics Step ----
        # sh_buf rows: 0=vel, 1=next_v, 2=inc, 3=warm_inc, 4=res, 5=slope, 6=nl, 7=step, 8=trial, 9=rhs, 10=shaft_rxn, 11=inv_L
        # ax_buf rows: 0=z, 1=vz, 2=next_vz, 3=sides, 4=x, 5=last_side, 6=region, 7=bd_rate, 8=anchor,
        #              9=rec, 10=mat, 11=bone, 12=peak_tick, 13=m_rhs, 14=m_diag, 15=m_m, 16=m_l,
        #              17=l_mrate, 18=l_brate, 19=l_krate, 20=pm, 21=pl
        # fl_buf rows: 0=free_flex, 1=flex_tmp, 2=std_bias_tr, 3=std_dbias_tr, 4=inv_s
        if do_res:
            for i in range(fc):
                flex_force[i] = 0.0
        for i in range(n):
            sh_buf[0, i] = ports[i, 0]
            sh_buf[0, i + n] = ports[i, 1]
            if brakes:
                ports[i, 61] = 0.0
            if ports[i, 35] == 0.0:
                ax_buf[0, i] = 0.0
                ax_buf[1, i] = 0.0
            else:
                ax_buf[0, i] = ports[i, 2]
                ax_buf[1, i] = ports[i, 3]
            s_i = ports[i, 43]
            ax_buf[3, i] = s_i
            ax_buf[5, i] = s_i
            if has_dyn_cols:
                dyn_i = ports[i, 49] > 0.0
                dyn_mask[i] = dyn_i
                ax_buf[4, i] = ports[i, 48]
                if dyn_i and has_side_col:
                    ax_buf[5, i] = ports[i, 54]
            else:
                dyn_mask[i] = False
                ax_buf[4, i] = 0.0
            ax_buf[8, i] = ax_buf[5, i]
            ax_buf[7, i] = np.nan
            ax_buf[9, i] = 1.0
            ax_buf[10, i] = 1.0
            ax_buf[11, i] = 0.0
            ax_buf[12, i] = 0.0
            work[i, 0] = 0.0; work[i, 1] = 0.0; work[i, 2] = 0.0; work[i, 3] = 0.0
            steps[i, 1] = 0.0; steps[i, 4] = 0.0; steps[i, 2] = 0.0; steps[i, 5] = 0.0
            events[i, 0] = 0.0
            events[i, 1] = np.nan
            events[i, 2] = np.nan
        for s_idx in range(substeps):
            for i in range(n):
                peaks[s_idx, i] = 0.0

        sub = 0
        elapsed = 0.0
        remaining = base_h
        h = remaining
        low = 0.0
        high = remaining
        target_axis = -1
        target_boundary = 0.0

        while sub < substeps:
            if has_presliding_col:
                for i in range(n):
                    ports[i, 59] = h
            is_std = h == base_h
            if is_std:
                inertia_rate = std_inertia_rate
                coupling = std_coupling
                velocity_transfer = std_vel_tr
                displacement_transfer = std_disp_tr
                alt_bias_tr = fl_buf[2]
            else:
                inertia_rate, coupling, velocity_transfer, displacement_transfer, alt_bias_tr = _condense(
                    mass, spatial_vecs[4], shafts, flex_q, stiffness, h, damping_time
                )
            for i in range(n):
                if dyn_mask[i]:
                    rate = ports[i, 40] * sh_buf[0, i] + ports[i, 41] * sh_buf[0, n + i]
                    if np.isfinite(ax_buf[7, i]):
                        rate = ax_buf[7, i]
                    g_i = ports[i, 49]
                    side = _flank(ax_buf[4, i], g_i, rate)
                    ax_buf[6, i] = side
                    ax_buf[3, i] = side
                    ax_buf[9, i] = 0.0
                    ax_buf[10, i] = 0.0
                    ax_buf[11, i] = 0.0
                    if side != 0.0:
                        k_st = ports[i, 50] if side > 0.0 else ports[i, 51]
                        depth = ports[i, 52] if side > 0.0 else ports[i, 53]
                        w_rec = min(1.0, max(0.0, side * (ax_buf[4, i] + h * rate) - g_i) / depth)
                        ax_buf[9, i] = w_rec
                        ax_buf[10, i] = w_rec if (side == ports[i, 43] and side == ax_buf[8, i]) else 0.0
                        ax_buf[11, i] = (1.0 - ax_buf[10, i]) * k_st
            if fc:
                hd = h + damping_time
                for i in range(fc):
                    fl_buf[1, i] = flex_q[i] + hd * flex_v[i]
                if is_std:
                    for i in range(fc):
                        s_val = -(fl_buf[2, i] + alpha_dt * fl_buf[3, i])
                        for j in range(fc):
                            s_val -= displacement_transfer[i, j] * fl_buf[1, j]
                        fl_buf[0, i] = s_val
                else:
                    for i in range(fc):
                        s_val = -alt_bias_tr[i]
                        for j in range(fc):
                            s_val -= displacement_transfer[i, j] * fl_buf[1, j]
                        fl_buf[0, i] = s_val
                for i in range(shafts):
                    s_val = 0.0
                    for j in range(fc):
                        s_val += coupling[i, j] * fl_buf[0, j]
                    sh_buf[10, i] = s_val

            for attempt in range(n + 1):
                for i in range(shafts):
                    for j in range(shafts):
                        matrix[i, j] = inertia_rate[i, j]
                for i in range(n):
                    j = i + n
                    s_i = ax_buf[3, i]
                    engaged = s_i != 0.0
                    rec_i = ax_buf[9, i]
                    mat_i = ax_buf[10, i]
                    c_m = rec_i * ports[i, 38] if engaged else 0.0
                    bulk = rec_i * ports[i, 39] if engaged else 0.0
                    spring_k = ax_buf[11, i] if engaged else 0.0
                    c_implicit = c_m + spring_k * h
                    spring_start = spring_k * (ax_buf[4, i] - s_i * ports[i, 49]) if dyn_mask[i] else 0.0
                    modal_force = mat_i * (ports[i, 31] + ports[i, 32] + ports[i, 33] - ports[i, 34]) if engaged else 0.0
                    am = ports[i, 40]
                    al = ports[i, 41]
                    ratio = ports[i, 42]
                    rz, zz, mz, lz = _modal_row(
                        ports[i, 35], ports[i, 36], ports[i, 37], c_m, am, al, ax_buf[0, i], ax_buf[1, i], modal_force, h
                    )
                    ax_buf[13, i] = rz
                    ax_buf[14, i] = zz
                    ax_buf[15, i] = mz
                    ax_buf[16, i] = lz
                    inv_zz = 1.0 / zz
                    inv_r = 1.0 / ratio
                    dmm = ports[i, 4] + c_implicit * am * am + bulk * inv_r * inv_r - mz * mz * inv_zz
                    dml = c_implicit * am * al - bulk * inv_r - mz * lz * inv_zz
                    dll = ports[i, 5] + c_implicit * al * al + bulk - lz * lz * inv_zz
                    matrix[i, i] += dmm
                    matrix[i, j] += dml
                    matrix[j, i] += dml
                    matrix[j, j] += dll
                    em = ports[i, 24] - (mat_i * ports[i, 27] + spring_start * am if engaged else 0.0)
                    flange = ports[i, 26] + (mat_i * ports[i, 28] - spring_start * al if engaged else 0.0)
                    sh_buf[9, i] = em - spatial_vecs[4, i] - mz * rz * inv_zz - dmm * sh_buf[0, i] - dml * sh_buf[0, j]
                    sh_buf[9, j] = flange - spatial_vecs[4, j] - lz * rz * inv_zz - dml * sh_buf[0, i] - dll * sh_buf[0, j]
                if fc:
                    for i in range(shafts):
                        sh_buf[9, i] -= sh_buf[10, i]
                if brakes:
                    for i in range(n):
                        if ports[i, 60] > 0.0:
                            for col in range(shafts):
                                locked_rows[i, col] = matrix[i, col]
                            locked_rhs[i] = sh_buf[9, i]
                    for i in range(n):
                        if ports[i, 60] > 0.0:
                            vi = sh_buf[0, i]
                            for row in range(shafts):
                                sh_buf[9, row] += matrix[row, i] * vi
                                matrix[row, i] = 0.0
                                matrix[i, row] = 0.0
                            matrix[i, i] = 1.0
                            sh_buf[9, i] = -vi

                # ---- Direct Warm-Started Exact Newton + Chord O(12) Residual Identity ----
                rhs_max = 0.0
                for i in range(shafts):
                    av = abs(sh_buf[9, i])
                    if av > rhs_max:
                        rhs_max = av
                tol_s = 2.0e-12 * (1.0 + rhs_max)
                peak_s = 0.0
                for i in range(shafts):
                    inc_i = sh_buf[3, i]
                    sh_buf[2, i] = inc_i
                    ax_i = i if i < n else i - n
                    col_i = 6 if i < n else 15
                    fr, dr = _smooth_friction_2d(sh_buf[0, i] + inc_i, ports, ax_i, col_i, has_presliding_col, True)
                    val = fr - sh_buf[9, i]
                    for j in range(shafts):
                        val += matrix[i, j] * sh_buf[3, j]
                    sh_buf[6, i] = fr
                    sh_buf[5, i] = dr
                    sh_buf[4, i] = val
                    av = abs(val)
                    if av > peak_s:
                        peak_s = av

                solved_s = peak_s <= tol_s
                if solved_s:
                    for i in range(shafts):
                        sh_buf[1, i] = sh_buf[0, i] + sh_buf[2, i]
                else:
                    # Factor L = chol(matrix + diag(slope_0)) ONCE
                    ok_ch = True
                    for i in range(shafts):
                        for j in range(i + 1):
                            val = matrix[i, j]
                            for k_i in range(j):
                                val -= factor[i, k_i] * factor[j, k_i]
                            if i == j:
                                val += sh_buf[5, i]
                                if val <= 0.0:
                                    ok_ch = False
                                    break
                                d_i = np.sqrt(val)
                                factor[i, j] = d_i
                                sh_buf[11, i] = 1.0 / d_i
                            else:
                                factor[i, j] = val * sh_buf[11, j]
                        if not ok_ch:
                            break
                        val = -sh_buf[4, i]
                        for k_i in range(i):
                            val -= factor[i, k_i] * sh_buf[7, k_i]
                        sh_buf[7, i] = val * sh_buf[11, i]
                    if ok_ch:
                        # Exact Chord-Newton loop reusing L with exact O(12) residual identity:
                        # r_k = f(v + inc_k) - f(v + inc_{k-1}) - slope_0 * step_k (ZERO 12x12 matvec!)
                        cur_peak = peak_s
                        for _ch in range(4):
                            if _ch > 0:
                                for i in range(shafts):
                                    val = -sh_buf[4, i]
                                    for k_i in range(i):
                                        val -= factor[i, k_i] * sh_buf[7, k_i]
                                    sh_buf[7, i] = val * sh_buf[11, i]
                            for i in range(shafts - 1, -1, -1):
                                val = sh_buf[7, i]
                                for k_i in range(i + 1, shafts):
                                    val -= factor[k_i, i] * sh_buf[7, k_i]
                                sh_buf[7, i] = val * sh_buf[11, i]
                            t_peak = 0.0
                            for i in range(shafts):
                                tr_i = sh_buf[2, i] + sh_buf[7, i]
                                sh_buf[8, i] = tr_i
                                ax_i = i if i < n else i - n
                                col_i = 6 if i < n else 15
                                fr1, _ = _smooth_friction_2d(sh_buf[0, i] + tr_i, ports, ax_i, col_i, has_presliding_col, False)
                                r1 = fr1 - sh_buf[6, i] - sh_buf[5, i] * sh_buf[7, i]
                                sh_buf[4, i] = r1
                                sh_buf[6, i] = fr1
                                av = abs(r1)
                                if av > t_peak:
                                    t_peak = av
                            if t_peak <= tol_s:
                                for i in range(shafts):
                                    tr_i = sh_buf[8, i]
                                    sh_buf[2, i] = tr_i
                                    sh_buf[3, i] = tr_i
                                    sh_buf[1, i] = sh_buf[0, i] + tr_i
                                solved_s = True
                                break
                            if t_peak < 0.25 * cur_peak:
                                for i in range(shafts):
                                    sh_buf[2, i] = sh_buf[8, i]
                                cur_peak = t_peak
                            else:
                                if t_peak < cur_peak:
                                    for i in range(shafts):
                                        sh_buf[2, i] = sh_buf[8, i]
                                break
                    if not solved_s:
                        _solve_shafts_compact(matrix, 9, 0, ports, has_presliding_col, sh_buf, factor)

                release = -1
                worst = 0.0
                for i in range(n):
                    vm_i = sh_buf[1, i]
                    vl_i = sh_buf[1, i + n]
                    nvz = (ax_buf[13, i] - ax_buf[15, i] * vm_i - ax_buf[16, i] * vl_i) / ax_buf[14, i]
                    ax_buf[2, i] = nvz
                    am = ports[i, 40]
                    al = ports[i, 41]
                    ratio = ports[i, 42]
                    kin_rate = am * vm_i + al * vl_i
                    rate = kin_rate - nvz
                    bulk_rate = vm_i / ratio - vl_i
                    ax_buf[17, i] = rate
                    ax_buf[18, i] = bulk_rate
                    ax_buf[19, i] = kin_rate
                    s_i = ax_buf[3, i]
                    if s_i == 0.0:
                        ax_buf[20, i] = 0.0
                        ax_buf[21, i] = 0.0
                    else:
                        spring_end = ax_buf[11, i] * (ax_buf[4, i] + h * kin_rate - s_i * ports[i, 49]) if dyn_mask[i] else 0.0
                        rec_i = ax_buf[9, i]
                        mat_i = ax_buf[10, i]
                        c38 = ports[i, 38]
                        c39 = ports[i, 39]
                        ax_buf[20, i] = mat_i * ports[i, 27] + spring_end * am + rec_i * (c38 * am * rate + c39 * bulk_rate / ratio)
                        ax_buf[21, i] = mat_i * ports[i, 28] - spring_end * al + rec_i * (-c38 * al * rate + c39 * bulk_rate)
                        signed_force = s_i * ax_buf[21, i]
                        if s_i != 2.0 and signed_force <= worst:
                            worst = signed_force
                            release = i
                if release == -1:
                    break
                ax_buf[3, release] = 0.0

            fraction = 1.0
            cross_axis = -1
            cross_boundary = 0.0
            retry_boundary = False
            for i in range(n):
                if not dyn_mask[i]:
                    continue
                g_lim = ports[i, 49]
                delta = h * ax_buf[19, i]
                ahead = ax_buf[4, i] + delta
                if (
                    abs(abs(ax_buf[4, i]) - g_lim) <= 2e-14
                    and abs(delta) > 2e-14
                    and not np.isfinite(ax_buf[7, i])
                    and _flank(ax_buf[4, i], g_lim, ax_buf[19, i]) != ax_buf[6, i]
                ):
                    ax_buf[7, i] = ax_buf[19, i]
                    retry_boundary = True
                if delta > 0.0:
                    boundary = -g_lim if ax_buf[6, i] < 0.0 else g_lim
                    crossed = ax_buf[6, i] <= 0.0 and ahead > boundary
                else:
                    boundary = g_lim if ax_buf[6, i] > 0.0 else -g_lim
                    crossed = ax_buf[6, i] >= 0.0 and ahead < boundary
                if crossed and abs(boundary - ax_buf[4, i]) > 2e-14:
                    tr_f = (boundary - ax_buf[4, i]) / delta
                    if 0.0 < tr_f < fraction:
                        fraction = tr_f
                        cross_axis = i
                        cross_boundary = boundary
            if retry_boundary:
                continue
            if fraction < 1.0 and (1.0 - fraction) * h > 1e-13 and h - low > 1e-13:
                target_axis = cross_axis
                target_boundary = cross_boundary
                high = h
                estimate = h * fraction
                h_next = estimate if low + 1e-14 < estimate < high - 1e-14 else 0.5 * (low + high)
                if low < h_next < high:
                    h = h_next
                    continue
            if target_axis >= 0:
                rate = ax_buf[19, target_axis]
                error = target_boundary - (ax_buf[4, target_axis] + h * rate)
                if abs(error) > 2e-14 and high - h > 1e-13:
                    low = h
                    estimate = h + error / rate if rate != 0.0 else high
                    h_next = estimate if low + 1e-14 < estimate < high - 1e-14 else 0.5 * (low + high)
                    if low < h_next < high:
                        h = h_next
                        continue

            if fc:
                for i in range(fc):
                    s_val = fl_buf[0, i]
                    for j in range(shafts):
                        s_val -= velocity_transfer[i, j] * sh_buf[2, j]
                    flex_v[i] += s_val
                    flex_q[i] += h * flex_v[i]
                if do_res:
                    fac = h * inv_dt
                    for i in range(fc):
                        s_val = 0.0
                        for p_idx in range(k_starts[i], k_starts[i + 1]):
                            s_val += k_vals[p_idx] * flex_q[k_cols[p_idx]]
                        flex_force[i] -= s_val * fac

            for i in range(n):
                j = i + n
                vm_i = sh_buf[1, i]
                vl_i = sh_buf[1, j]
                new_vz = ax_buf[2, i]
                if has_presliding_col and ports[i, 56] > 0.0:
                    ports[i, 58] = _presliding_torque(vl_i, ports[i, 56], ports[i, 57], ports[i, 58], h)[0]
                if dyn_mask[i]:
                    ax_buf[4, i] += h * ax_buf[19, i]
                if abs(ax_buf[21, i]) > abs(peaks[sub, i]):
                    peaks[sub, i] = ax_buf[21, i]
                if dyn_mask[i] and ax_buf[3, i] != 0.0 and ax_buf[5, i] != ax_buf[3, i]:
                    if events[i, 0] == 0.0:
                        events[i, 1] = elapsed
                    events[i, 0] += 1.0
                if abs(ax_buf[21, i]) > ax_buf[12, i]:
                    ax_buf[12, i] = abs(ax_buf[21, i])
                    events[i, 2] = elapsed + h
                if dyn_mask[i] and ax_buf[3, i] != ax_buf[8, i]:
                    ax_buf[8, i] = 0.0
                ax_buf[5, i] = ax_buf[3, i]
                ax_buf[0, i] += h * new_vz
                fm = sh_buf[6, i] + ports[i, 4] * vm_i
                fl = sh_buf[6, j] + ports[i, 5] * vl_i
                if brakes and ports[i, 60] > 0.0:
                    reaction = sh_buf[6, i] - locked_rhs[i]
                    for m_idx in range(shafts):
                        reaction += locked_rows[i, m_idx] * sh_buf[2, m_idx]
                    ports[i, 61] += (h * inv_dt) * reaction
                steps[i, 1] += h * vm_i
                steps[i, 4] += h * vl_i
                steps[i, 2] += h * sh_buf[6, i]
                steps[i, 5] += h * sh_buf[6, j]
                work[i, 0] += h * ax_buf[20, i]
                work[i, 1] += h * ax_buf[21, i]
                work[i, 2] += h * fm
                work[i, 3] += h * fl
            for i in range(shafts):
                sh_buf[0, i] = sh_buf[1, i]
            for i in range(n):
                ax_buf[1, i] = ax_buf[2, i]
            elapsed += h
            remaining -= h
            if remaining <= 1.0e-17:
                sub += 1
                elapsed = sub * base_h
                remaining = base_h
            low = 0.0
            high = remaining
            h = remaining
            target_axis = -1
            for i in range(n):
                ax_buf[7, i] = np.nan

        for i in range(n):
            work[i, 0] *= inv_dt
            work[i, 1] *= inv_dt
            work[i, 2] *= inv_dt
            work[i, 3] *= inv_dt
            steps[i, 0] = sh_buf[0, i]
            steps[i, 3] = sh_buf[0, i + n]
            steps[i, 2] *= inv_dt
            steps[i, 5] *= inv_dt
            steps[i, 6] = ax_buf[3, i]
            steps[i, 7] = ax_buf[21, i]
            steps[i, 8] = ax_buf[0, i]
            steps[i, 9] = ax_buf[1, i]

        # ---- 5. Inlined _commit_six + Snapshot + Interval Recording ----
        for j in range(6):
            tm_n = values_6[j, servo.S_THETA_M] + steps[j, 1]
            tl_n = values_6[j, servo.S_THETA_L] + steps[j, 4]
            vm_n = steps[j, 0]
            vl_n = steps[j, 3]
            inv_r_j = 1.0 / ports[j, 42]
            values_6[j, servo.S_THETA_M] = tm_n
            values_6[j, servo.S_THETA_L] = tl_n
            values_6[j, servo.S_OMEGA_M] = vm_n
            values_6[j, servo.S_OMEGA_L] = vl_n
            values_6[j, servo.S_ALPHA_L_PREV] = (vl_n - ports[j, 1]) * inv_dt
            values_6[j, servo.S_TRANSMISSION_DEFLECTION_L] = tm_n * inv_r_j - tl_n
            values_6[j, servo.S_TRANSMISSION_DEFLECTION_RATE_L] = vm_n * inv_r_j - vl_n
            values_6[j, servo.S_X_FLEX_SERIES_L] = steps[j, 8]
            values_6[j, servo.S_OMEGA_X_FLEX_SERIES_L] = steps[j, 9]
            values_6[j, servo.S_TAU_TR_MAIN_PREV_L] = steps[j, 7]
            s_end = steps[j, 6]
            if s_end != 2.0:
                values_6[j, servo.S_BACKLASH_CONTACT_SIDE] = s_end
            if s_end == 0.0 or events[j, 0] > 0.0:
                nhms_j = hms_n_6[j]
                for hi in range(nhms_j):
                    hms_z_6[j, hi] = 0.0
                values_6[j, servo.S_Q_HMS_DRIVE] = 0.0
                values_6[j, servo.S_Q_HMS_EVENT_DRIVE] = 0.0
            if s_end == 0.0:
                values_6[j, servo.S_TAU_TR_MAIN_PREV_L] = 0.0

        if snapshot_samples is not None:
            slot = k % len(snapshot_samples)
            for j in range(6):
                snapshot_samples[slot, j, 0] = ports[j, 46]
                snapshot_samples[slot, j, 1] = ports[j, 47]
                snapshot_samples[slot, j, 2] = ports[j, 44]

        for j in range(6):
            relaxation_torque = transmission_memory[j, 4] if has_mem else 0.0
            extra_tr = hm_out[j, 0] if use_hm != 0 else 0.0
            tr_add = relaxation_torque + extra_tr
            torque = sign[j] * (work[j, 1] + tr_add)
            current = 0.0 if (brakes and ports[j, 60] > 0.0) else values_6[j, servo.S_IQ_PREV]
            if k < 0:
                atq = abs(torque)
                if atq > hold_peak[j]:
                    hold_peak[j] = atq
                if k == -1:
                    hold_speed[j] = steps[j, 3]
            else:
                mean_torque[k, j] = torque
                last_torque[k, j] = sign[j] * (steps[j, 7] + tr_add)
                pk_t = 0.0
                for s_idx in range(substeps):
                    av = abs(peaks[s_idx, j] + tr_add)
                    if av > pk_t:
                        pk_t = av
                peak_torque[k, j] = pk_t
                iq_out[k, j] = current
                iq_sampled[k, j] = ports[j, 44]
                p45 = ports[j, 45]
                lim_j = limits[j]
                iq_command[k, j] = p45
                current_clipped[k, j] = abs(p45) > lim_j
                voltage_clipped[k, j] = saturated[j]
                motor_encoder[k, j] = ports[j, 46]
                load_encoder[k, j] = ports[j, 47]
                sides_out[k, j] = steps[j, 6]
                closures[k, j] = events[j, 0]
                first_closure[k, j] = events[j, 1]
                peak_offset[k, j] = events[j, 2]
            if do_res:
                app_m = kt[j] * current - work[j, 0] - work[j, 2]
                if brakes:
                    app_m += ports[j, 61]
                spatial_vecs[7, j] = app_m
                spatial_vecs[7, 6 + j] = work[j, 1] - work[j, 3] + ports[j, 26]
                spatial_vecs[6, j] = (steps[j, 0] - spatial_vecs[5, j]) * inv_dt
                spatial_vecs[6, 6 + j] = (steps[j, 3] - spatial_vecs[5, 6 + j]) * inv_dt

        if do_res:
            if has_damping:
                dfac = damping_time * inv_dt
                for i in range(fc):
                    s_v = 0.0
                    for p_idx in range(k_starts[i], k_starts[i + 1]):
                        c_idx = k_cols[p_idx]
                        s_v += k_vals[p_idx] * (flex_q[c_idx] - spatial_vecs[8, c_idx])
                    spatial_vecs[7, 12 + i] = flex_force[i] - dfac * s_v
            else:
                for i in range(fc):
                    spatial_vecs[7, 12 + i] = flex_force[i]
            for i in range(fc):
                spatial_vecs[6, 12 + i] = (flex_v[i] - spatial_vecs[5, 12 + i]) * inv_dt
            for i in range(n_tot):
                s_v = spatial_vecs[4, i] - spatial_vecs[7, i]
                for j in range(n_tot):
                    s_v += mass[i, j] * spatial_vecs[6, j]
                av = abs(s_v)
                if av > residual_max[i]:
                    residual_max[i] = av

        if adaptive_flag and sample + 1 < stop:
            refresh = sample + 1 == hold
            if not refresh:
                for j in range(6):
                    if (events[j, 0] > 0.0
                            or abs(values_6[j, servo.S_THETA_L] - ref_ax[0, j]) > guard_q
                            or abs(steps[j, 0] - ref_ax[1, j]) > guard_vm
                            or abs(steps[j, 3] - ref_ax[2, j]) > guard_vl):
                        refresh = True
                        break
            if not refresh:
                for i in range(fc):
                    if (abs(flex_q[i] - ref_fl[0, i]) > guard_flex_q
                            or abs(flex_v[i] - ref_fl[1, i]) > guard_flex_v):
                        refresh = True
                        break
            if refresh:
                return sample + 1, True

    return end_tick, end_tick == stop


def _pack_v4_fast_tables(fast_pack, hm_params, ratios):
    """Pre-pack L1-resident branch-free V4 servo/transmission and division-free HM parameter tables."""
    sc, fl, cs, bl = fast_pack[0], fast_pack[1], fast_pack[2], fast_pack[3]
    aux = fast_pack[17]
    v4_p = np.zeros((6, 80), dtype=np.float64)
    for ax in range(6):
        Ts = float(sc[ax, 0])
        Kp_i = float(sc[ax, 1])
        Ki_i = float(sc[ax, 2])
        Kp_w = float(sc[ax, 3])
        Ki_w = float(sc[ax, 4])
        Nkin = float(sc[ax, 6])
        inv_N = 1.0 / Nkin
        uImax = float(sc[ax, 17])
        iWmax = float(sc[ax, 18])
        IqMax = float(sc[ax, 19])
        v4_p[ax, 0] = Ts
        v4_p[ax, 1] = 1.0 / Ts
        v4_p[ax, 2] = Kp_i
        v4_p[ax, 3] = Ki_i
        v4_p[ax, 4] = (uImax / max(Kp_i, _FC_EPS)) if np.isfinite(uImax) else 1.0e300
        v4_p[ax, 5] = Kp_w
        v4_p[ax, 6] = Ki_w * Ts * Kp_w
        v4_p[ax, 7] = iWmax if np.isfinite(iWmax) else 1.0e300
        v4_p[ax, 8] = 1.0 if Ki_w != 0.0 else 0.0
        v4_p[ax, 9] = float(sc[ax, 5])                  # Kp_theta
        v4_p[ax, 10] = Nkin
        v4_p[ax, 11] = inv_N
        v4_p[ax, 12] = 1.0 - inv_N                      # m_cfg_fac
        v4_p[ax, 13] = float(sc[ax, 11])                # Bl
        v4_p[ax, 14] = float(sc[ax, 12])                # Kt
        v4_p[ax, 15] = float(sc[ax, 13] * sc[ax, 14])   # pole_pairs * psi_f
        v4_p[ax, 16] = float(sc[ax, 13])                # pole_pairs
        v4_p[ax, 17] = float(sc[ax, 15])                # Vmax
        v4_p[ax, 18] = float(sc[ax, 16])                # tol_v
        v4_p[ax, 19] = IqMax if np.isfinite(IqMax) else 1.0e300
        v4_p[ax, 20] = 1.0 if Ki_i != 0.0 else 0.0
        v4_p[ax, 21] = float(sc[ax, 33])                # w_fb offset
        v4_p[ax, 22] = float(sc[ax, 34])                # w_ff gain
        v4_p[ax, 23] = float(sc[ax, 35])                # iq_a
        v4_p[ax, 24] = float(sc[ax, 36])                # iq_b
        v4_p[ax, 25] = float(sc[ax, 37])                # res_m
        v4_p[ax, 26] = 1.0 / float(sc[ax, 37])
        v4_p[ax, 27] = float(sc[ax, 38])                # res_l
        v4_p[ax, 28] = 1.0 / float(sc[ax, 38])
        v4_p[ax, 29] = float(sc[ax, 39])                # rep_m_lim
        v4_p[ax, 30] = float(sc[ax, 40])                # rep_l_lim
        v4_p[ax, 31] = float(sc[ax, 41])                # rep_m_rho
        v4_p[ax, 32] = float(sc[ax, 42])                # rep_l_rho
        v4_p[ax, 33] = float(aux[ax, 0])                # sqrt_rep_m
        v4_p[ax, 34] = float(aux[ax, 1])                # sqrt_rep_l
        v4_p[ax, 35] = float(sc[ax, 44])                # ff_v
        v4_p[ax, 36] = float(sc[ax, 45])                # ff_a
        v4_p[ax, 37] = 1.0 if fl[ax, 1] != 0 else 0.0   # ffcur_en
        v4_p[ax, 38] = 0.5 * float(bl[ax, 1])           # backlash_half_gap
        v4_p[ax, 39] = float(aux[ax, 4] - 1.0)          # g_scale - 1
        v4_p[ax, 40] = float(sc[ax, 113] * aux[ax, 5])  # s113 * rc_val
        v4_p[ax, 41] = float(sc[ax, 113] * aux[ax, 6])  # s113 * rs_val
        v4_p[ax, 42] = float(sc[ax, 144])
        v4_p[ax, 43] = float(sc[ax, 145])
        v4_p[ax, 44] = float(aux[ax, 2])                # o4s
        v4_p[ax, 45] = float(aux[ax, 3])                # o4c
        v4_p[ax, 46] = float(sc[ax, 115])               # k_mod amp
        v4_p[ax, 47] = float(aux[ax, 7])                # k_mod cos
        v4_p[ax, 48] = float(aux[ax, 8])                # k_mod sin
        v4_p[ax, 49] = float(sc[ax, 121])               # c_mesh
        v4_p[ax, 50] = float(sc[ax, 122])               # c_bulk
        v4_p[ax, 51] = float(sc[ax, 150])               # fs_kn
        v4_p[ax, 52] = float(sc[ax, 151])               # fs_cn
        v4_p[ax, 53] = float(sc[ax, 152])               # fs_kp
        v4_p[ax, 54] = float(sc[ax, 153])               # fs_cp
        v4_p[ax, 55] = 1.0 / float(sc[ax, 154])
        v4_p[ax, 56] = float(sc[ax, 160])
        v4_p[ax, 57] = float(sc[ax, 161])
        v4_p[ax, 58] = float(sc[ax, 162])
        v4_p[ax, 59] = float(sc[ax, 163])
        v4_p[ax, 60] = float(sc[ax, 174])
        v4_p[ax, 61] = 1.0 / float(sc[ax, 173])
        v4_p[ax, 62] = float(sc[ax, 189])               # k1p
        v4_p[ax, 63] = float(sc[ax, 190])               # k1n
        v4_p[ax, 64] = float(sc[ax, 191])               # k2p
        v4_p[ax, 65] = float(sc[ax, 192])               # k2n
        v4_p[ax, 66] = float(sc[ax, 193])               # k3p
        v4_p[ax, 67] = float(sc[ax, 194])               # k3n
        v4_p[ax, 68] = float(sc[ax, 215])               # h1p
        v4_p[ax, 69] = float(sc[ax, 216])               # h2p
        v4_p[ax, 70] = float(sc[ax, 217])               # h1n
        v4_p[ax, 71] = float(sc[ax, 218])               # h2n
        v4_p[ax, 72] = float(cs[ax, 0])
        v4_p[ax, 73] = float(cs[ax, 1])
        v4_p[ax, 74] = float(cs[ax, 2])
        v4_p[ax, 75] = float(cs[ax, 3])
        v4_p[ax, 76] = float(fl[ax, 35])                # mpc_m
        v4_p[ax, 77] = float(fl[ax, 36])                # mpc_l
        v4_p[ax, 78] = float(fl[ax, 37] if fl.shape[1] > 37 else 5)
        v4_p[ax, 79] = float(fl[ax, 38] if fl.shape[1] > 38 else 5)

    hm_fast = np.zeros((6, 19), dtype=np.float64)
    for j in range(6):
        if hm_params[j, 0] == 0.0:
            continue
        ts_hm = float(hm_params[j, 16])
        hm_fast[j, 0] = 1.0
        hm_fast[j, 1] = float(hm_params[j, 1])
        hm_fast[j, 2] = float(hm_params[j, 2])
        hm_fast[j, 3] = float(hm_params[j, 3])
        hm_fast[j, 4] = float(hm_params[j, 4])
        for c_idx in range(2):
            cb = 5 + 3 * c_idx
            jc = float(hm_params[j, cb])
            cc = float(hm_params[j, cb + 1])
            kc = float(hm_params[j, cb + 2])
            ob = 5 + 3 * c_idx
            if kc > 0.0 and jc > 0.0:
                j_ts = jc / ts_hm
                inv_den = 1.0 / (j_ts + cc + kc * ts_hm)
                hm_fast[j, ob] = kc
                hm_fast[j, ob + 1] = j_ts * inv_den
                hm_fast[j, ob + 2] = kc * inv_den
        hm_fast[j, 11] = ts_hm
        hm_fast[j, 12] = float(hm_params[j, 11])        # mu_sym
        hm_fast[j, 13] = float(hm_params[j, 12])        # mu_quad
        hm_fast[j, 14] = float(hm_params[j, 13])        # preload
        hm_fast[j, 15] = (1.0 / float(hm_params[j, 14])) if hm_params[j, 14] != 0.0 else 0.0
        hm_fast[j, 16] = (1.0 / float(hm_params[j, 15])) if hm_params[j, 15] != 0.0 else 0.0
        hm_fast[j, 17] = 1.0 / abs(float(ratios[j]))
        hm_fast[j, 18] = 1.0 / float(ratios[j])
    return v4_p, hm_fast


@njit(cache=True)
def _init_fast_servo(fast_pack, ports, targets, spatial_vecs, first):
    """Initialize 6-axis servo states and constant port columns once before the hot loop."""
    (
        scalars_6, flags_6, _curr_samp_6, _backlash_6,
        _hms_jw_6, hms_n_6, hms_z_6,
        _hd_6, _hd_n_6, _flt_6, _ss_ng_6, _ss_n_6,
        values_6, idx_6, buf_i_6, buf_w_6, buf_th_6, aux_6,
    ) = fast_pack
    for ax in range(6):
        ports[ax, 4] = scalars_6[ax, 10]
        ports[ax, 5] = scalars_6[ax, 11]
        ports[ax, 6] = scalars_6[ax, 23]
        ports[ax, 7] = scalars_6[ax, 24]
        ports[ax, 8] = scalars_6[ax, 25]
        ports[ax, 9] = scalars_6[ax, 26]
        ports[ax, 10] = scalars_6[ax, 27]
        ports[ax, 11] = scalars_6[ax, 46]
        ports[ax, 12] = scalars_6[ax, 47]
        ports[ax, 13] = scalars_6[ax, 48]
        ports[ax, 14] = scalars_6[ax, 49]
        ports[ax, 15] = scalars_6[ax, 28]
        ports[ax, 16] = scalars_6[ax, 29]
        ports[ax, 17] = scalars_6[ax, 30]
        ports[ax, 18] = scalars_6[ax, 31]
        ports[ax, 19] = scalars_6[ax, 32]
        ports[ax, 20] = scalars_6[ax, 50]
        ports[ax, 21] = scalars_6[ax, 51]
        ports[ax, 22] = scalars_6[ax, 52]
        ports[ax, 23] = scalars_6[ax, 53]
        ports[ax, 35] = scalars_6[ax, 149]
        ports[ax, 38] = scalars_6[ax, 121]
        ports[ax, 39] = scalars_6[ax, 122]
        ports[ax, 42] = scalars_6[ax, 6]

        Nkin = scalars_6[ax, 6]
        ffcur_en = flags_6[ax, 1] != 0
        nd_th = flags_6[ax, 6]
        o2m_local_hms = flags_6[ax, 22] != 0
        fs_en = flags_6[ax, 28] != 0
        fs_inc = flags_6[ax, 29] != 0
        nhms = hms_n_6[ax]
        theta_ref_k = targets[first, ax]
        tau_g_l_k = spatial_vecs[2, 6 + ax]

        theta_l = scalars_6[ax, 43]
        theta_m = Nkin * theta_l
        hms_coord_prev = theta_m / Nkin - theta_l
        tau_app_init = tau_g_l_k
        if o2m_local_hms:
            ml_i = abs(tau_app_init + (aux_6[ax, 4] - 1.0) * tau_g_l_k)
            ms_i = scalars_6[ax, 113] * aux_6[ax, 5] + ml_i * scalars_6[ax, 144]
            mc_i = scalars_6[ax, 113] * aux_6[ax, 6] + ml_i * scalars_6[ax, 145]
            hms_coord_prev -= ms_i * np.sin(2.0 * theta_m) + mc_i * np.cos(2.0 * theta_m)
        em_i = 0.0
        if flags_6[ax, 8] != 0:
            em_i += scalars_6[ax, 54] * np.sin(theta_m) + scalars_6[ax, 55] * np.cos(theta_m)
        if flags_6[ax, 24] != 0:
            em_i += scalars_6[ax, 128] * np.sin(2.0 * theta_m) + scalars_6[ax, 129] * np.cos(2.0 * theta_m)
        if flags_6[ax, 9] != 0:
            em_i += _obs_o16(
                theta_m, theta_l, 0.0, Nkin, scalars_6[ax, 38],
                scalars_6[ax, 56], scalars_6[ax, 57], scalars_6[ax, 58], scalars_6[ax, 59], scalars_6[ax, 60],
                scalars_6[ax, 61], scalars_6[ax, 62], tau_app_init,
                scalars_6[ax, 185], scalars_6[ax, 186], scalars_6[ax, 187], scalars_6[ax, 188],
            )
        m_in_i = theta_m + em_i
        l_in_i = theta_l + scalars_6[ax, 219] * np.sin(theta_l) + scalars_6[ax, 220] * np.cos(theta_l)
        th_m_meas_i = _mround(m_in_i / scalars_6[ax, 37]) * scalars_6[ax, 37]
        th_l_meas_i = _mround(l_in_i / scalars_6[ax, 38]) * scalars_6[ax, 38]
        for di in range(nd_th + 1):
            buf_th_6[ax, di] = th_l_meas_i
        for bi in range(buf_i_6.shape[1]):
            buf_i_6[ax, bi] = 0.0
        for bw in range(buf_w_6.shape[1]):
            buf_w_6[ax, bw] = 0.0
        for hi in range(nhms):
            hms_z_6[ax, hi] = 0.0
        x_fs = 0.0
        if fs_en and fs_inc:
            fp_i = 0.5 * (1.0 + np.tanh(tau_app_init / scalars_6[ax, 154]))
            x_fs = tau_app_init / ((1.0 - fp_i) * scalars_6[ax, 150] + fp_i * scalars_6[ax, 152])
        env_nm = abs(tau_app_init)
        z_src = (env_nm - scalars_6[ax, 213]) / scalars_6[ax, 214]
        src_rec_q = 1.0 if z_src > 19.5 else (0.0 if z_src < -19.5 else 0.5 * (1.0 + np.tanh(z_src)))
        sv18 = theta_ref_k if ffcur_en else 0.0

        values_6[ax, servo.S_E_REP_M] = 0.0
        values_6[ax, servo.S_E_REP_L] = 0.0
        values_6[ax, servo.S_ENCODER_FILTER] = m_in_i
        values_6[ax, servo.S_ENCODER_FILTER + 1] = m_in_i
        values_6[ax, servo.S_ENCODER_FILTER + 2] = l_in_i
        values_6[ax, servo.S_ENCODER_FILTER + 3] = l_in_i
        values_6[ax, servo.S_THETA_M_MEAS_PREV] = th_m_meas_i
        values_6[ax, servo.S_XFB0] = 0.0
        values_6[ax, servo.S_XFB1] = 0.0
        values_6[ax, servo.S_XOUT0] = 0.0
        values_6[ax, servo.S_XOUT1] = 0.0
        values_6[ax, servo.S_XFF0] = 0.0
        values_6[ax, servo.S_XFF1] = 0.0
        values_6[ax, servo.S_XPOSFF0] = theta_ref_k
        values_6[ax, servo.S_XPOSFF1] = 0.0
        values_6[ax, servo.S_THETA_REF_PREV] = theta_ref_k
        values_6[ax, servo.S_I_W] = 0.0
        values_6[ax, servo.S_I_I] = 0.0
        values_6[ax, servo.S_THETA_REF_FF_PREV] = sv18
        values_6[ax, servo.S_THETA_REF_FF_PREVPREV] = sv18
        values_6[ax, servo.S_IQ_PREV] = 0.0
        values_6[ax, servo.S_OMEGA_REF_PREV_FOR_DBG] = 0.0
        values_6[ax, servo.S_THETA_M] = theta_m
        values_6[ax, servo.S_OMEGA_M] = 0.0
        values_6[ax, servo.S_THETA_L] = theta_l
        values_6[ax, servo.S_OMEGA_L] = 0.0
        values_6[ax, servo.S_HMS_COORDINATE_PREV] = hms_coord_prev
        values_6[ax, servo.S_X_FLEX_SERIES_L] = x_fs
        values_6[ax, servo.S_OMEGA_X_FLEX_SERIES_L] = 0.0
        values_6[ax, servo.S_TAU_TR_MAIN_PREV_L] = tau_app_init
        values_6[ax, servo.S_FLEX_SERIES_LOAD_ENVELOPE_NM] = env_nm
        values_6[ax, servo.S_SOURCE_RECRUITMENT_Q_PREV] = src_rec_q
        values_6[ax, servo.S_BACKLASH_GAP] = 0.0
        values_6[ax, servo.S_BACKLASH_GAP_RATE] = 0.0
        values_6[ax, servo.S_BACKLASH_CONTACT_SIDE] = 0.0
        idx_6[ax, servo.SI_WI] = 0
        idx_6[ax, servo.SI_WW] = 0
        idx_6[ax, servo.SI_WTH] = 0
        idx_6[ax, servo.SI_SAMPLE_INDEX] = 0


@njit(cache=True, fastmath={"contract"})
def _v4_servo_hm_step(
    sample, has_vel_ff, alpha_dt, do_extrap, use_hm,
    v4_p, flt_6, hms_jw_6, hms_n_6, hms_z_6, ss_ng_6, ss_n_6,
    values_6, idx_6, ports, saturated, targets, noise, spatial_vecs,
    hm_fast, hm_state, hm_out,
):
    """Lean branch-free V4 6-axis 20 kHz servo + transmission + harmonic mechanics step."""
    for ax in range(6):
        Ts = v4_p[ax, 0]
        inv_Ts = v4_p[ax, 1]
        Kp_i = v4_p[ax, 2]
        Ki_i = v4_p[ax, 3]
        Iimax = v4_p[ax, 4]
        Kp_w = v4_p[ax, 5]
        Ki_w_Ts_Kp_w = v4_p[ax, 6]
        iWmax = v4_p[ax, 7]
        Kp_theta = v4_p[ax, 9]
        Nkin = v4_p[ax, 10]
        inv_N = v4_p[ax, 11]
        m_cfg_fac = v4_p[ax, 12]
        Bl = v4_p[ax, 13]
        Kt_ax = v4_p[ax, 14]
        Vmax = v4_p[ax, 17]
        tol_v = v4_p[ax, 18]
        IqMax = v4_p[ax, 19]
        half_gap = v4_p[ax, 38]

        theta_ref_k = targets[sample, ax]
        omega_ref_k = targets[sample, ax + 6] if has_vel_ff else 0.0
        noise_m_k = noise[sample, ax, 0]
        noise_l_k = noise[sample, ax, 1]
        tau_app_k = spatial_vecs[2, 6 + ax] + (alpha_dt * spatial_vecs[3, 6 + ax] if do_extrap else 0.0)
        nhms = hms_n_6[ax]

        sv0 = values_6[ax, servo.S_E_REP_M]
        sv1 = values_6[ax, servo.S_E_REP_L]
        sv2 = values_6[ax, servo.S_ENCODER_FILTER]
        sv3 = values_6[ax, servo.S_ENCODER_FILTER + 1]
        sv4 = values_6[ax, servo.S_ENCODER_FILTER + 2]
        sv5 = values_6[ax, servo.S_ENCODER_FILTER + 3]
        sv6 = values_6[ax, servo.S_THETA_M_MEAS_PREV]
        sv7 = values_6[ax, servo.S_XFB0]
        sv8 = values_6[ax, servo.S_XFB1]
        sv9 = values_6[ax, servo.S_XOUT0]
        sv10 = values_6[ax, servo.S_XOUT1]
        sv11 = values_6[ax, servo.S_XFF0]
        sv12 = values_6[ax, servo.S_XFF1]
        sv13 = values_6[ax, servo.S_XPOSFF0]
        sv14 = values_6[ax, servo.S_XPOSFF1]
        sv15 = values_6[ax, servo.S_THETA_REF_PREV]
        sv16 = values_6[ax, servo.S_I_W]
        sv17 = values_6[ax, servo.S_I_I]
        sv18 = values_6[ax, servo.S_THETA_REF_FF_PREV]
        sv19 = values_6[ax, servo.S_THETA_REF_FF_PREVPREV]
        sv20 = values_6[ax, servo.S_IQ_PREV]
        theta_m = values_6[ax, servo.S_THETA_M]
        omega_m = values_6[ax, servo.S_OMEGA_M]
        theta_l = values_6[ax, servo.S_THETA_L]
        omega_l = values_6[ax, servo.S_OMEGA_L]
        hms_coord_prev = values_6[ax, servo.S_HMS_COORDINATE_PREV]
        x_fs = values_6[ax, servo.S_X_FLEX_SERIES_L]
        w_fs = values_6[ax, servo.S_OMEGA_X_FLEX_SERIES_L]
        tau_tr_main_prev = values_6[ax, servo.S_TAU_TR_MAIN_PREV_L]
        backlash_side_prev = values_6[ax, servo.S_BACKLASH_CONTACT_SIDE]
        sample_index = idx_6[ax, servo.SI_SAMPLE_INDEX]

        ss_gain = _ss_gain_2d(omega_l, ss_ng_6, ax, ss_n_6[ax])
        trans_defl = theta_m * inv_N - theta_l
        trans_defl_rate = omega_m * inv_N - omega_l
        tau_fl_pre = _stribeck(
            omega_l, ports[ax, 15], ports[ax, 16], ports[ax, 17], ports[ax, 18], ports[ax, 19],
            ports[ax, 20], ports[ax, 21], ports[ax, 22], ports[ax, 23],
        )
        tau_load_f_pre = tau_fl_pre + Bl * omega_l

        # ---- V4 O2M + O4M + Flex-Series + Backlash + PWL Spring ----
        mesh_ph = 2.0 * (theta_m - theta_l)
        mesh_spd = omega_m - omega_l
        ml_abs = abs(tau_tr_main_prev + v4_p[ax, 39] * tau_app_k)
        mr_sin = v4_p[ax, 40] + ml_abs * v4_p[ax, 42]
        mr_cos = v4_p[ax, 41] + ml_abs * v4_p[ax, 43]
        s_mp = np.sin(mesh_ph)
        c_mp = np.cos(mesh_ph)
        o2m_rest = mr_sin * s_mp + mr_cos * c_mp
        dmesh_rest_dm = 2.0 * (mr_sin * c_mp - mr_cos * s_mp)
        o4s = v4_p[ax, 44]
        o4c = v4_p[ax, 45]
        if o4s != 0.0 or o4c != 0.0:
            s_o4 = 2.0 * s_mp * c_mp
            c_o4 = c_mp * c_mp - s_mp * s_mp
            o2m_rest += o4s * s_o4 + o4c * c_o4
            dmesh_rest_dm += 4.0 * (o4s * c_o4 - o4c * s_o4)
        a_m = inv_N - dmesh_rest_dm
        a_l = -1.0 + dmesh_rest_dm

        z_sf = tau_tr_main_prev * v4_p[ax, 55]
        side_fs = 1.0 if z_sf > 19.5 else (-1.0 if z_sf < -19.5 else np.tanh(z_sf))
        pw = 0.5 * (1.0 + side_fs)
        nw = 1.0 - pw
        fs_stiff = nw * v4_p[ax, 51] + pw * v4_p[ax, 53]
        fs_damp = nw * v4_p[ax, 52] + pw * v4_p[ax, 54]
        f_sin = nw * v4_p[ax, 56] + pw * v4_p[ax, 58]
        f_cos = nw * v4_p[ax, 57] + pw * v4_p[ax, 59]
        tabs = abs(tau_tr_main_prev)
        ov = tabs - v4_p[ax, 60]
        etau = (v4_p[ax, 60] + ov / (1.0 + ov * v4_p[ax, 61])) if ov > 0.0 else tabs
        x_fs_qs = (tau_app_k + tau_load_f_pre) / fs_stiff
        fs_force_drive = etau * (f_sin * s_mp + f_cos * c_mp)
        d_fs_force_dm = 2.0 * etau * (f_sin * c_mp - f_cos * s_mp)

        s115 = v4_p[ax, 46]
        if s115 != 0.0:
            s_kph = s_mp * v4_p[ax, 47] + c_mp * v4_p[ax, 48]
            c_kph = c_mp * v4_p[ax, 47] - s_mp * v4_p[ax, 48]
            o2m_scale = 1.0 + s115 * s_kph
            dk_dm = 2.0 * s115 * c_kph
        else:
            o2m_scale = 1.0
            dk_dm = 0.0

        contact_delta_k = trans_defl - o2m_rest
        contact_delta_dot_k = trans_defl_rate - dmesh_rest_dm * mesh_spd
        mesh_defl, o2m_defl_rate, backlash_gap, backlash_gap_rate, backlash_side = backlash_deflection(
            contact_delta_k, contact_delta_dot_k, half_gap
        )
        delta_h_k = 0.0 if backlash_side == 0.0 else (mesh_defl + o2m_rest)
        delta_h_dot_k = 0.0 if backlash_side == 0.0 else trans_defl_rate
        mesh_defl -= x_fs
        o2m_defl_rate -= w_fs

        # Inline PWL 3-segment backbone spring (model == 1)
        if mesh_defl >= 0.0:
            h1p = v4_p[ax, 68]
            k1p = v4_p[ax, 62]
            if mesh_defl <= h1p:
                base_tau_raw = k1p * mesh_defl
                base_pot_raw = 0.5 * k1p * mesh_defl * mesh_defl
            else:
                h2p = v4_p[ax, 69]
                k2p = v4_p[ax, 64]
                t1 = k1p * h1p
                if mesh_defl <= h2p:
                    d1 = mesh_defl - h1p
                    base_tau_raw = t1 + k2p * d1
                    base_pot_raw = 0.5 * k1p * h1p * h1p + t1 * d1 + 0.5 * k2p * d1 * d1
                else:
                    d12 = h2p - h1p
                    t2 = t1 + k2p * d12
                    d2 = mesh_defl - h2p
                    k3p = v4_p[ax, 66]
                    base_tau_raw = t2 + k3p * d2
                    base_pot_raw = (
                        0.5 * k1p * h1p * h1p + t1 * d12 + 0.5 * k2p * d12 * d12
                        + t2 * d2 + 0.5 * k3p * d2 * d2
                    )
        else:
            ad = -mesh_defl
            h1n = v4_p[ax, 70]
            k1n = v4_p[ax, 63]
            if ad <= h1n:
                base_tau_raw = -k1n * ad
                base_pot_raw = 0.5 * k1n * ad * ad
            else:
                h2n = v4_p[ax, 71]
                k2n = v4_p[ax, 65]
                t1 = k1n * h1n
                if ad <= h2n:
                    d1 = ad - h1n
                    base_tau_raw = -(t1 + k2n * d1)
                    base_pot_raw = 0.5 * k1n * h1n * h1n + t1 * d1 + 0.5 * k2n * d1 * d1
                else:
                    d12 = h2n - h1n
                    t2 = t1 + k2n * d12
                    d2 = ad - h2n
                    k3n = v4_p[ax, 67]
                    base_tau_raw = -(t2 + k3n * d2)
                    base_pot_raw = (
                        0.5 * k1n * h1n * h1n + t1 * d12 + 0.5 * k2n * d12 * d12
                        + t2 * d2 + 0.5 * k3n * d2 * d2
                    )

        base_tau = ss_gain * base_tau_raw
        tau_tb_k = o2m_scale * base_tau
        tau_o2m_cfg_m = dk_dm * (ss_gain * base_pot_raw) - tau_tb_k * dmesh_rest_dm - x_fs * d_fs_force_dm
        c_mesh = v4_p[ax, 49]
        c_bulk = v4_p[ax, 50]
        tau_o2m_damp_l = c_mesh * o2m_defl_rate if c_mesh > 0.0 else 0.0
        tau_o2m_damp_cfg_m = -tau_o2m_damp_l * dmesh_rest_dm if c_mesh > 0.0 else 0.0
        tau_o2m_bulk_l = c_bulk * delta_h_dot_k if c_bulk > 0.0 else 0.0

        # ---- HMS hysteresis ----
        hms_coord = delta_h_k - x_fs
        dhms = hms_coord - hms_coord_prev
        tau_th_k = 0.0
        ev_sum = 0.0
        drv_sum = 0.0
        drv_cnt = 0
        for hi in range(nhms):
            zi = hms_z_6[ax, hi] + hms_jw_6[ax, 0, hi] * dhms
            wi_lim = hms_jw_6[ax, 1, hi]
            if zi > wi_lim:
                zi = wi_lim
                ev_sum += 1.0
            elif zi < -wi_lim:
                zi = -wi_lim
                ev_sum += 1.0
            hms_z_6[ax, hi] = zi
            tau_th_k += zi
            if wi_lim > _FC_EPS:
                fi = abs(zi) / wi_lim
                drv_sum += 1.0 if fi > 1.0 else fi
                drv_cnt += 1
        q_hms_drive = (drv_sum / drv_cnt) if drv_cnt > 0 else 0.0
        q_hms_ev = (ev_sum / nhms) if nhms > 0 else 0.0

        tau_tr_main = tau_tb_k + tau_th_k + tau_o2m_damp_l + tau_o2m_bulk_l + tau_o2m_cfg_m + tau_o2m_damp_cfg_m
        tau_tr_l_k = tau_tr_main
        tau_tr_m_k = tau_tr_main * inv_N + m_cfg_fac * tau_o2m_cfg_m + m_cfg_fac * tau_o2m_damp_cfg_m

        if backlash_side == 0.0:
            tau_tb_k = 0.0
            tau_th_k = 0.0
            tau_tr_l_k = 0.0
            tau_tr_m_k = 0.0
            tau_o2m_cfg_m = 0.0
            fs_force_drive = 0.0
            for hi in range(nhms):
                hms_z_6[ax, hi] = 0.0
            q_hms_drive = 0.0
            q_hms_ev = 0.0

        # ---- 3-Loop FOC / PID / iC-MU ----
        e_rep_m = v4_p[ax, 31] * sv0 + v4_p[ax, 33] * noise_m_k
        lim_rm = v4_p[ax, 29]
        if e_rep_m > lim_rm:
            e_rep_m = lim_rm
        elif e_rep_m < -lim_rm:
            e_rep_m = -lim_rm
        e_rep_l = v4_p[ax, 32] * sv1 + v4_p[ax, 34] * noise_l_k
        lim_rl = v4_p[ax, 30]
        if e_rep_l > lim_rl:
            e_rep_l = lim_rl
        elif e_rep_l < -lim_rl:
            e_rep_l = -lim_rl
        sv0 = e_rep_m
        sv1 = e_rep_l

        m_in = theta_m + e_rep_m
        l_in = theta_l + e_rep_l
        if v4_p[ax, 78] == 5.0:
            m_flt = ic_mu_filt5(m_in, sv2, sv3, Ts, v4_p[ax, 76])
        else:
            m_flt = ic_mu_filt(m_in, sv2, sv3, Ts, v4_p[ax, 76], int(v4_p[ax, 78]))
        if v4_p[ax, 79] == 5.0:
            l_flt = ic_mu_filt5(l_in, sv4, sv5, Ts, v4_p[ax, 77])
        else:
            l_flt = ic_mu_filt(l_in, sv4, sv5, Ts, v4_p[ax, 77], int(v4_p[ax, 79]))
        sv2 = m_in; sv3 = m_flt; sv4 = l_in; sv5 = l_flt

        res_m = v4_p[ax, 25]
        res_l = v4_p[ax, 27]
        th_m_meas = _mround(m_flt / res_m) * res_m
        th_l_meas = _mround(l_flt / res_l) * res_l
        w_meas = 0.0 if sample_index == 0 else (th_m_meas - sv6) * inv_Ts
        sv6 = th_m_meas

        w_fb = flt_6[ax, 0, 6] * sv7 + flt_6[ax, 0, 7] * sv8 + flt_6[ax, 0, 8] * w_meas + v4_p[ax, 21]
        n_sv7 = flt_6[ax, 0, 0] * sv7 + flt_6[ax, 0, 1] * sv8 + flt_6[ax, 0, 4] * w_meas
        sv8 = flt_6[ax, 0, 2] * sv7 + flt_6[ax, 0, 3] * sv8 + flt_6[ax, 0, 5] * w_meas
        sv7 = n_sv7

        w_p = Kp_theta * (theta_ref_k - th_l_meas)
        w_ff_raw = 0.0 if sample_index == 0 else (theta_ref_k - sv15) * inv_Ts
        sv15 = theta_ref_k
        w_ff_f = flt_6[ax, 2, 6] * sv11 + flt_6[ax, 2, 7] * sv12 + flt_6[ax, 2, 8] * w_ff_raw
        n_sv11 = flt_6[ax, 2, 0] * sv11 + flt_6[ax, 2, 1] * sv12 + flt_6[ax, 2, 4] * w_ff_raw
        sv12 = flt_6[ax, 2, 2] * sv11 + flt_6[ax, 2, 3] * sv12 + flt_6[ax, 2, 5] * w_ff_raw
        sv11 = n_sv11
        w_ref_m = Nkin * (w_p + v4_p[ax, 22] * w_ff_f + omega_ref_k)

        e_w = w_ref_m - w_fb
        if v4_p[ax, 8] != 0.0:
            sv16 += e_w * Ki_w_Ts_Kp_w
            if sv16 > iWmax:
                sv16 = iWmax
            elif sv16 < -iWmax:
                sv16 = -iWmax
        else:
            sv16 = 0.0
        iq_pi = sv16 + e_w * Kp_w
        iq_cmd_f = flt_6[ax, 1, 6] * sv9 + flt_6[ax, 1, 7] * sv10 + flt_6[ax, 1, 8] * iq_pi
        n_sv9 = flt_6[ax, 1, 0] * sv9 + flt_6[ax, 1, 1] * sv10 + flt_6[ax, 1, 4] * iq_pi
        sv10 = flt_6[ax, 1, 2] * sv9 + flt_6[ax, 1, 3] * sv10 + flt_6[ax, 1, 5] * iq_pi
        sv9 = n_sv9

        if v4_p[ax, 37] != 0.0:
            th_ff_f = flt_6[ax, 3, 6] * sv13 + flt_6[ax, 3, 7] * sv14 + flt_6[ax, 3, 8] * theta_ref_k
            n_sv13 = flt_6[ax, 3, 0] * sv13 + flt_6[ax, 3, 1] * sv14 + flt_6[ax, 3, 4] * theta_ref_k
            sv14 = flt_6[ax, 3, 2] * sv13 + flt_6[ax, 3, 3] * sv14 + flt_6[ax, 3, 5] * theta_ref_k
            sv13 = n_sv13
            iq_pre = iq_cmd_f + v4_p[ax, 35] * (th_ff_f - sv18) + v4_p[ax, 36] * (th_ff_f - 2.0 * sv18 + sv19)
            sv19 = sv18
            sv18 = th_ff_f
        else:
            iq_pre = iq_cmd_f

        iq_cmd = IqMax if iq_pre > IqMax else (-IqMax if iq_pre < -IqMax else iq_pre)
        iq_true = sv20
        if v4_p[ax, 72] != 0.0:
            th_e = v4_p[ax, 16] * theta_m + v4_p[ax, 75]
            iq_meas = iq_true + v4_p[ax, 73] * np.sin(th_e) + v4_p[ax, 74] * np.cos(th_e)
        else:
            iq_meas = iq_true
        e_i = iq_cmd - iq_meas
        if v4_p[ax, 20] != 0.0:
            sv17 += e_i * Ki_i
            if sv17 > Iimax:
                sv17 = Iimax
            elif sv17 < -Iimax:
                sv17 = -Iimax
        else:
            sv17 = 0.0
        u_qp = (sv17 + e_i) * Kp_i
        v_sat = Vmax if u_qp > Vmax else (-Vmax if u_qp < -Vmax else u_qp)
        saturated[ax] = abs(u_qp - v_sat) > tol_v
        iq_k = v4_p[ax, 23] * iq_true + v4_p[ax, 24] * (v_sat - v4_p[ax, 15] * omega_m)
        sv20 = iq_k
        tau_em = Kt_ax * iq_k

        if backlash_side == 0.0:
            port_static_m = tau_tr_m_k
            port_static_l = tau_tr_l_k
        else:
            port_static_m = tau_tr_m_k - (c_mesh * o2m_defl_rate * a_m + c_bulk * trans_defl_rate * inv_N)
            port_static_l = tau_tr_l_k - (-c_mesh * o2m_defl_rate * a_l + c_bulk * trans_defl_rate)

        bb_s = ss_gain * o2m_scale
        ports[ax, 0] = omega_m
        ports[ax, 1] = omega_l
        ports[ax, 2] = x_fs
        ports[ax, 3] = w_fs
        ports[ax, 24] = tau_em
        ports[ax, 25] = tau_app_k
        ports[ax, 26] = 0.0
        ports[ax, 27] = port_static_m
        ports[ax, 28] = port_static_l
        ports[ax, 29] = tau_tb_k * inv_N + tau_o2m_cfg_m
        ports[ax, 30] = tau_tb_k + tau_o2m_cfg_m
        ports[ax, 31] = tau_tb_k
        ports[ax, 32] = tau_th_k
        ports[ax, 33] = fs_force_drive
        ports[ax, 34] = tau_app_k + tau_load_f_pre
        ports[ax, 36] = fs_stiff
        ports[ax, 37] = fs_damp
        ports[ax, 40] = a_m
        ports[ax, 41] = a_l
        ports[ax, 43] = backlash_side
        ports[ax, 44] = iq_meas
        ports[ax, 45] = iq_pre
        ports[ax, 46] = th_m_meas
        ports[ax, 47] = th_l_meas
        ports[ax, 48] = contact_delta_k
        ports[ax, 49] = half_gap
        ports[ax, 50] = bb_s * v4_p[ax, 62]
        ports[ax, 51] = bb_s * v4_p[ax, 63]
        ports[ax, 52] = v4_p[ax, 68]
        ports[ax, 53] = v4_p[ax, 70]
        ports[ax, 54] = backlash_side_prev
        ports[ax, 55] = iq_cmd

        # ---- Division-free Harmonic Mechanics (in-register!) ----
        if use_hm != 0 and hm_fast[ax, 0] != 0.0:
            eng_hm = not (half_gap > 0.0 and abs(contact_delta_k) <= half_gap)
            if eng_hm:
                deff_hm = (contact_delta_k - half_gap) if contact_delta_k > 0.0 else (contact_delta_k + half_gap)
            else:
                deff_hm = 0.0
            if hm_state[ax, 0] == 0.0:
                hm_state[ax, 0] = 1.0
                hm_state[ax, 1] = deff_hm
                hm_state[ax, 2] = 0.0
                hm_state[ax, 3] = 0.0
                hm_state[ax, 4] = deff_hm
                hm_state[ax, 5] = 0.0
                hm_state[ax, 6] = deff_hm
                hm_state[ax, 7] = 0.0
            dd_hm = deff_hm - hm_state[ax, 1]
            hm_state[ax, 1] = deff_hm
            t_port = 0.0
            g0 = hm_fast[ax, 2]
            if g0 > 0.0:
                sm0 = hm_fast[ax, 1] * hm_state[ax, 2] + (g0 * dd_hm if eng_hm else 0.0)
                hm_state[ax, 2] = sm0
                if eng_hm:
                    t_port += sm0
            g1 = hm_fast[ax, 4]
            if g1 > 0.0:
                sm1 = hm_fast[ax, 3] * hm_state[ax, 3] + (g1 * dd_hm if eng_hm else 0.0)
                hm_state[ax, 3] = sm1
                if eng_hm:
                    t_port += sm1
            ts_hm = hm_fast[ax, 11]
            kc0 = hm_fast[ax, 5]
            if kc0 > 0.0:
                qp0 = hm_state[ax, 4]
                vn0 = hm_fast[ax, 6] * hm_state[ax, 5] + hm_fast[ax, 7] * (deff_hm - qp0)
                qn0 = qp0 + ts_hm * vn0
                hm_state[ax, 4] = qn0
                hm_state[ax, 5] = vn0
                if eng_hm:
                    t_port += kc0 * (deff_hm - qn0)
            kc1 = hm_fast[ax, 8]
            if kc1 > 0.0:
                qp1 = hm_state[ax, 6]
                vn1 = hm_fast[ax, 9] * hm_state[ax, 7] + hm_fast[ax, 10] * (deff_hm - qp1)
                qn1 = qp1 + ts_hm * vn1
                hm_state[ax, 6] = qn1
                hm_state[ax, 7] = vn1
                if eng_hm:
                    t_port += kc1 * (deff_hm - qn1)
            mu_sym = hm_fast[ax, 12]
            t_mesh_m = 0.0
            if mu_sym > 0.0 and (eng_hm or hm_fast[ax, 14] > 0.0):
                tau_tot = (port_static_l + t_port) if eng_hm else 0.0
                prl = hm_fast[ax, 14]
                fn_hm = np.sqrt(tau_tot * tau_tot + prl * prl)
                z_pm = (tau_tot * omega_m * hm_fast[ax, 18]) * hm_fast[ax, 16]
                th_pm = 1.0 if z_pm > 19.5 else (-1.0 if z_pm < -19.5 else np.tanh(z_pm))
                z_om = omega_m * hm_fast[ax, 15]
                th_om = 1.0 if z_om > 19.5 else (-1.0 if z_om < -19.5 else np.tanh(z_om))
                t_mesh_m = (fn_hm * hm_fast[ax, 17]) * (mu_sym + hm_fast[ax, 13] * th_pm) * th_om
            hm_out[ax, 0] = t_port
            hm_out[ax, 1] = t_mesh_m
            if t_port != 0.0 or t_mesh_m != 0.0:
                spatial_vecs[4, ax] += t_port * hm_fast[ax, 18] + t_mesh_m
                spatial_vecs[4, 6 + ax] -= t_port
        elif use_hm != 0:
            hm_out[ax, 0] = 0.0
            hm_out[ax, 1] = 0.0

        tau_tr_main_prev_next = 0.0 if backlash_side == 0.0 else tau_tr_l_k
        values_6[ax, servo.S_E_REP_M] = sv0
        values_6[ax, servo.S_E_REP_L] = sv1
        values_6[ax, servo.S_ENCODER_FILTER] = sv2
        values_6[ax, servo.S_ENCODER_FILTER + 1] = sv3
        values_6[ax, servo.S_ENCODER_FILTER + 2] = sv4
        values_6[ax, servo.S_ENCODER_FILTER + 3] = sv5
        values_6[ax, servo.S_THETA_M_MEAS_PREV] = sv6
        values_6[ax, servo.S_XFB0] = sv7
        values_6[ax, servo.S_XFB1] = sv8
        values_6[ax, servo.S_XOUT0] = sv9
        values_6[ax, servo.S_XOUT1] = sv10
        values_6[ax, servo.S_XFF0] = sv11
        values_6[ax, servo.S_XFF1] = sv12
        values_6[ax, servo.S_XPOSFF0] = sv13
        values_6[ax, servo.S_XPOSFF1] = sv14
        values_6[ax, servo.S_THETA_REF_PREV] = sv15
        values_6[ax, servo.S_I_W] = sv16
        values_6[ax, servo.S_I_I] = sv17
        values_6[ax, servo.S_THETA_REF_FF_PREV] = sv18
        values_6[ax, servo.S_THETA_REF_FF_PREVPREV] = sv19
        values_6[ax, servo.S_IQ_PREV] = sv20
        values_6[ax, servo.S_OMEGA_REF_PREV_FOR_DBG] = w_ref_m
        values_6[ax, servo.S_DELTA_H_PREV] = trans_defl
        values_6[ax, servo.S_HMS_COORDINATE_PREV] = hms_coord
        values_6[ax, servo.S_Q_HMS_DRIVE] = q_hms_drive
        values_6[ax, servo.S_Q_HMS_EVENT_DRIVE] = q_hms_ev
        values_6[ax, servo.S_ALPHA_L_PREV] = 0.0
        values_6[ax, servo.S_X_FLEX_SERIES_QS_PREV_L] = x_fs_qs
        values_6[ax, servo.S_TAU_TR_MAIN_PREV_L] = tau_tr_main_prev_next
        values_6[ax, servo.S_TRANSMISSION_DEFLECTION_L] = trans_defl
        values_6[ax, servo.S_TRANSMISSION_DEFLECTION_RATE_L] = trans_defl_rate
        values_6[ax, servo.S_BACKLASH_GAP] = backlash_gap
        values_6[ax, servo.S_BACKLASH_GAP_RATE] = backlash_gap_rate
        values_6[ax, servo.S_BACKLASH_CONTACT_SIDE] = backlash_side
        idx_6[ax, servo.SI_SAMPLE_INDEX] = sample_index + 1


@njit(cache=True, fastmath={"contract"})
def _v4_coupled_step(
    substeps, base_h, inv_dt, alpha_dt, damping_time, do_res, tol_scale,
    v4_p, ports, mass, spatial_vecs, flex_q, flex_v, stiffness,
    k_starts, k_cols, k_vals, flex_force, steps, work, peaks, events,
    compact_scratch,
):
    """Dedicated-register 40 kHz coupled shaft + structural mechanics step.

    Uses zero-alloc 13-col SPD Cholesky condensation for non-standard h,
    cached-Stribeck inc=0 initial residual (zero Stribeck evals & zero 12x12 matvec for r_0),
    and self-verifying persistent cached-L Quasi-Newton verified against exact M*inc + f - rhs.
    """
    (
        sh_buf, ax_buf, fl_buf, dyn_mask, mat_pair,
        _locked_rows, _locked_rhs,
        std_inertia_rate, std_coupling, std_vel_tr, std_disp_tr,
        chol_f, cond_rhs, flags_c,
        alt_inertia_rate, alt_coupling, alt_vel_tr,
    ) = compact_scratch
    matrix = mat_pair[0]
    factor = mat_pair[1]
    n = 6
    shafts = 12
    fc = len(flex_q)
    sb_valid = flags_c[0] != 0
    chol_valid = flags_c[1] != 0

    if do_res:
        for i in range(fc):
            flex_force[i] = 0.0
    for i in range(n):
        sh_buf[0, i] = ports[i, 0]
        sh_buf[0, i + n] = ports[i, 1]
        if ports[i, 35] == 0.0:
            ax_buf[0, i] = 0.0
            ax_buf[1, i] = 0.0
        else:
            ax_buf[0, i] = ports[i, 2]
            ax_buf[1, i] = ports[i, 3]
        s_i = ports[i, 43]
        ax_buf[3, i] = s_i
        dyn_i = ports[i, 49] > 0.0
        dyn_mask[i] = dyn_i
        ax_buf[4, i] = ports[i, 48]
        ax_buf[5, i] = ports[i, 54] if dyn_i else s_i
        ax_buf[8, i] = ax_buf[5, i]
        ax_buf[7, i] = np.nan
        ax_buf[9, i] = 1.0
        ax_buf[10, i] = 1.0
        ax_buf[11, i] = 0.0
        ax_buf[12, i] = 0.0
        work[i, 0] = 0.0; work[i, 1] = 0.0; work[i, 2] = 0.0; work[i, 3] = 0.0
        steps[i, 1] = 0.0; steps[i, 4] = 0.0; steps[i, 2] = 0.0; steps[i, 5] = 0.0
        events[i, 0] = 0.0
        events[i, 1] = np.nan
        events[i, 2] = np.nan
    for s_idx in range(substeps):
        for i in range(n):
            peaks[s_idx, i] = 0.0

    sub = 0
    elapsed = 0.0
    remaining = base_h
    h = remaining
    low = 0.0
    high = remaining
    target_axis = -1
    target_boundary = 0.0

    while sub < substeps:
        for i in range(n):
            ports[i, 59] = h
        is_std = h == base_h
        if is_std:
            inertia_rate = std_inertia_rate
            velocity_transfer = std_vel_tr
            if fc:
                hd = h + damping_time
                for i in range(fc):
                    fl_buf[1, i] = flex_q[i] + hd * flex_v[i]
                for i in range(fc):
                    s_val = -(fl_buf[2, i] + alpha_dt * fl_buf[3, i])
                    for j in range(fc):
                        s_val -= std_disp_tr[i, j] * fl_buf[1, j]
                    fl_buf[0, i] = s_val
                for i in range(shafts):
                    s_val = 0.0
                    for j in range(fc):
                        s_val += std_coupling[i, j] * fl_buf[0, j]
                    sh_buf[10, i] = s_val
        else:
            _condense_alt_13(
                mass, spatial_vecs[4], shafts, flex_q, flex_v, stiffness,
                k_starts, k_cols, k_vals, h, damping_time,
                alt_inertia_rate, alt_coupling, alt_vel_tr, fl_buf, sh_buf, chol_f, cond_rhs,
            )
            inertia_rate = alt_inertia_rate
            velocity_transfer = alt_vel_tr

        for i in range(n):
            if dyn_mask[i]:
                rate = ports[i, 40] * sh_buf[0, i] + ports[i, 41] * sh_buf[0, n + i]
                if np.isfinite(ax_buf[7, i]):
                    rate = ax_buf[7, i]
                g_i = ports[i, 49]
                side = _flank(ax_buf[4, i], g_i, rate)
                ax_buf[6, i] = side
                ax_buf[3, i] = side
                if side != 0.0:
                    k_st = ports[i, 50] if side > 0.0 else ports[i, 51]
                    depth = ports[i, 52] if side > 0.0 else ports[i, 53]
                    w_rec = min(1.0, max(0.0, side * (ax_buf[4, i] + h * rate) - g_i) / depth)
                    ax_buf[9, i] = w_rec
                    mat_i = w_rec if (side == ports[i, 43] and side == ax_buf[8, i]) else 0.0
                    ax_buf[10, i] = mat_i
                    ax_buf[11, i] = (1.0 - mat_i) * k_st
                else:
                    ax_buf[9, i] = 0.0
                    ax_buf[10, i] = 0.0
                    ax_buf[11, i] = 0.0

        sb_next_valid = False
        for attempt in range(n + 1):
            for i in range(shafts):
                for j in range(shafts):
                    matrix[i, j] = inertia_rate[i, j]
            for i in range(n):
                j = i + n
                s_i = ax_buf[3, i]
                engaged = s_i != 0.0
                rec_i = ax_buf[9, i]
                mat_i = ax_buf[10, i]
                c_m = rec_i * ports[i, 38] if engaged else 0.0
                bulk = rec_i * ports[i, 39] if engaged else 0.0
                spring_k = ax_buf[11, i] if engaged else 0.0
                c_implicit = c_m + spring_k * h
                spring_start = spring_k * (ax_buf[4, i] - s_i * ports[i, 49]) if dyn_mask[i] else 0.0
                modal_force = mat_i * (ports[i, 31] + ports[i, 32] + ports[i, 33] - ports[i, 34]) if engaged else 0.0
                am = ports[i, 40]
                al = ports[i, 41]
                inv_r = v4_p[i, 11]
                rz, zz, mz, lz = _modal_row(
                    ports[i, 35], ports[i, 36], ports[i, 37], c_m, am, al, ax_buf[0, i], ax_buf[1, i], modal_force, h
                )
                inv_zz = 1.0 / zz
                ax_buf[13, i] = rz
                ax_buf[15, i] = mz
                ax_buf[16, i] = lz
                ax_buf[26, i] = inv_zz
                dmm = ports[i, 4] + c_implicit * am * am + bulk * inv_r * inv_r - mz * mz * inv_zz
                dml = c_implicit * am * al - bulk * inv_r - mz * lz * inv_zz
                dll = ports[i, 5] + c_implicit * al * al + bulk - lz * lz * inv_zz
                matrix[i, i] += dmm
                matrix[i, j] += dml
                matrix[j, i] += dml
                matrix[j, j] += dll
                em = ports[i, 24] - (mat_i * ports[i, 27] + spring_start * am if engaged else 0.0)
                flange = ports[i, 26] + (mat_i * ports[i, 28] - spring_start * al if engaged else 0.0)
                sh_buf[9, i] = em - spatial_vecs[4, i] - mz * rz * inv_zz - dmm * sh_buf[0, i] - dml * sh_buf[0, j]
                sh_buf[9, j] = flange - spatial_vecs[4, j] - lz * rz * inv_zz - dml * sh_buf[0, i] - dll * sh_buf[0, j]
            if fc:
                for i in range(shafts):
                    sh_buf[9, i] -= sh_buf[10, i]

            # ---- Cached-Stribeck inc=0 + Persistent Cached-L Quasi-Newton + Exact Chord ----
            rhs_max = 0.0
            for i in range(shafts):
                av = abs(sh_buf[9, i])
                if av > rhs_max:
                    rhs_max = av
            tol_s = (tol_scale if is_std else 2.0e-12) * (1.0 + rhs_max)
            use_cached_L = chol_valid and is_std and (attempt == 0)
            peak_s = 0.0
            sb_next_valid = True
            if use_cached_L and sb_valid:
                # Zero Stribeck evals AND zero 12x12 matvec for r_0 at inc=0!
                for i in range(n):
                    sh_buf[2, i] = 0.0
                    sb_m = sh_buf[12, i]
                    sh_buf[13, i] = sb_m
                    sh_buf[6, i] = sb_m
                    val_m = sb_m - sh_buf[9, i]
                    sh_buf[4, i] = val_m
                    av = abs(val_m)
                    if av > peak_s:
                        peak_s = av
                    j = i + n
                    sh_buf[2, j] = 0.0
                    sb_l = sh_buf[12, j]
                    sh_buf[13, j] = sb_l
                    drg = _presliding_torque(sh_buf[0, j], ports[i, 56], ports[i, 57], ports[i, 58], h)[0] if ports[i, 56] > 0.0 else 0.0
                    fr_l = sb_l + drg
                    sh_buf[6, j] = fr_l
                    val_l = fr_l - sh_buf[9, j]
                    sh_buf[4, j] = val_l
                    av = abs(val_l)
                    if av > peak_s:
                        peak_s = av
            elif use_cached_L:
                for i in range(shafts):
                    inc_i = sh_buf[3, i]
                    sh_buf[2, i] = inc_i
                    ax_i = i if i < n else i - n
                    col_i = 6 if i < n else 15
                    sb, drg, _ = _smooth_friction_2d_split(sh_buf[0, i] + inc_i, ports, ax_i, col_i, True, False)
                    fr = sb + drg
                    val = fr - sh_buf[9, i]
                    for j in range(shafts):
                        val += matrix[i, j] * sh_buf[3, j]
                    sh_buf[13, i] = sb
                    sh_buf[6, i] = fr
                    sh_buf[4, i] = val
                    av = abs(val)
                    if av > peak_s:
                        peak_s = av
            else:
                for i in range(shafts):
                    inc_i = sh_buf[3, i]
                    sh_buf[2, i] = inc_i
                    ax_i = i if i < n else i - n
                    col_i = 6 if i < n else 15
                    sb, drg, dr = _smooth_friction_2d_split(sh_buf[0, i] + inc_i, ports, ax_i, col_i, True, True)
                    fr = sb + drg
                    val = fr - sh_buf[9, i]
                    for j in range(shafts):
                        val += matrix[i, j] * sh_buf[3, j]
                    sh_buf[13, i] = sb
                    sh_buf[6, i] = fr
                    sh_buf[5, i] = dr
                    sh_buf[4, i] = val
                    av = abs(val)
                    if av > peak_s:
                        peak_s = av

            solved_s = peak_s <= tol_s
            if solved_s:
                for i in range(shafts):
                    sh_buf[1, i] = sh_buf[0, i] + sh_buf[2, i]
            else:
                if use_cached_L:
                    cur_peak = peak_s
                    for _qn in range(2):
                        for i in range(shafts):
                            val = -sh_buf[4, i]
                            for k_i in range(i):
                                val -= factor[i, k_i] * sh_buf[7, k_i]
                            sh_buf[7, i] = val * sh_buf[11, i]
                        for i in range(shafts - 1, -1, -1):
                            val = sh_buf[7, i]
                            for k_i in range(i + 1, shafts):
                                val -= factor[k_i, i] * sh_buf[7, k_i]
                            sh_buf[7, i] = val * sh_buf[11, i]
                        for i in range(shafts):
                            sh_buf[8, i] = sh_buf[2, i] + sh_buf[7, i]
                        t_peak = 0.0
                        for i in range(shafts):
                            tr_i = sh_buf[8, i]
                            ax_i = i if i < n else i - n
                            col_i = 6 if i < n else 15
                            sb1, drg1, _ = _smooth_friction_2d_split(sh_buf[0, i] + tr_i, ports, ax_i, col_i, True, False)
                            fr1 = sb1 + drg1
                            r1 = fr1 - sh_buf[9, i]
                            for j in range(shafts):
                                r1 += matrix[i, j] * sh_buf[8, j]
                            sh_buf[13, i] = sb1
                            sh_buf[4, i] = r1
                            sh_buf[6, i] = fr1
                            av = abs(r1)
                            if av > t_peak:
                                t_peak = av
                        if t_peak <= tol_s:
                            for i in range(shafts):
                                tr_i = sh_buf[8, i]
                                sh_buf[2, i] = tr_i
                                sh_buf[3, i] = tr_i
                                sh_buf[1, i] = sh_buf[0, i] + tr_i
                            solved_s = True
                            break
                        if t_peak < 0.15 * cur_peak:
                            for i in range(shafts):
                                sh_buf[2, i] = sh_buf[8, i]
                            cur_peak = t_peak
                        else:
                            if t_peak < cur_peak:
                                for i in range(shafts):
                                    sh_buf[2, i] = sh_buf[8, i]
                            break
                if not solved_s:
                    if use_cached_L:
                        peak_s = 0.0
                        for i in range(shafts):
                            ax_i = i if i < n else i - n
                            col_i = 6 if i < n else 15
                            sb, drg, dr = _smooth_friction_2d_split(sh_buf[0, i] + sh_buf[2, i], ports, ax_i, col_i, True, True)
                            fr = sb + drg
                            val = fr - sh_buf[9, i]
                            for j in range(shafts):
                                val += matrix[i, j] * sh_buf[2, j]
                            sh_buf[13, i] = sb
                            sh_buf[6, i] = fr
                            sh_buf[5, i] = dr
                            sh_buf[4, i] = val
                            av = abs(val)
                            if av > peak_s:
                                peak_s = av
                    ok_ch = True
                    for i in range(shafts):
                        for j in range(i + 1):
                            val = matrix[i, j]
                            for k_i in range(j):
                                val -= factor[i, k_i] * factor[j, k_i]
                            if i == j:
                                val += sh_buf[5, i]
                                if val <= 0.0:
                                    ok_ch = False
                                    break
                                d_i = np.sqrt(val)
                                factor[i, j] = d_i
                                sh_buf[11, i] = 1.0 / d_i
                            else:
                                factor[i, j] = val * sh_buf[11, j]
                        if not ok_ch:
                            break
                        val = -sh_buf[4, i]
                        for k_i in range(i):
                            val -= factor[i, k_i] * sh_buf[7, k_i]
                        sh_buf[7, i] = val * sh_buf[11, i]
                    if ok_ch:
                        chol_valid = is_std and (attempt == 0)
                        cur_peak = peak_s
                        for _ch in range(4):
                            if _ch > 0:
                                for i in range(shafts):
                                    val = -sh_buf[4, i]
                                    for k_i in range(i):
                                        val -= factor[i, k_i] * sh_buf[7, k_i]
                                    sh_buf[7, i] = val * sh_buf[11, i]
                            for i in range(shafts - 1, -1, -1):
                                val = sh_buf[7, i]
                                for k_i in range(i + 1, shafts):
                                    val -= factor[k_i, i] * sh_buf[7, k_i]
                                sh_buf[7, i] = val * sh_buf[11, i]
                            t_peak = 0.0
                            for i in range(shafts):
                                tr_i = sh_buf[2, i] + sh_buf[7, i]
                                sh_buf[8, i] = tr_i
                                ax_i = i if i < n else i - n
                                col_i = 6 if i < n else 15
                                sb1, drg1, _ = _smooth_friction_2d_split(sh_buf[0, i] + tr_i, ports, ax_i, col_i, True, False)
                                fr1 = sb1 + drg1
                                r1 = fr1 - sh_buf[6, i] - sh_buf[5, i] * sh_buf[7, i]
                                sh_buf[13, i] = sb1
                                sh_buf[4, i] = r1
                                sh_buf[6, i] = fr1
                                av = abs(r1)
                                if av > t_peak:
                                    t_peak = av
                            if t_peak <= tol_s:
                                for i in range(shafts):
                                    tr_i = sh_buf[8, i]
                                    sh_buf[2, i] = tr_i
                                    sh_buf[3, i] = tr_i
                                    sh_buf[1, i] = sh_buf[0, i] + tr_i
                                solved_s = True
                                break
                            if t_peak < 0.25 * cur_peak:
                                for i in range(shafts):
                                    sh_buf[2, i] = sh_buf[8, i]
                                cur_peak = t_peak
                            else:
                                if t_peak < cur_peak:
                                    for i in range(shafts):
                                        sh_buf[2, i] = sh_buf[8, i]
                                break
                    else:
                        chol_valid = False
                    if not solved_s:
                        _solve_shafts_compact(matrix, 9, 0, ports, True, sh_buf, factor)
                        chol_valid = False
                        sb_next_valid = False

            release = -1
            worst = 0.0
            for i in range(n):
                vm_i = sh_buf[1, i]
                vl_i = sh_buf[1, i + n]
                nvz = (ax_buf[13, i] - ax_buf[15, i] * vm_i - ax_buf[16, i] * vl_i) * ax_buf[26, i]
                ax_buf[2, i] = nvz
                am = ports[i, 40]
                al = ports[i, 41]
                inv_r = v4_p[i, 11]
                kin_rate = am * vm_i + al * vl_i
                rate = kin_rate - nvz
                bulk_rate = vm_i * inv_r - vl_i
                ax_buf[17, i] = rate
                ax_buf[18, i] = bulk_rate
                ax_buf[19, i] = kin_rate
                s_i = ax_buf[3, i]
                if s_i == 0.0:
                    ax_buf[20, i] = 0.0
                    ax_buf[21, i] = 0.0
                else:
                    spring_end = ax_buf[11, i] * (ax_buf[4, i] + h * kin_rate - s_i * ports[i, 49]) if dyn_mask[i] else 0.0
                    rec_i = ax_buf[9, i]
                    mat_i = ax_buf[10, i]
                    c38 = ports[i, 38]
                    c39 = ports[i, 39]
                    ax_buf[20, i] = mat_i * ports[i, 27] + spring_end * am + rec_i * (c38 * am * rate + c39 * bulk_rate * inv_r)
                    ax_buf[21, i] = mat_i * ports[i, 28] - spring_end * al + rec_i * (-c38 * al * rate + c39 * bulk_rate)
                    signed_force = s_i * ax_buf[21, i]
                    if s_i != 2.0 and signed_force <= worst:
                        worst = signed_force
                        release = i
            if release == -1:
                break
            ax_buf[3, release] = 0.0

        fraction = 1.0
        cross_axis = -1
        cross_boundary = 0.0
        retry_boundary = False
        for i in range(n):
            if not dyn_mask[i]:
                continue
            g_lim = ports[i, 49]
            delta = h * ax_buf[19, i]
            ahead = ax_buf[4, i] + delta
            if (
                abs(abs(ax_buf[4, i]) - g_lim) <= 2e-14
                and abs(delta) > 2e-14
                and not np.isfinite(ax_buf[7, i])
                and _flank(ax_buf[4, i], g_lim, ax_buf[19, i]) != ax_buf[6, i]
            ):
                ax_buf[7, i] = ax_buf[19, i]
                retry_boundary = True
            if delta > 0.0:
                boundary = -g_lim if ax_buf[6, i] < 0.0 else g_lim
                crossed = ax_buf[6, i] <= 0.0 and ahead > boundary
            else:
                boundary = g_lim if ax_buf[6, i] > 0.0 else -g_lim
                crossed = ax_buf[6, i] >= 0.0 and ahead < boundary
            if crossed and abs(boundary - ax_buf[4, i]) > 2e-14:
                tr_f = (boundary - ax_buf[4, i]) / delta
                if 0.0 < tr_f < fraction:
                    fraction = tr_f
                    cross_axis = i
                    cross_boundary = boundary
        if retry_boundary:
            continue
        if fraction < 1.0 and (1.0 - fraction) * h > 1e-13 and h - low > 1e-13:
            target_axis = cross_axis
            target_boundary = cross_boundary
            high = h
            estimate = h * fraction
            h_next = estimate if low + 1e-14 < estimate < high - 1e-14 else 0.5 * (low + high)
            if low < h_next < high:
                h = h_next
                continue
        if target_axis >= 0:
            rate = ax_buf[19, target_axis]
            error = target_boundary - (ax_buf[4, target_axis] + h * rate)
            if abs(error) > 2e-14 and high - h > 1e-13:
                low = h
                estimate = h + error / rate if rate != 0.0 else high
                h_next = estimate if low + 1e-14 < estimate < high - 1e-14 else 0.5 * (low + high)
                if low < h_next < high:
                    h = h_next
                    continue

        if fc:
            for i in range(fc):
                s_val = fl_buf[0, i]
                for j in range(shafts):
                    s_val -= velocity_transfer[i, j] * sh_buf[2, j]
                flex_v[i] += s_val
                flex_q[i] += h * flex_v[i]
            if do_res:
                fac = h * inv_dt
                for i in range(fc):
                    s_val = 0.0
                    for p_idx in range(k_starts[i], k_starts[i + 1]):
                        s_val += k_vals[p_idx] * flex_q[k_cols[p_idx]]
                    flex_force[i] -= s_val * fac

        for i in range(n):
            j = i + n
            vm_i = sh_buf[1, i]
            vl_i = sh_buf[1, j]
            new_vz = ax_buf[2, i]
            if ports[i, 56] > 0.0:
                ports[i, 58] = _presliding_torque(vl_i, ports[i, 56], ports[i, 57], ports[i, 58], h)[0]
            if dyn_mask[i]:
                ax_buf[4, i] += h * ax_buf[19, i]
            if abs(ax_buf[21, i]) > abs(peaks[sub, i]):
                peaks[sub, i] = ax_buf[21, i]
            if dyn_mask[i] and ax_buf[3, i] != 0.0 and ax_buf[5, i] != ax_buf[3, i]:
                if events[i, 0] == 0.0:
                    events[i, 1] = elapsed
                events[i, 0] += 1.0
            if abs(ax_buf[21, i]) > ax_buf[12, i]:
                ax_buf[12, i] = abs(ax_buf[21, i])
                events[i, 2] = elapsed + h
            if dyn_mask[i] and ax_buf[3, i] != ax_buf[8, i]:
                ax_buf[8, i] = 0.0
            ax_buf[5, i] = ax_buf[3, i]
            ax_buf[0, i] += h * new_vz
            fm = sh_buf[6, i] + ports[i, 4] * vm_i
            fl = sh_buf[6, j] + ports[i, 5] * vl_i
            steps[i, 1] += h * vm_i
            steps[i, 4] += h * vl_i
            steps[i, 2] += h * sh_buf[6, i]
            steps[i, 5] += h * sh_buf[6, j]
            work[i, 0] += h * ax_buf[20, i]
            work[i, 1] += h * ax_buf[21, i]
            work[i, 2] += h * fm
            work[i, 3] += h * fl
        for i in range(shafts):
            sh_buf[0, i] = sh_buf[1, i]
            sh_buf[12, i] = sh_buf[13, i]
        sb_valid = sb_next_valid
        for i in range(n):
            ax_buf[1, i] = ax_buf[2, i]
        elapsed += h
        remaining -= h
        if remaining <= 1.0e-17:
            sub += 1
            elapsed = sub * base_h
            remaining = base_h
        low = 0.0
        high = remaining
        h = remaining
        target_axis = -1
        for i in range(n):
            ax_buf[7, i] = np.nan

    for i in range(n):
        work[i, 0] *= inv_dt
        work[i, 1] *= inv_dt
        work[i, 2] *= inv_dt
        work[i, 3] *= inv_dt
        steps[i, 0] = sh_buf[0, i]
        steps[i, 3] = sh_buf[0, i + n]
        steps[i, 2] *= inv_dt
        steps[i, 5] *= inv_dt
        steps[i, 6] = ax_buf[3, i]
        steps[i, 7] = ax_buf[21, i]
        steps[i, 8] = ax_buf[0, i]
        steps[i, 9] = ax_buf[1, i]
    flags_c[0] = 1 if sb_valid else 0
    flags_c[1] = 1 if chol_valid else 0


@njit(cache=True, fastmath={"contract"})
def advance_ticks_v4_fast(
    first, stop, hold, fs, substeps, sign, kt, limits, targets, noise,
    v4_p, flt_6, hms_jw_6, hms_n_6, hms_z_6, ss_ng_6, ss_n_6, values_6, idx_6,
    compact_scratch, ports, saturated, mass,
    spatial_vecs, spatial_origin, bias_extrap_alpha,
    flex_q, flex_v, stiffness, k_starts, k_cols, k_vals, flex_force,
    steps, work, peaks, events,
    boundaries, intervals, closures, hold_peak, hold_speed, residual_max,
    stop_before, ref_ax, ref_fl, adaptive_flag,
    snapshot_samples, transmission_memory, damping_time,
    use_hm, hm_fast, hm_state, hm_out,
    check_residual_all, guard_q, guard_vm, guard_vl, guard_flex_q, guard_flex_v,
):
    """Specialized low-register-pressure V4 6-axis multi-tick driver."""
    (b_q, b_qd, b_alpha, b_vm, b_fq, b_fv) = boundaries
    (mean_torque, last_torque, peak_torque, iq_out, iq_sampled, iq_command,
     current_clipped, voltage_clipped, motor_encoder, load_encoder, sides_out,
     first_closure, peak_offset) = intervals

    fc = len(flex_q)
    n_tot = spatial_vecs.shape[1]
    dt = 1.0 / fs
    base_h = dt / substeps
    inv_dt = float(fs)
    has_vel_ff = targets.shape[1] == 12
    has_mem = transmission_memory is not None
    has_damping = damping_time != 0.0
    do_extrap = bias_extrap_alpha != 0.0
    tol_scale = 1.0e-7 if adaptive_flag else 2.0e-12

    end_tick = stop if stop_before < 0 else (stop if stop < stop_before else stop_before)

    for sample in range(first, end_tick):
        k = sample - hold
        do_res = check_residual_all or (sample == spatial_origin)
        alpha_dt = bias_extrap_alpha * float(sample - spatial_origin) if do_extrap else 0.0

        # ---- 1. Boundary recording + extrapolated bias + relaxation ----
        if do_extrap and alpha_dt != 0.0:
            for i in range(n_tot):
                spatial_vecs[4, i] = spatial_vecs[0, i] + alpha_dt * spatial_vecs[1, i]
        else:
            for i in range(n_tot):
                spatial_vecs[4, i] = spatial_vecs[0, i]

        for j in range(6):
            vm_j = values_6[j, servo.S_OMEGA_M]
            vl_j = values_6[j, servo.S_OMEGA_L]
            if do_res:
                spatial_vecs[5, j] = vm_j
                spatial_vecs[5, 6 + j] = vl_j
            if k >= 0:
                b_q[k, j] = sign[j] * values_6[j, servo.S_THETA_L]
                b_qd[k, j] = sign[j] * vl_j
                b_alpha[k, j] = values_6[j, servo.S_THETA_M]
                b_vm[k, j] = vm_j
            if has_mem:
                m_ratio = transmission_memory[j, 0]
                if m_ratio != 0.0:
                    inv_mr = v4_p[j, 11] if m_ratio == v4_p[j, 10] else (1.0 / m_ratio)
                    twist_m = values_6[j, servo.S_THETA_M] * inv_mr - values_6[j, servo.S_THETA_L]
                    m_trq = stress_torque(
                        twist_m,
                        transmission_memory[j, 3],
                        transmission_memory[j, 4],
                        transmission_memory[j, 1],
                        transmission_memory[j, 2],
                    )
                    transmission_memory[j, 3] = twist_m
                    transmission_memory[j, 4] = m_trq
                    spatial_vecs[4, j] += m_trq * inv_mr
                    spatial_vecs[4, 6 + j] -= m_trq

        if do_res:
            for i in range(fc):
                spatial_vecs[5, 12 + i] = flex_v[i]
        if k >= 0:
            for i in range(fc):
                b_fq[k, i] = flex_q[i]
                b_fv[k, i] = flex_v[i]
        if has_damping and do_res:
            for i in range(fc):
                spatial_vecs[8, i] = flex_q[i]

        # ---- 2+3. Dedicated-register V4 Servo + Harmonic Mechanics ----
        _v4_servo_hm_step(
            sample, has_vel_ff, alpha_dt, do_extrap, use_hm,
            v4_p, flt_6, hms_jw_6, hms_n_6, hms_z_6, ss_ng_6, ss_n_6,
            values_6, idx_6, ports, saturated, targets, noise, spatial_vecs,
            hm_fast, hm_state, hm_out,
        )

        # ---- 4. Dedicated-register 40 kHz Coupled Shaft + Structural Mechanics ----
        _v4_coupled_step(
            substeps, base_h, inv_dt, alpha_dt, damping_time, do_res, tol_scale,
            v4_p, ports, mass, spatial_vecs, flex_q, flex_v, stiffness,
            k_starts, k_cols, k_vals, flex_force, steps, work, peaks, events,
            compact_scratch,
        )

        # ---- 5. Commit + Snapshot + Interval Recording ----
        for j in range(6):
            tm_n = values_6[j, servo.S_THETA_M] + steps[j, 1]
            tl_n = values_6[j, servo.S_THETA_L] + steps[j, 4]
            vm_n = steps[j, 0]
            vl_n = steps[j, 3]
            inv_r_j = v4_p[j, 11]
            values_6[j, servo.S_THETA_M] = tm_n
            values_6[j, servo.S_THETA_L] = tl_n
            values_6[j, servo.S_OMEGA_M] = vm_n
            values_6[j, servo.S_OMEGA_L] = vl_n
            values_6[j, servo.S_ALPHA_L_PREV] = (vl_n - ports[j, 1]) * inv_dt
            values_6[j, servo.S_TRANSMISSION_DEFLECTION_L] = tm_n * inv_r_j - tl_n
            values_6[j, servo.S_TRANSMISSION_DEFLECTION_RATE_L] = vm_n * inv_r_j - vl_n
            values_6[j, servo.S_X_FLEX_SERIES_L] = steps[j, 8]
            values_6[j, servo.S_OMEGA_X_FLEX_SERIES_L] = steps[j, 9]
            values_6[j, servo.S_TAU_TR_MAIN_PREV_L] = steps[j, 7]
            s_end = steps[j, 6]
            if s_end != 2.0:
                values_6[j, servo.S_BACKLASH_CONTACT_SIDE] = s_end
            if s_end == 0.0 or events[j, 0] > 0.0:
                nhms_j = hms_n_6[j]
                for hi in range(nhms_j):
                    hms_z_6[j, hi] = 0.0
                values_6[j, servo.S_Q_HMS_DRIVE] = 0.0
                values_6[j, servo.S_Q_HMS_EVENT_DRIVE] = 0.0
            if s_end == 0.0:
                values_6[j, servo.S_TAU_TR_MAIN_PREV_L] = 0.0

        if snapshot_samples is not None:
            slot = k % len(snapshot_samples)
            for j in range(6):
                snapshot_samples[slot, j, 0] = ports[j, 46]
                snapshot_samples[slot, j, 1] = ports[j, 47]
                snapshot_samples[slot, j, 2] = ports[j, 44]

        for j in range(6):
            tr_add = (transmission_memory[j, 4] if has_mem else 0.0) + (hm_out[j, 0] if use_hm != 0 else 0.0)
            torque = sign[j] * (work[j, 1] + tr_add)
            current = values_6[j, servo.S_IQ_PREV]
            if k < 0:
                atq = abs(torque)
                if atq > hold_peak[j]:
                    hold_peak[j] = atq
                if k == -1:
                    hold_speed[j] = steps[j, 3]
            else:
                mean_torque[k, j] = torque
                last_torque[k, j] = sign[j] * (steps[j, 7] + tr_add)
                pk_t = 0.0
                for s_idx in range(substeps):
                    av = abs(peaks[s_idx, j] + tr_add)
                    if av > pk_t:
                        pk_t = av
                peak_torque[k, j] = pk_t
                iq_out[k, j] = current
                iq_sampled[k, j] = ports[j, 44]
                p45 = ports[j, 45]
                lim_j = limits[j]
                iq_command[k, j] = p45
                current_clipped[k, j] = abs(p45) > lim_j
                voltage_clipped[k, j] = saturated[j]
                motor_encoder[k, j] = ports[j, 46]
                load_encoder[k, j] = ports[j, 47]
                sides_out[k, j] = steps[j, 6]
                closures[k, j] = events[j, 0]
                first_closure[k, j] = events[j, 1]
                peak_offset[k, j] = events[j, 2]
            if do_res:
                spatial_vecs[7, j] = kt[j] * current - work[j, 0] - work[j, 2]
                spatial_vecs[7, 6 + j] = work[j, 1] - work[j, 3]
                spatial_vecs[6, j] = (steps[j, 0] - spatial_vecs[5, j]) * inv_dt
                spatial_vecs[6, 6 + j] = (steps[j, 3] - spatial_vecs[5, 6 + j]) * inv_dt

        if do_res:
            if has_damping:
                dfac = damping_time * inv_dt
                for i in range(fc):
                    s_v = 0.0
                    for p_idx in range(k_starts[i], k_starts[i + 1]):
                        c_idx = k_cols[p_idx]
                        s_v += k_vals[p_idx] * (flex_q[c_idx] - spatial_vecs[8, c_idx])
                    spatial_vecs[7, 12 + i] = flex_force[i] - dfac * s_v
            else:
                for i in range(fc):
                    spatial_vecs[7, 12 + i] = flex_force[i]
            for i in range(fc):
                spatial_vecs[6, 12 + i] = (flex_v[i] - spatial_vecs[5, 12 + i]) * inv_dt
            for i in range(n_tot):
                s_v = spatial_vecs[4, i] - spatial_vecs[7, i]
                for j in range(n_tot):
                    s_v += mass[i, j] * spatial_vecs[6, j]
                av = abs(s_v)
                if av > residual_max[i]:
                    residual_max[i] = av

        if adaptive_flag and sample + 1 < stop:
            refresh = sample + 1 == hold
            if not refresh:
                for j in range(6):
                    if (events[j, 0] > 0.0
                            or abs(values_6[j, servo.S_THETA_L] - ref_ax[0, j]) > guard_q
                            or abs(steps[j, 0] - ref_ax[1, j]) > guard_vm
                            or abs(steps[j, 3] - ref_ax[2, j]) > guard_vl):
                        refresh = True
                        break
            if not refresh:
                for i in range(fc):
                    if (abs(flex_q[i] - ref_fl[0, i]) > guard_flex_q
                            or abs(flex_v[i] - ref_fl[1, i]) > guard_flex_v):
                        refresh = True
                        break
            if refresh:
                return sample + 1, True

    return end_tick, end_tick == stop


def _solver_state_views(scratch):
    """Only the Newton warm start, friction cache and factor survive a spatial refresh."""
    shafts = scratch[0]
    return {
        "warm_inc": shafts[3],
        "inv_diag": shafts[11],
        "stribeck": shafts[12],
        "factor": scratch[4][1],
        "valid": scratch[13],
    }


def replay(terms, arm, bank, prehold, demand, hold, fs, substeps, stride, boundaries,
           intervals, flex_q, flex_v, flex_force, steps, work, peaks, events,
           hold_peak, hold_speed, residual_max, servo_threads=1, online=None, board_velocity_ff=None,
           checkpoint_stride_ticks=0, checkpoints=None, resume_from=None, stop_tick=None, noise_override=None,
           *, bias_extrap_alpha=None, guard_q=None, guard_vm=None, guard_vl=None,
           guard_flex_q=None, guard_flex_v=None, check_residual_all=None):
    """Record signed pre-limit demand in iq_command (port 45). The servo applies port 55.

    Checkpoints precede a spatial refresh. Resume with the same input prefix,
    timing, solver settings and any externally provided noise array.
    """
    full_total = hold + len(demand)
    save_checkpoints = checkpoint_stride_ticks > 0 and checkpoints is not None
    noise_origin = None
    hm_state = np.zeros((6, HARMONIC_MECH_STATE_DIM), dtype=np.float64)
    hm_out = np.zeros((6, 2), dtype=np.float64)
    if resume_from is not None:
        k0 = int(resume_from["k"])
        k1 = len(demand) if stop_tick is None else min(len(demand), int(stop_tick))
        if k0 < 0 or k1 <= k0:
            raise ValueError(f"Invalid causal resume window [{k0}, {k1})")
        s0, s1 = hold + k0, hold + k1
        n_seg = k1 - k0
        bank.restore_state(resume_from["bank"])
        flex_q[:] = resume_from["flex_q"]
        flex_v[:] = resume_from["flex_v"]
        hm_state[:] = resume_from["hm_state"]
        if "hold_peak" in resume_from:
            hold_peak[:] = resume_from["hold_peak"]
            hold_speed[:] = resume_from["hold_speed"]
            residual_max[:] = resume_from["residual_max"]
        if noise_override is not None:
            noise = np.ascontiguousarray(noise_override[s0:s1])
        else:
            noise_origin = resume_from.get("noise_origin")
            if noise_origin is None:
                noise_origin = np.random.default_rng(bank._seed).bit_generator.state
            bank.rng.bit_generator.state = noise_origin
            noise = bank.rng.standard_normal((full_total, 6, 2))[s0:s1]
        targets = np.zeros((n_seg, 6 if board_velocity_ff is None else 12))
        targets[:, :6] = demand[k0:k1]
        if board_velocity_ff is not None:
            targets[:, 6:] = board_velocity_ff[k0:k1]
        hold_eff = 0
        end_eff = n_seg
        k_base = k0
        s_base = s0
    else:
        k1 = len(demand) if stop_tick is None else min(len(demand), int(stop_tick))
        end_eff = hold + k1
        if noise_override is not None:
            noise = np.ascontiguousarray(noise_override[:end_eff])
        else:
            if save_checkpoints:
                noise_origin = bank.rng.bit_generator.state
            noise = bank.rng.standard_normal((full_total, 6, 2))
        targets = np.zeros((end_eff, 6 if board_velocity_ff is None else 12))
        targets[:hold, :6] = prehold
        targets[hold:, :6] = demand[:k1]
        if board_velocity_ff is not None:
            targets[hold:, 6:] = board_velocity_ff[:k1]
        hold_eff = hold
        k_base = 0
        s_base = 0
    history = tuple(boundaries[key] for key in ("q", "qd", "alpha", "vm", "flex_q", "flex_v"))
    samples = tuple(intervals[key] for key in (
        "torque", "torque_last_substep", "abs_peak_substep_torque", "iq", "iq_sampled",
        "iq_command", "current_clipped", "voltage_clipped", "motor_encoder", "load_encoder",
        "side", "first_closure_offset_s", "peak_torque_offset_s"))
    if servo_threads > 1:
        from numba import get_num_threads, set_num_threads
        previous_threads = get_num_threads()
        set_num_threads(servo_threads)
    parallel_servo = servo_threads if servo_threads > 1 else None
    first = updates = 0
    memory = bank.transmission_memory if np.any(bank.transmission_memory[:, 0]) else None
    damping_time = float(getattr(arm, "damping_time_s", 0.0))
    use_hm, hm_params = bank.harmonic_mechanics
    next_ckpt = hold_eff if save_checkpoints else -1

    use_fast = (parallel_servo is None) and (getattr(bank, "_fast_pack", None) is not None)
    use_v4_fast = (
        use_fast
        and is_v4_std_pack(bank._fast_pack)
        and 60 <= bank.ports.shape[1] < 62
    )
    if use_fast:
        fc = len(flex_q)
        n_tot = 12 + fc
        compact_scratch = make_compact_coupled_scratch(6, fc)
        k_starts, k_cols, k_vals = pack_sparse_stiffness(arm.stiffness)
        spatial_vecs = np.zeros((9, n_tot), dtype=np.float64)
        bias_prev = np.zeros(n_tot, dtype=np.float64)
        grav_prev = np.zeros(n_tot, dtype=np.float64)
        ref_ax = np.zeros((3, 6), dtype=np.float64)
        ref_fl = np.zeros((2, fc), dtype=np.float64)
        base_h = (1.0 / fs) / substeps
        extrap_alpha = (
            (ADAPTIVE_DEFAULT_BIAS_EXTRAP if stride > 1 else 0.0)
            if bias_extrap_alpha is None else float(bias_extrap_alpha)
        )
        gq = ADAPTIVE_GUARD_Q if guard_q is None else float(guard_q)
        gvm = ADAPTIVE_GUARD_VM if guard_vm is None else float(guard_vm)
        gvl = ADAPTIVE_GUARD_VL if guard_vl is None else float(guard_vl)
        gfq = ADAPTIVE_GUARD_FLEX_Q if guard_flex_q is None else float(guard_flex_q)
        gfv = ADAPTIVE_GUARD_FLEX_V if guard_flex_v is None else float(guard_flex_v)
        chk_res = (stride == 1) if check_residual_all is None else bool(check_residual_all)
        # Use the full replay clock for FOH. A relative offset of -1 is a valid interval.
        prev_spatial_tick = None
        if resume_from is not None and "solver" in resume_from:
            for name, view in _solver_state_views(compact_scratch).items():
                view[:] = resume_from["solver"][name]
        if resume_from is not None and "spatial_prev" in resume_from:
            sp_prev = resume_from["spatial_prev"]
            bias_prev[:] = sp_prev["bias_prev"]
            grav_prev[:] = sp_prev["grav_prev"]
            prev_spatial_tick = s_base + int(sp_prev["tick_offset"])
        if use_v4_fast:
            v4_p, hm_fast = _pack_v4_fast_tables(bank._fast_pack, hm_params, bank.ratios)
            fp = bank._fast_pack
            # Ensure static port columns are populated even when resuming from checkpoint
            sc0 = fp[0]
            bank.ports[:, 4] = sc0[:, 10]
            bank.ports[:, 5] = sc0[:, 11]
            bank.ports[:, 6:11] = sc0[:, 23:28]
            bank.ports[:, 11:15] = sc0[:, 46:50]
            bank.ports[:, 15:20] = sc0[:, 28:33]
            bank.ports[:, 20:24] = sc0[:, 50:54]
            bank.ports[:, 35] = sc0[:, 149]
            bank.ports[:, 38] = sc0[:, 121]
            bank.ports[:, 39] = sc0[:, 122]
            bank.ports[:, 42] = sc0[:, 6]

    try:
        while first < end_eff:
            tick = s_base + first
            if next_ckpt >= 0 and first >= next_ckpt:
                ckpt = {
                    "k": int(k_base + first - hold_eff),
                    "sample": int(tick),
                    "bank": bank.snapshot_state(),
                    "flex_q": flex_q.copy(),
                    "flex_v": flex_v.copy(),
                    "hm_state": hm_state.copy(),
                    "hold_peak": hold_peak.copy(),
                    "hold_speed": hold_speed.copy(),
                    "residual_max": residual_max.copy(),
                    "noise_origin": noise_origin,
                }
                if use_fast:
                    ckpt["solver"] = {
                        name: view.copy() for name, view in _solver_state_views(compact_scratch).items()
                    }
                if use_fast and prev_spatial_tick is not None:
                    ckpt["spatial_prev"] = {
                        "bias_prev": bias_prev.copy(),
                        "grav_prev": grav_prev.copy(),
                        "tick_offset": int(prev_spatial_tick - tick),
                    }
                checkpoints.append(ckpt)
                next_ckpt = first + checkpoint_stride_ticks
            mass, coriolis, gravity = terms(bank.beta, bank.vm, bank.vl, flex_q, flex_v)
            stop = min(first + stride, end_eff)
            if use_fast:
                spatial_vecs[0] = coriolis + gravity
                spatial_vecs[2] = gravity
                has_slope = (
                    extrap_alpha != 0.0
                    and prev_spatial_tick is not None
                    and tick > prev_spatial_tick
                    and not (prev_spatial_tick < hold <= tick)
                )
                if has_slope:
                    inv_span = 1.0 / float(tick - prev_spatial_tick)
                    spatial_vecs[1] = (spatial_vecs[0] - bias_prev) * inv_span
                    spatial_vecs[3] = (spatial_vecs[2] - grav_prev) * inv_span
                else:
                    spatial_vecs[1] = 0.0
                    spatial_vecs[3] = 0.0
                bias_prev[:] = spatial_vecs[0]
                grav_prev[:] = spatial_vecs[2]
                spatial_origin = first
                prev_spatial_tick = tick
                _condense_into_extrap(
                    mass, spatial_vecs[0], spatial_vecs[1], 12, arm.stiffness, base_h, damping_time,
                    compact_scratch[7], compact_scratch[8], compact_scratch[9], compact_scratch[10],
                    compact_scratch[2], compact_scratch[11], compact_scratch[12], has_slope,
                )
                # Truncating the output must keep the full replay's per-tick tolerance.
                adaptive_flag = stride > 1 and tick + 1 < full_total
                if adaptive_flag:
                    ref_ax[0] = bank.beta
                    ref_ax[1] = bank.vm
                    ref_ax[2] = bank.vl
                    ref_fl[0] = flex_q
                    ref_fl[1] = flex_v
                while True:
                    boundary = -1 if online is None else online.before(first, hold_eff, targets)
                    if use_v4_fast:
                        if bank._initial != 0:
                            _init_fast_servo(bank._fast_pack, bank.ports, targets, spatial_vecs, first)
                            bank._initial = 0
                        first, refresh = advance_ticks_v4_fast(
                            first, stop, hold_eff, fs, substeps, arm.sign, bank.kt,
                            bank.current_limits, targets, noise,
                            v4_p, fp[9], fp[4], fp[5], fp[6], fp[10], fp[11], fp[12], fp[13],
                            compact_scratch, bank.ports, bank.voltage_saturated, mass,
                            spatial_vecs, spatial_origin, extrap_alpha if adaptive_flag else 0.0,
                            flex_q, flex_v, arm.stiffness, k_starts, k_cols, k_vals, flex_force,
                            steps, work, peaks, events,
                            history, samples, intervals["contact_closure_count"],
                            hold_peak, hold_speed, residual_max,
                            boundary, ref_ax, ref_fl, adaptive_flag,
                            None if online is None else online.samples, memory, damping_time,
                            use_hm, hm_fast, hm_state, hm_out,
                            chk_res, gq, gvm, gvl, gfq, gfv,
                        )
                    else:
                        first, refresh = advance_ticks_fast(
                            first, stop, hold_eff, fs, substeps, arm.sign, bank.kt, bank.ratios,
                            bank.current_limits, bank._initial, targets, noise,
                            bank._fast_pack, compact_scratch, bank.ports, bank.voltage_saturated, mass,
                            spatial_vecs, spatial_origin, extrap_alpha if adaptive_flag else 0.0,
                            flex_q, flex_v, arm.stiffness, k_starts, k_cols, k_vals, flex_force,
                            steps, work, peaks, events,
                            history, samples, intervals["contact_closure_count"],
                            hold_peak, hold_speed, residual_max,
                            boundary, ref_ax, ref_fl, adaptive_flag,
                            None if online is None else online.samples, memory, damping_time,
                            use_hm, hm_params, hm_state, hm_out,
                            chk_res, gq, gvm, gvl, gfq, gfv,
                        )
                        bank._initial = 0
                    if refresh:
                        break
            else:
                adaptive_reference = None
                if online is not None and stride > 1:
                    adaptive_reference = (bank.beta.copy(), bank.vm.copy(), bank.vl.copy(),
                                          flex_q.copy(), flex_v.copy())
                while True:
                    boundary = -1 if online is None else online.before(first, hold_eff, targets)
                    first, refresh = advance_ticks(
                        first, stop, hold_eff, fs, substeps, arm.sign, bank.kt, bank.ratios,
                        bank.current_limits, bank._initial, targets, noise, bank._signals,
                        bank._arguments, bank._values, bank._hms, bank.ports, bank.voltage_saturated,
                        mass, coriolis + gravity, gravity, flex_q, flex_v, arm.stiffness, flex_force,
                        steps, work, peaks, events, history, samples, intervals["contact_closure_count"],
                        hold_peak, hold_speed, residual_max, parallel_servo, boundary,
                        adaptive_reference, None if online is None else online.samples, memory,
                        damping_time, bank.geom_o2_a, bank.geom_o2_b, bank.geom_o4_a, bank.geom_o4_b,
                        bank.geom_rel_phase, use_hm, hm_params, hm_state, hm_out,
                    )
                    bank._initial = 0
                    if refresh:
                        break
            updates += 1
    finally:
        if servo_threads > 1:
            set_num_threads(previous_threads)
    return updates

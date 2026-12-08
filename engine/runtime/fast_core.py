"""Fast-compiling modular production single-joint 20 kHz / 40 kHz Numba kernel.

Purpose:
- Execute the exact pure-mechanistic single-joint coaxial closed-loop physics (Position, Velocity,
  and Current modes; O2/O4 kinematic harmonic completion; unilateral backlash; incremental flexspline
  series mode; multi-branch HMS hysteresis; Generalized Maxwell relaxation; harmonic mechanics
  compliance & 4-quadrant mesh friction; dual-end grease rheology; iC-MU encoder filter; Q16 servo
  filters; elastic bench fixture; continuation state; all core & coax debug channels) with
  bit-identical equations to `two_inertia._joint_servo_core_numba`.
- Decomposed into four compact `@njit(cache=True, nogil=True)` functions (~100-220 lines each) with
  an O(1) debug slot table instead of a 135-branch `elif` chain, cutting cold Numba compile time
  from >120 s down to a few seconds while preserving full disk caching.

Boundary:
- Automatically dispatched by `PreparedRuntime.run()` when `coax_enabled` is active, `arm_port` is
  None, `ctrl_mode in (1, 2, 3)`, and legacy experimental flags (`order2_contact`, `order2_wg`,
  `order2_flex_mode`) are disabled. All other cases transparently use `_joint_servo_core_numba`.
"""
from __future__ import annotations

import numpy as np
from numba import njit

from .backlash_equivalent import backlash_deflection, recontact_data
from .coaxial import COAX_FIELDS, advance_coaxial
from .coupled_mechanics import stress_torque
from .friction import _stribeck_friction_nb as _stribeck
from .harmonic_mechanics import (
    HARMONIC_MECH_SCALAR_LEN,
    HARMONIC_MECH_STATE_DIM,
    step_harmonic_mechanics_axis,
)
from .ic_mu_filter import ic_mu_filt5
from .spring_speed import spring_speed_gain_nb
from . import two_inertia as _ti

EPS = _ti.EPS
CORE_LEN = len(_ti.CORE_HISTORY_FIELDS)
COAX_LEN = len(COAX_FIELDS)
I_COAX_FIRST = _ti.I_COAX_FIRST
N_DBG_FIELDS = len(_ti.DBG_FIELDS)
I_X_FLEX_L = _ti.I_X_FLEX_L
I_OMEGA_X_FLEX_L = _ti.I_OMEGA_X_FLEX_L
_spring_tau = _ti._transmission_spring_torque_nb
_spring_pot = _ti._transmission_spring_potential_nb
_sum_hd = _ti._sum_hd
_mround = _ti._matlab_round_scalar_nb
_obs_o16 = _ti._obs_menc_o16_error_nb

S_XFB0 = _ti.S_XFB0
S_XFB1 = _ti.S_XFB1
S_XOUT0 = _ti.S_XOUT0
S_XOUT1 = _ti.S_XOUT1
S_XFF0 = _ti.S_XFF0
S_XFF1 = _ti.S_XFF1
S_XPOSFF0 = _ti.S_XPOSFF0
S_XPOSFF1 = _ti.S_XPOSFF1
S_THETA_M = _ti.S_THETA_M
S_OMEGA_M = _ti.S_OMEGA_M
S_THETA_L = _ti.S_THETA_L
S_OMEGA_L = _ti.S_OMEGA_L
S_DELTA_H_PREV = _ti.S_DELTA_H_PREV
S_HMS_COORDINATE_PREV = _ti.S_HMS_COORDINATE_PREV
S_THETA_M_MEAS_PREV = _ti.S_THETA_M_MEAS_PREV
S_ENCODER_FILTER = _ti.S_ENCODER_FILTER
S_MEMORY_TWIST = _ti.S_MEMORY_TWIST
S_MEMORY_TORQUE = _ti.S_MEMORY_TORQUE
S_HARMONIC_MECH = _ti.S_HARMONIC_MECH
S_E_REP_M = _ti.S_E_REP_M
S_E_REP_L = _ti.S_E_REP_L
S_I_W = _ti.S_I_W
S_I_I = _ti.S_I_I
S_THETA_REF_PREV = _ti.S_THETA_REF_PREV
S_OMEGA_REF_PREV_FOR_DBG = _ti.S_OMEGA_REF_PREV_FOR_DBG
S_THETA_REF_FF_PREV = _ti.S_THETA_REF_FF_PREV
S_THETA_REF_FF_PREVPREV = _ti.S_THETA_REF_FF_PREVPREV
S_IQ_PREV = _ti.S_IQ_PREV
S_ALPHA_L_PREV = _ti.S_ALPHA_L_PREV
S_Q_O2_CONTACT = _ti.S_Q_O2_CONTACT
S_Q_O2_COUNT = _ti.S_Q_O2_COUNT
S_Q_HMS_DRIVE = _ti.S_Q_HMS_DRIVE
S_Q_HMS_EVENT_DRIVE = _ti.S_Q_HMS_EVENT_DRIVE
S_X_FLEX_L = _ti.S_X_FLEX_L
S_OMEGA_X_FLEX_L = _ti.S_OMEGA_X_FLEX_L
S_X_FLEX_SERIES_L = _ti.S_X_FLEX_SERIES_L
S_OMEGA_X_FLEX_SERIES_L = _ti.S_OMEGA_X_FLEX_SERIES_L
S_X_FLEX_SERIES_QS_PREV_L = _ti.S_X_FLEX_SERIES_QS_PREV_L
S_TAU_TR_MAIN_PREV_L = _ti.S_TAU_TR_MAIN_PREV_L
S_FLEX_SERIES_LOAD_ENVELOPE_NM = _ti.S_FLEX_SERIES_LOAD_ENVELOPE_NM
S_SOURCE_RECRUITMENT_Q_PREV = _ti.S_SOURCE_RECRUITMENT_Q_PREV
S_TRANSMISSION_DEFLECTION_L = _ti.S_TRANSMISSION_DEFLECTION_L
S_TRANSMISSION_DEFLECTION_RATE_L = _ti.S_TRANSMISSION_DEFLECTION_RATE_L
S_BACKLASH_GAP = _ti.S_BACKLASH_GAP
S_BACKLASH_GAP_RATE = _ti.S_BACKLASH_GAP_RATE
S_BACKLASH_CONTACT_SIDE = _ti.S_BACKLASH_CONTACT_SIDE
S_THETA_FIXTURE = _ti.S_THETA_FIXTURE
S_OMEGA_FIXTURE = _ti.S_OMEGA_FIXTURE
SI_WI = _ti.SI_WI
SI_WW = _ti.SI_WW
SI_WTH = _ti.SI_WTH
SI_SAMPLE_INDEX = _ti.SI_SAMPLE_INDEX

I_Y = _ti.I_Y
I_THETA_REF = _ti.I_THETA_REF
I_OMEGA_REF_IN = _ti.I_OMEGA_REF_IN
I_IQ_REF = _ti.I_IQ_REF
I_THETA_MEAS = _ti.I_THETA_MEAS
I_E_THETA = _ti.I_E_THETA
I_OMEGA_P = _ti.I_OMEGA_P
I_OMEGA_FF_RAW = _ti.I_OMEGA_FF_RAW
I_OMEGA_FF_F = _ti.I_OMEGA_FF_F
I_OMEGA_REF_L = _ti.I_OMEGA_REF_L
I_OMEGA_REF_M = _ti.I_OMEGA_REF_M
I_THETA_REF_FF_F = _ti.I_THETA_REF_FF_F
I_DPOS_FF = _ti.I_DPOS_FF
I_DDPOS_FF = _ti.I_DDPOS_FF
I_IQ_FF_VEL = _ti.I_IQ_FF_VEL
I_IQ_FF_ACC = _ti.I_IQ_FF_ACC
I_IQ_CMD_PRESAT = _ti.I_IQ_CMD_PRESAT
I_E_W = _ti.I_E_W
I_I_W = _ti.I_I_W
I_IQ_PI = _ti.I_IQ_PI
I_IQ_CMD_F = _ti.I_IQ_CMD_F
I_IQ_CMD = _ti.I_IQ_CMD
I_IQ_FF_O2_ACTIVE = _ti.I_IQ_FF_O2_ACTIVE
I_IQ_MEAS = _ti.I_IQ_MEAS
I_IQ_TRUE_SAMPLE = _ti.I_IQ_TRUE_SAMPLE
I_IQ_SAMPLING_ERROR = _ti.I_IQ_SAMPLING_ERROR
I_THETA_E_SAMPLE = _ti.I_THETA_E_SAMPLE
I_IQ = _ti.I_IQ
I_E_I = _ti.I_E_I
I_I_I = _ti.I_I_I
I_U_I_I = _ti.I_U_I_I
I_U_QP = _ti.I_U_QP
I_V_Q_UNSAT = _ti.I_V_Q_UNSAT
I_V_Q_SAT = _ti.I_V_Q_SAT
I_V_Q_DELAY = _ti.I_V_Q_DELAY
I_V_BEMF_TRUE = _ti.I_V_BEMF_TRUE
I_U_QP_EFF = _ti.I_U_QP_EFF
I_U_DELAY = _ti.I_U_DELAY
I_TAU_EM = _ti.I_TAU_EM
I_THETA_M = _ti.I_THETA_M
I_OMEGA_M = _ti.I_OMEGA_M
I_THETA_L = _ti.I_THETA_L
I_OMEGA_L = _ti.I_OMEGA_L
I_ALPHA_M = _ti.I_ALPHA_M
I_ALPHA_L = _ti.I_ALPHA_L
I_DELTA_H = _ti.I_DELTA_H
I_DELTA_H_DOT = _ti.I_DELTA_H_DOT
I_THETA_L_IDEAL = _ti.I_THETA_L_IDEAL
I_OMEGA_L_IDEAL = _ti.I_OMEGA_L_IDEAL
I_TAU_TB = _ti.I_TAU_TB
I_TAU_TH = _ti.I_TAU_TH
I_TAU_TR_MAIN_L = _ti.I_TAU_TR_MAIN_L
I_TAU_TR_L = _ti.I_TAU_TR_L
I_TAU_HD_PROP_L = _ti.I_TAU_HD_PROP_L
I_TAU_HD_BASE_L = _ti.I_TAU_HD_BASE_L
I_TAU_HD_RES_L = _ti.I_TAU_HD_RES_L
I_TAU_HD_PROP_M = _ti.I_TAU_HD_PROP_M
I_TAU_HD_BASE_M = _ti.I_TAU_HD_BASE_M
I_TAU_HD_RES_M = _ti.I_TAU_HD_RES_M
I_THETA_M_MEAS = _ti.I_THETA_M_MEAS
I_THETA_L_MEAS = _ti.I_THETA_L_MEAS
I_OMEGA_M_DIFF_RAW = _ti.I_OMEGA_M_DIFF_RAW
I_OMEGA_MEAS = _ti.I_OMEGA_MEAS
I_OMEGA_FB = _ti.I_OMEGA_FB
I_TAU_F_M = _ti.I_TAU_F_M
I_TAU_F_L = _ti.I_TAU_F_L
I_TAU_G_L = _ti.I_TAU_G_L
I_TAU_LOAD_L = _ti.I_TAU_LOAD_L
I_TAU_TR_M = _ti.I_TAU_TR_M
I_TAU_FM_NL = _ti.I_TAU_FM_NL
I_TAU_FL_NL = _ti.I_TAU_FL_NL
I_TAU_VM = _ti.I_TAU_VM
I_TAU_VL = _ti.I_TAU_VL
I_DOMEGA_CMD = _ti.I_DOMEGA_CMD
I_TAU_O16_LOAD_L = _ti.I_TAU_O16_LOAD_L
I_TAU_O16_LOAD_SOURCE_L = _ti.I_TAU_O16_LOAD_SOURCE_L
I_TAU_O2_CONTACT_STATE_L = _ti.I_TAU_O2_CONTACT_STATE_L
I_O2_MESH_SCALE = _ti.I_O2_MESH_SCALE
I_O2_MESH_REST_ERROR_L = _ti.I_O2_MESH_REST_ERROR_L
I_O2_MESH_POTENTIAL_J = _ti.I_O2_MESH_POTENTIAL_J
I_TAU_O2_MESH_CONFIG_M = _ti.I_TAU_O2_MESH_CONFIG_M
I_TAU_O2_MESH_LOAD_DELTA_L = _ti.I_TAU_O2_MESH_LOAD_DELTA_L
I_O2_MESH_LOSS_RATIO = _ti.I_O2_MESH_LOSS_RATIO
I_O2_MESH_NORMAL_LOAD_L = _ti.I_O2_MESH_NORMAL_LOAD_L
I_TAU_O2_MESH_LOSS_M = _ti.I_TAU_O2_MESH_LOSS_M
I_O2_MESH_DEFLECTION_RATE_L = _ti.I_O2_MESH_DEFLECTION_RATE_L
I_TAU_O2_MESH_DAMP_L = _ti.I_TAU_O2_MESH_DAMP_L
I_TAU_O2_MESH_DAMP_CONFIG_M = _ti.I_TAU_O2_MESH_DAMP_CONFIG_M
I_TAU_O2_MESH_BULK_DAMP_L = _ti.I_TAU_O2_MESH_BULK_DAMP_L
I_X_FLEX_SERIES_L = _ti.I_X_FLEX_SERIES_L
I_OMEGA_X_FLEX_SERIES_L = _ti.I_OMEGA_X_FLEX_SERIES_L
I_X0_FLEX_SERIES_L = _ti.I_X0_FLEX_SERIES_L
I_TAU_FLEX_SERIES_INTERNAL_L = _ti.I_TAU_FLEX_SERIES_INTERNAL_L
I_TAU_FLEX_SERIES_CONFIG_M = _ti.I_TAU_FLEX_SERIES_CONFIG_M
I_FLEX_SERIES_SIDE_STATE = _ti.I_FLEX_SERIES_SIDE_STATE
I_FLEX_SERIES_ALIGNMENT = _ti.I_FLEX_SERIES_ALIGNMENT
I_TAU_EXT_L = _ti.I_TAU_EXT_L
I_THETA_FIXTURE = _ti.I_THETA_FIXTURE
I_OMEGA_FIXTURE = _ti.I_OMEGA_FIXTURE
I_TAU_FIXTURE_SPRING = _ti.I_TAU_FIXTURE_SPRING
I_FORCE_FLEX_O2 = _ti.I_FORCE_FLEX_O2
I_FLEX_SOURCE_STATE_TAU = _ti.I_FLEX_SOURCE_STATE_TAU
I_FLEX_BALANCE_DRIVE = _ti.I_FLEX_BALANCE_DRIVE
I_FLEX_ACTUAL_MAIN_TORQUE = _ti.I_FLEX_ACTUAL_MAIN_TORQUE
I_BACKLASH_GAP_L = _ti.I_BACKLASH_GAP_L
I_BACKLASH_GAP_RATE_L = _ti.I_BACKLASH_GAP_RATE_L
I_BACKLASH_CONTACT_SIDE = _ti.I_BACKLASH_CONTACT_SIDE
I_BACKLASH_TRANSMITTED_TORQUE_L = _ti.I_BACKLASH_TRANSMITTED_TORQUE_L
I_BACKLASH_EVENTS = _ti.I_BACKLASH_EVENTS


@njit(cache=True, nogil=True)
def _eval_flex_series_step(
    scalars: np.ndarray,
    inc_en: bool,
    rel_phase: bool,
    env_en: bool,
    Ts: float,
    theta_m_k: float,
    theta_l_k: float,
    omega_m_k: float,
    omega_l_k: float,
    mesh_phase_k: float,
    tau_o2_contact_state_l_k: float,
    tau_tr_main_prev_l: float,
    tau_applied_l_k: float,
    tau_load_f_pre_k: float,
    x_fs_k: float,
    w_fs_k: float,
    x_fs_qs_prev_k: float,
    env_nm: float,
):
    """Evaluate order-2 flexspline series-compliance parameters and harmonic forcing."""
    fph = 2.0 * (theta_m_k - theta_l_k) if rel_phase else mesh_phase_k
    fspd = (omega_m_k - omega_l_k) if rel_phase else omega_m_k
    st_tau = tau_tr_main_prev_l if inc_en else tau_o2_contact_state_l_k

    env_q = 1.0
    if env_en:
        t_abs = abs(st_tau)
        e_tau = scalars[202] if t_abs >= env_nm else scalars[203]
        env_nm += (1.0 - np.exp(-Ts / e_tau)) * (t_abs - env_nm)
        rq = 0.5 * (1.0 + np.tanh((env_nm - scalars[200]) / scalars[201]))
        env_q = scalars[199] + (1.0 - scalars[199]) * rq

    side = np.tanh(st_tau / scalars[154])
    pw = 0.5 * (1.0 + side)
    nw = 1.0 - pw
    stiff = nw * scalars[150] + pw * scalars[152]
    damp = nw * scalars[151] + pw * scalars[153]

    nf = 1.0 + (scalars[170] - 1.0) * (1.0 - abs(side))
    stiff *= nf
    damp *= np.sqrt(nf)

    ff = 1.0 + scalars[171] * np.exp(-((abs(st_tau) / scalars[172]) ** 2))
    stiff *= ff * ff
    damp *= ff

    s_sin = nw * scalars[155] + pw * scalars[157]
    s_cos = nw * scalars[156] + pw * scalars[158]
    f_sin = nw * scalars[160] + pw * scalars[162]
    f_cos = nw * scalars[161] + pw * scalars[163]

    ds = np.tanh(omega_l_k / scalars[169])
    f_sin += ds * (nw * scalars[164] + pw * scalars[166])
    f_cos += ds * (nw * scalars[165] + pw * scalars[167])

    lt = 0.5 * (1.0 + np.tanh((abs(st_tau) - scalars[175]) / scalars[176]))
    ls = (nw * scalars[177] + pw * scalars[179]) + ds * (nw * scalars[181] + pw * scalars[183])
    lc = (nw * scalars[178] + pw * scalars[180]) + ds * (nw * scalars[182] + pw * scalars[184])
    if env_en:
        f_sin = (1.0 - env_q) * scalars[204] + env_q * f_sin + lt * ls
        f_cos = (1.0 - env_q) * scalars[205] + env_q * f_cos + lt * lc
    else:
        f_sin += lt * ls
        f_cos += lt * lc

    align = scalars[168] + (1.0 - scalars[168]) * (abs(np.sin(theta_l_k)) ** scalars[159])
    tabs = abs(st_tau)
    ov = tabs - scalars[174]
    etau = (scalars[174] + ov / (1.0 + ov / scalars[173])) if ov > 0.0 else tabs
    sc = etau * align

    sp = np.sin(fph)
    cp = np.cos(fph)
    x0 = sc * (s_sin * sp + s_cos * cp)
    dx0 = 2.0 * sc * (s_sin * cp - s_cos * sp)
    x0d = dx0 * fspd

    x_qs = 0.0
    fd = 0.0
    dfd = 0.0
    if inc_en:
        x_qs = (tau_applied_l_k + tau_load_f_pre_k) / stiff
        x0d = (x_qs - x_fs_qs_prev_k) / Ts
        fd = sc * (f_sin * sp + f_cos * cp)
        dfd = 2.0 * sc * (f_sin * cp - f_cos * sp)
        x0 = x_qs

    return env_nm, st_tau, side, align, stiff, damp, x0, dx0, x0d, x_qs, fd, dfd


@njit(cache=True, nogil=True)
def _eval_transmission_step(
    scalars: np.ndarray,
    flags: np.ndarray,
    hms_j: np.ndarray,
    hms_W: np.ndarray,
    z_hms: np.ndarray,
    hd_l_orders: np.ndarray,
    hd_l_ratios: np.ndarray,
    hd_l_phases: np.ndarray,
    hd_l_base_orders: np.ndarray,
    hd_l_base_amps: np.ndarray,
    hd_l_base_phases: np.ndarray,
    hd_m_orders: np.ndarray,
    hd_m_ratios: np.ndarray,
    hd_m_phases: np.ndarray,
    hd_m_base_orders: np.ndarray,
    hd_m_base_amps: np.ndarray,
    hd_m_base_phases: np.ndarray,
    o4_sin: float,
    o4_cos: float,
    mesh_g_w: float,
    backlash_enabled: bool,
    backlash_half_gap: float,
    theta_m_k: float,
    omega_m_k: float,
    theta_l_k: float,
    omega_l_k: float,
    spring_speed_gain_k: float,
    x_fs_k: float,
    w_fs_k: float,
    x_fs_qs_prev_k: float,
    env_nm: float,
    tau_tr_main_prev_l: float,
    hms_coord_prev: float,
    tau_g_l_k: float,
    tau_applied_l_k: float,
    tau_load_f_pre_k: float,
    backlash_gap: float,
    backlash_gap_rate: float,
    has_extra: bool,
    dbg_slot: np.ndarray,
    out_buf: np.ndarray,
):
    """Evaluate all transmission constitutive torques (O2/O4, flex-series, backlash, spring, HMS, hd, o16)."""
    Ts = scalars[0]
    Nkin = scalars[6]
    o2m_en = flags[20] != 0
    o2m_local_hms = flags[22] != 0
    o2m_bb_rest = flags[23] != 0
    fs_en = flags[28] != 0
    fs_inc = flags[29] != 0
    fs_rel_ph = flags[30] != 0
    o2m_rel_ph = flags[31] != 0
    spring_model = flags[32]
    fs_env_en = flags[33] != 0
    hms_en = flags[34] != 0
    hd_en = flags[2] != 0
    hd_prop = flags[3] != 0
    load_o16_en = flags[14] != 0

    delta_h_k = theta_m_k / Nkin - theta_l_k
    delta_h_dot_k = omega_m_k / Nkin - omega_l_k
    contact_delta_k = delta_h_k
    backlash_side = 2.0
    if backlash_enabled and not (o2m_en and o2m_bb_rest):
        delta_h_k, delta_h_dot_k, backlash_gap, backlash_gap_rate, backlash_side = backlash_deflection(
            delta_h_k, delta_h_dot_k, backlash_half_gap
        )

    tau_o2_state = tau_tr_main_prev_l
    o2m_scale = 1.0
    o2m_rest = 0.0
    o2m_pot = 0.0
    tau_o2m_cfg_m = 0.0
    tau_o2m_cfg_l = 0.0
    tau_o2_hms_cfg_m = 0.0
    tau_o2m_load_delta = 0.0
    o2m_loss_ratio = 0.0
    o2m_normal_load = 0.0
    tau_o2m_loss_m = 0.0
    o2m_defl_rate = 0.0
    mesh_defl = delta_h_k
    dmesh_rest_dm = 0.0
    tau_o2m_damp_l = 0.0
    tau_o2m_damp_cfg_m = 0.0
    tau_o2m_damp_cfg_l = 0.0
    tau_o2m_bulk_l = 0.0
    a_m = 1.0 / Nkin
    a_l = -1.0

    fs_state_tau = 0.0
    fs_side = 0.0
    fs_align = 0.0
    fs_stiff = 0.0
    fs_damp = 0.0
    x0_fs = 0.0
    dx0_fs_dm = 0.0
    x0dot_fs = 0.0
    x_fs_qs = 0.0
    fs_force_drive = 0.0
    d_fs_force_dm = 0.0
    tau_fs_int = 0.0
    tau_fs_cfg_m = 0.0

    if o2m_en:
        mesh_ph = 2.0 * (theta_m_k - theta_l_k) if o2m_rel_ph else (2.0 * theta_m_k)
        mesh_kph = mesh_ph + scalars[116]
        mesh_spd = (omega_m_k - omega_l_k) if o2m_rel_ph else omega_m_k
        ml_abs = abs(tau_o2_state + (mesh_g_w - 1.0) * tau_g_l_k)
        rest_ph = scalars[114]
        if scalars[221] != 0.0 or scalars[222] != 0.0:
            amp_sl = scalars[221] if mesh_spd > 0.0 else scalars[222]
            rest_ph += amp_sl * (np.tanh(mesh_spd / scalars[223]) ** 2)
        mr_sin = scalars[113] * np.cos(rest_ph) + ml_abs * scalars[144]
        mr_cos = scalars[113] * np.sin(rest_ph) + ml_abs * scalars[145]
        s_mp = np.sin(mesh_ph)
        c_mp = np.cos(mesh_ph)
        o2m_rest = mr_sin * s_mp + mr_cos * c_mp
        dmesh_rest_dm = 2.0 * (mr_sin * c_mp - mr_cos * s_mp)
        if o4_sin != 0.0 or o4_cos != 0.0:
            o4_ph = 2.0 * mesh_ph
            s_o4 = np.sin(o4_ph)
            c_o4 = np.cos(o4_ph)
            o2m_rest += o4_sin * s_o4 + o4_cos * c_o4
            dmesh_rest_dm += 4.0 * (o4_sin * c_o4 - o4_cos * s_o4)
        a_m = 1.0 / Nkin - dmesh_rest_dm
        if o2m_rel_ph:
            a_l = -1.0 + dmesh_rest_dm

        if fs_en:
            (
                env_nm, fs_state_tau, fs_side, fs_align, fs_stiff, fs_damp,
                x0_fs, dx0_fs_dm, x0dot_fs, x_fs_qs, fs_force_drive, d_fs_force_dm,
            ) = _eval_flex_series_step(
                scalars, fs_inc, fs_rel_ph, fs_env_en, Ts,
                theta_m_k, theta_l_k, omega_m_k, omega_l_k, mesh_ph,
                tau_o2_state, tau_tr_main_prev_l, tau_applied_l_k, tau_load_f_pre_k,
                x_fs_k, w_fs_k, x_fs_qs_prev_k, env_nm,
            )

        o2m_scale = 1.0 + scalars[115] * np.sin(mesh_kph)
        dk_dm = 2.0 * scalars[115] * np.cos(mesh_kph)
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
            mesh_defl -= x_fs_k
            o2m_defl_rate -= w_fs_k
        bb_defl = mesh_defl if o2m_bb_rest else (delta_h_k - x_fs_k)

        base_tau = spring_speed_gain_k * _spring_tau(
            bb_defl, spring_model, scalars[20], scalars[21], scalars[22],
            scalars[189], scalars[190], scalars[191], scalars[192],
            scalars[193], scalars[194], scalars[215], scalars[216], scalars[217], scalars[218],
        )
        base_pot = spring_speed_gain_k * _spring_pot(
            bb_defl, spring_model, scalars[20], scalars[21], scalars[22],
            scalars[189], scalars[190], scalars[191], scalars[192],
            scalars[193], scalars[194], scalars[215], scalars[216], scalars[217], scalars[218],
        )
        tau_tb_k = o2m_scale * base_tau
        o2m_pot = o2m_scale * base_pot
        tau_o2m_cfg_m = dk_dm * base_pot
        if o2m_bb_rest:
            tau_o2m_cfg_m -= tau_tb_k * dmesh_rest_dm
        if has_extra:
            tau_o2m_load_delta = tau_tb_k - spring_speed_gain_k * _spring_tau(
                delta_h_k, spring_model, scalars[20], scalars[21], scalars[22],
                scalars[189], scalars[190], scalars[191], scalars[192],
                scalars[193], scalars[194], scalars[215], scalars[216], scalars[217], scalars[218],
            )
        if fs_en:
            if fs_inc:
                tau_fs_int = fs_stiff * x_fs_k + fs_damp * w_fs_k
                tau_fs_cfg_m = -x_fs_k * d_fs_force_dm
                o2m_pot += 0.5 * fs_stiff * (x_fs_k ** 2) - fs_force_drive * x_fs_k
            else:
                tau_fs_int = fs_stiff * (x_fs_k - x0_fs) + fs_damp * (w_fs_k - x0dot_fs)
                tau_fs_cfg_m = -tau_fs_int * dx0_fs_dm
                o2m_pot += 0.5 * fs_stiff * (x_fs_k - x0_fs) ** 2
            tau_o2m_cfg_m += tau_fs_cfg_m
        if scalars[121] > 0.0:
            tau_o2m_damp_l = scalars[121] * o2m_defl_rate
            tau_o2m_damp_cfg_m = -tau_o2m_damp_l * dmesh_rest_dm
        if scalars[122] > 0.0:
            tau_o2m_bulk_l = scalars[122] * delta_h_dot_k
    else:
        tau_tb_k = spring_speed_gain_k * _spring_tau(
            delta_h_k, spring_model, scalars[20], scalars[21], scalars[22],
            scalars[189], scalars[190], scalars[191], scalars[192],
            scalars[193], scalars[194], scalars[215], scalars[216], scalars[217], scalars[218],
        )

    hms_coord = mesh_defl if o2m_local_hms else (delta_h_k - x_fs_k)
    tau_th_k = 0.0
    q_hms_drive = 0.0
    q_hms_ev = 0.0
    if hms_en:
        dhms = hms_coord - hms_coord_prev
        Nhms = hms_j.size
        ev_sum = 0.0
        drv_sum = 0.0
        drv_cnt = 0
        for i in range(Nhms):
            zi = z_hms[i] + hms_j[i] * dhms
            wi_lim = hms_W[i]
            if zi > wi_lim:
                zi = wi_lim
                ev_sum += 1.0
            elif zi < -wi_lim:
                zi = -wi_lim
                ev_sum += 1.0
            z_hms[i] = zi
            tau_th_k += zi
            if wi_lim > EPS:
                fi = abs(zi) / wi_lim
                drv_sum += 1.0 if fi > 1.0 else fi
                drv_cnt += 1
        if o2m_local_hms:
            tau_o2_hms_cfg_m = -tau_th_k * dmesh_rest_dm
        q_hms_drive = (drv_sum / drv_cnt) if drv_cnt > 0 else 0.0
        q_hms_ev = (ev_sum / Nhms) if Nhms > 0 else 0.0

    if o2m_rel_ph:
        tau_o2m_cfg_l = tau_o2m_cfg_m
        tau_o2m_damp_cfg_l = tau_o2m_damp_cfg_m

    tau_tr_main = tau_tb_k + tau_th_k + tau_o2m_damp_l + tau_o2m_bulk_l + tau_o2m_cfg_l + tau_o2m_damp_cfg_l
    if o2m_en and scalars[117] > 0.0:
        o2m_loss_ratio = scalars[117] + scalars[118] * np.sin(2.0 * theta_m_k + scalars[119])
        o2m_normal_load = np.sqrt(tau_tr_main * tau_tr_main + scalars[120] * scalars[120])
        ds_m = 1.0 if omega_m_k > EPS else (-1.0 if omega_m_k < -EPS else 0.0)
        tau_o2m_loss_m = ds_m * o2m_loss_ratio * o2m_normal_load / Nkin

    tau_hd_prop_l = 0.0
    tau_hd_base_l = 0.0
    tau_hd_prop_m = 0.0
    tau_hd_base_m = 0.0
    if hd_en:
        th_hl = theta_l_k if flags[10] == 1 else (delta_h_k if flags[10] == 2 else theta_m_k)
        th_hbl = theta_l_k if flags[11] == 1 else (delta_h_k if flags[11] == 2 else theta_m_k)
        th_hm = theta_l_k if flags[12] == 1 else (delta_h_k if flags[12] == 2 else theta_m_k)
        th_hbm = theta_l_k if flags[13] == 1 else (delta_h_k if flags[13] == 2 else theta_m_k)
        if hd_prop and hd_l_orders.size > 0:
            tau_hd_prop_l = abs(tau_tr_main) * _sum_hd(hd_l_orders, hd_l_ratios, hd_l_phases, th_hl)
        if hd_l_base_orders.size > 0:
            tau_hd_base_l = _sum_hd(hd_l_base_orders, hd_l_base_amps, hd_l_base_phases, th_hbl)
        if hd_prop and hd_m_orders.size > 0:
            tau_hd_prop_m = abs(tau_tr_main / Nkin) * _sum_hd(hd_m_orders, hd_m_ratios, hd_m_phases, th_hm)
        if hd_m_base_orders.size > 0:
            tau_hd_base_m = _sum_hd(hd_m_base_orders, hd_m_base_amps, hd_m_base_phases, th_hbm)

    tau_hd_res_l = tau_hd_prop_l + tau_hd_base_l
    tau_hd_res_m = tau_hd_prop_m + tau_hd_base_m
    tau_tr_l_k = tau_tr_main + tau_hd_res_l
    m_cfg_fac = (1.0 - 1.0 / Nkin) if o2m_rel_ph else 1.0
    tau_tr_m_k = (
        tau_tr_main / Nkin + tau_hd_res_m + m_cfg_fac * tau_o2m_cfg_m
        + tau_o2_hms_cfg_m + m_cfg_fac * tau_o2m_damp_cfg_m + tau_o2m_loss_m
    )

    tau_o16_src = 0.0
    tau_o16_l = 0.0
    if load_o16_en:
        tau_o16_src = abs(tau_g_l_k) if flags[16] == 1 else (abs(tau_load_f_pre_k) if flags[16] == 2 else abs(tau_applied_l_k + tau_load_f_pre_k))
        th_o16 = theta_l_k if flags[15] == 1 else (delta_h_k if flags[15] == 2 else theta_m_k)
        tau_o16_l = tau_o16_src * scalars[63] * np.sin(16.0 * th_o16 + scalars[64])

    if backlash_enabled and backlash_side == 0.0:
        tau_tb_k = 0.0
        tau_th_k = 0.0
        tau_tr_l_k = 0.0
        tau_tr_m_k = 0.0
        tau_tr_main = 0.0
        tau_o2m_damp_l = 0.0
        tau_o2m_bulk_l = 0.0
        tau_o2m_damp_cfg_m = 0.0
        tau_o2m_cfg_m = 0.0
        tau_o2_hms_cfg_m = 0.0
        fs_force_drive = 0.0
        z_hms[:] = 0.0
        q_hms_drive = 0.0
        q_hms_ev = 0.0

    if has_extra:
        dbg_slot[I_TAU_TB] = tau_tb_k
        dbg_slot[I_TAU_TH] = tau_th_k
        dbg_slot[I_TAU_TR_MAIN_L] = tau_tr_main
        dbg_slot[I_TAU_HD_PROP_L] = tau_hd_prop_l
        dbg_slot[I_TAU_HD_BASE_L] = tau_hd_base_l
        dbg_slot[I_TAU_HD_RES_L] = tau_hd_res_l
        dbg_slot[I_TAU_HD_PROP_M] = tau_hd_prop_m
        dbg_slot[I_TAU_HD_BASE_M] = tau_hd_base_m
        dbg_slot[I_TAU_HD_RES_M] = tau_hd_res_m
        dbg_slot[I_TAU_O16_LOAD_L] = tau_o16_l
        dbg_slot[I_TAU_O16_LOAD_SOURCE_L] = tau_o16_src
        dbg_slot[I_TAU_O2_CONTACT_STATE_L] = tau_o2_state
        dbg_slot[I_O2_MESH_SCALE] = o2m_scale
        dbg_slot[I_O2_MESH_REST_ERROR_L] = o2m_rest
        dbg_slot[I_O2_MESH_POTENTIAL_J] = o2m_pot
        dbg_slot[I_TAU_O2_MESH_CONFIG_M] = tau_o2m_cfg_m
        dbg_slot[I_TAU_O2_MESH_LOAD_DELTA_L] = tau_o2m_load_delta
        dbg_slot[I_O2_MESH_LOSS_RATIO] = o2m_loss_ratio
        dbg_slot[I_O2_MESH_NORMAL_LOAD_L] = o2m_normal_load
        dbg_slot[I_TAU_O2_MESH_LOSS_M] = tau_o2m_loss_m
        dbg_slot[I_O2_MESH_DEFLECTION_RATE_L] = o2m_defl_rate
        dbg_slot[I_TAU_O2_MESH_DAMP_L] = tau_o2m_damp_l
        dbg_slot[I_TAU_O2_MESH_DAMP_CONFIG_M] = tau_o2m_damp_cfg_m
        dbg_slot[I_TAU_O2_MESH_BULK_DAMP_L] = tau_o2m_bulk_l
        dbg_slot[I_X_FLEX_SERIES_L] = x_fs_k
        dbg_slot[I_OMEGA_X_FLEX_SERIES_L] = w_fs_k
        dbg_slot[I_X0_FLEX_SERIES_L] = x0_fs
        dbg_slot[I_TAU_FLEX_SERIES_INTERNAL_L] = tau_fs_int
        dbg_slot[I_TAU_FLEX_SERIES_CONFIG_M] = tau_fs_cfg_m
        dbg_slot[I_FLEX_SERIES_SIDE_STATE] = fs_side
        dbg_slot[I_FLEX_SERIES_ALIGNMENT] = fs_align
        dbg_slot[I_FORCE_FLEX_O2] = fs_force_drive
        dbg_slot[I_FLEX_SOURCE_STATE_TAU] = fs_state_tau

    out_buf[0] = tau_tr_l_k
    out_buf[1] = tau_tr_m_k
    out_buf[2] = tau_tr_main
    out_buf[3] = tau_tb_k
    out_buf[4] = tau_th_k
    out_buf[5] = tau_o2m_cfg_m
    out_buf[6] = tau_o2m_cfg_l
    out_buf[7] = o2m_defl_rate
    out_buf[8] = a_m
    out_buf[9] = a_l
    out_buf[10] = o2m_scale
    out_buf[11] = contact_delta_k
    out_buf[12] = backlash_side
    out_buf[13] = backlash_gap
    out_buf[14] = backlash_gap_rate
    out_buf[15] = hms_coord
    out_buf[16] = q_hms_drive
    out_buf[17] = q_hms_ev
    out_buf[18] = tau_o16_l
    out_buf[19] = env_nm
    out_buf[20] = fs_stiff
    out_buf[21] = fs_damp
    out_buf[22] = fs_force_drive
    out_buf[23] = x_fs_qs


@njit(cache=True, nogil=True)
def _eval_servo_step(
    scalars: np.ndarray,
    flags: np.ndarray,
    curr_samp: np.ndarray,
    o2ff_coeff: np.ndarray,
    o2ff_en: int,
    o2ff_max: float,
    o2ff_fade: int,
    Afb: np.ndarray, Bfb: np.ndarray, Cfb: np.ndarray, Dfb: float,
    Aout: np.ndarray, Bout: np.ndarray, Cout: np.ndarray, Dout: float,
    Aff: np.ndarray, Bff: np.ndarray, Cff: np.ndarray, Dff: float,
    Aposff: np.ndarray, Bposff: np.ndarray, Cposff: np.ndarray, Dposff: float,
    buf_i: np.ndarray, buf_w: np.ndarray, buf_th: np.ndarray,
    sample_index: int,
    theta_m_k: float, omega_m_k: float, theta_l_k: float,
    tau_load_o16: float,
    theta_ref_k: float, omega_ref_k: float, iq_ref_k: float, iq_ff_k: float,
    noise_m_k: float, noise_l_k: float,
    sqrt_rep_m: float, sqrt_rep_l: float,
    sv: np.ndarray,
    si: np.ndarray,
    has_extra: bool,
    dbg_slot: np.ndarray,
):
    """Advance sensor noise/filters, 3-loop PID servo, voltage saturation, and RL current state."""
    Ts = scalars[0]
    Kp_i, Ki_i, Kp_w, Ki_w, Kp_theta = scalars[1], scalars[2], scalars[3], scalars[4], scalars[5]
    Nkin, pole_pairs, psi_f, Vmax, tol = scalars[6], scalars[13], scalars[14], scalars[15], scalars[16]
    uImax, iWmax, IqMax = scalars[17], scalars[18], scalars[19]
    ctrl_mode = flags[0]
    ffcur_en = flags[1] != 0
    nd_i, nd_w, nd_th = flags[4], flags[5], flags[6]

    e_rep_m = scalars[41] * sv[0] + sqrt_rep_m * noise_m_k
    if e_rep_m > scalars[39]:
        e_rep_m = scalars[39]
    elif e_rep_m < -scalars[39]:
        e_rep_m = -scalars[39]
    e_rep_l = scalars[42] * sv[1] + sqrt_rep_l * noise_l_k
    if e_rep_l > scalars[40]:
        e_rep_l = scalars[40]
    elif e_rep_l < -scalars[40]:
        e_rep_l = -scalars[40]
    sv[0] = e_rep_m
    sv[1] = e_rep_l

    m_in = theta_m_k + e_rep_m
    if flags[8] != 0:
        m_in += scalars[54] * np.sin(theta_m_k) + scalars[55] * np.cos(theta_m_k)
    if flags[24] != 0:
        m_in += scalars[128] * np.sin(2.0 * theta_m_k) + scalars[129] * np.cos(2.0 * theta_m_k)
    if flags[9] != 0:
        m_in += _obs_o16(
            theta_m_k, theta_l_k, omega_m_k, Nkin, scalars[38],
            scalars[56], scalars[57], scalars[58], scalars[59], scalars[60],
            scalars[61], scalars[62], tau_load_o16,
            scalars[185], scalars[186], scalars[187], scalars[188],
        )
    l_in = theta_l_k + e_rep_l
    if scalars[219] != 0.0 or scalars[220] != 0.0:
        l_in += scalars[219] * np.sin(theta_l_k) + scalars[220] * np.cos(theta_l_k)
    if flags[35]:
        m_flt = ic_mu_filt5(m_in, sv[2], sv[3], Ts, flags[35])
        l_flt = ic_mu_filt5(l_in, sv[4], sv[5], Ts, flags[36])
    else:
        m_flt = m_in
        l_flt = l_in
    sv[2], sv[3], sv[4], sv[5] = m_in, m_flt, l_in, l_flt
    th_m_meas = _mround(m_flt / scalars[37]) * scalars[37]
    th_l_meas = _mround(l_flt / scalars[38]) * scalars[38]

    if nd_th > 0:
        wth = si[2]
        buf_th[wth] = th_l_meas
        rr = wth + 1
        if rr >= nd_th + 1:
            rr = 0
        th_meas = buf_th[rr]
        si[2] = rr
    else:
        th_meas = th_l_meas

    wm_raw = 0.0 if sample_index == 0 else (th_m_meas - sv[6]) / Ts
    sv[6] = th_m_meas

    if nd_w > 0:
        ww = si[1]
        buf_w[ww] = wm_raw
        rr = ww + 1
        if rr >= nd_w + 1:
            rr = 0
        w_meas = buf_w[rr]
        si[1] = rr
    else:
        w_meas = wm_raw

    xfb0, xfb1 = sv[7], sv[8]
    w_fb = Cfb[0] * xfb0 + Cfb[1] * xfb1 + Dfb * w_meas + scalars[33]
    sv[7] = Afb[0, 0] * xfb0 + Afb[0, 1] * xfb1 + Bfb[0] * w_meas
    sv[8] = Afb[1, 0] * xfb0 + Afb[1, 1] * xfb1 + Bfb[1] * w_meas

    e_th = 0.0
    w_p = 0.0
    w_ff_raw = 0.0
    w_ff_f = 0.0
    w_ref_l = 0.0
    w_ref_m = 0.0
    if ctrl_mode == 1:
        e_th = theta_ref_k - th_meas
        w_p = Kp_theta * e_th
        w_ff_raw = 0.0 if sample_index == 0 else (theta_ref_k - sv[15]) / Ts
        sv[15] = theta_ref_k
        xff0, xff1 = sv[11], sv[12]
        w_ff_f = Cff[0] * xff0 + Cff[1] * xff1 + Dff * w_ff_raw
        sv[11] = Aff[0, 0] * xff0 + Aff[0, 1] * xff1 + Bff[0] * w_ff_raw
        sv[12] = Aff[1, 0] * xff0 + Aff[1, 1] * xff1 + Bff[1] * w_ff_raw
        w_ref_l = w_p + scalars[34] * w_ff_f + omega_ref_k
        w_ref_m = Nkin * w_ref_l
    elif ctrl_mode == 2:
        w_ref_l = omega_ref_k
        w_ref_m = Nkin * w_ref_l

    iq_o2 = 0.0
    if (ctrl_mode == 1 or ctrl_mode == 2) and o2ff_en != 0:
        pe = 2.0 * theta_m_k
        pr = 2.0 * (theta_m_k - theta_l_k)
        iq_o2 = o2ff_coeff[0] * np.sin(pe) + o2ff_coeff[1] * np.cos(pe) + o2ff_coeff[2] * np.sin(pr) + o2ff_coeff[3] * np.cos(pr)
        if o2ff_fade > 0 and sample_index < o2ff_fade:
            fd = float(sample_index) / float(o2ff_fade)
            iq_o2 *= fd * fd * (3.0 - 2.0 * fd)
        if iq_o2 > o2ff_max:
            iq_o2 = o2ff_max
        elif iq_o2 < -o2ff_max:
            iq_o2 = -o2ff_max

    e_w = 0.0
    iq_pi = 0.0
    iq_cmd_f = 0.0
    th_ff_f = 0.0
    dpos_ff = 0.0
    ddpos_ff = 0.0
    iq_ff_v = 0.0
    iq_ff_a = 0.0
    if ctrl_mode == 1 or ctrl_mode == 2:
        e_w = w_ref_m - w_fb
        I_w = sv[16]
        if Ki_w != 0.0:
            I_w += e_w * Ki_w * Ts * Kp_w
            if np.isfinite(iWmax):
                if I_w > iWmax:
                    I_w = iWmax
                elif I_w < -iWmax:
                    I_w = -iWmax
        else:
            I_w = 0.0
        sv[16] = I_w
        iq_pi = I_w + e_w * Kp_w
        xo0, xo1 = sv[9], sv[10]
        iq_cmd_f = Cout[0] * xo0 + Cout[1] * xo1 + Dout * iq_pi
        sv[9] = Aout[0, 0] * xo0 + Aout[0, 1] * xo1 + Bout[0] * iq_pi
        sv[10] = Aout[1, 0] * xo0 + Aout[1, 1] * xo1 + Bout[1] * iq_pi
        if ctrl_mode == 1 and ffcur_en:
            xp0, xp1 = sv[13], sv[14]
            th_ff_f = Cposff[0] * xp0 + Cposff[1] * xp1 + Dposff * theta_ref_k
            sv[13] = Aposff[0, 0] * xp0 + Aposff[0, 1] * xp1 + Bposff[0] * theta_ref_k
            sv[14] = Aposff[1, 0] * xp0 + Aposff[1, 1] * xp1 + Bposff[1] * theta_ref_k
            dpos_ff = th_ff_f - sv[18]
            ddpos_ff = th_ff_f - 2.0 * sv[18] + sv[19]
            iq_ff_v = scalars[44] * dpos_ff
            iq_ff_a = scalars[45] * ddpos_ff
            sv[19] = sv[18]
            sv[18] = th_ff_f
        iq_pre = iq_cmd_f + iq_ff_v + iq_ff_a + iq_ff_k + iq_o2
        iq_cmd = iq_pre
        if np.isfinite(IqMax):
            if iq_cmd > IqMax:
                iq_cmd = IqMax
            elif iq_cmd < -IqMax:
                iq_cmd = -IqMax
    else:
        sv[16] = 0.0
        iq_pre = iq_ref_k + iq_ff_k
        iq_cmd = iq_pre

    iq_true = sv[20]
    th_e = pole_pairs * theta_m_k + curr_samp[3]
    iq_serr = (curr_samp[1] * np.sin(th_e) + curr_samp[2] * np.cos(th_e)) if curr_samp[0] != 0.0 else 0.0
    iq_meas = iq_true + iq_serr
    e_i = iq_cmd - iq_meas
    I_i = sv[17]
    if Ki_i != 0.0:
        I_i += e_i * Ki_i
        if np.isfinite(uImax):
            Iimax = uImax / (Kp_i if Kp_i > EPS else EPS)
            if I_i > Iimax:
                I_i = Iimax
            elif I_i < -Iimax:
                I_i = -Iimax
    else:
        I_i = 0.0
    sv[17] = I_i

    u_qp = (I_i + e_i) * Kp_i
    v_sat = Vmax if u_qp > Vmax else (-Vmax if u_qp < -Vmax else u_qp)
    is_vsat_k = abs(u_qp - v_sat) > tol

    if nd_i > 0:
        wi = si[0]
        buf_i[wi] = v_sat
        rr = wi + 1
        if rr >= nd_i + 1:
            rr = 0
        v_del = buf_i[rr]
        si[0] = rr
    else:
        v_del = v_sat

    v_bemf = pole_pairs * omega_m_k * psi_f
    u_eff = v_del - v_bemf
    iq_k = scalars[35] * iq_true + scalars[36] * u_eff
    sv[20] = iq_k
    dw_cmd = 0.0 if sample_index == 0 else (w_ref_m - sv[21])
    sv[21] = w_ref_m

    if has_extra:
        dbg_slot[I_THETA_MEAS] = th_meas
        dbg_slot[I_E_THETA] = e_th
        dbg_slot[I_OMEGA_P] = w_p
        dbg_slot[I_OMEGA_FF_RAW] = w_ff_raw
        dbg_slot[I_OMEGA_FF_F] = w_ff_f
        dbg_slot[I_OMEGA_REF_L] = w_ref_l
        dbg_slot[I_OMEGA_REF_M] = w_ref_m
        dbg_slot[I_THETA_REF_FF_F] = th_ff_f
        dbg_slot[I_DPOS_FF] = dpos_ff
        dbg_slot[I_DDPOS_FF] = ddpos_ff
        dbg_slot[I_IQ_FF_VEL] = iq_ff_v
        dbg_slot[I_IQ_FF_ACC] = iq_ff_a
        dbg_slot[I_IQ_CMD_PRESAT] = iq_pre
        dbg_slot[I_E_W] = e_w
        dbg_slot[I_I_W] = sv[16]
        dbg_slot[I_IQ_PI] = iq_pi
        dbg_slot[I_IQ_CMD_F] = iq_cmd_f
        dbg_slot[I_IQ_CMD] = iq_cmd
        dbg_slot[I_IQ_FF_O2_ACTIVE] = iq_o2
        dbg_slot[I_IQ_MEAS] = iq_meas
        dbg_slot[I_IQ_TRUE_SAMPLE] = iq_true
        dbg_slot[I_IQ_SAMPLING_ERROR] = iq_serr
        dbg_slot[I_THETA_E_SAMPLE] = th_e
        dbg_slot[I_IQ] = iq_k
        dbg_slot[I_E_I] = e_i
        dbg_slot[I_I_I] = I_i
        dbg_slot[I_U_I_I] = Kp_i * I_i
        dbg_slot[I_U_QP] = u_qp
        dbg_slot[I_V_Q_UNSAT] = u_qp
        dbg_slot[I_V_Q_SAT] = v_sat
        dbg_slot[I_V_Q_DELAY] = v_del
        dbg_slot[I_V_BEMF_TRUE] = v_bemf
        dbg_slot[I_U_QP_EFF] = u_eff
        dbg_slot[I_U_DELAY] = u_eff
        dbg_slot[I_THETA_M_MEAS] = th_m_meas
        dbg_slot[I_THETA_L_MEAS] = th_l_meas
        dbg_slot[I_OMEGA_M_DIFF_RAW] = wm_raw
        dbg_slot[I_OMEGA_MEAS] = w_meas
        dbg_slot[I_OMEGA_FB] = w_fb
        dbg_slot[I_DOMEGA_CMD] = dw_cmd

    return iq_k, is_vsat_k


@njit(cache=True, nogil=True)
def _joint_servo_core_prod_numba(
    theta_ref: np.ndarray,
    omega_ref: np.ndarray,
    iq_ref: np.ndarray,
    iq_ff_target: np.ndarray,
    tau_ext_l: np.ndarray,
    o2ff_coefficients_A: np.ndarray,
    o2ff_enable: int,
    o2ff_max_A: float,
    o2ff_fade_samples: int,
    hms_j: np.ndarray,
    hms_W: np.ndarray,
    hd_l_orders: np.ndarray,
    hd_l_ratios: np.ndarray,
    hd_l_phases: np.ndarray,
    hd_l_base_orders: np.ndarray,
    hd_l_base_amps: np.ndarray,
    hd_l_base_phases: np.ndarray,
    hd_m_orders: np.ndarray,
    hd_m_ratios: np.ndarray,
    hd_m_phases: np.ndarray,
    hd_m_base_orders: np.ndarray,
    hd_m_base_amps: np.ndarray,
    hd_m_base_phases: np.ndarray,
    Afb: np.ndarray, Bfb: np.ndarray, Cfb: np.ndarray, Dfb: float,
    Aout: np.ndarray, Bout: np.ndarray, Cout: np.ndarray, Dout: float,
    Aff: np.ndarray, Bff: np.ndarray, Cff: np.ndarray, Dff: float,
    Aposff: np.ndarray, Bposff: np.ndarray, Cposff: np.ndarray, Dposff: float,
    noise_m_seq: np.ndarray,
    noise_l_seq: np.ndarray,
    scalars: np.ndarray,
    flags: np.ndarray,
    current_sampling_parameters: np.ndarray,
    backlash_parameters: np.ndarray,
    spring_speed_nodes: np.ndarray,
    spring_speed_gains: np.ndarray,
    extra_field_indices: np.ndarray,
    capture_flags: np.ndarray,
    capture_hms_history: int,
    state_values: np.ndarray,
    state_indices: np.ndarray,
    state_buf_i: np.ndarray,
    state_buf_w: np.ndarray,
    state_buf_th: np.ndarray,
    state_z_hms: np.ndarray,
    initialize_state: int,
    ext_angle_amplitude: float = 0.0,
    ext_angle_phase: float = 0.0,
):
    backlash_enabled = backlash_parameters[0] != 0.0 and backlash_parameters[1] > 0.0
    backlash_half_gap = 0.5 * backlash_parameters[1]
    Nsamples = theta_ref.size
    Nhms = hms_j.size

    Ts, Nkin, TauG = scalars[0], scalars[6], scalars[7]
    Jm, Jl, Bm, Bl, Kt = scalars[8], scalars[9], scalars[10], scalars[11], scalars[12]
    theta_l0 = scalars[43]
    ctrl_mode = flags[0]
    event_substeps = max(1, flags[7])
    fs_en = flags[28] != 0
    fs_inc = flags[29] != 0
    hms_en = flags[34] != 0

    scalars_base = scalars[:-HARMONIC_MECH_SCALAR_LEN]
    hm_pack = scalars[-HARMONIC_MECH_SCALAR_LEN:]
    o4_sin, o4_cos = hm_pack[0], hm_pack[1]
    hm_params = hm_pack[2:]
    coax_mass = scalars_base[-8:-4]
    if coax_mass[2] != 0.0 and (ext_angle_amplitude != 0.0 or np.any(tau_ext_l != 0.0)):
        raise ValueError("free coaxial housing requires zero external output torque")
    fixture_J, fixture_K, fixture_C, mesh_g_w = scalars_base[-4], scalars_base[-3], scalars_base[-2], scalars_base[-1]
    stress_decay, stress_gain = scalars_base[-10], scalars_base[-9]
    if Jm / Ts + Bm <= 0.0 or Jl / Ts + Bl <= 0.0:
        raise ValueError("阻尼隐式更新要求 J/Ts + B > 0")

    theta_m = Nkin * theta_l0
    omega_m = 0.0
    theta_l = theta_l0
    omega_l = 0.0
    theta_fixture = theta_l0 - (TauG * np.sin(theta_l0) / fixture_K if fixture_J > 0.0 else 0.0)
    omega_fixture = 0.0
    fixture_force = 0.0
    backlash_gap = 0.0
    backlash_gap_rate = 0.0
    backlash_side_prev = 0.0
    delta_h_prev = theta_m / Nkin - theta_l
    hms_coord_prev = delta_h_prev

    init_g = TauG * np.sin(theta_l)
    tau_app_init = init_g + tau_ext_l[0] + (ext_angle_amplitude * np.sin(theta_l + ext_angle_phase) if ext_angle_amplitude != 0.0 else 0.0)
    if flags[22] != 0:
        ml_i = abs(tau_app_init + (mesh_g_w - 1.0) * init_g)
        ms_i = scalars[113] * np.cos(scalars[114]) + ml_i * scalars[144]
        mc_i = scalars[113] * np.sin(scalars[114]) + ml_i * scalars[145]
        hms_coord_prev -= ms_i * np.sin(2.0 * theta_m) + mc_i * np.cos(2.0 * theta_m)

    em_i = 0.0
    if flags[8] != 0:
        em_i += scalars[54] * np.sin(theta_m) + scalars[55] * np.cos(theta_m)
    if flags[24] != 0:
        em_i += scalars[128] * np.sin(2.0 * theta_m) + scalars[129] * np.cos(2.0 * theta_m)
    if flags[9] != 0:
        em_i += _obs_o16(
            theta_m, theta_l, omega_m, Nkin, scalars[38],
            scalars[56], scalars[57], scalars[58], scalars[59], scalars[60],
            scalars[61], scalars[62], tau_app_init,
            scalars[185], scalars[186], scalars[187], scalars[188],
        )
    m_in_i = theta_m + em_i
    l_in_i = theta_l + scalars[219] * np.sin(theta_l) + scalars[220] * np.cos(theta_l)
    th_m_meas_i = _mround(m_in_i / scalars[37]) * scalars[37]
    th_l_meas_i = _mround(l_in_i / scalars[38]) * scalars[38]
    if initialize_state != 0:
        for i in range(flags[6] + 1):
            state_buf_th[i] = th_l_meas_i

    # Compact servo state vector sv[0..21] and ring indices si[0..2]
    sv = np.zeros(22, dtype=np.float64)
    sv[2], sv[3], sv[4], sv[5], sv[6] = m_in_i, m_in_i, l_in_i, l_in_i, th_m_meas_i
    sv[13] = theta_ref[0]
    sv[15] = theta_ref[0]
    sv[18] = theta_ref[0] if flags[1] != 0 else 0.0
    sv[19] = sv[18]
    si = np.zeros(3, dtype=np.int64)

    x_fs = 0.0
    w_fs = 0.0
    x_fs_qs_prev = 0.0
    if fs_en and fs_inc:
        fp_i = 0.5 * (1.0 + np.tanh(tau_app_init / scalars[154]))
        x_fs = tau_app_init / ((1.0 - fp_i) * scalars[150] + fp_i * scalars[152])
        x_fs_qs_prev = x_fs
    tau_tr_main_prev = tau_app_init
    env_nm = abs(tau_tr_main_prev)
    q_hms_drive = 0.0
    q_hms_ev = 0.0
    alpha_l_prev = 0.0
    x_flex_l_const = delta_h_prev
    omega_x_flex_l_const = 0.0
    src_rec_q = 0.5 * (1.0 + np.tanh((env_nm - scalars[213]) / scalars[214]))

    if initialize_state == 0:
        sv[7], sv[8] = state_values[S_XFB0], state_values[S_XFB1]
        sv[9], sv[10] = state_values[S_XOUT0], state_values[S_XOUT1]
        sv[11], sv[12] = state_values[S_XFF0], state_values[S_XFF1]
        sv[13], sv[14] = state_values[S_XPOSFF0], state_values[S_XPOSFF1]
        theta_m, omega_m = state_values[S_THETA_M], state_values[S_OMEGA_M]
        theta_l, omega_l = state_values[S_THETA_L], state_values[S_OMEGA_L]
        delta_h_prev = state_values[S_DELTA_H_PREV]
        hms_coord_prev = state_values[S_HMS_COORDINATE_PREV]
        sv[6] = state_values[S_THETA_M_MEAS_PREV]
        sv[2], sv[3], sv[4], sv[5] = state_values[S_ENCODER_FILTER], state_values[S_ENCODER_FILTER + 1], state_values[S_ENCODER_FILTER + 2], state_values[S_ENCODER_FILTER + 3]
        sv[0], sv[1] = state_values[S_E_REP_M], state_values[S_E_REP_L]
        sv[16], sv[17] = state_values[S_I_W], state_values[S_I_I]
        sv[15], sv[21] = state_values[S_THETA_REF_PREV], state_values[S_OMEGA_REF_PREV_FOR_DBG]
        sv[18], sv[19] = state_values[S_THETA_REF_FF_PREV], state_values[S_THETA_REF_FF_PREVPREV]
        sv[20] = state_values[S_IQ_PREV]
        alpha_l_prev = state_values[S_ALPHA_L_PREV]
        x_flex_l_const = state_values[S_X_FLEX_L]
        omega_x_flex_l_const = state_values[S_OMEGA_X_FLEX_L]
        if hms_en:
            q_hms_drive = state_values[S_Q_HMS_DRIVE]
            q_hms_ev = state_values[S_Q_HMS_EVENT_DRIVE]
        if fs_en:
            x_fs = state_values[S_X_FLEX_SERIES_L]
            w_fs = state_values[S_OMEGA_X_FLEX_SERIES_L]
            x_fs_qs_prev = state_values[S_X_FLEX_SERIES_QS_PREV_L]
            env_nm = state_values[S_FLEX_SERIES_LOAD_ENVELOPE_NM]
        tau_tr_main_prev = state_values[S_TAU_TR_MAIN_PREV_L]
        src_rec_q = state_values[S_SOURCE_RECRUITMENT_Q_PREV]
        backlash_gap = state_values[S_BACKLASH_GAP]
        backlash_gap_rate = state_values[S_BACKLASH_GAP_RATE]
        backlash_side_prev = state_values[S_BACKLASH_CONTACT_SIDE]
        theta_fixture, omega_fixture = state_values[S_THETA_FIXTURE], state_values[S_OMEGA_FIXTURE]
        si[0], si[1], si[2] = state_indices[SI_WI], state_indices[SI_WW], state_indices[SI_WTH]

    sample_base = state_indices[SI_SAMPLE_INDEX] if initialize_state == 0 else 0
    y = np.zeros(Nsamples, dtype=np.float64)
    core_hist = np.empty((CORE_LEN, Nsamples), dtype=np.float64)
    extra_hist = np.empty((extra_field_indices.size, Nsamples), dtype=np.float64)
    is_vsat = np.zeros(Nsamples, dtype=np.bool_)
    z_hms_hist = np.empty((Nsamples, Nhms), dtype=np.float64) if capture_hms_history else np.empty((0, 0), dtype=np.float64)
    has_extra = extra_field_indices.size > 0
    dbg_slot = np.zeros(N_DBG_FIELDS, dtype=np.float64)
    tr_out = np.zeros(24, dtype=np.float64)

    sqrt_rep_m = np.sqrt(max(0.0, 1.0 - scalars[41] * scalars[41])) * (scalars[39] / 3.0)
    sqrt_rep_l = np.sqrt(max(0.0, 1.0 - scalars[42] * scalars[42])) * (scalars[40] / 3.0)
    coax_work = np.zeros(COAX_LEN, dtype=np.float64)
    coax_events = np.zeros((1, 3), dtype=np.float64)
    coax_fixture = np.array([0.0, 0.0, fixture_J, fixture_K, fixture_C, 0.0])
    stress_prev = np.nan if initialize_state else state_values[S_MEMORY_TWIST]
    stress = 0.0 if initialize_state else state_values[S_MEMORY_TORQUE]
    hm_state = np.zeros(HARMONIC_MECH_STATE_DIM, dtype=np.float64)
    if not initialize_state:
        for _si in range(HARMONIC_MECH_STATE_DIM):
            hm_state[_si] = state_values[S_HARMONIC_MECH + _si]

    fm_tup = (scalars[23], scalars[24], scalars[25], scalars[26], scalars[27], scalars[46], scalars[47], scalars[48], scalars[49])
    fl_tup = (scalars[28], scalars[29], scalars[30], scalars[31], scalars[32], scalars[50], scalars[51], scalars[52], scalars[53])

    for k in range(Nsamples):
        sample_index = sample_base + k
        theta_m_k, omega_m_k, theta_l_k, omega_l_k = theta_m, omega_m, theta_l, omega_l
        ss_gain = spring_speed_gain_nb(omega_l_k, spring_speed_nodes, spring_speed_gains)
        trans_defl = theta_m_k / Nkin - theta_l_k
        trans_defl_rate = omega_m_k / Nkin - omega_l_k
        src_rec_q = 0.5 * (1.0 + np.tanh((env_nm - scalars[213]) / scalars[214]))

        tau_g_l_k = TauG * np.sin(theta_fixture) if fixture_J > 0.0 else (TauG * np.sin(theta_l_k))
        tau_ext_k = tau_ext_l[k] + (ext_angle_amplitude * np.sin(theta_l_k + ext_angle_phase) if ext_angle_amplitude != 0.0 else 0.0)
        tau_app_k = tau_g_l_k + tau_ext_k
        tau_fl_pre = _stribeck(omega_l_k, fl_tup[0], fl_tup[1], fl_tup[2], fl_tup[3], fl_tup[4], fl_tup[5], fl_tup[6], fl_tup[7], fl_tup[8])
        tau_load_f_pre = tau_fl_pre + Bl * omega_l_k

        if ctrl_mode == 1:
            y[k] = theta_l_k
        elif ctrl_mode == 2:
            y[k] = omega_l_k

        _eval_transmission_step(
            scalars, flags, hms_j, hms_W, state_z_hms,
            hd_l_orders, hd_l_ratios, hd_l_phases, hd_l_base_orders, hd_l_base_amps, hd_l_base_phases,
            hd_m_orders, hd_m_ratios, hd_m_phases, hd_m_base_orders, hd_m_base_amps, hd_m_base_phases,
            o4_sin, o4_cos, mesh_g_w, backlash_enabled, backlash_half_gap,
            theta_m_k, omega_m_k, theta_l_k, omega_l_k, ss_gain,
            x_fs, w_fs, x_fs_qs_prev, env_nm, tau_tr_main_prev, hms_coord_prev,
            tau_g_l_k, tau_app_k, tau_load_f_pre, backlash_gap, backlash_gap_rate,
            has_extra, dbg_slot, tr_out,
        )
        tau_tr_l_k = tr_out[0]
        tau_tr_m_k = tr_out[1]
        tau_tr_main = tr_out[2]
        tau_tb_k = tr_out[3]
        tau_th_k = tr_out[4]
        tau_o2m_cfg_m = tr_out[5]
        tau_o2m_cfg_l = tr_out[6]
        o2m_defl_rate = tr_out[7]
        a_m = tr_out[8]
        a_l = tr_out[9]
        o2m_scale = tr_out[10]
        contact_delta_k = tr_out[11]
        backlash_side = tr_out[12]
        backlash_gap = tr_out[13]
        backlash_gap_rate = tr_out[14]
        hms_coord = tr_out[15]
        q_hms_drive = tr_out[16]
        q_hms_ev = tr_out[17]
        tau_o16_l = tr_out[18]
        env_nm = tr_out[19]
        fs_stiff = tr_out[20]
        fs_damp = tr_out[21]
        fs_force_drive = tr_out[22]
        x_fs_qs = tr_out[23]

        iq_k, is_vsat_k = _eval_servo_step(
            scalars, flags, current_sampling_parameters,
            o2ff_coefficients_A, o2ff_enable, o2ff_max_A, o2ff_fade_samples,
            Afb, Bfb, Cfb, Dfb, Aout, Bout, Cout, Dout, Aff, Bff, Cff, Dff, Aposff, Bposff, Cposff, Dposff,
            state_buf_i, state_buf_w, state_buf_th, sample_index,
            theta_m_k, omega_m_k, theta_l_k, tau_app_k + tau_load_f_pre,
            theta_ref[k], omega_ref[k], iq_ref[k], iq_ff_target[k],
            noise_m_seq[k], noise_l_seq[k], sqrt_rep_m, sqrt_rep_l,
            sv, si, has_extra, dbg_slot,
        )
        if ctrl_mode == 3:
            y[k] = iq_k
        tau_em = Kt * iq_k

        md_m_res = scalars[121] * o2m_defl_rate * a_m + scalars[122] * trans_defl_rate / Nkin
        md_l_drv = -scalars[121] * o2m_defl_rate * a_l + scalars[122] * trans_defl_rate
        if backlash_enabled and backlash_side == 0.0:
            md_m_res = 0.0
            md_l_drv = 0.0
        if stress_gain != 0.0:
            stress = stress_torque(trans_defl, stress_prev, stress, stress_decay, stress_gain)
            stress_prev = trans_defl
        port_static_m = tau_tr_m_k - md_m_res
        port_static_l = tau_tr_l_k - md_l_drv
        hm_port = 0.0
        hm_mesh_m = 0.0
        if hm_params[0] != 0.0:
            hm_port, hm_mesh_m = step_harmonic_mechanics_axis(
                hm_state, contact_delta_k, backlash_half_gap if backlash_enabled else 0.0,
                omega_m_k, port_static_l, Nkin, hm_params,
            )
        if fixture_J > 0.0:
            fixture_force = fixture_K * (theta_l_k - theta_fixture)
            coax_fixture[0] = theta_fixture - theta_l_k
            coax_fixture[1] = omega_fixture - omega_l_k
            coax_fixture[5] = tau_g_l_k

        contact = recontact_data(
            contact_delta_k, backlash_half_gap if backlash_enabled else 0.0,
            ss_gain * o2m_scale, scalars[189], scalars[190], scalars[215], scalars[217], backlash_side_prev,
        )
        (
            omega_m_next, dtheta_m_step, tau_fm_nl_eff,
            omega_l_next, dtheta_l_step, tau_fl_nl_eff,
            backlash_side, projected_port_torque, coax_z, coax_vz,
        ) = advance_coaxial(
            omega_m_k, omega_l_k, x_fs, w_fs, Ts, event_substeps, coax_mass, Bm, Bl, fm_tup, fl_tup,
            tau_em - (stress + hm_port) / Nkin - hm_mesh_m, tau_app_k, tau_o16_l + stress + hm_port,
            port_static_m, port_static_l, tau_tb_k / Nkin + tau_o2m_cfg_m, tau_tb_k + tau_o2m_cfg_l,
            tau_tb_k, tau_th_k, fs_force_drive, tau_app_k + tau_load_f_pre,
            scalars[149], fs_stiff, fs_damp, scalars[121], scalars[122],
            a_m, a_l, Nkin, backlash_side, coax_work, contact, coax_events, coax_fixture,
        )

        tau_vm_k = Bm * omega_m_next
        tau_vl_k = Bl * omega_l_next
        tau_f_m_k = tau_fm_nl_eff + tau_vm_k
        tau_f_l_k = tau_fl_nl_eff + tau_vl_k
        alpha_m_k = (omega_m_next - omega_m_k) / Ts
        alpha_l_k = (omega_l_next - omega_l_k) / Ts
        theta_m = theta_m_k + dtheta_m_step
        theta_l = theta_l_k + dtheta_l_step
        omega_m = omega_m_next
        omega_l = omega_l_next
        if fixture_J > 0.0:
            theta_fixture = theta_l + coax_fixture[0]
            omega_fixture = omega_l + coax_fixture[1]
        x_fs, w_fs = coax_z, coax_vz
        x_fs_qs_prev = x_fs_qs
        tau_tr_main_prev = projected_port_torque
        flex_actual_main = projected_port_torque
        alpha_l_prev = alpha_l_k
        delta_h_prev = trans_defl
        if hms_en:
            hms_coord_prev = hms_coord

        backlash_events = 0.0
        if backlash_enabled and backlash_side == 0.0:
            flex_actual_main = 0.0
        bl_tx_tau = flex_actual_main
        if backlash_enabled:
            bl_tx_tau = projected_port_torque
            if backlash_side == 0.0 or coax_events[0, 0] > 0.0:
                state_z_hms[:] = 0.0
                q_hms_drive = 0.0
                q_hms_ev = 0.0
            if backlash_side == 0.0:
                tau_tr_main_prev = 0.0
            backlash_events = 1.0 if backlash_side != backlash_side_prev else 0.0
            if backlash_side * backlash_side_prev < 0.0:
                backlash_events = 2.0
            backlash_side_prev = backlash_side

        core_hist[0, k] = theta_m_k
        core_hist[1, k] = omega_m_k
        core_hist[2, k] = theta_l_k
        core_hist[3, k] = omega_l_k
        core_hist[4, k] = iq_k
        core_hist[5, k] = trans_defl
        core_hist[6, k] = tau_em
        core_hist[7, k] = tau_tr_l_k + stress + hm_port
        core_hist[8, k] = tau_g_l_k
        is_vsat[k] = is_vsat_k
        if capture_hms_history:
            for i in range(Nhms):
                z_hms_hist[k, i] = state_z_hms[i]

        if has_extra:
            dbg_slot[I_Y] = y[k]
            dbg_slot[I_THETA_REF] = theta_ref[k]
            dbg_slot[I_OMEGA_REF_IN] = omega_ref[k]
            dbg_slot[I_IQ_REF] = iq_ref[k]
            dbg_slot[I_TAU_EM] = tau_em
            dbg_slot[I_THETA_M] = theta_m_k
            dbg_slot[I_OMEGA_M] = omega_m_k
            dbg_slot[I_THETA_L] = theta_l_k
            dbg_slot[I_OMEGA_L] = omega_l_k
            dbg_slot[I_ALPHA_M] = alpha_m_k
            dbg_slot[I_ALPHA_L] = alpha_l_k
            dbg_slot[I_DELTA_H] = trans_defl
            dbg_slot[I_DELTA_H_DOT] = trans_defl_rate
            dbg_slot[I_THETA_L_IDEAL] = theta_m_k / Nkin
            dbg_slot[I_OMEGA_L_IDEAL] = omega_m_k / Nkin
            dbg_slot[I_TAU_TR_L] = tau_tr_l_k + stress + hm_port
            dbg_slot[I_TAU_F_M] = tau_f_m_k
            dbg_slot[I_TAU_F_L] = tau_f_l_k
            dbg_slot[I_TAU_G_L] = tau_g_l_k
            dbg_slot[I_TAU_LOAD_L] = tau_app_k + tau_f_l_k
            dbg_slot[I_TAU_TR_M] = tau_tr_m_k + (stress + hm_port) / Nkin + hm_mesh_m
            dbg_slot[I_TAU_FM_NL] = tau_fm_nl_eff
            dbg_slot[I_TAU_FL_NL] = tau_fl_nl_eff
            dbg_slot[I_TAU_VM] = tau_vm_k
            dbg_slot[I_TAU_VL] = tau_vl_k
            dbg_slot[I_TAU_EXT_L] = tau_ext_k
            dbg_slot[I_THETA_FIXTURE] = theta_fixture
            dbg_slot[I_OMEGA_FIXTURE] = omega_fixture
            dbg_slot[I_TAU_FIXTURE_SPRING] = fixture_force
            dbg_slot[I_X_FLEX_L] = x_flex_l_const
            dbg_slot[I_OMEGA_X_FLEX_L] = omega_x_flex_l_const
            dbg_slot[I_FLEX_BALANCE_DRIVE] = (tau_tb_k + tau_th_k - tau_app_k - tau_load_f_pre) if (fs_en and backlash_side != 0.0) else 0.0
            dbg_slot[I_FLEX_ACTUAL_MAIN_TORQUE] = flex_actual_main
            dbg_slot[I_BACKLASH_GAP_L] = backlash_gap
            dbg_slot[I_BACKLASH_GAP_RATE_L] = backlash_gap_rate
            dbg_slot[I_BACKLASH_CONTACT_SIDE] = backlash_side
            dbg_slot[I_BACKLASH_TRANSMITTED_TORQUE_L] = bl_tx_tau
            dbg_slot[I_BACKLASH_EVENTS] = backlash_events
            for row in range(extra_field_indices.size):
                fi = extra_field_indices[row]
                if fi >= I_COAX_FIRST and fi < I_COAX_FIRST + COAX_LEN:
                    extra_hist[row, k] = coax_work[fi - I_COAX_FIRST]
                else:
                    extra_hist[row, k] = dbg_slot[fi]

    state_values[S_XFB0], state_values[S_XFB1] = sv[7], sv[8]
    state_values[S_XOUT0], state_values[S_XOUT1] = sv[9], sv[10]
    state_values[S_XFF0], state_values[S_XFF1] = sv[11], sv[12]
    state_values[S_XPOSFF0], state_values[S_XPOSFF1] = sv[13], sv[14]
    state_values[S_THETA_M], state_values[S_OMEGA_M] = theta_m, omega_m
    state_values[S_THETA_L], state_values[S_OMEGA_L] = theta_l, omega_l
    state_values[S_DELTA_H_PREV] = delta_h_prev
    state_values[S_HMS_COORDINATE_PREV] = hms_coord_prev
    state_values[S_THETA_M_MEAS_PREV] = sv[6]
    state_values[S_MEMORY_TWIST] = stress_prev
    state_values[S_MEMORY_TORQUE] = stress
    for _si in range(HARMONIC_MECH_STATE_DIM):
        state_values[S_HARMONIC_MECH + _si] = hm_state[_si]
    state_values[S_ENCODER_FILTER], state_values[S_ENCODER_FILTER + 1] = sv[2], sv[3]
    state_values[S_ENCODER_FILTER + 2], state_values[S_ENCODER_FILTER + 3] = sv[4], sv[5]
    state_values[S_E_REP_M], state_values[S_E_REP_L] = sv[0], sv[1]
    state_values[S_I_W], state_values[S_I_I] = sv[16], sv[17]
    state_values[S_THETA_REF_PREV] = sv[15]
    state_values[S_OMEGA_REF_PREV_FOR_DBG] = sv[21]
    state_values[S_THETA_REF_FF_PREV] = sv[18]
    state_values[S_THETA_REF_FF_PREVPREV] = sv[19]
    state_values[S_IQ_PREV] = sv[20]
    state_values[S_ALPHA_L_PREV] = alpha_l_prev
    state_values[S_Q_O2_CONTACT] = 0.0
    state_values[S_Q_O2_COUNT] = 0.0
    state_values[S_Q_HMS_DRIVE] = q_hms_drive
    state_values[S_Q_HMS_EVENT_DRIVE] = q_hms_ev
    state_values[S_X_FLEX_L] = x_flex_l_const
    state_values[S_OMEGA_X_FLEX_L] = omega_x_flex_l_const
    state_values[S_X_FLEX_SERIES_L] = x_fs
    state_values[S_OMEGA_X_FLEX_SERIES_L] = w_fs
    state_values[S_X_FLEX_SERIES_QS_PREV_L] = x_fs_qs_prev
    state_values[S_TAU_TR_MAIN_PREV_L] = tau_tr_main_prev
    state_values[S_FLEX_SERIES_LOAD_ENVELOPE_NM] = env_nm
    state_values[S_SOURCE_RECRUITMENT_Q_PREV] = src_rec_q
    state_values[S_TRANSMISSION_DEFLECTION_L] = theta_m / Nkin - theta_l
    state_values[S_TRANSMISSION_DEFLECTION_RATE_L] = omega_m / Nkin - omega_l
    state_values[S_BACKLASH_GAP] = backlash_gap
    state_values[S_BACKLASH_GAP_RATE] = backlash_gap_rate
    state_values[S_BACKLASH_CONTACT_SIDE] = backlash_side_prev
    state_values[S_THETA_FIXTURE] = theta_fixture
    state_values[S_OMEGA_FIXTURE] = omega_fixture
    state_indices[SI_WI] = si[0]
    state_indices[SI_WW] = si[1]
    state_indices[SI_WTH] = si[2]
    state_indices[SI_SAMPLE_INDEX] = sample_base + Nsamples
    return y, core_hist, extra_hist, is_vsat, z_hms_hist

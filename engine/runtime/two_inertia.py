"""Numba-accelerated two-inertia joint servo model.

The formal transmission model includes an energy-consistent two-lobe mesh
potential and one zero-mean incremental flexspline coordinate. The order2
model keeps the housing-fixed motor-angle source and the flexspline-relative
source as separate physical paths; the relative path is an equal internal
force pair. A transmitted-torque history state continuously blends no-load
and loaded TE/force phasors without a speed-magnitude gate or campaign lookup.
No motor position or speed waveform is written directly.

The outer Python layer parses P, discretizes filters and assembles dbg; Numba
compiles only the numerical core. P supports namespace/dataclass-style
attribute access.
"""

from __future__ import annotations

from dataclasses import dataclass
from math import isfinite
from types import SimpleNamespace
from typing import Any

import numpy as np
from numba import njit

from .backlash_equivalent import backlash_deflection, recontact_data
from .coaxial import COAX_FIELDS, advance_coaxial, pack_coaxial
from .coupled_mechanics import stress_torque, relaxation_coefficients
from .harmonic_mechanics import (
    HARMONIC_MECH_SCALAR_LEN, HARMONIC_MECH_STATE_DIM,
    geometric_harmonic_torque, pack_harmonic_mechanics_scalars, step_harmonic_mechanics_axis,
)
from .angle_torque import AngleTorqueSource
from .friction import _advance_mech_axis_event_nb, _advance_mech_pair_implicit_damping_nb, _stribeck_friction_nb
from .filters import c2d_zoh, lpf2_zoh, paired_encoder_filter_config, paired_encoder_filter_zeta, velocity_loop_filter
from .ic_mu_filter import ic_mu_filt, ic_mu_filt_2p
from .spring_speed import prepare_spring_speed_gain, spring_speed_gain_nb
EPS = np.finfo(float).eps

DBG_FIELDS = ['y', 'theta_ref', 'omega_ref_in', 'iq_ref', 'theta_meas', 'e_theta', 'omega_p', 'omega_ff_raw', 'omega_ff_f', 'omega_ref_l', 'omega_ref_m', 'theta_ref_ff_f', 'dpos_ff', 'ddpos_ff', 'iq_ff_vel', 'iq_ff_acc', 'iq_cmd_preSat', 'e_w', 'I_w', 'iq_pi', 'iq_cmd_f', 'iq_cmd', 'iq_meas', 'iq', 'e_i', 'I_i', 'u_I_i', 'u_qp', 'v_q_unsat', 'v_q_sat', 'v_q_delay', 'v_bemf_true', 'u_qp_eff', 'u_delay', 'tau_em', 'theta_m', 'omega_m', 'theta_l', 'omega_l', 'alpha_m', 'alpha_l', 'delta_h', 'delta_h_dot', 'theta_l_ideal', 'omega_l_ideal', 'tau_tb', 'tau_th', 'tau_tr_main_l', 'tau_tr_l', 'tau_hd_prop_l', 'tau_hd_base_l', 'tau_hd_res_l', 'tau_hd_prop_m', 'tau_hd_base_m', 'tau_hd_res_m', 'theta_m_meas', 'theta_l_meas', 'omega_m_diff_raw', 'omega_meas', 'omega_fb', 'tau_f_m', 'tau_f_l', 'tau_g_l', 'tau_load_l', 'tau_tr_m', 'tau_fm_nl', 'tau_fl_nl', 'tau_vm', 'tau_vl', 'dOmega_cmd', 'tau_o16_load_l', 'tau_o16_load_source_l', 'tau_o2_contact_l', 'tau_o2_contact_state_l', 'e2_contact_l', 'de2_contact_l', 'q_o2_contact', 'u_o2_engage', 'hms_o2_release_drive', 'o2_engage_event', 'o2_hardzone_window', 'o2_contact_count_event', 'q_o2_count', 'u_o2_count', 'o2_mesh_scale', 'o2_mesh_rest_error_l', 'o2_mesh_potential_J', 'tau_o2_mesh_config_m', 'tau_o2_mesh_load_delta_l', 'o2_mesh_loss_ratio', 'o2_mesh_normal_load_l', 'tau_o2_mesh_loss_m', 'o2_mesh_deflection_rate_l', 'tau_o2_mesh_damp_l', 'tau_o2_mesh_damp_config_m', 'tau_o2_mesh_bulk_damp_l', 'o2_wg_potential_J', 'tau_o2_wg_m', 'tau_o2_wg_state_l', 'tau_o2_wg_load_l', 'o2_wg_orientation_sin', 'o2_wg_coordinate_state', 'tau_o2_wg_loss_m', 'o2_wg_loss_envelope', 'o2_wg_loss_power']
I_Y = 0
I_THETA_REF = 1
I_OMEGA_REF_IN = 2
I_IQ_REF = 3
I_THETA_MEAS = 4
I_E_THETA = 5
I_OMEGA_P = 6
I_OMEGA_FF_RAW = 7
I_OMEGA_FF_F = 8
I_OMEGA_REF_L = 9
I_OMEGA_REF_M = 10
I_THETA_REF_FF_F = 11
I_DPOS_FF = 12
I_DDPOS_FF = 13
I_IQ_FF_VEL = 14
I_IQ_FF_ACC = 15
I_IQ_CMD_PRESAT = 16
I_E_W = 17
I_I_W = 18
I_IQ_PI = 19
I_IQ_CMD_F = 20
I_IQ_CMD = 21
I_IQ_MEAS = 22
I_IQ = 23
I_E_I = 24
I_I_I = 25
I_U_I_I = 26
I_U_QP = 27
I_V_Q_UNSAT = 28
I_V_Q_SAT = 29
I_V_Q_DELAY = 30
I_V_BEMF_TRUE = 31
I_U_QP_EFF = 32
I_U_DELAY = 33
I_TAU_EM = 34
I_THETA_M = 35
I_OMEGA_M = 36
I_THETA_L = 37
I_OMEGA_L = 38
I_ALPHA_M = 39
I_ALPHA_L = 40
I_DELTA_H = 41
I_DELTA_H_DOT = 42
I_THETA_L_IDEAL = 43
I_OMEGA_L_IDEAL = 44
I_TAU_TB = 45
I_TAU_TH = 46
I_TAU_TR_MAIN_L = 47
I_TAU_TR_L = 48
I_TAU_HD_PROP_L = 49
I_TAU_HD_BASE_L = 50
I_TAU_HD_RES_L = 51
I_TAU_HD_PROP_M = 52
I_TAU_HD_BASE_M = 53
I_TAU_HD_RES_M = 54
I_THETA_M_MEAS = 55
I_THETA_L_MEAS = 56
I_OMEGA_M_DIFF_RAW = 57
I_OMEGA_MEAS = 58
I_OMEGA_FB = 59
I_TAU_F_M = 60
I_TAU_F_L = 61
I_TAU_G_L = 62
I_TAU_LOAD_L = 63
I_TAU_TR_M = 64
I_TAU_FM_NL = 65
I_TAU_FL_NL = 66
I_TAU_VM = 67
I_TAU_VL = 68
I_DOMEGA_CMD = 69
I_TAU_O16_LOAD_L = 70
I_TAU_O16_LOAD_SOURCE_L = 71
I_TAU_O2_CONTACT_L = 72
I_TAU_O2_CONTACT_STATE_L = 73
I_E2_CONTACT_L = 74
I_DE2_CONTACT_L = 75
I_Q_O2_CONTACT = 76
I_U_O2_ENGAGE = 77
I_HMS_O2_RELEASE_DRIVE = 78
I_O2_ENGAGE_EVENT = 79
I_O2_HARDZONE_WINDOW = 80
I_O2_CONTACT_COUNT_EVENT = 81
I_Q_O2_COUNT = 82
I_U_O2_COUNT = 83
I_O2_MESH_SCALE = 84
I_O2_MESH_REST_ERROR_L = 85
I_O2_MESH_POTENTIAL_J = 86
I_TAU_O2_MESH_CONFIG_M = 87
I_TAU_O2_MESH_LOAD_DELTA_L = 88
I_O2_MESH_LOSS_RATIO = 89
I_O2_MESH_NORMAL_LOAD_L = 90
I_TAU_O2_MESH_LOSS_M = 91
I_O2_MESH_DEFLECTION_RATE_L = 92
I_TAU_O2_MESH_DAMP_L = 93
I_TAU_O2_MESH_DAMP_CONFIG_M = 94
I_TAU_O2_MESH_BULK_DAMP_L = 95
I_O2_WG_POTENTIAL_J = 96
I_TAU_O2_WG_M = 97
I_TAU_O2_WG_STATE_L = 98
I_TAU_O2_WG_LOAD_L = 99
I_O2_WG_ORIENTATION_SIN = 100
I_O2_WG_COORDINATE_STATE = 101
I_TAU_O2_WG_LOSS_M = 102
I_O2_WG_LOSS_ENVELOPE = 103
I_O2_WG_LOSS_POWER = 104
N_DBG_FIELDS = 105
DBG_FIELDS += [
    "x_flex_l",
    "omega_x_flex_l",
    "alpha_x_flex_l",
    "tau_flex_el_l",
    "tau_flex_damp_l",
]
I_X_FLEX_L = 105
I_OMEGA_X_FLEX_L = 106
I_ALPHA_X_FLEX_L = 107
I_TAU_FLEX_EL_L = 108
I_TAU_FLEX_DAMP_L = 109
N_DBG_FIELDS = 110
DBG_FIELDS += [
    "x_flex_series_l",
    "omega_x_flex_series_l",
    "x0_flex_series_l",
    "tau_flex_series_internal_l",
    "tau_flex_series_config_m",
    "flex_series_side_state",
    "flex_series_alignment",
]
I_X_FLEX_SERIES_L = 110
I_OMEGA_X_FLEX_SERIES_L = 111
I_X0_FLEX_SERIES_L = 112
I_TAU_FLEX_SERIES_INTERNAL_L = 113
I_TAU_FLEX_SERIES_CONFIG_M = 114
I_FLEX_SERIES_SIDE_STATE = 115
I_FLEX_SERIES_ALIGNMENT = 116
N_DBG_FIELDS = 117
DBG_FIELDS += ["iq_ff_o2_active"]
I_IQ_FF_O2_ACTIVE = 117
N_DBG_FIELDS = 118
DBG_FIELDS += ["tau_ext_l"]
I_TAU_EXT_L = 118
N_DBG_FIELDS = 119
# Fixture states use end-of-step time; the existing motor/hub states use
# beginning-of-step time. Keep this convention explicit for phase analysis.
DBG_FIELDS += ["theta_fixture", "omega_fixture", "tau_fixture_spring",
               "force_flex_o2", "flex_source_state_tau", "flex_balance_drive",
               "flex_actual_main_torque"]
I_THETA_FIXTURE = 119
I_OMEGA_FIXTURE = 120
I_TAU_FIXTURE_SPRING = 121
I_FORCE_FLEX_O2 = 122
I_FLEX_SOURCE_STATE_TAU = 123
I_FLEX_BALANCE_DRIVE = 124
I_FLEX_ACTUAL_MAIN_TORQUE = 125
DBG_FIELDS += ["iq_true_sample", "iq_sampling_error", "theta_e_sample"]
I_IQ_TRUE_SAMPLE = 126
I_IQ_SAMPLING_ERROR = 127
I_THETA_E_SAMPLE = 128
DBG_FIELDS += ['backlash_gap_l', 'backlash_gap_rate_l', 'backlash_contact_side', 'backlash_transmitted_torque_l', 'backlash_events']
I_BACKLASH_GAP_L = 129
I_BACKLASH_GAP_RATE_L = 130
I_BACKLASH_CONTACT_SIDE = 131
I_BACKLASH_TRANSMITTED_TORQUE_L = 132
I_BACKLASH_EVENTS = 133
I_COAX_FIRST = len(DBG_FIELDS)
DBG_FIELDS.extend(COAX_FIELDS)
N_DBG_FIELDS = len(DBG_FIELDS)


# Histories required by the public output contract. External load torque is
# the input array applied by the runtime.
CORE_HISTORY_FIELDS = (
    "theta_m",
    "omega_m",
    "theta_l",
    "omega_l",
    "iq",
    "delta_h",
    "tau_em",
    "tau_tr_l",
    "tau_g_l",
)
CORE_RUNTIME_FIELDS = CORE_HISTORY_FIELDS + ("tau_ext_l",)


(
    S_XFB0,
    S_XFB1,
    S_XOUT0,
    S_XOUT1,
    S_XFF0,
    S_XFF1,
    S_XPOSFF0,
    S_XPOSFF1,
    S_THETA_M,
    S_OMEGA_M,
    S_THETA_L,
    S_OMEGA_L,
    S_DELTA_H_PREV,
    S_HMS_COORDINATE_PREV,
    S_THETA_M_MEAS_PREV,
    S_E_REP_M,
    S_E_REP_L,
    S_I_W,
    S_I_I,
    S_THETA_REF_PREV,
    S_OMEGA_REF_PREV_FOR_DBG,
    S_THETA_REF_FF_PREV,
    S_THETA_REF_FF_PREVPREV,
    S_IQ_PREV,
    S_ALPHA_L_PREV,
    S_Q_O2_CONTACT,
    S_Q_O2_COUNT,
    S_Q_HMS_DRIVE,
    S_Q_HMS_EVENT_DRIVE,
    S_X_FLEX_L,
    S_OMEGA_X_FLEX_L,
    S_X_FLEX_SERIES_L,
    S_OMEGA_X_FLEX_SERIES_L,
    S_X_FLEX_SERIES_QS_PREV_L,
    S_TAU_TR_MAIN_PREV_L,
    S_FLEX_SERIES_LOAD_ENVELOPE_NM,
    S_SOURCE_RECRUITMENT_Q_PREV,
    S_TRANSMISSION_DEFLECTION_L,
    S_TRANSMISSION_DEFLECTION_RATE_L,
    S_THETA_FIXTURE,
    S_OMEGA_FIXTURE,
    S_BACKLASH_GAP,
    S_BACKLASH_GAP_RATE,
    S_BACKLASH_CONTACT_SIDE,
) = range(44)
S_ENCODER_FILTER = 44
S_MEMORY_TWIST = S_ENCODER_FILTER + 4
S_MEMORY_TORQUE = S_MEMORY_TWIST + 1
S_HARMONIC_MECH = S_MEMORY_TORQUE + 1
S_ENCODER_FILTER_V = S_HARMONIC_MECH + HARMONIC_MECH_STATE_DIM
N_RUNTIME_STATE_FLOATS = S_ENCODER_FILTER_V + 2

SI_WI = 0
SI_WW = 1
SI_WTH = 2
SI_SAMPLE_INDEX = 3
N_RUNTIME_STATE_INTS = 4


@dataclass
class RuntimeState:
    """Complete solver state at one simulation-time boundary."""

    values: np.ndarray
    indices: np.ndarray
    voltage_delay: np.ndarray
    velocity_delay: np.ndarray
    position_delay: np.ndarray
    hms: np.ndarray
    hms_orders: np.ndarray
    initialized: bool = False

    @property
    def sample_index(self) -> int:
        return int(self.indices[SI_SAMPLE_INDEX])

    @property
    def motor_position_rad(self) -> float:
        return float(self.values[S_THETA_M])

    @property
    def motor_velocity_rad_s(self) -> float:
        return float(self.values[S_OMEGA_M])

    @property
    def load_position_rad(self) -> float:
        return float(self.values[S_THETA_L])

    @property
    def load_velocity_rad_s(self) -> float:
        return float(self.values[S_OMEGA_L])

    @property
    def motor_current_a(self) -> float:
        return float(self.values[S_IQ_PREV])

    @property
    def transmission_deflection_load_rad(self) -> float:
        return float(self.values[S_TRANSMISSION_DEFLECTION_L])

    @property
    def transmission_deflection_rate_load_rad_s(self) -> float:
        return float(self.values[S_TRANSMISSION_DEFLECTION_RATE_L])

    def clone(self) -> "RuntimeState":
        return RuntimeState(
            values=self.values.copy(),
            indices=self.indices.copy(),
            voltage_delay=self.voltage_delay.copy(),
            velocity_delay=self.velocity_delay.copy(),
            position_delay=self.position_delay.copy(),
            hms=self.hms.copy(),
            hms_orders=self.hms_orders.copy(),
            initialized=bool(self.initialized),
        )


def _new_runtime_state(flags: np.ndarray, hms_orders: np.ndarray) -> RuntimeState:
    return RuntimeState(
        values=np.zeros(N_RUNTIME_STATE_FLOATS, dtype=np.float64),
        indices=np.zeros(N_RUNTIME_STATE_INTS, dtype=np.int64),
        voltage_delay=np.zeros(int(flags[4]) + 1, dtype=np.float64),
        velocity_delay=np.zeros(int(flags[5]) + 1, dtype=np.float64),
        position_delay=np.zeros(int(flags[6]) + 1, dtype=np.float64),
        hms=np.zeros(hms_orders.size, dtype=np.float64),
        hms_orders=np.asarray(hms_orders, dtype=np.float64).copy(),
    )


def _resize_delay_buffer(
    values: np.ndarray,
    pointer: int,
    new_size: int,
) -> tuple[np.ndarray, int]:
    if values.size == new_size:
        return values.copy(), int(pointer)
    chronological = np.concatenate((values[pointer:], values[:pointer]))
    if new_size <= chronological.size:
        resized = chronological[-new_size:].copy()
    else:
        fill = chronological[0] if chronological.size else 0.0
        resized = np.concatenate(
            (np.full(new_size - chronological.size, fill), chronological)
        )
    return np.asarray(resized, dtype=np.float64), 0


def _adapt_runtime_state(
    state: RuntimeState | None,
    flags: np.ndarray,
    hms_orders: np.ndarray,
) -> RuntimeState:
    if state is None or not state.initialized:
        return _new_runtime_state(flags, hms_orders)

    result = state.clone()
    # Previous releases stored the encoder filters at offset 88.
    if result.values.size in (88, 92, 94):
        result.values = np.r_[result.values[:S_ENCODER_FILTER], result.values[88:]]
    if result.values.size == S_ENCODER_FILTER:
        motor = result.values[S_THETA_M]
        load = result.values[S_THETA_L]
        result.values = np.r_[result.values, motor, motor, load, load]
    if result.values.size == S_MEMORY_TWIST:
        result.values = np.r_[result.values, np.nan, 0.]
    if result.values.size == S_HARMONIC_MECH:
        result.values = np.r_[result.values, np.zeros(HARMONIC_MECH_STATE_DIM, dtype=np.float64)]
    if result.values.size == S_ENCODER_FILTER_V:
        result.values = np.r_[result.values, 0.0, 0.0]
    if result.voltage_delay.size != int(flags[4]) + 1:
        result.voltage_delay, result.indices[SI_WI] = _resize_delay_buffer(
            result.voltage_delay, int(result.indices[SI_WI]), int(flags[4]) + 1,
        )
    if result.velocity_delay.size != int(flags[5]) + 1:
        result.velocity_delay, result.indices[SI_WW] = _resize_delay_buffer(
            result.velocity_delay, int(result.indices[SI_WW]), int(flags[5]) + 1,
        )
    if result.position_delay.size != int(flags[6]) + 1:
        result.position_delay, result.indices[SI_WTH] = _resize_delay_buffer(
            result.position_delay, int(result.indices[SI_WTH]), int(flags[6]) + 1,
        )

    requested_orders = np.asarray(hms_orders, dtype=np.float64).reshape(-1)
    if not np.array_equal(result.hms_orders, requested_orders):
        remapped = np.zeros(requested_orders.size, dtype=np.float64)
        for new_index, order in enumerate(requested_orders):
            matches = np.flatnonzero(result.hms_orders == order)
            if matches.size:
                remapped[new_index] = result.hms[int(matches[0])]
        result.hms = remapped
        result.hms_orders = requested_orders.copy()
    return result


@dataclass(frozen=True)
class RuntimeExecutionResult:
    """Simulation result produced by the runtime."""

    response: np.ndarray
    histories: dict[str, np.ndarray]
    voltage_saturation_mask: np.ndarray
    final_state: RuntimeState

    @property
    def allocated_history_bytes(self) -> int:
        unique = {id(values): values for values in self.histories.values()}
        return int(
            self.response.nbytes
            + self.voltage_saturation_mask.nbytes
            + sum(values.nbytes for values in unique.values())
        )

    @property
    def voltage_saturation_fraction(self) -> float:
        return float(np.mean(self.voltage_saturation_mask))


def ns(**kwargs: Any) -> SimpleNamespace:
    return SimpleNamespace(**kwargs)


@dataclass(frozen=True)
class PreparedRuntime:
    """Fixed full-model coefficients reused across solver segments.

    Prepared parameters belong to one parameter/controller/output configuration.
    Each run clones its supplied boundary state before advancing the model.
    """

    control_mode: int
    sample_rate_hz: float
    constitutive_args: tuple[Any, ...]
    solver_args: tuple[Any, ...]
    flags: np.ndarray
    hms_orders: np.ndarray
    field_names: tuple[str, ...]
    capture_hms_history: bool

    def run(
        self,
        ref: np.ndarray,
        t: np.ndarray,
        *,
        rng: np.random.Generator | None = None,
        iq_ff_target: np.ndarray | None = None,
        o2ff_coefficients_A: np.ndarray | None = None,
        o2ff_max_A: float = np.inf,
        o2ff_fade_s: float = 0.0,
        tau_ext_l: float | np.ndarray | AngleTorqueSource | None = None,
        runtime_state: RuntimeState | None = None,
        noise_pair: np.ndarray | None = None,
    ) -> RuntimeExecutionResult:
        """Advance complete servo, electrical, mechanical and observation states."""
        ctrl_mode = self.control_mode
        Fs = self.sample_rate_hz
        t = np.asarray(t, dtype=np.float64).reshape(-1)
        Nsamples = int(t.size)
        ref = np.asarray(ref, dtype=np.float64).reshape(-1)
        if ref.size != Nsamples:
            raise ValueError("ref and t must have the same length")

        angle_amplitude = angle_phase = 0.
        if isinstance(tau_ext_l, AngleTorqueSource):
            tau_ext_l_array = np.full(Nsamples, tau_ext_l.bias_nm, dtype=np.float64)
            angle_amplitude, angle_phase = float(tau_ext_l.amplitude_nm), float(tau_ext_l.phase_rad)
        elif tau_ext_l is None:
            tau_ext_l_array = np.zeros(Nsamples, dtype=np.float64)
        else:
            tau_ext_l_array = np.asarray(tau_ext_l, dtype=np.float64)
            if tau_ext_l_array.ndim == 0:
                torque_value = float(tau_ext_l_array)
                if not isfinite(torque_value):
                    raise ValueError("tau_ext_l must contain only finite values")
                tau_ext_l_array = np.full(Nsamples, torque_value, dtype=np.float64)
            else:
                tau_ext_l_array = tau_ext_l_array.reshape(-1)
                if tau_ext_l_array.size != Nsamples:
                    raise ValueError("tau_ext_l must be a scalar or an array matching t")
                if not np.all(np.isfinite(tau_ext_l_array)):
                    raise ValueError("tau_ext_l must contain only finite values")

        if iq_ff_target is None:
            iq_ff_target_array = np.zeros(Nsamples, dtype=np.float64)
        else:
            iq_ff_target_array = np.asarray(iq_ff_target, dtype=np.float64).reshape(-1)
            if iq_ff_target_array.size != Nsamples:
                raise ValueError("iq_ff_target and t must have the same length")

        if o2ff_coefficients_A is None:
            o2ff_enable = 0
            o2ff_coefficients_array = np.zeros(4, dtype=np.float64)
        else:
            o2ff_enable = 1
            o2ff_coefficients_array = np.asarray(o2ff_coefficients_A, dtype=np.float64).reshape(-1)
            if o2ff_coefficients_array.size != 4 or not np.all(np.isfinite(o2ff_coefficients_array)):
                raise ValueError("o2ff_coefficients_A must contain four finite values")
        o2ff_max_A_value = float(o2ff_max_A)
        if not np.isfinite(o2ff_max_A_value):
            o2ff_max_A_value = 1.0e300
        if o2ff_max_A_value < 0.0:
            raise ValueError("o2ff_max_A must be nonnegative")
        o2ff_fade_samples = max(0, int(round(float(o2ff_fade_s) * Fs)))

        # Reference arrays are read-only inputs to the numerical core.
        # Inactive modes can share one zero array for this solver segment.
        ref = np.ascontiguousarray(ref)
        zeros = np.zeros(Nsamples, dtype=np.float64)
        theta_ref = omega_ref = iq_ref = zeros
        if ctrl_mode == 1:
            theta_ref = ref
        elif ctrl_mode == 2:
            omega_ref = ref
        else:
            iq_ref = ref

        if noise_pair is None:
            if rng is None:
                rng = np.random.default_rng()
            active_noise_pair = rng.standard_normal((Nsamples, 2))
        else:
            active_noise_pair = np.asarray(noise_pair, dtype=np.float64)
            if active_noise_pair.shape != (Nsamples, 2):
                raise ValueError("noise_pair must have shape (len(t), 2)")
        noise_m_seq = np.ascontiguousarray(active_noise_pair[:, 0], dtype=np.float64)
        noise_l_seq = np.ascontiguousarray(active_noise_pair[:, 1], dtype=np.float64)

        final_state = _adapt_runtime_state(runtime_state, self.flags, self.hms_orders)
        initialize_state = int(not final_state.initialized)
        scalars_arr = self.solver_args[0]
        flags_arr = self.solver_args[1]
        extra_idx_arr = self.solver_args[6]
        coax_m0 = float(scalars_arr[-HARMONIC_MECH_SCALAR_LEN - 8])
        use_prod_fast = (
            coax_m0 != 0.0
            and int(flags_arr[0]) in (1, 2, 3)
            and int(flags_arr[17]) == 0
            and int(flags_arr[21]) == 0
            and int(flags_arr[27]) == 0
        )
        if use_prod_fast:
            prod_kernel = _get_prod_core_numba()
            y, core_hist, extra_hist, is_vsat, z_hms_hist = prod_kernel(
                theta_ref, omega_ref, iq_ref, iq_ff_target_array, tau_ext_l_array,
                o2ff_coefficients_array, o2ff_enable, o2ff_max_A_value, o2ff_fade_samples,
                *self.constitutive_args,
                noise_m_seq, noise_l_seq,
                *self.solver_args,
                final_state.values,
                final_state.indices,
                final_state.voltage_delay,
                final_state.velocity_delay,
                final_state.position_delay,
                final_state.hms,
                initialize_state,
                angle_amplitude, angle_phase,
            )
        else:
            y, core_hist, extra_hist, is_vsat, z_hms_hist = _joint_servo_core_numba(
                theta_ref, omega_ref, iq_ref, iq_ff_target_array, tau_ext_l_array,
                o2ff_coefficients_array, o2ff_enable, o2ff_max_A_value, o2ff_fade_samples,
                *self.constitutive_args,
                noise_m_seq, noise_l_seq,
                *self.solver_args,
                final_state.values,
                final_state.indices,
                final_state.voltage_delay,
                final_state.velocity_delay,
                final_state.position_delay,
                final_state.hms,
                initialize_state,
                None, angle_amplitude, angle_phase,
            )
        final_state.initialized = True

        histories = {
            name: core_hist[index]
            for index, name in enumerate(CORE_HISTORY_FIELDS)
        }
        histories["tau_ext_l"] = tau_ext_l_array
        if angle_amplitude:
            histories["tau_ext_l"] = tau_ext_l_array + angle_amplitude * np.sin(histories["theta_l"] + angle_phase)
        for index, name in enumerate(self.field_names):
            histories[name] = extra_hist[index]
        if self.capture_hms_history:
            histories["z_hms"] = z_hms_hist
        return RuntimeExecutionResult(
            response=y,
            histories=histories,
            voltage_saturation_mask=is_vsat,
            final_state=final_state,
        )


_PROD_CORE_NUMBA = None


def _get_prod_core_numba():
    global _PROD_CORE_NUMBA
    if _PROD_CORE_NUMBA is None:
        from .fast_core import _joint_servo_core_prod_numba
        _PROD_CORE_NUMBA = _joint_servo_core_prod_numba
    return _PROD_CORE_NUMBA


def effective_motor_kt(phys):
    """Convert physical q-axis amperes to electromagnetic N·m at the motor."""
    return float(phys.Kt) * float(getattr(phys, "current_to_torque_gain_scale", 1.0))


def prepare_runtime(
    opti: np.ndarray,
    P: SimpleNamespace,
    ctrl_mode: int = 1,
    *,
    capture_fields: tuple[str, ...] = (),
    capture_hms_history: bool = False,
) -> PreparedRuntime:
    """Parse one fixed parameter revision and compile its output selection."""
    ctrl_mode = int(np.round(ctrl_mode))
    if ctrl_mode not in (1, 2, 3):
        raise ValueError("ctrl_mode must be 1 (position), 2 (velocity), or 3 (current)")

    opti = np.asarray(opti, dtype=np.float64).reshape(-1)
    if ctrl_mode == 1 and opti.size < 5:
        raise ValueError("Position mode (ctrl_mode=1) requires opti with at least [Kp_i, Ki_i, Kp_w, Ki_w, Kp_theta]")
    if ctrl_mode == 2 and opti.size < 4:
        raise ValueError("Velocity mode (ctrl_mode=2) requires opti with at least [Kp_i, Ki_i, Kp_w, Ki_w]")
    if ctrl_mode == 3 and opti.size < 2:
        raise ValueError("Current mode requires opti with at least [Kp_i, Ki_i]")

    Kp_i = float(opti[0])
    Ki_i = float(opti[1])
    Kp_w = float(opti[2]) if opti.size >= 3 else 0.0
    Ki_w = float(opti[3]) if opti.size >= 4 else 0.0
    Kp_theta = float(opti[4]) if opti.size >= 5 else 0.0

    Fs = float(P.sim.Fs)
    Ts = 1.0 / Fs
    event_substeps = int(getattr(P.sim, "event_substeps", 2))
    if event_substeps < 1:
        raise ValueError("P.sim.event_substeps must be >= 1")

    Vdc = float(P.phys.Vdc)
    Kt = effective_motor_kt(P.phys)
    L = float(P.phys.L)
    R = float(P.phys.R)
    pole_pairs = float(P.phys.pole_pairs)
    psi_f = float(P.phys.psi_f)

    Jm = float(P.phys.Jm)
    Jl = float(P.phys.Jl)
    Bm = float(P.phys.Bm)
    Bl = float(P.phys.Bl)
    N = float(P.phys.N)
    Nkin = float(P.phys.Nkin) if hasattr(P.phys, "Nkin") and P.phys.Nkin is not None else N + 1.0
    TauG = float(P.phys.TauG)
    theta_l0 = float(P.phys.theta_l0)

    if Nkin <= 1:
        raise ValueError("Nkin must be > 1")
    if Jm <= 0 or Jl <= 0:
        raise ValueError("Jm and Jl must be > 0")
    if L <= 0 or R <= 0:
        raise ValueError("L and R must be > 0")

    delaytime_i = float(P.delay.i) if hasattr(P, "delay") else 0.0
    delaytime_w = float(P.delay.w) if hasattr(P, "delay") else 0.0
    delaytime_theta = float(P.delay.theta) if hasattr(P, "delay") else 0.0

    fc_fb = float(P.filt.fc_fb)
    zeta_fb_pct = float(P.filt.zeta_fb_pct)
    fc_out = float(P.filt.fc_out)
    zeta_out_pct = float(P.filt.zeta_out_pct)
    fc_ff = float(P.filt.fc_ff)
    zeta_ff_pct = float(P.filt.zeta_ff_pct)
    FF_pct = float(P.filt.FF_pct)

    uImax = float(P.lim.uImax)
    iWmax = float(P.lim.iWmax)
    IqMax = float(P.lim.IqMax)

    enc_bits_m = int(P.enc.bits_m)
    enc_bits_l = int(P.enc.bits_l)
    rep_arcsec_m = float(P.enc.rep_arcsec_m)
    rho_rep_m = float(P.enc.rho_rep_m)
    rep_arcsec_l = float(P.enc.rep_arcsec_l)
    rho_rep_l = float(P.enc.rho_rep_l)

    if hasattr(P, "ffcur") and hasattr(P.ffcur, "enable") and bool(P.ffcur.enable):
        ffcur_enable = True
        fc_posref = float(P.ffcur.fc_posref)
        zeta_posref_pct = float(P.ffcur.zeta_posref_pct)
        Kff_vel = float(P.ffcur.Kff_vel)
        Kff_acc = float(P.ffcur.Kff_acc)
    else:
        ffcur_enable = False
        fc_posref = 300.0
        zeta_posref_pct = 60.0
        Kff_vel = 0.0
        Kff_acc = 0.0

    wbias_value = float(P.wbias.value) if hasattr(P, "wbias") and hasattr(P.wbias, "value") else 0.0

    # Electrical-order-1 error belongs to current feedback at the start of
    # the control tick. The electrical state still supplies physical torque.
    backlash = getattr(P.trans, "backlash", ns())
    backlash_parameters = np.array([
        float(bool(getattr(backlash, "enable", False))),
        float(getattr(backlash, "total_gap_rad", 0.0)),
        float(getattr(backlash, "substeps", 4)),
    ], dtype=np.float64)
    if backlash_parameters[1] < 0.0 or backlash_parameters[2] < 1:
        raise ValueError("Backlash requires a nonnegative total gap and at least one mechanical substep")
    sampling = getattr(getattr(P, "obs", ns()), "current_sampling", ns())
    current_sampling_parameters = np.array([
        float(bool(getattr(sampling, "enable", False))),
        float(getattr(sampling, "error_sin_A", 0.0)),
        float(getattr(sampling, "error_cos_A", 0.0)),
        float(getattr(sampling, "electrical_zero_rad", 0.0)),
    ], dtype=np.float64)

    obs_menc_o1_enable = False
    obs_menc_o1_sin_rad = 0.0
    obs_menc_o1_cos_rad = 0.0
    if hasattr(P, "obs") and hasattr(P.obs, "menc_o1_enable") and bool(P.obs.menc_o1_enable):
        obs_menc_o1_enable = True
        obs_menc_o1_sin_rad = float(P.obs.menc_o1_sin_rad) if hasattr(P.obs, "menc_o1_sin_rad") else 0.0
        obs_menc_o1_cos_rad = float(P.obs.menc_o1_cos_rad) if hasattr(P.obs, "menc_o1_cos_rad") else 0.0

    # Optional diagnostic path: fixed motor-angle order2 encoder error.
    obs_menc_o2_enable = False
    obs_menc_o2_sin_rad = 0.0
    obs_menc_o2_cos_rad = 0.0
    if hasattr(P, "obs") and hasattr(P.obs, "menc_o2_enable") and bool(P.obs.menc_o2_enable):
        obs_menc_o2_enable = True
        obs_menc_o2_sin_rad = float(getattr(P.obs, "menc_o2_sin_rad", 0.0))
        obs_menc_o2_cos_rad = float(getattr(P.obs, "menc_o2_cos_rad", 0.0))

    obs_menc_o16_enable = False
    obs_menc_o16_phase_rad = 0.0
    obs_menc_o16_base_rad = 0.0
    obs_menc_o16_load_phase_cos_rad = 0.0
    obs_menc_o16_load_phase_sin_rad = 0.0
    obs_menc_o16_load_phase_zero_rad = 0.0
    obs_menc_o16_low_speed_gain_rad = 0.0
    obs_menc_o16_low_speed_decay_count_s = 1.0
    obs_menc_o16_load_abs_gain_rad = 0.0
    obs_menc_o16_load_signed_gain_rad = 0.0
    obs_menc_o16_load_state_decay_count_s = 1.0
    obs_menc_o16_load_torque_scale_Nm = 100.0
    if hasattr(P, "obs") and hasattr(P.obs, "menc_o16_enable") and bool(P.obs.menc_o16_enable):
        obs_menc_o16_enable = True
        obs_menc_o16_phase_rad = float(P.obs.menc_o16_phase_rad) if hasattr(P.obs, "menc_o16_phase_rad") else 0.0
        obs_menc_o16_base_rad = float(P.obs.menc_o16_base_rad) if hasattr(P.obs, "menc_o16_base_rad") else 0.0
        obs_menc_o16_load_phase_cos_rad = (
            float(P.obs.menc_o16_load_phase_cos_rad) if hasattr(P.obs, "menc_o16_load_phase_cos_rad") else 0.0
        )
        obs_menc_o16_load_phase_sin_rad = (
            float(P.obs.menc_o16_load_phase_sin_rad) if hasattr(P.obs, "menc_o16_load_phase_sin_rad") else 0.0
        )
        obs_menc_o16_load_phase_zero_rad = (
            float(P.obs.menc_o16_load_phase_zero_rad) if hasattr(P.obs, "menc_o16_load_phase_zero_rad") else 0.0
        )
        obs_menc_o16_low_speed_gain_rad = (
            float(P.obs.menc_o16_low_speed_gain_rad) if hasattr(P.obs, "menc_o16_low_speed_gain_rad") else 0.0
        )
        obs_menc_o16_low_speed_decay_count_s = (
            float(P.obs.menc_o16_low_speed_decay_count_s)
            if hasattr(P.obs, "menc_o16_low_speed_decay_count_s")
            else 1.0
        )
        obs_menc_o16_load_abs_gain_rad = float(
            getattr(P.obs, "menc_o16_load_abs_gain_rad", 0.0)
        )
        obs_menc_o16_load_signed_gain_rad = float(
            getattr(P.obs, "menc_o16_load_signed_gain_rad", 0.0)
        )
        obs_menc_o16_load_state_decay_count_s = float(
            getattr(P.obs, "menc_o16_load_state_decay_count_s", 1.0)
        )
        obs_menc_o16_load_torque_scale_Nm = float(
            getattr(P.obs, "menc_o16_load_torque_scale_Nm", 100.0)
        )
        if obs_menc_o16_load_state_decay_count_s <= 0.0:
            raise ValueError("P.obs.menc_o16_load_state_decay_count_s must be > 0")
        if obs_menc_o16_load_torque_scale_Nm <= 0.0:
            raise ValueError("P.obs.menc_o16_load_torque_scale_Nm must be > 0")

    load_o16_enable = False
    load_o16_gain = 0.0
    load_o16_phase_rad = 0.0
    load_o16_theta_source = 0
    load_o16_source = 0
    if hasattr(P, "load_o16") and hasattr(P.load_o16, "enable") and bool(P.load_o16.enable):
        load_o16_enable = True
        load_o16_gain = float(P.load_o16.gain) if hasattr(P.load_o16, "gain") else 0.0
        load_o16_phase_rad = float(P.load_o16.phase_rad) if hasattr(P.load_o16, "phase_rad") else 0.0
        load_o16_theta_source = parse_hd_theta_source(
            getattr(P.load_o16, "theta_source", "motor"),
            "P.load_o16.theta_source",
        )
        load_o16_source = parse_load_o16_source(
            getattr(P.load_o16, "source", "tau_load_abs"),
            "P.load_o16.source",
        )

    # Optional legacy internal order2 contact/tooth-flexibility source.
    # A fixed geometric order2 displacement is converted to torque by
    # contact stiffness/damping driven by transmitted-load state.
    order2_contact_enable = False
    order2_contact_mode = 0
    order2_contact_q_source = 0
    order2_contact_source_amp_rad = 0.0
    order2_contact_phase_rad = 0.0
    order2_contact_noload_source_sin_rad = 0.0
    order2_contact_noload_source_cos_rad = 0.0
    order2_source_recruitment_onset_Nm = 25.0
    order2_source_recruitment_span_Nm = 5.0
    order2_contact_k0 = 0.0
    order2_contact_k_abs = 0.0
    order2_contact_k_signed = 0.0
    order2_contact_k_dir = 0.0
    order2_contact_k_release = 0.0
    order2_contact_threshold_Nm = 0.0
    order2_contact_threshold_span_Nm = 1.0
    order2_contact_power = 1.0
    order2_contact_c0 = 0.0
    order2_contact_c_abs = 0.0
    order2_contact_q_tau_s = 0.0
    order2_contact_threshold_high_Nm = 0.0
    order2_contact_threshold_low_Nm = 0.0
    order2_contact_q_charge_tau_s = 0.0
    order2_contact_q_discharge_tau_s = 0.0
    order2_contact_k_q = 0.0
    order2_contact_k_q_dir = 0.0
    order2_contact_c_q = 0.0
    order2_contact_rt0 = 0.0
    order2_contact_rt_q = 0.0
    order2_contact_rt_q_dir = 0.0
    order2_contact_rtc0 = 0.0
    order2_contact_rtc_q = 0.0
    order2_contact_q_bias = 0.0
    order2_contact_q_tau_abs = 0.0
    order2_contact_q_tau_signed = 0.0
    order2_contact_q_dir = 0.0
    order2_contact_q_phase = 0.0
    order2_contact_q_hms_event = 0.0
    order2_contact_q_delta = 0.0
    order2_contact_q_delta_scale = 1.0
    order2_contact_count_q_tau_s = 0.0
    order2_contact_k_count = 0.0
    order2_contact_k_count_dir = 0.0
    order2_contact_c_count = 0.0
    order2_contact_rt_count = 0.0
    order2_contact_rt_count_dir = 0.0
    order2_contact_rtc_count = 0.0
    order2_contact_count_q_bias = 0.0
    order2_contact_count_q_tau_abs = 0.0
    order2_contact_count_q_tau_signed = 0.0
    order2_contact_count_q_dir = 0.0
    order2_contact_count_q_phase = 0.0
    order2_contact_count_q_hms_event = 0.0
    order2_contact_count_q_delta = 0.0
    order2_contact_count_q_delta_scale = 1.0
    if hasattr(P, "order2_contact") and hasattr(P.order2_contact, "enable") and bool(P.order2_contact.enable):
        order2_contact_enable = True
        src = P.order2_contact
        mode_value = getattr(src, "mode", "torque")
        if isinstance(mode_value, (int, np.integer)):
            order2_contact_mode = int(mode_value)
        else:
            mode_text = str(mode_value).strip().lower()
            if mode_text in ("", "torque", "force"):
                order2_contact_mode = 0
            elif mode_text in ("te", "transmission_error", "delta_h", "deflection"):
                order2_contact_mode = 1
            elif mode_text in ("hybrid", "contact", "contact_te", "te_torque", "resistance_te"):
                order2_contact_mode = 2
            else:
                raise ValueError(f"P.order2_contact.mode unsupported: {mode_value!r}")
        if order2_contact_mode not in (0, 1, 2):
            raise ValueError("P.order2_contact.mode must be 0/torque, 1/te, or 2/hybrid")
        q_source_value = getattr(src, "q_source", "tau")
        if isinstance(q_source_value, (int, np.integer)):
            order2_contact_q_source = int(q_source_value)
        else:
            q_source_text = str(q_source_value).strip().lower()
            if q_source_text in ("", "tau", "load", "tau_tr", "transmitted_load"):
                order2_contact_q_source = 0
            elif q_source_text in ("hms", "hms_sat", "maxwell", "maxwell_sat", "z_hms"):
                order2_contact_q_source = 1
            elif q_source_text in ("mixed", "tau_or_hms", "max_tau_hms"):
                order2_contact_q_source = 2
            elif q_source_text in ("hms_event", "hms_slip", "slip_event", "maxwell_event"):
                order2_contact_q_source = 3
            elif q_source_text in ("mixed_event", "tau_or_hms_event", "max_tau_hms_event"):
                order2_contact_q_source = 4
            elif q_source_text in ("direction", "dir", "motion_direction"):
                order2_contact_q_source = 5
            elif q_source_text in (
                "direction_hold_event",
                "dir_hold_event",
                "direction_hms_hold",
                "dir_hms_hold",
                "direction_event_hold",
                "dir_event_hold",
            ):
                order2_contact_q_source = 6
            elif q_source_text in (
                "direction_flip_event",
                "dir_flip_event",
                "direction_hms_flip",
                "dir_hms_flip",
                "direction_event_flip",
                "dir_event_flip",
            ):
                order2_contact_q_source = 7
            elif q_source_text in (
                "engagement_state",
                "engage_state",
                "contact_state",
                "tooth_flex_state",
                "dynamic_engagement",
            ):
                order2_contact_q_source = 8
            elif q_source_text in (
                "engagement_event",
                "engage_event",
                "contact_event",
                "tooth_flex_event",
                "dynamic_engagement_event",
                "release_reseat_event",
            ):
                order2_contact_q_source = 9
            elif q_source_text in (
                "hardzone_event",
                "hard_zone_event",
                "local_hardzone_event",
                "hardspot_event",
                "local_tooth_event",
            ):
                order2_contact_q_source = 10
            elif q_source_text in (
                "anti_hardzone_event",
                "inverse_hardzone_event",
                "softzone_event",
                "local_softzone_event",
            ):
                order2_contact_q_source = 11
            elif q_source_text in (
                "contact_count_event",
                "tooth_count_event",
                "engaged_tooth_count_event",
                "stiffness_branch_event",
                "branch_transition_event",
            ):
                order2_contact_q_source = 12
            elif q_source_text in (
                "mixed_contact_count_event",
                "engagement_plus_count_event",
                "event_count_mix",
            ):
                order2_contact_q_source = 13
            else:
                raise ValueError(f"P.order2_contact.q_source unsupported: {q_source_value!r}")
        if order2_contact_q_source not in (0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13):
            raise ValueError(
                "P.order2_contact.q_source must be 0/tau, 1/hms_sat, 2/mixed, "
                "3/hms_event, 4/mixed_event, 5/direction, "
                "6/direction_hold_event, 7/direction_flip_event, "
                "8/engagement_state, 9/engagement_event, "
                "10/hardzone_event, 11/anti_hardzone_event, "
                "12/contact_count_event, or 13/mixed_contact_count_event"
            )
        order2_contact_source_amp_rad = float(getattr(src, "source_amp_rad", 0.0))
        order2_contact_phase_rad = float(getattr(src, "phase_rad", 0.0))
        order2_contact_loaded_source_sin_rad = (
            order2_contact_source_amp_rad * np.cos(order2_contact_phase_rad)
        )
        order2_contact_loaded_source_cos_rad = (
            order2_contact_source_amp_rad * np.sin(order2_contact_phase_rad)
        )
        order2_contact_noload_source_sin_rad = float(
            getattr(src, "noload_source_sin_rad", order2_contact_loaded_source_sin_rad)
        )
        order2_contact_noload_source_cos_rad = float(
            getattr(src, "noload_source_cos_rad", order2_contact_loaded_source_cos_rad)
        )
        order2_source_recruitment_onset_Nm = float(
            getattr(src, "source_recruitment_onset_Nm", 25.0)
        )
        order2_source_recruitment_span_Nm = float(
            getattr(src, "source_recruitment_span_Nm", 5.0)
        )
        order2_contact_k0 = float(getattr(src, "k0", 0.0))
        order2_contact_k_abs = float(getattr(src, "k_abs", 0.0))
        order2_contact_k_signed = float(getattr(src, "k_signed", 0.0))
        order2_contact_k_dir = float(getattr(src, "k_dir", 0.0))
        order2_contact_k_release = float(getattr(src, "k_release", 0.0))
        order2_contact_threshold_Nm = float(getattr(src, "threshold_Nm", 0.0))
        order2_contact_threshold_span_Nm = float(getattr(src, "threshold_span_Nm", 1.0))
        order2_contact_power = float(getattr(src, "power", 1.0))
        order2_contact_c0 = float(getattr(src, "c0", 0.0))
        order2_contact_c_abs = float(getattr(src, "c_abs", 0.0))
        if order2_source_recruitment_span_Nm <= 0.0:
            raise ValueError("P.order2_contact.source_recruitment_span_Nm must be > 0")
        order2_contact_q_tau_s = float(getattr(src, "q_tau_s", 0.0))
        order2_contact_threshold_high_Nm = float(getattr(src, "threshold_high_Nm", order2_contact_threshold_Nm))
        order2_contact_threshold_low_Nm = float(getattr(src, "threshold_low_Nm", order2_contact_threshold_Nm))
        order2_contact_q_charge_tau_s = float(getattr(src, "q_charge_tau_s", order2_contact_q_tau_s))
        order2_contact_q_discharge_tau_s = float(getattr(src, "q_discharge_tau_s", order2_contact_q_tau_s))
        order2_contact_k_q = float(getattr(src, "k_q", 0.0))
        order2_contact_k_q_dir = float(getattr(src, "k_q_dir", 0.0))
        order2_contact_c_q = float(getattr(src, "c_q", 0.0))
        order2_contact_rt0 = float(getattr(src, "rt0", getattr(src, "torque_k0", 0.0)))
        order2_contact_rt_q = float(getattr(src, "rt_q", getattr(src, "torque_k_q", 0.0)))
        order2_contact_rt_q_dir = float(getattr(src, "rt_q_dir", getattr(src, "torque_k_q_dir", 0.0)))
        order2_contact_rtc0 = float(getattr(src, "rtc0", getattr(src, "torque_c0", 0.0)))
        order2_contact_rtc_q = float(getattr(src, "rtc_q", getattr(src, "torque_c_q", 0.0)))
        order2_contact_q_bias = float(getattr(src, "q_bias", 0.0))
        order2_contact_q_tau_abs = float(getattr(src, "q_tau_abs", 0.0))
        order2_contact_q_tau_signed = float(getattr(src, "q_tau_signed", 0.0))
        order2_contact_q_dir = float(getattr(src, "q_dir", 0.0))
        order2_contact_q_phase = float(getattr(src, "q_phase", 0.0))
        order2_contact_q_hms_event = float(getattr(src, "q_hms_event", 0.0))
        order2_contact_q_delta = float(getattr(src, "q_delta", 0.0))
        order2_contact_q_delta_scale = float(getattr(src, "q_delta_scale", 1.0))
        order2_contact_count_q_tau_s = float(getattr(src, "count_q_tau_s", 0.0))
        order2_contact_k_count = float(getattr(src, "k_count", 0.0))
        order2_contact_k_count_dir = float(getattr(src, "k_count_dir", 0.0))
        order2_contact_c_count = float(getattr(src, "c_count", 0.0))
        order2_contact_rt_count = float(getattr(src, "rt_count", 0.0))
        order2_contact_rt_count_dir = float(getattr(src, "rt_count_dir", 0.0))
        order2_contact_rtc_count = float(getattr(src, "rtc_count", 0.0))
        order2_contact_count_q_bias = float(getattr(src, "count_q_bias", order2_contact_q_bias))
        order2_contact_count_q_tau_abs = float(getattr(src, "count_q_tau_abs", order2_contact_q_tau_abs))
        order2_contact_count_q_tau_signed = float(getattr(src, "count_q_tau_signed", order2_contact_q_tau_signed))
        order2_contact_count_q_dir = float(getattr(src, "count_q_dir", order2_contact_q_dir))
        order2_contact_count_q_phase = float(getattr(src, "count_q_phase", order2_contact_q_phase))
        order2_contact_count_q_hms_event = float(getattr(src, "count_q_hms_event", order2_contact_q_hms_event))
        order2_contact_count_q_delta = float(getattr(src, "count_q_delta", order2_contact_q_delta))
        order2_contact_count_q_delta_scale = float(getattr(src, "count_q_delta_scale", order2_contact_q_delta_scale))
        if order2_contact_source_amp_rad < 0.0:
            raise ValueError("P.order2_contact.source_amp_rad must be >= 0")
        if order2_contact_threshold_Nm < 0.0:
            raise ValueError("P.order2_contact.threshold_Nm must be >= 0")
        if order2_contact_threshold_span_Nm <= 0.0:
            raise ValueError("P.order2_contact.threshold_span_Nm must be > 0")
        if order2_contact_power <= 0.0:
            raise ValueError("P.order2_contact.power must be > 0")
        if order2_contact_q_tau_s < 0.0:
            raise ValueError("P.order2_contact.q_tau_s must be >= 0")
        if order2_contact_threshold_high_Nm < 0.0:
            raise ValueError("P.order2_contact.threshold_high_Nm must be >= 0")
        if order2_contact_threshold_low_Nm < 0.0:
            raise ValueError("P.order2_contact.threshold_low_Nm must be >= 0")
        if order2_contact_threshold_high_Nm + EPS < order2_contact_threshold_low_Nm:
            raise ValueError("P.order2_contact.threshold_high_Nm must be >= threshold_low_Nm")
        if order2_contact_q_charge_tau_s < 0.0:
            raise ValueError("P.order2_contact.q_charge_tau_s must be >= 0")
        if order2_contact_q_discharge_tau_s < 0.0:
            raise ValueError("P.order2_contact.q_discharge_tau_s must be >= 0")
        if order2_contact_q_delta_scale <= 0.0:
            raise ValueError("P.order2_contact.q_delta_scale must be > 0")
        if order2_contact_count_q_tau_s < 0.0:
            raise ValueError("P.order2_contact.count_q_tau_s must be >= 0")
        if order2_contact_count_q_delta_scale <= 0.0:
            raise ValueError("P.order2_contact.count_q_delta_scale must be > 0")

    # Energy-consistent two-lobe mesh law:
    # U(theta_m, delta) = s(theta_m) * V0(delta - e(theta_m)).
    # Both load-side tooth force and motor-side configurational reaction are
    # derived from U; no independent periodic torque is injected.
    order2_mesh_energy_enable = False
    order2_mesh_rest_error_amp_rad = 0.0
    order2_mesh_rest_error_phase_rad = 0.0
    order2_mesh_rest_error_abs_sin_rad_per_Nm = 0.0
    order2_mesh_rest_error_abs_cos_rad_per_Nm = 0.0
    order2_mesh_stiffness_mod_depth = 0.0
    order2_mesh_stiffness_phase_rad = 0.0
    order2_mesh_loss_mean_ratio = 0.0
    order2_mesh_loss_ripple_ratio = 0.0
    order2_mesh_loss_phase_rad = 0.0
    order2_mesh_loss_preload_Nm = 0.0
    order2_mesh_damping_Nm_s_per_rad = 0.0
    order2_mesh_bulk_damping_Nm_s_per_rad = 0.0
    order2_mesh_local_hms_enable = False
    order2_mesh_backbone_rest_error_enable = True
    order2_mesh_relative_phase = False
    if (
        hasattr(P, "order2_mesh_energy")
        and hasattr(P.order2_mesh_energy, "enable")
        and bool(P.order2_mesh_energy.enable)
    ):
        order2_mesh_energy_enable = True
        src = P.order2_mesh_energy
        order2_mesh_rest_error_amp_rad = float(getattr(src, "rest_error_amp_rad", 0.0))
        order2_mesh_rest_error_phase_rad = float(getattr(src, "rest_error_phase_rad", 0.0))
        order2_mesh_rest_error_abs_sin_rad_per_Nm = float(
            getattr(src, "rest_error_abs_sin_rad_per_Nm", 0.0)
        )
        order2_mesh_rest_error_abs_cos_rad_per_Nm = float(
            getattr(src, "rest_error_abs_cos_rad_per_Nm", 0.0)
        )
        order2_mesh_stiffness_mod_depth = float(getattr(src, "stiffness_mod_depth", 0.0))
        order2_mesh_stiffness_phase_rad = float(getattr(src, "stiffness_phase_rad", 0.0))
        order2_mesh_loss_mean_ratio = float(getattr(src, "loss_mean_ratio", 0.0))
        order2_mesh_loss_ripple_ratio = float(getattr(src, "loss_ripple_ratio", 0.0))
        order2_mesh_loss_phase_rad = float(getattr(src, "loss_phase_rad", 0.0))
        order2_mesh_loss_preload_Nm = float(getattr(src, "loss_preload_Nm", 0.0))
        order2_mesh_damping_Nm_s_per_rad = float(getattr(src, "damping_Nm_s_per_rad", 0.0))
        order2_mesh_bulk_damping_Nm_s_per_rad = float(getattr(src, "bulk_damping_Nm_s_per_rad", 0.0))
        order2_mesh_local_hms_enable = bool(getattr(src, "local_hms_enable", False))
        order2_mesh_backbone_rest_error_enable = bool(
            getattr(src, "backbone_rest_error_enable", True)
        )
        order2_mesh_relative_phase = bool(getattr(src, "relative_mesh_phase", False))
        if order2_mesh_rest_error_amp_rad < 0.0:
            raise ValueError("P.order2_mesh_energy.rest_error_amp_rad must be >= 0")
        if abs(order2_mesh_stiffness_mod_depth) >= 0.95:
            raise ValueError("abs(P.order2_mesh_energy.stiffness_mod_depth) must be < 0.95")
        if order2_mesh_loss_mean_ratio < 0.0:
            raise ValueError("P.order2_mesh_energy.loss_mean_ratio must be >= 0")
        if abs(order2_mesh_loss_ripple_ratio) > order2_mesh_loss_mean_ratio + EPS:
            raise ValueError("abs(loss_ripple_ratio) must be <= loss_mean_ratio")
        if order2_mesh_loss_preload_Nm < 0.0:
            raise ValueError("P.order2_mesh_energy.loss_preload_Nm must be >= 0")
        if order2_mesh_damping_Nm_s_per_rad < 0.0:
            raise ValueError("P.order2_mesh_energy.damping_Nm_s_per_rad must be >= 0")
        if order2_mesh_bulk_damping_Nm_s_per_rad < 0.0:
            raise ValueError("P.order2_mesh_energy.bulk_damping_Nm_s_per_rad must be >= 0")

    order2_flex_mode_enable = False
    order2_flex_mode_stiffness_Nm_per_rad = 0.0
    order2_flex_mode_inertance_kg_m2 = 0.0
    order2_flex_mode_damping_Nm_s_per_rad = 0.0
    if (
        hasattr(P, "order2_flex_mode")
        and hasattr(P.order2_flex_mode, "enable")
        and bool(P.order2_flex_mode.enable)
    ):
        order2_flex_mode_enable = True
        src = P.order2_flex_mode
        order2_flex_mode_stiffness_Nm_per_rad = float(src.stiffness_Nm_per_rad)
        order2_flex_mode_inertance_kg_m2 = float(src.inertance_kg_m2)
        order2_flex_mode_damping_Nm_s_per_rad = float(src.damping_Nm_s_per_rad)
        if not order2_mesh_energy_enable:
            raise ValueError("P.order2_flex_mode requires P.order2_mesh_energy.enable")
        if order2_flex_mode_stiffness_Nm_per_rad <= 0.0:
            raise ValueError("P.order2_flex_mode.stiffness_Nm_per_rad must be > 0")
        if order2_flex_mode_inertance_kg_m2 <= 0.0:
            raise ValueError("P.order2_flex_mode.inertance_kg_m2 must be > 0")
        if order2_flex_mode_damping_Nm_s_per_rad <= 0.0:
            raise ValueError("P.order2_flex_mode.damping_Nm_s_per_rad must be > 0")

    # Series flexspline coordinate. Unlike the legacy parallel
    # dynamic-stiffness arm, this state is part of the transmission
    # deformation and is driven by a load-dependent two-lobe preferred shape.
    order2_flex_series_enable = False
    order2_flex_series_inertance_kg_m2 = 0.0
    order2_flex_series_stiffness_neg_Nm_per_rad = 1.0
    order2_flex_series_damping_neg_Nm_s_per_rad = 1.0
    order2_flex_series_stiffness_pos_Nm_per_rad = 1.0
    order2_flex_series_damping_pos_Nm_s_per_rad = 1.0
    order2_flex_series_side_span_Nm = 5.0
    order2_flex_series_source_neg_sin_rad_per_Nm = 0.0
    order2_flex_series_source_neg_cos_rad_per_Nm = 0.0
    order2_flex_series_source_pos_sin_rad_per_Nm = 0.0
    order2_flex_series_source_pos_cos_rad_per_Nm = 0.0
    order2_flex_series_alignment_power = 2.0
    order2_flex_series_incremental_enable = False
    order2_flex_series_force_neg_sin_ratio = 0.0
    order2_flex_series_force_neg_cos_ratio = 0.0
    order2_flex_series_force_pos_sin_ratio = 0.0
    order2_flex_series_force_pos_cos_ratio = 0.0
    order2_flex_series_force_neg_sin_dir_ratio = 0.0
    order2_flex_series_force_neg_cos_dir_ratio = 0.0
    order2_flex_series_force_pos_sin_dir_ratio = 0.0
    order2_flex_series_force_pos_cos_dir_ratio = 0.0
    order2_flex_series_relative_mesh_phase = False
    order2_flex_series_alignment_floor = 0.0
    order2_flex_series_direction_speed_span_rad_s = 0.01
    order2_flex_series_neutral_stiffness_multiplier = 1.0
    order2_flex_series_low_load_frequency_gain = 0.0
    order2_flex_series_low_load_torque_scale_Nm = 50.0
    order2_flex_series_load_share_torque_Nm = 1e30
    order2_flex_series_load_share_onset_Nm = 0.0
    order2_flex_series_load_transition_onset_Nm = 50.0
    order2_flex_series_load_transition_span_Nm = 10.0
    order2_flex_series_force_neg_sin_load_ratio = 0.0
    order2_flex_series_force_neg_cos_load_ratio = 0.0
    order2_flex_series_force_pos_sin_load_ratio = 0.0
    order2_flex_series_force_pos_cos_load_ratio = 0.0
    order2_flex_series_force_neg_sin_dir_load_ratio = 0.0
    order2_flex_series_force_neg_cos_dir_load_ratio = 0.0
    order2_flex_series_force_pos_sin_dir_load_ratio = 0.0
    order2_flex_series_force_pos_cos_dir_load_ratio = 0.0
    order2_flex_series_envelope_recruitment_enable = False
    order2_flex_series_envelope_force_floor = 1.0
    order2_flex_series_envelope_onset_Nm = 25.0
    order2_flex_series_envelope_span_Nm = 5.0
    order2_flex_series_envelope_charge_tau_s = 0.2
    order2_flex_series_envelope_release_tau_s = 5.0
    order2_flex_series_envelope_low_sin_ratio = 0.0
    order2_flex_series_envelope_low_cos_ratio = 0.0
    if (
        hasattr(P, "order2_flex_series")
        and hasattr(P.order2_flex_series, "enable")
        and bool(P.order2_flex_series.enable)
    ):
        order2_flex_series_enable = True
        src = P.order2_flex_series
        order2_flex_series_inertance_kg_m2 = float(src.inertance_kg_m2)
        order2_flex_series_stiffness_neg_Nm_per_rad = float(src.stiffness_neg_Nm_per_rad)
        order2_flex_series_damping_neg_Nm_s_per_rad = float(src.damping_neg_Nm_s_per_rad)
        order2_flex_series_stiffness_pos_Nm_per_rad = float(src.stiffness_pos_Nm_per_rad)
        order2_flex_series_damping_pos_Nm_s_per_rad = float(src.damping_pos_Nm_s_per_rad)
        order2_flex_series_side_span_Nm = float(getattr(src, "side_span_Nm", 5.0))
        order2_flex_series_source_neg_sin_rad_per_Nm = float(
            getattr(src, "source_neg_sin_rad_per_Nm", 0.0)
        )
        order2_flex_series_source_neg_cos_rad_per_Nm = float(
            getattr(src, "source_neg_cos_rad_per_Nm", 0.0)
        )
        order2_flex_series_source_pos_sin_rad_per_Nm = float(
            getattr(src, "source_pos_sin_rad_per_Nm", 0.0)
        )
        order2_flex_series_source_pos_cos_rad_per_Nm = float(
            getattr(src, "source_pos_cos_rad_per_Nm", 0.0)
        )
        order2_flex_series_alignment_power = float(getattr(src, "alignment_power", 2.0))
        order2_flex_series_incremental_enable = bool(
            getattr(src, "incremental_about_quasistatic", False)
        )
        order2_flex_series_force_neg_sin_ratio = float(
            getattr(src, "force_neg_sin_ratio", 0.0)
        )
        order2_flex_series_force_neg_cos_ratio = float(
            getattr(src, "force_neg_cos_ratio", 0.0)
        )
        order2_flex_series_force_pos_sin_ratio = float(
            getattr(src, "force_pos_sin_ratio", 0.0)
        )
        order2_flex_series_force_pos_cos_ratio = float(
            getattr(src, "force_pos_cos_ratio", 0.0)
        )
        order2_flex_series_force_neg_sin_dir_ratio = float(
            getattr(src, "force_neg_sin_dir_ratio", 0.0)
        )
        order2_flex_series_force_neg_cos_dir_ratio = float(
            getattr(src, "force_neg_cos_dir_ratio", 0.0)
        )
        order2_flex_series_force_pos_sin_dir_ratio = float(
            getattr(src, "force_pos_sin_dir_ratio", 0.0)
        )
        order2_flex_series_force_pos_cos_dir_ratio = float(
            getattr(src, "force_pos_cos_dir_ratio", 0.0)
        )
        order2_flex_series_relative_mesh_phase = bool(
            getattr(src, "relative_mesh_phase", False)
        )
        order2_flex_series_alignment_floor = float(
            getattr(src, "alignment_floor", 0.0)
        )
        order2_flex_series_direction_speed_span_rad_s = float(
            getattr(src, "direction_speed_span_rad_s", 0.01)
        )
        order2_flex_series_neutral_stiffness_multiplier = float(
            getattr(src, "neutral_stiffness_multiplier", 1.0)
        )
        order2_flex_series_low_load_frequency_gain = float(
            getattr(src, "low_load_frequency_gain", 0.0)
        )
        order2_flex_series_low_load_torque_scale_Nm = float(
            getattr(src, "low_load_torque_scale_Nm", 50.0)
        )
        order2_flex_series_load_share_torque_Nm = float(
            getattr(src, "load_share_torque_Nm", 1e30)
        )
        order2_flex_series_load_share_onset_Nm = float(
            getattr(src, "load_share_onset_Nm", 0.0)
        )
        order2_flex_series_load_transition_onset_Nm = float(
            getattr(src, "load_transition_onset_Nm", 50.0)
        )
        order2_flex_series_load_transition_span_Nm = float(
            getattr(src, "load_transition_span_Nm", 10.0)
        )
        order2_flex_series_force_neg_sin_load_ratio = float(
            getattr(src, "force_neg_sin_load_ratio", 0.0)
        )
        order2_flex_series_force_neg_cos_load_ratio = float(
            getattr(src, "force_neg_cos_load_ratio", 0.0)
        )
        order2_flex_series_force_pos_sin_load_ratio = float(
            getattr(src, "force_pos_sin_load_ratio", 0.0)
        )
        order2_flex_series_force_pos_cos_load_ratio = float(
            getattr(src, "force_pos_cos_load_ratio", 0.0)
        )
        order2_flex_series_force_neg_sin_dir_load_ratio = float(
            getattr(src, "force_neg_sin_dir_load_ratio", 0.0)
        )
        order2_flex_series_force_neg_cos_dir_load_ratio = float(
            getattr(src, "force_neg_cos_dir_load_ratio", 0.0)
        )
        order2_flex_series_force_pos_sin_dir_load_ratio = float(
            getattr(src, "force_pos_sin_dir_load_ratio", 0.0)
        )
        order2_flex_series_force_pos_cos_dir_load_ratio = float(
            getattr(src, "force_pos_cos_dir_load_ratio", 0.0)
        )
        order2_flex_series_envelope_recruitment_enable = bool(
            getattr(src, "envelope_recruitment_enable", False)
        )
        order2_flex_series_envelope_force_floor = float(
            getattr(src, "envelope_force_floor", 1.0)
        )
        order2_flex_series_envelope_onset_Nm = float(
            getattr(src, "envelope_onset_Nm", 25.0)
        )
        order2_flex_series_envelope_span_Nm = float(
            getattr(src, "envelope_span_Nm", 5.0)
        )
        order2_flex_series_envelope_charge_tau_s = float(
            getattr(src, "envelope_charge_tau_s", 0.2)
        )
        order2_flex_series_envelope_release_tau_s = float(
            getattr(src, "envelope_release_tau_s", 5.0)
        )
        order2_flex_series_envelope_low_sin_ratio = float(
            getattr(src, "envelope_low_sin_ratio", 0.0)
        )
        order2_flex_series_envelope_low_cos_ratio = float(
            getattr(src, "envelope_low_cos_ratio", 0.0)
        )
        if not order2_mesh_energy_enable:
            raise ValueError("P.order2_flex_series requires P.order2_mesh_energy.enable")
        if order2_flex_series_inertance_kg_m2 <= 0.0:
            raise ValueError("P.order2_flex_series.inertance_kg_m2 must be > 0")
        if order2_flex_series_stiffness_neg_Nm_per_rad <= 0.0 or order2_flex_series_stiffness_pos_Nm_per_rad <= 0.0:
            raise ValueError("P.order2_flex_series side stiffnesses must be > 0")
        if order2_flex_series_damping_neg_Nm_s_per_rad <= 0.0 or order2_flex_series_damping_pos_Nm_s_per_rad <= 0.0:
            raise ValueError("P.order2_flex_series side damping values must be > 0")
        if order2_flex_series_side_span_Nm <= 0.0:
            raise ValueError("P.order2_flex_series.side_span_Nm must be > 0")
        if order2_flex_series_alignment_power <= 0.0:
            raise ValueError("P.order2_flex_series.alignment_power must be > 0")
        if not 0.0 <= order2_flex_series_alignment_floor <= 1.0:
            raise ValueError("P.order2_flex_series.alignment_floor must be within [0, 1]")
        if order2_flex_series_direction_speed_span_rad_s <= 0.0:
            raise ValueError("P.order2_flex_series.direction_speed_span_rad_s must be > 0")
        if order2_flex_series_neutral_stiffness_multiplier <= 0.0:
            raise ValueError("P.order2_flex_series.neutral_stiffness_multiplier must be > 0")
        if order2_flex_series_low_load_frequency_gain < 0.0:
            raise ValueError("P.order2_flex_series.low_load_frequency_gain must be >= 0")
        if order2_flex_series_low_load_torque_scale_Nm <= 0.0:
            raise ValueError("P.order2_flex_series.low_load_torque_scale_Nm must be > 0")
        if order2_flex_series_load_share_torque_Nm <= 0.0:
            raise ValueError("P.order2_flex_series.load_share_torque_Nm must be > 0")
        if order2_flex_series_load_share_onset_Nm < 0.0:
            raise ValueError("P.order2_flex_series.load_share_onset_Nm must be >= 0")
        if order2_flex_series_load_transition_span_Nm <= 0.0:
            raise ValueError("P.order2_flex_series.load_transition_span_Nm must be > 0")
        if not 0.0 <= order2_flex_series_envelope_force_floor <= 1.0:
            raise ValueError("P.order2_flex_series.envelope_force_floor must be within [0, 1]")
        if order2_flex_series_envelope_span_Nm <= 0.0:
            raise ValueError("P.order2_flex_series.envelope_span_Nm must be > 0")
        if order2_flex_series_envelope_charge_tau_s <= 0.0:
            raise ValueError("P.order2_flex_series.envelope_charge_tau_s must be > 0")
        if order2_flex_series_envelope_release_tau_s <= 0.0:
            raise ValueError("P.order2_flex_series.envelope_release_tau_s must be > 0")

    # Wave-generator/housing configurational potential. Its reaction is carried
    # by the fixed housing and therefore appears primarily on the motor side.
    order2_wg_potential_enable = False
    order2_wg_fixed_sin_torque_Nm = 0.0
    order2_wg_fixed_cos_torque_Nm = 0.0
    order2_wg_noload_fixed_sin_torque_Nm = 0.0
    order2_wg_noload_fixed_cos_torque_Nm = 0.0
    order2_wg_relative_sin_torque_Nm = 0.0
    order2_wg_relative_cos_torque_Nm = 0.0
    order2_wg_relative_loss_sin_torque_Nm = 0.0
    order2_wg_relative_loss_cos_torque_Nm = 0.0
    order2_wg_relative_loss_speed_eps_rad_s = 0.10
    order2_wg_load_sin_torque_Nm = 0.0
    order2_wg_load_cos_torque_Nm = 0.0
    order2_wg_load_scale_Nm = 50.0
    order2_wg_coordinate_law_enable = False
    order2_wg_coordinate_stiffness_Nm_per_rad = 0.0
    order2_wg_orientation_sin_torque_Nm = 0.0
    order2_wg_orientation_cos_torque_Nm = 0.0
    order2_wg_load_orientation_sin_torque_Nm = 0.0
    order2_wg_load_orientation_cos_torque_Nm = 0.0
    order2_wg_loss_enable = False
    order2_wg_loss_fixed_sin_torque_Nm = 0.0
    order2_wg_loss_fixed_cos_torque_Nm = 0.0
    order2_wg_loss_load_sin_torque_Nm = 0.0
    order2_wg_loss_load_cos_torque_Nm = 0.0
    order2_wg_loss_orientation_sin_torque_Nm = 0.0
    order2_wg_loss_orientation_cos_torque_Nm = 0.0
    order2_wg_loss_load_orientation_sin_torque_Nm = 0.0
    order2_wg_loss_load_orientation_cos_torque_Nm = 0.0
    order2_wg_loss_envelope_multiplier = 1.0
    if (
        hasattr(P, "order2_wg_potential")
        and hasattr(P.order2_wg_potential, "enable")
        and bool(P.order2_wg_potential.enable)
    ):
        order2_wg_potential_enable = True
        src = P.order2_wg_potential
        order2_wg_fixed_sin_torque_Nm = float(getattr(src, "fixed_sin_torque_Nm", 0.0))
        order2_wg_fixed_cos_torque_Nm = float(getattr(src, "fixed_cos_torque_Nm", 0.0))
        order2_wg_noload_fixed_sin_torque_Nm = float(
            getattr(src, "noload_fixed_sin_torque_Nm", order2_wg_fixed_sin_torque_Nm)
        )
        order2_wg_noload_fixed_cos_torque_Nm = float(
            getattr(src, "noload_fixed_cos_torque_Nm", order2_wg_fixed_cos_torque_Nm)
        )
        order2_wg_relative_sin_torque_Nm = float(getattr(src, "relative_sin_torque_Nm", 0.0))
        order2_wg_relative_cos_torque_Nm = float(getattr(src, "relative_cos_torque_Nm", 0.0))
        order2_wg_relative_loss_sin_torque_Nm = float(
            getattr(src, "relative_loss_sin_torque_Nm", 0.0)
        )
        order2_wg_relative_loss_cos_torque_Nm = float(
            getattr(src, "relative_loss_cos_torque_Nm", 0.0)
        )
        order2_wg_relative_loss_speed_eps_rad_s = float(
            getattr(src, "relative_loss_speed_eps_rad_s", 0.10)
        )
        order2_wg_load_sin_torque_Nm = float(getattr(src, "load_sin_torque_Nm", 0.0))
        order2_wg_load_cos_torque_Nm = float(getattr(src, "load_cos_torque_Nm", 0.0))
        order2_wg_load_scale_Nm = float(getattr(src, "load_scale_Nm", 50.0))
        order2_wg_coordinate_law_enable = bool(getattr(src, "coordinate_law_enable", False))
        order2_wg_coordinate_stiffness_Nm_per_rad = float(
            getattr(src, "coordinate_stiffness_Nm_per_rad", 0.0)
        )
        order2_wg_orientation_sin_torque_Nm = float(getattr(src, "orientation_sin_torque_Nm", 0.0))
        order2_wg_orientation_cos_torque_Nm = float(getattr(src, "orientation_cos_torque_Nm", 0.0))
        order2_wg_load_orientation_sin_torque_Nm = float(
            getattr(src, "load_orientation_sin_torque_Nm", 0.0)
        )
        order2_wg_load_orientation_cos_torque_Nm = float(
            getattr(src, "load_orientation_cos_torque_Nm", 0.0)
        )
        order2_wg_loss_enable = bool(getattr(src, "loss_enable", False))
        order2_wg_loss_fixed_sin_torque_Nm = float(getattr(src, "loss_fixed_sin_torque_Nm", 0.0))
        order2_wg_loss_fixed_cos_torque_Nm = float(getattr(src, "loss_fixed_cos_torque_Nm", 0.0))
        order2_wg_loss_load_sin_torque_Nm = float(getattr(src, "loss_load_sin_torque_Nm", 0.0))
        order2_wg_loss_load_cos_torque_Nm = float(getattr(src, "loss_load_cos_torque_Nm", 0.0))
        order2_wg_loss_orientation_sin_torque_Nm = float(
            getattr(src, "loss_orientation_sin_torque_Nm", 0.0)
        )
        order2_wg_loss_orientation_cos_torque_Nm = float(
            getattr(src, "loss_orientation_cos_torque_Nm", 0.0)
        )
        order2_wg_loss_load_orientation_sin_torque_Nm = float(
            getattr(src, "loss_load_orientation_sin_torque_Nm", 0.0)
        )
        order2_wg_loss_load_orientation_cos_torque_Nm = float(
            getattr(src, "loss_load_orientation_cos_torque_Nm", 0.0)
        )
        order2_wg_loss_envelope_multiplier = float(getattr(src, "loss_envelope_multiplier", 1.0))
        if order2_wg_load_scale_Nm <= 0.0:
            raise ValueError("P.order2_wg_potential.load_scale_Nm must be > 0")
        if order2_wg_relative_loss_speed_eps_rad_s <= 0.0:
            raise ValueError("P.order2_wg_potential.relative_loss_speed_eps_rad_s must be > 0")
        if order2_wg_coordinate_law_enable and order2_wg_coordinate_stiffness_Nm_per_rad <= 0.0:
            raise ValueError(
                "P.order2_wg_potential.coordinate_stiffness_Nm_per_rad must be > 0 "
                "when coordinate_law_enable is true"
            )
        if order2_wg_loss_enable and not order2_wg_coordinate_law_enable:
            raise ValueError("WG contact loss requires coordinate_law_enable")
        if order2_wg_loss_envelope_multiplier < 1.0:
            raise ValueError("P.order2_wg_potential.loss_envelope_multiplier must be >= 1")
    # TE contact enters the same energy-consistent transmission coordinate.
    if order2_mesh_energy_enable and order2_contact_enable and order2_contact_mode != 1:
        raise ValueError("P.order2_mesh_energy and legacy torque/hybrid contact cannot be enabled together")

    if not hasattr(P, "trans") or not hasattr(P.trans, "spring"):
        raise ValueError("P.trans.spring is required")
    spring = P.trans.spring
    spring_speed_nodes, spring_speed_gains = prepare_spring_speed_gain(spring)
    spring_type = str(getattr(spring, "type", "pwl")).strip().lower()
    spring_model = 0
    spring_k1 = float(getattr(spring, "k1", 0.0))
    spring_k0 = float(getattr(spring, "k0", 0.0))
    spring_h0 = float(getattr(spring, "h0", 0.0))
    spring_k1_positive = spring_k1
    spring_k1_negative = spring_k1
    spring_k2_positive = spring_k0
    spring_k2_negative = spring_k0
    spring_k3_positive = spring_k0
    spring_k3_negative = spring_k0
    spring_h1 = spring_h0
    spring_h2 = spring_h0
    spring_h1_positive = spring_h0
    spring_h2_positive = spring_h0
    spring_h1_negative = spring_h0
    spring_h2_negative = spring_h0
    if spring_type in ("pwl", "pwl2", "legacy_pwl"):
        for name in ("k1", "k0", "h0"):
            if not hasattr(spring, name):
                raise ValueError(f"P.trans.spring must contain {name} for type='pwl'")
        if spring_k1 <= 0.0 or spring_k0 <= 0.0 or spring_h0 <= 0.0:
            raise ValueError("P.trans.spring k1, k0, h0 must be > 0")
    elif spring_type in ("asym_pwl3", "asymmetric_pwl3", "pwl3_asym"):
        spring_model = 1
        required = (
            "k1_positive", "k1_negative", "k2_positive", "k2_negative",
            "k3_positive", "k3_negative",
        )
        for name in required:
            if not hasattr(spring, name):
                raise ValueError(f"P.trans.spring must contain {name} for type='asym_pwl3'")
        spring_k1_positive = float(spring.k1_positive)
        spring_k1_negative = float(spring.k1_negative)
        spring_k2_positive = float(spring.k2_positive)
        spring_k2_negative = float(spring.k2_negative)
        spring_k3_positive = float(spring.k3_positive)
        spring_k3_negative = float(spring.k3_negative)
        separate_thresholds = all(hasattr(spring, name) for name in (
            "h1_positive", "h2_positive", "h1_negative", "h2_negative",
        ))
        if separate_thresholds:
            spring_h1_positive = float(spring.h1_positive)
            spring_h2_positive = float(spring.h2_positive)
            spring_h1_negative = float(spring.h1_negative)
            spring_h2_negative = float(spring.h2_negative)
        elif hasattr(spring, "h1") and hasattr(spring, "h2"):
            spring_h1_positive = float(spring.h1)
            spring_h2_positive = float(spring.h2)
            spring_h1_negative = spring_h1_positive
            spring_h2_negative = spring_h2_positive
        else:
            raise ValueError(
                "P.trans.spring requires either h1/h2 or separate positive/negative thresholds"
            )
        spring_h1 = 0.5 * (spring_h1_positive + spring_h1_negative)
        spring_h2 = 0.5 * (spring_h2_positive + spring_h2_negative)
        if min(
            spring_k1_positive, spring_k1_negative,
            spring_k2_positive, spring_k2_negative,
            spring_k3_positive, spring_k3_negative,
        ) <= 0.0:
            raise ValueError("P.trans.spring asymmetric three-segment stiffnesses must be > 0")
        if not (
            0.0 < spring_h1_positive < spring_h2_positive
            and 0.0 < spring_h1_negative < spring_h2_negative
        ):
            raise ValueError(
                "P.trans.spring requires 0 < h1_side < h2_side for both signs"
            )
    else:
        raise ValueError(f"unsupported P.trans.spring.type: {spring_type!r}")

    if not hasattr(P.trans, "hms"):
        raise ValueError("P.trans.hms is required")
    hms_enable = bool(P.trans.hms.enable)
    if hms_enable:
        hms_j = as_row(P.trans.hms.j)
        hms_W = as_row(P.trans.hms.W)
        if hms_j.size != hms_W.size:
            raise ValueError("P.trans.hms.j and P.trans.hms.W must have the same length")
        if hms_j.size < 1:
            raise ValueError("At least 1 Maxwell-slip element is required")
    else:
        hms_j = np.empty(0, dtype=np.float64)
        hms_W = np.empty(0, dtype=np.float64)

    fric_m = P.fric.m
    fric_l = P.fric.l
    validate_friction_model(fric_m, "P.fric.m")
    validate_friction_model(fric_l, "P.fric.l")
    fm_low_boost, fm_low_ws, fm_low_p, fm_low_w_eps = friction_low_speed_params(fric_m, "P.fric.m")
    fl_low_boost, fl_low_ws, fl_low_p, fl_low_w_eps = friction_low_speed_params(fric_l, "P.fric.l")

    if hasattr(P, "hd") and hasattr(P.hd, "enable") and bool(P.hd.enable):
        hd_enable = True
        hd_use_prop = bool(P.hd.use_prop) if hasattr(P.hd, "use_prop") else False
        hd_load = parse_hd_side(P.hd, "load", allow_legacy_top=True)
        hd_motor = parse_hd_side(P.hd, "motor", allow_legacy_top=False)
    else:
        hd_enable = False
        hd_use_prop = False
        hd_load = empty_hd_side()
        hd_motor = empty_hd_side()

    Nenc_m = 2.0 ** enc_bits_m
    Nenc_l = 2.0 ** enc_bits_l
    dtheta_m_enc = 2.0 * np.pi / Nenc_m
    dtheta_l_enc = 2.0 * np.pi / Nenc_l

    Vmax = 0.95 * Vdc / np.sqrt(3.0)
    tol = 1e-12

    nd_i = max(0, matlab_round_scalar(delaytime_i / Ts) - 1)
    nd_w = max(0, matlab_round_scalar(delaytime_w / Ts) - 1)
    nd_th = max(0, matlab_round_scalar(delaytime_theta / Ts) - 1)
    motor_mpc, load_mpc, motor_filt, load_filt = paired_encoder_filter_config(P.enc)
    ic_mu_zeta_ppm = int(round(paired_encoder_filter_zeta(P.enc) * 1_000_000.0))
    if motor_mpc:
        nd_w = nd_th = 0

    alpha_e = R / L
    a_i = np.exp(-alpha_e * Ts)
    b_i = (1.0 / R) * (1.0 - a_i)

    Afb, Bfb, Cfb, Dfb = velocity_loop_filter(
        getattr(P.filt, "velocity_feedback_q16", None), fc_fb, zeta_fb_pct / 100.0, Ts)
    Aout, Bout, Cout, Dout = velocity_loop_filter(
        getattr(P.filt, "velocity_pi_output_q16", None), fc_out, zeta_out_pct / 100.0, Ts)
    Aff, Bff, Cff, Dff = lpf2_zoh(fc_ff, zeta_ff_pct / 100.0, Ts)

    if ffcur_enable:
        Aposff, Bposff, Cposff, Dposff = lpf2_zoh(fc_posref, zeta_posref_pct / 100.0, Ts)
    else:
        Aposff = np.zeros((2, 2), dtype=np.float64)
        Bposff = np.zeros(2, dtype=np.float64)
        Cposff = np.zeros(2, dtype=np.float64)
        Dposff = 0.0

    arcsec2rad = np.pi / (180.0 * 3600.0)
    e_rep_pk_m = rep_arcsec_m * arcsec2rad
    e_rep_pk_l = rep_arcsec_l * arcsec2rad

    scalars = np.array([
        Ts, Kp_i, Ki_i, Kp_w, Ki_w, Kp_theta,
        Nkin, TauG, Jm, Jl, Bm, Bl, Kt, pole_pairs, psi_f,
        Vmax, tol, uImax, iWmax, IqMax,
        spring_k1, spring_k0, spring_h0,
        float(fric_m.Tc), float(fric_m.Ts), float(fric_m.ws), float(fric_m.p), float(fric_m.w_eps),
        float(fric_l.Tc), float(fric_l.Ts), float(fric_l.ws), float(fric_l.p), float(fric_l.w_eps),
        wbias_value, FF_pct / 100.0,
        a_i, b_i, dtheta_m_enc, dtheta_l_enc,
        e_rep_pk_m, e_rep_pk_l, rho_rep_m, rho_rep_l,
        theta_l0,
        Kff_vel, Kff_acc,
        fm_low_boost, fm_low_ws, fm_low_p, fm_low_w_eps,
        fl_low_boost, fl_low_ws, fl_low_p, fl_low_w_eps,
        obs_menc_o1_sin_rad, obs_menc_o1_cos_rad,
        obs_menc_o16_phase_rad, obs_menc_o16_base_rad,
        obs_menc_o16_load_phase_cos_rad, obs_menc_o16_load_phase_sin_rad,
        obs_menc_o16_load_phase_zero_rad,
        obs_menc_o16_low_speed_gain_rad, obs_menc_o16_low_speed_decay_count_s,
        load_o16_gain, load_o16_phase_rad,
        order2_contact_source_amp_rad, order2_contact_phase_rad,
        order2_contact_k0, order2_contact_k_abs, order2_contact_k_signed, order2_contact_k_dir,
        order2_contact_k_release, order2_contact_threshold_Nm, order2_contact_threshold_span_Nm,
        order2_contact_power, order2_contact_c0, order2_contact_c_abs,
        order2_contact_q_tau_s,
        order2_contact_threshold_high_Nm, order2_contact_threshold_low_Nm,
        order2_contact_q_charge_tau_s, order2_contact_q_discharge_tau_s,
        order2_contact_k_q, order2_contact_k_q_dir, order2_contact_c_q,
        order2_contact_rt0, order2_contact_rt_q, order2_contact_rt_q_dir,
        order2_contact_rtc0, order2_contact_rtc_q,
        order2_contact_q_bias, order2_contact_q_tau_abs, order2_contact_q_tau_signed,
        order2_contact_q_dir, order2_contact_q_phase, order2_contact_q_hms_event,
        order2_contact_q_delta, order2_contact_q_delta_scale,
        order2_contact_count_q_tau_s,
        order2_contact_k_count, order2_contact_k_count_dir, order2_contact_c_count,
        order2_contact_rt_count, order2_contact_rt_count_dir, order2_contact_rtc_count,
        order2_contact_count_q_bias, order2_contact_count_q_tau_abs,
        order2_contact_count_q_tau_signed, order2_contact_count_q_dir,
        order2_contact_count_q_phase, order2_contact_count_q_hms_event,
        order2_contact_count_q_delta, order2_contact_count_q_delta_scale,
        order2_mesh_rest_error_amp_rad, order2_mesh_rest_error_phase_rad,
        order2_mesh_stiffness_mod_depth, order2_mesh_stiffness_phase_rad,
        order2_mesh_loss_mean_ratio, order2_mesh_loss_ripple_ratio,
        order2_mesh_loss_phase_rad, order2_mesh_loss_preload_Nm,
        order2_mesh_damping_Nm_s_per_rad,
        order2_mesh_bulk_damping_Nm_s_per_rad,
        order2_wg_fixed_sin_torque_Nm, order2_wg_fixed_cos_torque_Nm,
        order2_wg_load_sin_torque_Nm, order2_wg_load_cos_torque_Nm,
        order2_wg_load_scale_Nm,
        obs_menc_o2_sin_rad, obs_menc_o2_cos_rad,
        order2_wg_coordinate_stiffness_Nm_per_rad,
        order2_wg_orientation_sin_torque_Nm, order2_wg_orientation_cos_torque_Nm,
        order2_wg_load_orientation_sin_torque_Nm, order2_wg_load_orientation_cos_torque_Nm,
        order2_wg_loss_fixed_sin_torque_Nm, order2_wg_loss_fixed_cos_torque_Nm,
        order2_wg_loss_load_sin_torque_Nm, order2_wg_loss_load_cos_torque_Nm,
        order2_wg_loss_orientation_sin_torque_Nm, order2_wg_loss_orientation_cos_torque_Nm,
        order2_wg_loss_load_orientation_sin_torque_Nm,
        order2_wg_loss_load_orientation_cos_torque_Nm,
        order2_wg_loss_envelope_multiplier,
        order2_mesh_rest_error_abs_sin_rad_per_Nm,
        order2_mesh_rest_error_abs_cos_rad_per_Nm,
        order2_flex_mode_stiffness_Nm_per_rad,
        order2_flex_mode_inertance_kg_m2,
        order2_flex_mode_damping_Nm_s_per_rad,
        order2_flex_series_inertance_kg_m2,
        order2_flex_series_stiffness_neg_Nm_per_rad,
        order2_flex_series_damping_neg_Nm_s_per_rad,
        order2_flex_series_stiffness_pos_Nm_per_rad,
        order2_flex_series_damping_pos_Nm_s_per_rad,
        order2_flex_series_side_span_Nm,
        order2_flex_series_source_neg_sin_rad_per_Nm,
        order2_flex_series_source_neg_cos_rad_per_Nm,
        order2_flex_series_source_pos_sin_rad_per_Nm,
        order2_flex_series_source_pos_cos_rad_per_Nm,
        order2_flex_series_alignment_power,
        order2_flex_series_force_neg_sin_ratio,
        order2_flex_series_force_neg_cos_ratio,
        order2_flex_series_force_pos_sin_ratio,
        order2_flex_series_force_pos_cos_ratio,
        order2_flex_series_force_neg_sin_dir_ratio,
        order2_flex_series_force_neg_cos_dir_ratio,
        order2_flex_series_force_pos_sin_dir_ratio,
        order2_flex_series_force_pos_cos_dir_ratio,
        order2_flex_series_alignment_floor,
        order2_flex_series_direction_speed_span_rad_s,
        order2_flex_series_neutral_stiffness_multiplier,
        order2_flex_series_low_load_frequency_gain,
        order2_flex_series_low_load_torque_scale_Nm,
        order2_flex_series_load_share_torque_Nm,
        order2_flex_series_load_share_onset_Nm,
        order2_flex_series_load_transition_onset_Nm,
        order2_flex_series_load_transition_span_Nm,
        order2_flex_series_force_neg_sin_load_ratio,
        order2_flex_series_force_neg_cos_load_ratio,
        order2_flex_series_force_pos_sin_load_ratio,
        order2_flex_series_force_pos_cos_load_ratio,
        order2_flex_series_force_neg_sin_dir_load_ratio,
        order2_flex_series_force_neg_cos_dir_load_ratio,
        order2_flex_series_force_pos_sin_dir_load_ratio,
        order2_flex_series_force_pos_cos_dir_load_ratio,
        obs_menc_o16_load_abs_gain_rad,
        obs_menc_o16_load_signed_gain_rad,
        obs_menc_o16_load_state_decay_count_s,
        obs_menc_o16_load_torque_scale_Nm,
        spring_k1_positive, spring_k1_negative,
        spring_k2_positive, spring_k2_negative,
        spring_k3_positive, spring_k3_negative,
        spring_h1, spring_h2,
        order2_wg_relative_sin_torque_Nm, order2_wg_relative_cos_torque_Nm,
        order2_flex_series_envelope_force_floor,
        order2_flex_series_envelope_onset_Nm,
        order2_flex_series_envelope_span_Nm,
        order2_flex_series_envelope_charge_tau_s,
        order2_flex_series_envelope_release_tau_s,
        order2_flex_series_envelope_low_sin_ratio,
        order2_flex_series_envelope_low_cos_ratio,
        order2_wg_relative_loss_sin_torque_Nm,
        order2_wg_relative_loss_cos_torque_Nm,
        order2_wg_relative_loss_speed_eps_rad_s,
        order2_contact_noload_source_sin_rad,
        order2_contact_noload_source_cos_rad,
        order2_wg_noload_fixed_sin_torque_Nm,
        order2_wg_noload_fixed_cos_torque_Nm,
        order2_source_recruitment_onset_Nm,
        order2_source_recruitment_span_Nm,
        spring_h1_positive, spring_h2_positive,
        spring_h1_negative, spring_h2_negative,
        getattr(getattr(P, 'obs', None), 'load_o1_sin_rad', 0.),
        getattr(getattr(P, 'obs', None), 'load_o1_cos_rad', 0.),
    ], dtype=np.float64)
    sliding = getattr(getattr(P, 'order2_mesh_energy', None), 'rest_error_sliding_phase', None)
    width = float(getattr(sliding, 'transition_speed_rad_s', 1.0))
    if width <= 0.:
        raise ValueError("O2 sliding-phase transition speed must be positive")
    scalars = np.concatenate((scalars, [float(getattr(sliding, 'positive_rad', 0.)),
                                        float(getattr(sliding, 'negative_rad', 0.)), width]))

    flags = np.array(
        [
            int(ctrl_mode),
            int(ffcur_enable),
            int(hd_enable),
            int(hd_use_prop),
            nd_i,
            nd_w,
            nd_th,
            event_substeps,
            int(obs_menc_o1_enable),
            int(obs_menc_o16_enable),
            int(hd_load.theta_source),
            int(hd_load.base_theta_source),
            int(hd_motor.theta_source),
            int(hd_motor.base_theta_source),
            int(load_o16_enable),
            int(load_o16_theta_source),
            int(load_o16_source),
            int(order2_contact_enable),
            int(order2_contact_mode),
            int(order2_contact_q_source),
            int(order2_mesh_energy_enable),
            int(order2_wg_potential_enable),
            int(order2_mesh_local_hms_enable),
            int(order2_mesh_backbone_rest_error_enable),
            int(obs_menc_o2_enable),
            int(order2_wg_coordinate_law_enable),
            int(order2_wg_loss_enable),
            int(order2_flex_mode_enable),
            int(order2_flex_series_enable),
            int(order2_flex_series_incremental_enable),
            int(order2_flex_series_relative_mesh_phase),
            int(order2_mesh_relative_phase),
            spring_model,
            int(order2_flex_series_envelope_recruitment_enable),
            int(hms_enable),
            motor_mpc, load_mpc, motor_filt, load_filt, ic_mu_zeta_ppm,
        ],
        dtype=np.int64,
    )

    relaxation = getattr(P.trans, "relaxation", None)
    coefficients = (0., 0.) if relaxation is None else relaxation_coefficients(
        relaxation.tau_s, relaxation.stiffness_Nm_per_rad, Ts)
    scalars = np.concatenate((scalars, np.asarray(coefficients), pack_coaxial(P)))
    fixture = getattr(P, "trend", ns())
    scalars = np.concatenate((scalars, np.array([
        float(getattr(fixture, key, 0.0)) for key in
        ("fixture_inertia", "fixture_stiffness", "fixture_damping")
    ], dtype=float)))
    # Weight gravity only in the mesh rest-error load proxy. The physical
    # gravity drive and all other contact/flex state laws remain unchanged.
    mesh_error_gravity_weight = float(getattr(
        getattr(P, "order2_mesh_energy", ns()), "rest_error_gravity_weight", 1.0
    ))
    scalars = np.concatenate((scalars, np.array([mesh_error_gravity_weight]), pack_harmonic_mechanics_scalars(P, Fs)))
    field_indices: list[int] = []
    field_names: list[str] = []
    seen_fields: set[str] = set()
    for name in capture_fields:
        if name in seen_fields or name in CORE_RUNTIME_FIELDS:
            continue
        if name not in DBG_FIELDS:
            raise KeyError(f"unknown runtime field {name!r}")
        seen_fields.add(name)
        field_names.append(name)
        field_indices.append(DBG_FIELDS.index(name))
    extra_field_indices = np.asarray(field_indices, dtype=np.int64)
    capture_flags = np.zeros(N_DBG_FIELDS, dtype=np.bool_)
    capture_flags[extra_field_indices] = True

    return PreparedRuntime(
        control_mode=ctrl_mode,
        sample_rate_hz=Fs,
        constitutive_args=(
            hms_j, hms_W,
            as_row(hd_load.orders), as_row(hd_load.ratios), as_row(hd_load.phases),
            as_row(hd_load.base_orders), as_row(hd_load.base_amps), as_row(hd_load.base_phases),
            as_row(hd_motor.orders), as_row(hd_motor.ratios), as_row(hd_motor.phases),
            as_row(hd_motor.base_orders), as_row(hd_motor.base_amps), as_row(hd_motor.base_phases),
            np.ascontiguousarray(Afb, dtype=np.float64), np.ascontiguousarray(Bfb, dtype=np.float64), np.ascontiguousarray(Cfb, dtype=np.float64), float(Dfb),
            np.ascontiguousarray(Aout, dtype=np.float64), np.ascontiguousarray(Bout, dtype=np.float64), np.ascontiguousarray(Cout, dtype=np.float64), float(Dout),
            np.ascontiguousarray(Aff, dtype=np.float64), np.ascontiguousarray(Bff, dtype=np.float64), np.ascontiguousarray(Cff, dtype=np.float64), float(Dff),
            np.ascontiguousarray(Aposff, dtype=np.float64), np.ascontiguousarray(Bposff, dtype=np.float64), np.ascontiguousarray(Cposff, dtype=np.float64), float(Dposff),
        ),
        solver_args=(
            scalars, flags, current_sampling_parameters, backlash_parameters,
            spring_speed_nodes, spring_speed_gains,
            extra_field_indices, capture_flags, int(bool(capture_hms_history)),
        ),
        flags=flags,
        hms_orders=hms_j,
        field_names=tuple(field_names),
        capture_hms_history=bool(capture_hms_history),
    )


def joint_servo_loop_hms_two_inertia_numba(
    ref: np.ndarray,
    t: np.ndarray,
    opti: np.ndarray,
    P: SimpleNamespace,
    ctrl_mode: int = 1,
    rng: np.random.Generator | None = None,
    iq_ff_target: np.ndarray | None = None,
    o2ff_coefficients_A: np.ndarray | None = None,
    o2ff_max_A: float = np.inf,
    o2ff_fade_s: float = 0.0,
    tau_ext_l: float | np.ndarray | AngleTorqueSource | None = None,
    capture_fields: tuple[str, ...] = (),
    capture_hms_history: bool = False,
    runtime_state: RuntimeState | None = None,
    noise_pair: np.ndarray | None = None,
) -> RuntimeExecutionResult:
    """Run the full model with a newly prepared parameter configuration.

    Repeated segments with fixed parameters can use ``prepare_runtime`` once.
    Positive ``tau_ext_l`` is external load-side resistance in N·m.
    """
    prepared = prepare_runtime(
        opti, P, ctrl_mode,
        capture_fields=capture_fields,
        capture_hms_history=capture_hms_history,
    )
    return prepared.run(
        ref, t, rng=rng, iq_ff_target=iq_ff_target,
        o2ff_coefficients_A=o2ff_coefficients_A,
        o2ff_max_A=o2ff_max_A, o2ff_fade_s=o2ff_fade_s,
        tau_ext_l=tau_ext_l, runtime_state=runtime_state, noise_pair=noise_pair,
    )


# Compatibility alias
joint_servo_loop_hms_two_inertia = joint_servo_loop_hms_two_inertia_numba
JointServoLoop_HMS_TwoInertia = joint_servo_loop_hms_two_inertia_numba


@njit(cache=True)
def _matlab_round_scalar_nb(x: float) -> int:
    if x >= 0.0:
        return int(np.floor(x + 0.5))
    return int(np.ceil(x - 0.5))


@njit(cache=True)
def _hardening_spring_pwl_nb(x: float, k1: float, k0: float, h0: float) -> float:
    ax = abs(x)
    if ax <= h0:
        return k1 * x
    if x > 0.0:
        sg = 1.0
    elif x < 0.0:
        sg = -1.0
    else:
        sg = 0.0
    return k0 * x + (k1 - k0) * h0 * sg


@njit(cache=True)
def _hardening_spring_potential_nb(x: float, k1: float, k0: float, h0: float) -> float:
    """Potential whose derivative is _hardening_spring_pwl_nb."""
    ax = abs(x)
    if ax <= h0:
        return 0.5 * k1 * x * x
    v_h0 = 0.5 * k1 * h0 * h0
    return (
        v_h0
        + 0.5 * k0 * (ax * ax - h0 * h0)
        + (k1 - k0) * h0 * (ax - h0)
    )


@njit(cache=True)
def _asymmetric_three_segment_spring_nb(
    x: float,
    k1_positive: float,
    k1_negative: float,
    k2_positive: float,
    k2_negative: float,
    k3_positive: float,
    k3_negative: float,
    h1_positive: float,
    h2_positive: float,
    h1_negative: float,
    h2_negative: float,
) -> float:
    ax = abs(x)
    if x >= 0.0:
        k1 = k1_positive
        k2 = k2_positive
        k3 = k3_positive
        h1 = h1_positive
        h2 = h2_positive
        sign = 1.0
    else:
        k1 = k1_negative
        k2 = k2_negative
        k3 = k3_negative
        h1 = h1_negative
        h2 = h2_negative
        sign = -1.0
    if ax <= h1:
        magnitude = k1 * ax
    elif ax <= h2:
        magnitude = k1 * h1 + k2 * (ax - h1)
    else:
        magnitude = k1 * h1 + k2 * (h2 - h1) + k3 * (ax - h2)
    return sign * magnitude


@njit(cache=True)
def _asymmetric_three_segment_spring_potential_nb(
    x: float,
    k1_positive: float,
    k1_negative: float,
    k2_positive: float,
    k2_negative: float,
    k3_positive: float,
    k3_negative: float,
    h1_positive: float,
    h2_positive: float,
    h1_negative: float,
    h2_negative: float,
) -> float:
    ax = abs(x)
    if x >= 0.0:
        k1 = k1_positive
        k2 = k2_positive
        k3 = k3_positive
        h1 = h1_positive
        h2 = h2_positive
    else:
        k1 = k1_negative
        k2 = k2_negative
        k3 = k3_negative
        h1 = h1_negative
        h2 = h2_negative
    if ax <= h1:
        return 0.5 * k1 * ax * ax
    tau_h1 = k1 * h1
    dx2 = ax - h1
    v_h1 = 0.5 * k1 * h1 * h1
    if ax <= h2:
        return v_h1 + tau_h1 * dx2 + 0.5 * k2 * dx2 * dx2
    span2 = h2 - h1
    tau_h2 = tau_h1 + k2 * span2
    v_h2 = v_h1 + tau_h1 * span2 + 0.5 * k2 * span2 * span2
    dx3 = ax - h2
    return v_h2 + tau_h2 * dx3 + 0.5 * k3 * dx3 * dx3


@njit(cache=True)
def _transmission_spring_torque_nb(
    x: float,
    model: int,
    k1: float,
    k0: float,
    h0: float,
    k1_positive: float,
    k1_negative: float,
    k2_positive: float,
    k2_negative: float,
    k3_positive: float,
    k3_negative: float,
    h1_positive: float,
    h2_positive: float,
    h1_negative: float,
    h2_negative: float,
) -> float:
    if model == 1:
        return _asymmetric_three_segment_spring_nb(
            x,
            k1_positive,
            k1_negative,
            k2_positive,
            k2_negative,
            k3_positive,
            k3_negative,
            h1_positive,
            h2_positive,
            h1_negative,
            h2_negative,
        )
    return _hardening_spring_pwl_nb(x, k1, k0, h0)


@njit(cache=True)
def _transmission_spring_potential_nb(
    x: float,
    model: int,
    k1: float,
    k0: float,
    h0: float,
    k1_positive: float,
    k1_negative: float,
    k2_positive: float,
    k2_negative: float,
    k3_positive: float,
    k3_negative: float,
    h1_positive: float,
    h2_positive: float,
    h1_negative: float,
    h2_negative: float,
) -> float:
    if model == 1:
        return _asymmetric_three_segment_spring_potential_nb(
            x,
            k1_positive,
            k1_negative,
            k2_positive,
            k2_negative,
            k3_positive,
            k3_negative,
            h1_positive,
            h2_positive,
            h1_negative,
            h2_negative,
        )
    return _hardening_spring_potential_nb(x, k1, k0, h0)


@njit(cache=True)
def _sum_hd(orders: np.ndarray, amps: np.ndarray, phases: np.ndarray, theta: float) -> float:
    s = 0.0
    for i in range(orders.size):
        s += amps[i] * np.sin(orders[i] * theta + phases[i])
    return s


@njit(cache=True)
def _obs_menc_o16_error_nb(
    theta_m: float,
    theta_l: float,
    omega_m: float,
    Nkin: float,
    dtheta_l_enc: float,
    phase_rad: float,
    base_rad: float,
    load_phase_cos_rad: float,
    load_phase_sin_rad: float,
    load_phase_zero_rad: float,
    low_speed_gain_rad: float,
    low_speed_decay_count_s: float,
    load_torque_Nm: float,
    load_abs_gain_rad: float,
    load_signed_gain_rad: float,
    load_state_decay_count_s: float,
    load_torque_scale_Nm: float,
) -> float:
    den = Nkin * dtheta_l_enc
    if den > EPS:
        abs_speed_count_s = abs(omega_m) / den
    else:
        abs_speed_count_s = 0.0

    low_speed_extra = 0.0
    if low_speed_gain_rad != 0.0 and low_speed_decay_count_s > EPS:
        low_speed_extra = low_speed_gain_rad * np.exp(-abs_speed_count_s / low_speed_decay_count_s)

    load_state_extra = 0.0
    if load_state_decay_count_s > EPS and load_torque_scale_Nm > EPS:
        tau_norm = load_torque_Nm / load_torque_scale_Nm
        load_state_extra = (
            load_abs_gain_rad * abs(tau_norm) + load_signed_gain_rad * tau_norm
        ) * np.exp(-abs_speed_count_s / load_state_decay_count_s)

    load_phi = theta_l + load_phase_zero_rad
    amp_rad = (
        base_rad
        + load_phase_cos_rad * np.cos(load_phi)
        + load_phase_sin_rad * np.sin(load_phi)
        + low_speed_extra
        + load_state_extra
    )
    return amp_rad * np.sin(16.0 * theta_m + phase_rad)


@njit(cache=True)
def _joint_servo_core_numba(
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
    Afb: np.ndarray,
    Bfb: np.ndarray,
    Cfb: np.ndarray,
    Dfb: float,
    Aout: np.ndarray,
    Bout: np.ndarray,
    Cout: np.ndarray,
    Dout: float,
    Aff: np.ndarray,
    Bff: np.ndarray,
    Cff: np.ndarray,
    Dff: float,
    Aposff: np.ndarray,
    Bposff: np.ndarray,
    Cposff: np.ndarray,
    Dposff: float,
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
    arm_port=None,
    ext_angle_amplitude=0.,
    ext_angle_phase=0.,
):
    backlash_enabled = backlash_parameters[0] != 0.0 and backlash_parameters[1] > 0.0
    backlash_half_gap = 0.5 * backlash_parameters[1]
    backlash_substeps = int(backlash_parameters[2])
    Nsamples = theta_ref.size
    Nhms = hms_j.size

    current_sampling_enable = current_sampling_parameters[0] != 0.0
    current_error_sin_A = current_sampling_parameters[1]
    current_error_cos_A = current_sampling_parameters[2]
    current_electrical_zero_rad = current_sampling_parameters[3]

    Ts = scalars[0]
    Kp_i = scalars[1]
    Ki_i = scalars[2]
    Kp_w = scalars[3]
    Ki_w = scalars[4]
    Kp_theta = scalars[5]
    Nkin = scalars[6]
    TauG = scalars[7]
    Jm = scalars[8]
    Jl = scalars[9]
    Bm = scalars[10]
    Bl = scalars[11]
    Kt = scalars[12]
    pole_pairs = scalars[13]
    psi_f = scalars[14]
    Vmax = scalars[15]
    tol = scalars[16]
    uImax = scalars[17]
    iWmax = scalars[18]
    IqMax = scalars[19]
    spring_k1 = scalars[20]
    spring_k0 = scalars[21]
    spring_h0 = scalars[22]
    fm_Tc = scalars[23]
    fm_Ts = scalars[24]
    fm_ws = scalars[25]
    fm_p = scalars[26]
    fm_w_eps = scalars[27]
    fl_Tc = scalars[28]
    fl_Ts = scalars[29]
    fl_ws = scalars[30]
    fl_p = scalars[31]
    fl_w_eps = scalars[32]
    wbias_value = scalars[33]
    kff = scalars[34]
    a_i = scalars[35]
    b_i = scalars[36]
    dtheta_m_enc = scalars[37]
    dtheta_l_enc = scalars[38]
    e_rep_pk_m = scalars[39]
    e_rep_pk_l = scalars[40]
    rho_rep_m = scalars[41]
    rho_rep_l = scalars[42]
    theta_l0 = scalars[43]
    Kff_vel = scalars[44]
    Kff_acc = scalars[45]
    fm_low_boost = scalars[46]
    fm_low_ws = scalars[47]
    fm_low_p = scalars[48]
    fm_low_w_eps = scalars[49]
    fl_low_boost = scalars[50]
    fl_low_ws = scalars[51]
    fl_low_p = scalars[52]
    fl_low_w_eps = scalars[53]
    obs_menc_o1_sin_rad = scalars[54]
    obs_menc_o1_cos_rad = scalars[55]
    obs_menc_o16_phase_rad = scalars[56]
    obs_menc_o16_base_rad = scalars[57]
    obs_menc_o16_load_phase_cos_rad = scalars[58]
    obs_menc_o16_load_phase_sin_rad = scalars[59]
    obs_menc_o16_load_phase_zero_rad = scalars[60]
    obs_menc_o16_low_speed_gain_rad = scalars[61]
    obs_menc_o16_low_speed_decay_count_s = scalars[62]
    load_o16_gain = scalars[63]
    load_o16_phase_rad = scalars[64]
    order2_contact_source_amp_rad = scalars[65]
    order2_contact_phase_rad = scalars[66]
    order2_contact_k0 = scalars[67]
    order2_contact_k_abs = scalars[68]
    order2_contact_k_signed = scalars[69]
    order2_contact_k_dir = scalars[70]
    order2_contact_k_release = scalars[71]
    order2_contact_threshold_Nm = scalars[72]
    order2_contact_threshold_span_Nm = scalars[73]
    order2_contact_power = scalars[74]
    order2_contact_c0 = scalars[75]
    order2_contact_c_abs = scalars[76]
    order2_contact_q_tau_s = scalars[77]
    order2_contact_threshold_high_Nm = scalars[78]
    order2_contact_threshold_low_Nm = scalars[79]
    order2_contact_q_charge_tau_s = scalars[80]
    order2_contact_q_discharge_tau_s = scalars[81]
    order2_contact_k_q = scalars[82]
    order2_contact_k_q_dir = scalars[83]
    order2_contact_c_q = scalars[84]
    order2_contact_rt0 = scalars[85]
    order2_contact_rt_q = scalars[86]
    order2_contact_rt_q_dir = scalars[87]
    order2_contact_rtc0 = scalars[88]
    order2_contact_rtc_q = scalars[89]
    order2_contact_q_bias = scalars[90]
    order2_contact_q_tau_abs = scalars[91]
    order2_contact_q_tau_signed = scalars[92]
    order2_contact_q_dir = scalars[93]
    order2_contact_q_phase = scalars[94]
    order2_contact_q_hms_event = scalars[95]
    order2_contact_q_delta = scalars[96]
    order2_contact_q_delta_scale = scalars[97]
    order2_contact_count_q_tau_s = scalars[98]
    order2_contact_k_count = scalars[99]
    order2_contact_k_count_dir = scalars[100]
    order2_contact_c_count = scalars[101]
    order2_contact_rt_count = scalars[102]
    order2_contact_rt_count_dir = scalars[103]
    order2_contact_rtc_count = scalars[104]
    order2_contact_count_q_bias = scalars[105]
    order2_contact_count_q_tau_abs = scalars[106]
    order2_contact_count_q_tau_signed = scalars[107]
    order2_contact_count_q_dir = scalars[108]
    order2_contact_count_q_phase = scalars[109]
    order2_contact_count_q_hms_event = scalars[110]
    order2_contact_count_q_delta = scalars[111]
    order2_contact_count_q_delta_scale = scalars[112]
    order2_mesh_rest_error_amp_rad = scalars[113]
    order2_mesh_rest_error_phase_rad = scalars[114]
    order2_mesh_stiffness_mod_depth = scalars[115]
    order2_mesh_stiffness_phase_rad = scalars[116]
    order2_mesh_loss_mean_ratio = scalars[117]
    order2_mesh_loss_ripple_ratio = scalars[118]
    order2_mesh_loss_phase_rad = scalars[119]
    order2_mesh_loss_preload_Nm = scalars[120]
    order2_mesh_damping_Nm_s_per_rad = scalars[121]
    order2_mesh_bulk_damping_Nm_s_per_rad = scalars[122]
    order2_wg_fixed_sin_torque_Nm = scalars[123]
    order2_wg_fixed_cos_torque_Nm = scalars[124]
    order2_wg_load_sin_torque_Nm = scalars[125]
    order2_wg_load_cos_torque_Nm = scalars[126]
    order2_wg_load_scale_Nm = scalars[127]
    obs_menc_o2_sin_rad = scalars[128]
    obs_menc_o2_cos_rad = scalars[129]
    order2_wg_coordinate_stiffness_Nm_per_rad = scalars[130]
    order2_wg_orientation_sin_torque_Nm = scalars[131]
    order2_wg_orientation_cos_torque_Nm = scalars[132]
    order2_wg_load_orientation_sin_torque_Nm = scalars[133]
    order2_wg_load_orientation_cos_torque_Nm = scalars[134]
    order2_wg_loss_fixed_sin_torque_Nm = scalars[135]
    order2_wg_loss_fixed_cos_torque_Nm = scalars[136]
    order2_wg_loss_load_sin_torque_Nm = scalars[137]
    order2_wg_loss_load_cos_torque_Nm = scalars[138]
    order2_wg_loss_orientation_sin_torque_Nm = scalars[139]
    order2_wg_loss_orientation_cos_torque_Nm = scalars[140]
    order2_wg_loss_load_orientation_sin_torque_Nm = scalars[141]
    order2_wg_loss_load_orientation_cos_torque_Nm = scalars[142]
    order2_wg_loss_envelope_multiplier = scalars[143]
    order2_mesh_rest_error_abs_sin_rad_per_Nm = scalars[144]
    order2_mesh_rest_error_abs_cos_rad_per_Nm = scalars[145]
    order2_flex_mode_stiffness_Nm_per_rad = scalars[146]
    order2_flex_mode_inertance_kg_m2 = scalars[147]
    order2_flex_mode_damping_Nm_s_per_rad = scalars[148]
    order2_flex_series_inertance_kg_m2 = scalars[149]
    order2_flex_series_stiffness_neg_Nm_per_rad = scalars[150]
    order2_flex_series_damping_neg_Nm_s_per_rad = scalars[151]
    order2_flex_series_stiffness_pos_Nm_per_rad = scalars[152]
    order2_flex_series_damping_pos_Nm_s_per_rad = scalars[153]
    order2_flex_series_side_span_Nm = scalars[154]
    order2_flex_series_source_neg_sin_rad_per_Nm = scalars[155]
    order2_flex_series_source_neg_cos_rad_per_Nm = scalars[156]
    order2_flex_series_source_pos_sin_rad_per_Nm = scalars[157]
    order2_flex_series_source_pos_cos_rad_per_Nm = scalars[158]
    order2_flex_series_alignment_power = scalars[159]
    order2_flex_series_force_neg_sin_ratio = scalars[160]
    order2_flex_series_force_neg_cos_ratio = scalars[161]
    order2_flex_series_force_pos_sin_ratio = scalars[162]
    order2_flex_series_force_pos_cos_ratio = scalars[163]
    order2_flex_series_force_neg_sin_dir_ratio = scalars[164]
    order2_flex_series_force_neg_cos_dir_ratio = scalars[165]
    order2_flex_series_force_pos_sin_dir_ratio = scalars[166]
    order2_flex_series_force_pos_cos_dir_ratio = scalars[167]
    order2_flex_series_alignment_floor = scalars[168]
    order2_flex_series_direction_speed_span_rad_s = scalars[169]
    order2_flex_series_neutral_stiffness_multiplier = scalars[170]
    order2_flex_series_low_load_frequency_gain = scalars[171]
    order2_flex_series_low_load_torque_scale_Nm = scalars[172]
    order2_flex_series_load_share_torque_Nm = scalars[173]
    order2_flex_series_load_share_onset_Nm = scalars[174]
    order2_flex_series_load_transition_onset_Nm = scalars[175]
    order2_flex_series_load_transition_span_Nm = scalars[176]
    order2_flex_series_force_neg_sin_load_ratio = scalars[177]
    order2_flex_series_force_neg_cos_load_ratio = scalars[178]
    order2_flex_series_force_pos_sin_load_ratio = scalars[179]
    order2_flex_series_force_pos_cos_load_ratio = scalars[180]
    order2_flex_series_force_neg_sin_dir_load_ratio = scalars[181]
    order2_flex_series_force_neg_cos_dir_load_ratio = scalars[182]
    order2_flex_series_force_pos_sin_dir_load_ratio = scalars[183]
    order2_flex_series_force_pos_cos_dir_load_ratio = scalars[184]
    obs_menc_o16_load_abs_gain_rad = scalars[185]
    obs_menc_o16_load_signed_gain_rad = scalars[186]
    obs_menc_o16_load_state_decay_count_s = scalars[187]
    obs_menc_o16_load_torque_scale_Nm = scalars[188]
    spring_k1_positive = scalars[189]
    spring_k1_negative = scalars[190]
    spring_k2_positive = scalars[191]
    spring_k2_negative = scalars[192]
    spring_k3_positive = scalars[193]
    spring_k3_negative = scalars[194]
    spring_h1 = scalars[195]
    spring_h2 = scalars[196]
    order2_wg_relative_sin_torque_Nm = scalars[197]
    order2_wg_relative_cos_torque_Nm = scalars[198]
    order2_flex_series_envelope_force_floor = scalars[199]
    order2_flex_series_envelope_onset_Nm = scalars[200]
    order2_flex_series_envelope_span_Nm = scalars[201]
    order2_flex_series_envelope_charge_tau_s = scalars[202]
    order2_flex_series_envelope_release_tau_s = scalars[203]
    order2_flex_series_envelope_low_sin_ratio = scalars[204]
    order2_flex_series_envelope_low_cos_ratio = scalars[205]
    order2_wg_relative_loss_sin_torque_Nm = scalars[206]
    order2_wg_relative_loss_cos_torque_Nm = scalars[207]
    order2_wg_relative_loss_speed_eps_rad_s = scalars[208]
    order2_contact_noload_source_sin_rad = scalars[209]
    order2_contact_noload_source_cos_rad = scalars[210]
    order2_wg_noload_fixed_sin_torque_Nm = scalars[211]
    order2_wg_noload_fixed_cos_torque_Nm = scalars[212]
    order2_source_recruitment_onset_Nm = scalars[213]
    order2_source_recruitment_span_Nm = scalars[214]
    spring_h1_positive = scalars[215]
    spring_h2_positive = scalars[216]
    spring_h1_negative = scalars[217]
    spring_h2_negative = scalars[218]
    load_o1_sin, load_o1_cos = scalars[219], scalars[220]
    sliding_positive, sliding_negative, sliding_width = scalars[221], scalars[222], scalars[223]

    ctrl_mode = flags[0]
    ffcur_enable = flags[1] != 0
    hd_enable = flags[2] != 0
    hd_use_prop = flags[3] != 0
    nd_i = flags[4]
    nd_w = flags[5]
    nd_th = flags[6]
    event_substeps = flags[7]
    obs_menc_o1_enable = flags[8] != 0
    obs_menc_o16_enable = flags[9] != 0
    hd_l_theta_source = flags[10]
    hd_l_base_theta_source = flags[11]
    hd_m_theta_source = flags[12]
    hd_m_base_theta_source = flags[13]
    load_o16_enable = flags[14] != 0
    load_o16_theta_source = flags[15]
    load_o16_source = flags[16]
    order2_contact_enable = flags[17] != 0
    order2_contact_mode = flags[18]
    order2_contact_q_source = flags[19]
    order2_mesh_energy_enable = flags[20] != 0
    order2_wg_potential_enable = flags[21] != 0
    order2_mesh_local_hms_enable = flags[22] != 0
    order2_mesh_backbone_rest_error_enable = flags[23] != 0
    obs_menc_o2_enable = flags[24] != 0
    order2_wg_coordinate_law_enable = flags[25] != 0
    order2_wg_loss_enable = flags[26] != 0
    order2_flex_mode_enable = flags[27] != 0
    order2_flex_series_enable = flags[28] != 0
    order2_flex_series_incremental_enable = flags[29] != 0
    order2_flex_series_relative_mesh_phase = flags[30] != 0
    order2_mesh_relative_phase = flags[31] != 0
    spring_model = flags[32]
    order2_flex_series_envelope_recruitment_enable = flags[33] != 0
    hms_enable = flags[34] != 0
    motor_mpc, load_mpc = flags[35], flags[36]
    motor_filt = flags[37] if flags.size > 37 else 5
    load_filt = flags[38] if flags.size > 38 else 5
    ic_mu_zeta = (flags[39] * 1.0e-6) if flags.size > 39 else 0.0

    len_i = nd_i + 1
    len_w = nd_w + 1
    len_th = nd_th + 1
    buf_i = state_buf_i
    buf_w = state_buf_w
    buf_th = state_buf_th
    wi = 0
    ww = 0
    wth = 0

    xfb0 = 0.0
    xfb1 = 0.0
    xout0 = 0.0
    xout1 = 0.0
    xff0 = 0.0
    xff1 = 0.0

    xposff0 = theta_ref[0]
    xposff1 = 0.0

    theta_m = Nkin * theta_l0
    omega_m = 0.0
    theta_l = theta_l0
    scalars_base = scalars[:-HARMONIC_MECH_SCALAR_LEN]
    hm_pack = scalars[-HARMONIC_MECH_SCALAR_LEN:]
    o4_sin_rad = hm_pack[0]
    o4_cos_rad = hm_pack[1]
    hm_params = hm_pack[2:]
    coax_mass = scalars_base[-8:-4]
    coax_enabled = coax_mass[0] != 0.0 or arm_port is not None
    if coax_enabled and coax_mass[2] != 0.0 and (ext_angle_amplitude != 0.0 or np.any(tau_ext_l != 0.0)):
        raise ValueError('free coaxial housing requires zero external output torque')
    fixture_J = scalars_base[-4]
    fixture_K = scalars_base[-3]
    fixture_C = scalars_base[-2]
    mesh_error_gravity_weight = scalars_base[-1]
    theta_fixture = theta_l0
    if fixture_J > 0.0:
        theta_fixture -= TauG*np.sin(theta_l0)/fixture_K
    omega_fixture = 0.0
    fixture_force = 0.0
    omega_l = 0.0
    backlash_gap = 0.0
    backlash_gap_rate = 0.0
    backlash_side_previous = 0.0

    z_hms = state_z_hms
    delta_h_prev = theta_m / Nkin - theta_l
    hms_coordinate_prev = delta_h_prev
    initial_gravity = TauG * np.sin(theta_l) if arm_port is None else arm_port[25]
    tau_applied_init_l = initial_gravity + tau_ext_l[0]
    if ext_angle_amplitude != 0.:
        tau_applied_init_l += ext_angle_amplitude * np.sin(theta_l + ext_angle_phase)
    if order2_mesh_local_hms_enable:
        mesh_rest_phase_init = 2.0 * theta_m + order2_mesh_rest_error_phase_rad
        mesh_load_abs_init = abs(tau_applied_init_l + (mesh_error_gravity_weight-1.0)*initial_gravity)
        mesh_rest_sin_init = (
            order2_mesh_rest_error_amp_rad * np.cos(order2_mesh_rest_error_phase_rad)
            + mesh_load_abs_init * order2_mesh_rest_error_abs_sin_rad_per_Nm
        )
        mesh_rest_cos_init = (
            order2_mesh_rest_error_amp_rad * np.sin(order2_mesh_rest_error_phase_rad)
            + mesh_load_abs_init * order2_mesh_rest_error_abs_cos_rad_per_Nm
        )
        hms_coordinate_prev -= (
            mesh_rest_sin_init * np.sin(2.0 * theta_m)
            + mesh_rest_cos_init * np.cos(2.0 * theta_m)
        )

    e_m_o1_init = 0.0
    if obs_menc_o1_enable:
        e_m_o1_init = obs_menc_o1_sin_rad * np.sin(theta_m) + obs_menc_o1_cos_rad * np.cos(theta_m)
    e_m_o2_init = 0.0
    if obs_menc_o2_enable:
        e_m_o2_init = obs_menc_o2_sin_rad * np.sin(2.0 * theta_m) + obs_menc_o2_cos_rad * np.cos(2.0 * theta_m)
    e_m_o16_init = 0.0
    if obs_menc_o16_enable:
        e_m_o16_init = _obs_menc_o16_error_nb(
            theta_m,
            theta_l,
            omega_m,
            Nkin,
            dtheta_l_enc,
            obs_menc_o16_phase_rad,
            obs_menc_o16_base_rad,
            obs_menc_o16_load_phase_cos_rad,
            obs_menc_o16_load_phase_sin_rad,
            obs_menc_o16_load_phase_zero_rad,
            obs_menc_o16_low_speed_gain_rad,
            obs_menc_o16_low_speed_decay_count_s,
            tau_applied_init_l,
            obs_menc_o16_load_abs_gain_rad,
            obs_menc_o16_load_signed_gain_rad,
            obs_menc_o16_load_state_decay_count_s,
            obs_menc_o16_load_torque_scale_Nm,
        )
    motor_input_prev = motor_filtered = theta_m + e_m_o1_init + e_m_o2_init + e_m_o16_init
    motor_filt_v = 0.0
    load_filt_v = 0.0
    theta_m_meas_prev = _matlab_round_scalar_nb(motor_input_prev / dtheta_m_enc) * dtheta_m_enc
    e_l_o1_init = load_o1_sin*np.sin(theta_l) + load_o1_cos*np.cos(theta_l)
    load_input_prev = load_filtered = theta_l + e_l_o1_init
    theta_l_meas_init = _matlab_round_scalar_nb(load_input_prev / dtheta_l_enc) * dtheta_l_enc
    if initialize_state != 0:
        for i in range(len_th):
            buf_th[i] = theta_l_meas_init

    e_rep_m = 0.0
    e_rep_l = 0.0
    I_w = 0.0
    I_i = 0.0
    theta_ref_prev = theta_ref[0]
    omega_ref_prev_for_dbg = 0.0
    theta_ref_ff_prev = theta_ref[0] if ffcur_enable else 0.0
    theta_ref_ff_prevprev = theta_ref_ff_prev
    iq_prev = 0.0
    alpha_l_prev = 0.0
    q_o2_contact = 0.0
    q_o2_count = 0.0
    q_hms_drive = 0.0
    q_hms_event_drive = 0.0
    x_flex_l = delta_h_prev
    omega_x_flex_l = 0.0
    x_flex_series_l = 0.0
    omega_x_flex_series_l = 0.0
    x_flex_series_qs_prev_l = 0.0
    if order2_flex_series_enable and order2_flex_series_incremental_enable:
        flex_series_tau_init = tau_applied_init_l
        flex_series_side_init = np.tanh(
            flex_series_tau_init / order2_flex_series_side_span_Nm
        )
        flex_series_pos_init = 0.5 * (1.0 + flex_series_side_init)
        flex_series_k_init = (
            (1.0 - flex_series_pos_init) * order2_flex_series_stiffness_neg_Nm_per_rad
            + flex_series_pos_init * order2_flex_series_stiffness_pos_Nm_per_rad
        )
        x_flex_series_l = flex_series_tau_init / flex_series_k_init
        x_flex_series_qs_prev_l = x_flex_series_l
    tau_tr_main_prev_l = tau_applied_init_l
    flex_series_load_envelope_Nm = abs(tau_tr_main_prev_l)
    source_recruitment_q_prev = 0.5 * (
        1.0
        + np.tanh(
            (flex_series_load_envelope_Nm - order2_source_recruitment_onset_Nm)
            / order2_source_recruitment_span_Nm
        )
    )
    if order2_flex_mode_enable and order2_mesh_energy_enable:
        flex_load_abs_init = abs(tau_applied_init_l + (mesh_error_gravity_weight-1.0)*TauG*np.sin(theta_l))
        flex_rest_sin_init = (
            order2_mesh_rest_error_amp_rad * np.cos(order2_mesh_rest_error_phase_rad)
            + flex_load_abs_init * order2_mesh_rest_error_abs_sin_rad_per_Nm
        )
        flex_rest_cos_init = (
            order2_mesh_rest_error_amp_rad * np.sin(order2_mesh_rest_error_phase_rad)
            + flex_load_abs_init * order2_mesh_rest_error_abs_cos_rad_per_Nm
        )
        x_flex_l -= (
            flex_rest_sin_init * np.sin(2.0 * theta_m)
            + flex_rest_cos_init * np.cos(2.0 * theta_m)
        )

    if initialize_state == 0:
        xfb0 = state_values[S_XFB0]
        xfb1 = state_values[S_XFB1]
        xout0 = state_values[S_XOUT0]
        xout1 = state_values[S_XOUT1]
        xff0 = state_values[S_XFF0]
        xff1 = state_values[S_XFF1]
        xposff0 = state_values[S_XPOSFF0]
        xposff1 = state_values[S_XPOSFF1]
        theta_m = state_values[S_THETA_M]
        omega_m = state_values[S_OMEGA_M]
        theta_l = state_values[S_THETA_L]
        omega_l = state_values[S_OMEGA_L]
        delta_h_prev = state_values[S_DELTA_H_PREV]
        hms_coordinate_prev = state_values[S_HMS_COORDINATE_PREV]
        theta_m_meas_prev = state_values[S_THETA_M_MEAS_PREV]
        motor_input_prev, motor_filtered, load_input_prev, load_filtered = state_values[S_ENCODER_FILTER:S_MEMORY_TWIST]
        motor_filt_v = state_values[S_ENCODER_FILTER_V]
        load_filt_v = state_values[S_ENCODER_FILTER_V + 1]
        e_rep_m = state_values[S_E_REP_M]
        e_rep_l = state_values[S_E_REP_L]
        I_w = state_values[S_I_W]
        I_i = state_values[S_I_I]
        theta_ref_prev = state_values[S_THETA_REF_PREV]
        omega_ref_prev_for_dbg = state_values[S_OMEGA_REF_PREV_FOR_DBG]
        theta_ref_ff_prev = state_values[S_THETA_REF_FF_PREV]
        theta_ref_ff_prevprev = state_values[S_THETA_REF_FF_PREVPREV]
        iq_prev = state_values[S_IQ_PREV]
        alpha_l_prev = state_values[S_ALPHA_L_PREV]
        q_o2_contact = state_values[S_Q_O2_CONTACT]
        q_o2_count = state_values[S_Q_O2_COUNT]
        q_hms_drive = state_values[S_Q_HMS_DRIVE]
        q_hms_event_drive = state_values[S_Q_HMS_EVENT_DRIVE]
        if not hms_enable:
            q_hms_drive = 0.0
            q_hms_event_drive = 0.0
        x_flex_l = state_values[S_X_FLEX_L]
        omega_x_flex_l = state_values[S_OMEGA_X_FLEX_L]
        if order2_flex_series_enable:
            x_flex_series_l = state_values[S_X_FLEX_SERIES_L]
            omega_x_flex_series_l = state_values[S_OMEGA_X_FLEX_SERIES_L]
            x_flex_series_qs_prev_l = state_values[S_X_FLEX_SERIES_QS_PREV_L]
            flex_series_load_envelope_Nm = state_values[S_FLEX_SERIES_LOAD_ENVELOPE_NM]
        tau_tr_main_prev_l = state_values[S_TAU_TR_MAIN_PREV_L]
        source_recruitment_q_prev = state_values[S_SOURCE_RECRUITMENT_Q_PREV]
        backlash_gap = state_values[S_BACKLASH_GAP]
        backlash_gap_rate = state_values[S_BACKLASH_GAP_RATE]
        backlash_side_previous = state_values[S_BACKLASH_CONTACT_SIDE]
        theta_fixture = state_values[S_THETA_FIXTURE]
        omega_fixture = state_values[S_OMEGA_FIXTURE]
        wi = state_indices[SI_WI]
        ww = state_indices[SI_WW]
        wth = state_indices[SI_WTH]

    sample_base = state_indices[SI_SAMPLE_INDEX] if initialize_state == 0 else 0

    y = np.zeros(Nsamples, dtype=np.float64)
    core_hist = np.empty((len(CORE_HISTORY_FIELDS), Nsamples), dtype=np.float64)
    extra_hist = np.empty((extra_field_indices.size, Nsamples), dtype=np.float64)
    is_vsat = np.zeros(Nsamples, dtype=np.bool_)
    if capture_hms_history:
        z_hms_hist = np.empty((Nsamples, Nhms), dtype=np.float64)
    else:
        z_hms_hist = np.empty((0, 0), dtype=np.float64)

    sqrt_rep_m = np.sqrt(max(0.0, 1.0 - rho_rep_m * rho_rep_m)) * (e_rep_pk_m / 3.0)
    sqrt_rep_l = np.sqrt(max(0.0, 1.0 - rho_rep_l * rho_rep_l)) * (e_rep_pk_l / 3.0)

    denom_m = Jm / Ts + Bm
    denom_l = Jl / Ts + Bl
    if denom_m <= 0.0 or denom_l <= 0.0:
        raise ValueError("Implicit damping update requires J/Ts + B > 0")

    coax_work = np.zeros(len(COAX_FIELDS))
    coax_events = np.zeros((1, 3))
    coax_fixture = np.array([0., 0., fixture_J, fixture_K, fixture_C, 0.])
    coax_z = 0.0
    coax_vz = 0.0
    stress_decay, stress_gain = scalars_base[-10], scalars_base[-9]
    stress_previous = np.nan if initialize_state else state_values[S_MEMORY_TWIST]
    stress = 0. if initialize_state else state_values[S_MEMORY_TORQUE]
    hm_state = np.zeros(HARMONIC_MECH_STATE_DIM, dtype=np.float64)
    if not initialize_state:
        for _si in range(HARMONIC_MECH_STATE_DIM):
            hm_state[_si] = state_values[S_HARMONIC_MECH + _si]
    for k in range(Nsamples):
        sample_index = sample_base + k
        theta_m_k = theta_m
        omega_m_k = omega_m
        theta_l_k = theta_l
        omega_l_k = omega_l
        spring_speed_gain_k = spring_speed_gain_nb(omega_l_k, spring_speed_nodes, spring_speed_gains)
        x_flex_l_k = x_flex_l
        omega_x_flex_l_k = omega_x_flex_l
        x_flex_series_l_k = x_flex_series_l
        omega_x_flex_series_l_k = omega_x_flex_series_l
        x_flex_series_qs_prev_l_k = x_flex_series_qs_prev_l

        backlash_contact_side = 2.0
        backlash_events = 0.0
        theta_l_ideal_k = theta_m_k / Nkin
        omega_l_ideal_k = omega_m_k / Nkin
        transmission_deflection_l_k = theta_l_ideal_k - theta_l_k
        transmission_deflection_rate_l_k = omega_l_ideal_k - omega_l_k
        delta_h_k = transmission_deflection_l_k
        delta_h_dot_k = transmission_deflection_rate_l_k
        physical_delta_k = delta_h_k
        physical_delta_dot_k = delta_h_dot_k
        contact_delta_k = physical_delta_k
        contact_delta_dot_k = physical_delta_dot_k
        if backlash_enabled and not (order2_mesh_energy_enable and order2_mesh_backbone_rest_error_enable):
            (delta_h_k, delta_h_dot_k, backlash_gap, backlash_gap_rate,
             backlash_contact_side) = backlash_deflection(contact_delta_k, contact_delta_dot_k, backlash_half_gap)

        source_recruitment_q_k = 0.5 * (
            1.0
            + np.tanh(
                (flex_series_load_envelope_Nm - order2_source_recruitment_onset_Nm)
                / order2_source_recruitment_span_Nm
            )
        )
        source_recruitment_q_dot_k = (
            source_recruitment_q_k - source_recruitment_q_prev
        ) / Ts
        source_recruitment_q_prev = source_recruitment_q_k

        tau_g_l_k = TauG * np.sin(theta_l_k) if arm_port is None else arm_port[25]
        if fixture_J > 0.0 and coax_enabled:
            tau_g_l_k = TauG * np.sin(theta_fixture)
        tau_ext_l_k = tau_ext_l[k]
        if ext_angle_amplitude != 0.:
            tau_ext_l_k += ext_angle_amplitude * np.sin(theta_l_k + ext_angle_phase)
        tau_applied_l_k = tau_g_l_k + tau_ext_l_k
        tau_fl_nl_k = _stribeck_friction_nb(
            omega_l_k, fl_Tc, fl_Ts, fl_ws, fl_p, fl_w_eps, fl_low_boost, fl_low_ws, fl_low_p, fl_low_w_eps
        )
        tau_load_f_pre_k = tau_fl_nl_k + Bl * omega_l_k

        tau_o2_contact_l_k = 0.0
        tau_o2_contact_state_l_k = 0.0
        e2_contact_l_k = 0.0
        de2_contact_l_k = 0.0
        e2_contact_drive_l_k = 0.0
        de2_contact_drive_l_k = 0.0
        q_o2_contact_k = q_o2_contact
        q_o2_count_k = q_o2_count
        u_o2_engage_k = 0.0
        u_o2_count_k = 0.0
        hms_o2_release_drive_k = 0.0
        o2_engage_event_k = 0.0
        o2_hardzone_window_k = 0.0
        o2_contact_count_event_k = 0.0
        contact_stiffness_l_k = 0.0
        contact_damping_l_k = 0.0
        contact_torque_stiffness_l_k = 0.0
        contact_torque_damping_l_k = 0.0
        o2_mesh_scale_k = 1.0
        o2_mesh_rest_error_l_k = 0.0
        o2_mesh_potential_J_k = 0.0
        tau_o2_mesh_config_m_k = 0.0
        tau_o2_mesh_config_l_k = 0.0
        tau_o2_hms_config_m_k = 0.0
        tau_o2_mesh_load_delta_l_k = 0.0
        o2_mesh_loss_ratio_k = 0.0
        o2_mesh_normal_load_l_k = 0.0
        tau_o2_mesh_loss_m_k = 0.0
        o2_mesh_deflection_rate_l_k = 0.0
        mesh_deflection_l_k = delta_h_k
        dmesh_rest_dtheta_m_k = 0.0
        tau_o2_mesh_damp_l_k = 0.0
        tau_o2_mesh_damp_config_m_k = 0.0
        tau_o2_mesh_damp_config_l_k = 0.0
        tau_o2_mesh_bulk_damp_l_k = 0.0
        o2_mesh_damp_a_m_k = 1.0 / Nkin
        o2_mesh_damp_a_l_k = -1.0
        alpha_x_flex_l_k = 0.0
        tau_flex_el_l_k = 0.0
        tau_flex_damp_l_k = 0.0
        x0_flex_series_l_k = 0.0
        x0dot_flex_series_l_k = 0.0
        dx0_flex_series_dtheta_m_k = 0.0
        tau_flex_series_internal_l_k = 0.0
        tau_flex_series_config_m_k = 0.0
        flex_series_side_state_k = 0.0
        flex_series_alignment_k = 0.0
        flex_series_stiffness_k = 0.0
        flex_series_damping_k = 0.0
        flex_series_force_drive_l_k = 0.0
        flex_series_state_tau_k = 0.0
        flex_series_balance_drive_k = 0.0
        d_flex_series_force_dtheta_m_k = 0.0
        x_flex_series_qs_l_k = 0.0
        omega_x_flex_series_qs_l_k = 0.0
        x_flex_series_dynamic_l_k = x_flex_series_l_k
        omega_x_flex_series_dynamic_l_k = omega_x_flex_series_l_k
        tau_flex_config_m_k = 0.0
        o2_wg_potential_J_k = 0.0
        tau_o2_wg_m_k = 0.0
        tau_o2_wg_state_l_k = 0.0
        tau_o2_wg_load_l_k = 0.0
        o2_wg_orientation_sin_k = 0.0
        o2_wg_coordinate_state_k = 0.0
        tau_o2_wg_loss_m_k = 0.0
        o2_wg_loss_envelope_k = 0.0
        o2_wg_loss_power_k = 0.0
        if order2_mesh_energy_enable:
            tau_o2_contact_state_l_k = tau_applied_l_k + tau_load_f_pre_k + Jl * alpha_l_prev
        if coax_enabled:
            # Previous applied mesh-port reaction includes the condensed mass cross term.
            tau_o2_contact_state_l_k = tau_tr_main_prev_l
        if order2_contact_enable:
            if not coax_enabled:
                tau_o2_contact_state_l_k = tau_applied_l_k + tau_load_f_pre_k + Jl * alpha_l_prev
            tau_o2_state_abs_l_k = abs(tau_o2_contact_state_l_k)
            tau_o2_state_pow_l_k = tau_o2_state_abs_l_k ** order2_contact_power
            tau_o2_state_scale_l_k = order2_contact_threshold_Nm
            if tau_o2_state_scale_l_k <= EPS:
                tau_o2_state_scale_l_k = 80.0

            dir_sign_contact_l = 0.0
            if omega_l_k > EPS:
                dir_sign_contact_l = 1.0
            elif omega_l_k < -EPS:
                dir_sign_contact_l = -1.0

            phase_o2_contact_l_k = 2.0 * theta_m_k + order2_contact_phase_rad
            g2_contact_l_k = np.sin(phase_o2_contact_l_k)

            release_arg = (
                (tau_o2_state_abs_l_k - order2_contact_threshold_Nm)
                / order2_contact_threshold_span_Nm
            )
            if release_arg > 60.0:
                release_o2_l_k = 1.0
            elif release_arg < -60.0:
                release_o2_l_k = 0.0
            else:
                release_o2_l_k = 1.0 / (1.0 + np.exp(-release_arg))

            q_target_tau_o2_l_k = release_o2_l_k
            if order2_contact_threshold_high_Nm > order2_contact_threshold_low_Nm + EPS:
                if tau_o2_state_abs_l_k >= order2_contact_threshold_high_Nm:
                    q_target_tau_o2_l_k = 1.0
                elif tau_o2_state_abs_l_k <= order2_contact_threshold_low_Nm:
                    q_target_tau_o2_l_k = 0.0
                else:
                    q_target_tau_o2_l_k = q_o2_contact

            q_hms_drive_k = q_hms_drive
            if q_hms_drive_k < 0.0:
                q_hms_drive_k = 0.0
            elif q_hms_drive_k > 1.0:
                q_hms_drive_k = 1.0
            q_hms_event_drive_k = q_hms_event_drive
            if q_hms_event_drive_k < 0.0:
                q_hms_event_drive_k = 0.0
            elif q_hms_event_drive_k > 1.0:
                q_hms_event_drive_k = 1.0
            hms_o2_release_drive_k = q_hms_event_drive_k
            q_target_dir_o2_l_k = q_o2_contact
            if dir_sign_contact_l >= 0.0:
                q_target_dir_o2_l_k = 0.0
            elif dir_sign_contact_l < 0.0:
                q_target_dir_o2_l_k = 1.0
            delta_drive_o2_l_k = delta_h_dot_k / order2_contact_q_delta_scale
            u_o2_engage_k = (
                order2_contact_q_bias
                + order2_contact_q_tau_abs * (tau_o2_state_abs_l_k / tau_o2_state_scale_l_k)
                + order2_contact_q_tau_signed * (tau_o2_contact_state_l_k / tau_o2_state_scale_l_k)
                + order2_contact_q_dir * dir_sign_contact_l
                + order2_contact_q_phase * g2_contact_l_k
                + order2_contact_q_hms_event * hms_o2_release_drive_k
                + order2_contact_q_delta * delta_drive_o2_l_k
            )
            if u_o2_engage_k > 60.0:
                q_target_engage_o2_l_k = 1.0
            elif u_o2_engage_k < -60.0:
                q_target_engage_o2_l_k = 0.0
            else:
                q_target_engage_o2_l_k = 1.0 / (1.0 + np.exp(-u_o2_engage_k))
            o2_engage_event_k = 4.0 * q_target_engage_o2_l_k * (1.0 - q_target_engage_o2_l_k)
            delta_drive_count_o2_l_k = delta_h_dot_k / order2_contact_count_q_delta_scale
            u_o2_count_k = (
                order2_contact_count_q_bias
                + order2_contact_count_q_tau_abs * (tau_o2_state_abs_l_k / tau_o2_state_scale_l_k)
                + order2_contact_count_q_tau_signed * (tau_o2_contact_state_l_k / tau_o2_state_scale_l_k)
                + order2_contact_count_q_dir * dir_sign_contact_l
                + order2_contact_count_q_phase * g2_contact_l_k
                + order2_contact_count_q_hms_event * hms_o2_release_drive_k
                + order2_contact_count_q_delta * delta_drive_count_o2_l_k
            )
            if u_o2_count_k > 60.0:
                q_target_count_state_o2_l_k = 1.0
            elif u_o2_count_k < -60.0:
                q_target_count_state_o2_l_k = 0.0
            else:
                q_target_count_state_o2_l_k = 1.0 / (1.0 + np.exp(-u_o2_count_k))
            o2_hardzone_window_k = 0.5 + 0.5 * g2_contact_l_k
            if o2_hardzone_window_k < 0.0:
                o2_hardzone_window_k = 0.0
            elif o2_hardzone_window_k > 1.0:
                o2_hardzone_window_k = 1.0
            o2_count_event_base_k = 4.0 * q_target_count_state_o2_l_k * (1.0 - q_target_count_state_o2_l_k)
            o2_contact_count_event_k = 4.0 * o2_count_event_base_k * (1.0 - o2_count_event_base_k)

            if sample_index == 0:
                q_o2_count = o2_contact_count_event_k
            if order2_contact_count_q_tau_s > EPS:
                q_count_alpha = 1.0 - np.exp(-Ts / order2_contact_count_q_tau_s)
                q_o2_count = q_o2_count + q_count_alpha * (o2_contact_count_event_k - q_o2_count)
            else:
                q_o2_count = o2_contact_count_event_k
            q_o2_count_k = q_o2_count

            q_target_o2_l_k = q_target_tau_o2_l_k
            if order2_contact_q_source == 1:
                q_target_o2_l_k = q_hms_drive_k
            elif order2_contact_q_source == 2:
                if q_hms_drive_k > q_target_tau_o2_l_k:
                    q_target_o2_l_k = q_hms_drive_k
            elif order2_contact_q_source == 3:
                q_target_o2_l_k = q_hms_event_drive_k
            elif order2_contact_q_source == 4:
                if q_hms_event_drive_k > q_target_tau_o2_l_k:
                    q_target_o2_l_k = q_hms_event_drive_k
            elif order2_contact_q_source == 5:
                q_target_o2_l_k = q_target_dir_o2_l_k
            elif order2_contact_q_source == 6:
                q_target_o2_l_k = q_target_dir_o2_l_k + q_hms_event_drive_k * (
                    q_o2_contact - q_target_dir_o2_l_k
                )
            elif order2_contact_q_source == 7:
                q_target_o2_l_k = q_target_dir_o2_l_k + q_hms_event_drive_k * (
                    1.0 - 2.0 * q_target_dir_o2_l_k
                )
            elif order2_contact_q_source == 8:
                q_target_o2_l_k = q_target_engage_o2_l_k
            elif order2_contact_q_source == 9:
                q_target_o2_l_k = o2_engage_event_k
            elif order2_contact_q_source == 10:
                q_target_o2_l_k = o2_engage_event_k * o2_hardzone_window_k
            elif order2_contact_q_source == 11:
                q_target_o2_l_k = o2_engage_event_k * (1.0 - o2_hardzone_window_k)
            elif order2_contact_q_source == 12:
                q_target_o2_l_k = o2_contact_count_event_k
            elif order2_contact_q_source == 13:
                q_target_o2_l_k = 0.5 * (o2_engage_event_k + o2_contact_count_event_k)

            if sample_index == 0:
                q_o2_contact = q_target_o2_l_k
            q_tau_eff = order2_contact_q_tau_s
            if q_target_o2_l_k >= q_o2_contact and order2_contact_q_charge_tau_s > 0.0:
                q_tau_eff = order2_contact_q_charge_tau_s
            elif q_target_o2_l_k < q_o2_contact and order2_contact_q_discharge_tau_s > 0.0:
                q_tau_eff = order2_contact_q_discharge_tau_s
            if q_tau_eff > EPS:
                q_alpha = 1.0 - np.exp(-Ts / q_tau_eff)
                q_o2_contact = q_o2_contact + q_alpha * (q_target_o2_l_k - q_o2_contact)
            else:
                q_o2_contact = q_target_o2_l_k
            q_o2_contact_k = q_o2_contact

            contact_stiffness_l_k = (
                order2_contact_k0
                + order2_contact_k_abs * tau_o2_state_pow_l_k
                + order2_contact_k_signed * tau_o2_contact_state_l_k
                + order2_contact_k_dir * dir_sign_contact_l * tau_o2_state_abs_l_k
                + order2_contact_k_release * release_o2_l_k
                + order2_contact_k_q * q_o2_contact_k
                + order2_contact_k_q_dir * dir_sign_contact_l * q_o2_contact_k
                + order2_contact_k_count * q_o2_count_k
                + order2_contact_k_count_dir * dir_sign_contact_l * q_o2_count_k
            )
            contact_damping_l_k = (
                order2_contact_c0
                + order2_contact_c_abs * tau_o2_state_pow_l_k
                + order2_contact_c_q * q_o2_contact_k
                + order2_contact_c_count * q_o2_count_k
            )
            contact_torque_stiffness_l_k = (
                order2_contact_rt0
                + order2_contact_rt_q * q_o2_contact_k
                + order2_contact_rt_q_dir * dir_sign_contact_l * q_o2_contact_k
                + order2_contact_rt_count * q_o2_count_k
                + order2_contact_rt_count_dir * dir_sign_contact_l * q_o2_count_k
            )
            contact_torque_damping_l_k = (
                order2_contact_rtc0
                + order2_contact_rtc_q * q_o2_contact_k
                + order2_contact_rtc_count * q_o2_count_k
            )

            order2_contact_loaded_source_sin_rad_k = (
                order2_contact_source_amp_rad * np.cos(order2_contact_phase_rad)
            )
            order2_contact_loaded_source_cos_rad_k = (
                order2_contact_source_amp_rad * np.sin(order2_contact_phase_rad)
            )
            order2_contact_source_sin_rad_k = (
                (1.0 - source_recruitment_q_k) * order2_contact_noload_source_sin_rad
                + source_recruitment_q_k * order2_contact_loaded_source_sin_rad_k
            )
            order2_contact_source_cos_rad_k = (
                (1.0 - source_recruitment_q_k) * order2_contact_noload_source_cos_rad
                + source_recruitment_q_k * order2_contact_loaded_source_cos_rad_k
            )
            order2_contact_source_q_sin_delta_rad_k = (
                order2_contact_loaded_source_sin_rad_k
                - order2_contact_noload_source_sin_rad
            )
            order2_contact_source_q_cos_delta_rad_k = (
                order2_contact_loaded_source_cos_rad_k
                - order2_contact_noload_source_cos_rad
            )
            order2_contact_base_phase_k = 2.0 * theta_m_k
            order2_contact_base_sin_k = np.sin(order2_contact_base_phase_k)
            order2_contact_base_cos_k = np.cos(order2_contact_base_phase_k)
            e2_base_l_k = (
                order2_contact_source_sin_rad_k * order2_contact_base_sin_k
                + order2_contact_source_cos_rad_k * order2_contact_base_cos_k
            )
            de2_base_l_k = (
                2.0
                * omega_m_k
                * (
                    order2_contact_source_sin_rad_k * order2_contact_base_cos_k
                    - order2_contact_source_cos_rad_k * order2_contact_base_sin_k
                )
                + source_recruitment_q_dot_k
                * (
                    order2_contact_source_q_sin_delta_rad_k * order2_contact_base_sin_k
                    + order2_contact_source_q_cos_delta_rad_k * order2_contact_base_cos_k
                )
            )
            e2_contact_drive_l_k = e2_base_l_k
            de2_contact_drive_l_k = de2_base_l_k
            if order2_contact_mode == 1 or order2_contact_mode == 2:
                e2_contact_l_k = contact_stiffness_l_k * e2_base_l_k + contact_damping_l_k * de2_base_l_k
                de2_contact_l_k = contact_stiffness_l_k * de2_base_l_k
                delta_h_k = delta_h_k - e2_contact_l_k
                delta_h_dot_k = delta_h_dot_k - de2_contact_l_k
            else:
                e2_contact_l_k = e2_base_l_k
                de2_contact_l_k = de2_base_l_k

        if ctrl_mode == 1:
            y[k] = theta_l_k
        elif ctrl_mode == 2:
            y[k] = omega_l_k

        if order2_mesh_energy_enable:
            mesh_phase_k = 2.0 * theta_m_k
            mesh_stiffness_phase_k = 2.0 * theta_m_k + order2_mesh_stiffness_phase_rad
            mesh_phase_speed_k = omega_m_k
            if order2_mesh_relative_phase:
                mesh_phase_k = 2.0 * (theta_m_k - theta_l_k)
                mesh_stiffness_phase_k = mesh_phase_k + order2_mesh_stiffness_phase_rad
                mesh_phase_speed_k = omega_m_k - omega_l_k
            mesh_load_abs_l_k = abs(tau_o2_contact_state_l_k + (mesh_error_gravity_weight-1.0)*tau_g_l_k)
            # The installed sliding direction changes the reference strain inside the mesh spring.
            # Freeze this contact coefficient during the mechanical substeps, as for load recruitment.
            rest_phase_k = order2_mesh_rest_error_phase_rad
            if sliding_positive != 0. or sliding_negative != 0.:
                amplitude = sliding_positive if mesh_phase_speed_k > 0. else sliding_negative
                rest_phase_k += amplitude * np.tanh(mesh_phase_speed_k / sliding_width)**2
            mesh_rest_sin_l_k = (
                order2_mesh_rest_error_amp_rad * np.cos(rest_phase_k)
                + mesh_load_abs_l_k * order2_mesh_rest_error_abs_sin_rad_per_Nm
            )
            mesh_rest_cos_l_k = (
                order2_mesh_rest_error_amp_rad * np.sin(rest_phase_k)
                + mesh_load_abs_l_k * order2_mesh_rest_error_abs_cos_rad_per_Nm
            )
            o2_mesh_rest_error_l_k = (
                mesh_rest_sin_l_k * np.sin(mesh_phase_k)
                + mesh_rest_cos_l_k * np.cos(mesh_phase_k)
            )
            # The total-load proxy is treated as a frozen contact state when
            # differentiating U with respect to the motor/load coordinates.
            dmesh_rest_dtheta_m_k = 2.0 * (
                mesh_rest_sin_l_k * np.cos(mesh_phase_k)
                - mesh_rest_cos_l_k * np.sin(mesh_phase_k)
            )
            if o4_sin_rad != 0.0 or o4_cos_rad != 0.0:
                o4_phase_k = 2.0 * mesh_phase_k
                o2_mesh_rest_error_l_k += (
                    o4_sin_rad * np.sin(o4_phase_k)
                    + o4_cos_rad * np.cos(o4_phase_k)
                )
                dmesh_rest_dtheta_m_k += 4.0 * (
                    o4_sin_rad * np.cos(o4_phase_k)
                    - o4_cos_rad * np.sin(o4_phase_k)
                )
            o2_mesh_damp_a_m_k = 1.0 / Nkin - dmesh_rest_dtheta_m_k
            if order2_mesh_relative_phase:
                o2_mesh_damp_a_l_k = -1.0 + dmesh_rest_dtheta_m_k
            if order2_flex_series_enable:
                flex_mesh_phase_k = mesh_phase_k
                flex_mesh_speed_k = omega_m_k
                if order2_flex_series_relative_mesh_phase:
                    flex_mesh_phase_k = 2.0 * (theta_m_k - theta_l_k)
                    flex_mesh_speed_k = omega_m_k - omega_l_k
                flex_series_state_tau_k = tau_o2_contact_state_l_k
                if order2_flex_series_incremental_enable:
                    flex_series_state_tau_k = tau_tr_main_prev_l
                flex_series_envelope_q_k = 1.0
                if order2_flex_series_envelope_recruitment_enable:
                    flex_series_load_target_Nm_k = abs(flex_series_state_tau_k)
                    if flex_series_load_target_Nm_k >= flex_series_load_envelope_Nm:
                        flex_series_envelope_tau_s_k = order2_flex_series_envelope_charge_tau_s
                    else:
                        flex_series_envelope_tau_s_k = order2_flex_series_envelope_release_tau_s
                    flex_series_envelope_alpha_k = 1.0 - np.exp(-Ts / flex_series_envelope_tau_s_k)
                    flex_series_load_envelope_Nm += flex_series_envelope_alpha_k * (
                        flex_series_load_target_Nm_k - flex_series_load_envelope_Nm
                    )
                    flex_series_envelope_raw_q_k = 0.5 * (
                        1.0
                        + np.tanh(
                            (
                                flex_series_load_envelope_Nm
                                - order2_flex_series_envelope_onset_Nm
                            )
                            / order2_flex_series_envelope_span_Nm
                        )
                    )
                    flex_series_envelope_q_k = (
                        order2_flex_series_envelope_force_floor
                        + (1.0 - order2_flex_series_envelope_force_floor)
                        * flex_series_envelope_raw_q_k
                    )
                flex_series_side_state_k = np.tanh(
                    flex_series_state_tau_k / order2_flex_series_side_span_Nm
                )
                flex_series_pos_weight_k = 0.5 * (1.0 + flex_series_side_state_k)
                flex_series_neg_weight_k = 1.0 - flex_series_pos_weight_k
                flex_series_stiffness_k = (
                    flex_series_neg_weight_k * order2_flex_series_stiffness_neg_Nm_per_rad
                    + flex_series_pos_weight_k * order2_flex_series_stiffness_pos_Nm_per_rad
                )
                flex_series_damping_k = (
                    flex_series_neg_weight_k * order2_flex_series_damping_neg_Nm_s_per_rad
                    + flex_series_pos_weight_k * order2_flex_series_damping_pos_Nm_s_per_rad
                )
                # Near zero transmitted torque both flanks share load and the
                # effective engaged-tooth set differs from either fully loaded
                # side.  Scale K there and scale C by sqrt(K ratio) to preserve
                # the interpolated damping ratio rather than creating a gate.
                flex_series_neutral_weight_k = 1.0 - abs(flex_series_side_state_k)
                flex_series_neutral_stiffness_factor_k = (
                    1.0
                    + (order2_flex_series_neutral_stiffness_multiplier - 1.0)
                    * flex_series_neutral_weight_k
                )
                flex_series_stiffness_k *= flex_series_neutral_stiffness_factor_k
                flex_series_damping_k *= np.sqrt(flex_series_neutral_stiffness_factor_k)
                # The high-load side frequencies are asymptotes.  At lower
                # total transmitted load, fewer teeth and less flexspline mass
                # participate in the local mode.  Represent that observable
                # frequency shift directly while preserving damping ratio.
                flex_series_low_load_weight_k = np.exp(
                    -(abs(flex_series_state_tau_k) / order2_flex_series_low_load_torque_scale_Nm) ** 2
                )
                flex_series_frequency_factor_k = (
                    1.0
                    + order2_flex_series_low_load_frequency_gain
                    * flex_series_low_load_weight_k
                )
                flex_series_stiffness_k *= flex_series_frequency_factor_k**2
                flex_series_damping_k *= flex_series_frequency_factor_k
                flex_series_source_sin_k = (
                    flex_series_neg_weight_k * order2_flex_series_source_neg_sin_rad_per_Nm
                    + flex_series_pos_weight_k * order2_flex_series_source_pos_sin_rad_per_Nm
                )
                flex_series_source_cos_k = (
                    flex_series_neg_weight_k * order2_flex_series_source_neg_cos_rad_per_Nm
                    + flex_series_pos_weight_k * order2_flex_series_source_pos_cos_rad_per_Nm
                )
                flex_series_force_sin_k = (
                    flex_series_neg_weight_k * order2_flex_series_force_neg_sin_ratio
                    + flex_series_pos_weight_k * order2_flex_series_force_pos_sin_ratio
                )
                flex_series_force_cos_k = (
                    flex_series_neg_weight_k * order2_flex_series_force_neg_cos_ratio
                    + flex_series_pos_weight_k * order2_flex_series_force_pos_cos_ratio
                )
                # Contact loading and unloading traverse the same tooth flank in
                # opposite directions.  This signed term changes the force phasor,
                # not its speed magnitude, and therefore is not a speed gate.
                flex_series_direction_state_k = np.tanh(
                    omega_l_k / order2_flex_series_direction_speed_span_rad_s
                )
                flex_series_force_sin_dir_k = (
                    flex_series_neg_weight_k * order2_flex_series_force_neg_sin_dir_ratio
                    + flex_series_pos_weight_k * order2_flex_series_force_pos_sin_dir_ratio
                )
                flex_series_force_cos_dir_k = (
                    flex_series_neg_weight_k * order2_flex_series_force_neg_cos_dir_ratio
                    + flex_series_pos_weight_k * order2_flex_series_force_pos_cos_dir_ratio
                )
                flex_series_force_sin_k += (
                    flex_series_direction_state_k * flex_series_force_sin_dir_k
                )
                flex_series_force_cos_k += (
                    flex_series_direction_state_k * flex_series_force_cos_dir_k
                )
                # A higher transmitted load recruits additional tooth pairs.
                # Blend to a second contact phasor through the simulated load
                # state; this is continuous and independent of speed magnitude
                # or any campaign/load label.
                flex_series_load_transition_k = 0.5 * (
                    1.0
                    + np.tanh(
                        (
                            abs(flex_series_state_tau_k)
                            - order2_flex_series_load_transition_onset_Nm
                        )
                        / order2_flex_series_load_transition_span_Nm
                    )
                )
                flex_series_force_sin_load_k = (
                    flex_series_neg_weight_k * order2_flex_series_force_neg_sin_load_ratio
                    + flex_series_pos_weight_k * order2_flex_series_force_pos_sin_load_ratio
                )
                flex_series_force_cos_load_k = (
                    flex_series_neg_weight_k * order2_flex_series_force_neg_cos_load_ratio
                    + flex_series_pos_weight_k * order2_flex_series_force_pos_cos_load_ratio
                )
                flex_series_force_sin_dir_load_k = (
                    flex_series_neg_weight_k * order2_flex_series_force_neg_sin_dir_load_ratio
                    + flex_series_pos_weight_k * order2_flex_series_force_pos_sin_dir_load_ratio
                )
                flex_series_force_cos_dir_load_k = (
                    flex_series_neg_weight_k * order2_flex_series_force_neg_cos_dir_load_ratio
                    + flex_series_pos_weight_k * order2_flex_series_force_pos_cos_dir_load_ratio
                )
                flex_series_loaded_delta_sin_k = (
                    flex_series_force_sin_load_k
                    + flex_series_direction_state_k * flex_series_force_sin_dir_load_k
                )
                flex_series_loaded_delta_cos_k = (
                    flex_series_force_cos_load_k
                    + flex_series_direction_state_k * flex_series_force_cos_dir_load_k
                )
                if order2_flex_series_envelope_recruitment_enable:
                    # Load history selects the low-preload or loaded base tooth
                    # set. Instantaneous torque independently recruits the
                    # high-load increment, so crossing torque zero does not
                    # collapse a previously loaded joint into the no-load law.
                    flex_series_force_sin_k = (
                        (1.0 - flex_series_envelope_q_k)
                        * order2_flex_series_envelope_low_sin_ratio
                        + flex_series_envelope_q_k
                        * flex_series_force_sin_k
                        + flex_series_load_transition_k
                        * flex_series_loaded_delta_sin_k
                    )
                    flex_series_force_cos_k = (
                        (1.0 - flex_series_envelope_q_k)
                        * order2_flex_series_envelope_low_cos_ratio
                        + flex_series_envelope_q_k
                        * flex_series_force_cos_k
                        + flex_series_load_transition_k
                        * flex_series_loaded_delta_cos_k
                    )
                else:
                    flex_series_force_sin_k += (
                        flex_series_load_transition_k * flex_series_loaded_delta_sin_k
                    )
                    flex_series_force_cos_k += (
                        flex_series_load_transition_k * flex_series_loaded_delta_cos_k
                    )
                # theta_l is the simulator gravity angle: |sin(theta_l)| is
                # the load/engagement alignment corresponding to |cos| in
                # the historical encoder-angle convention.
                flex_series_alignment_shape_k = (
                    abs(np.sin(theta_l_k)) ** order2_flex_series_alignment_power
                )
                flex_series_alignment_k = (
                    order2_flex_series_alignment_floor
                    + (1.0 - order2_flex_series_alignment_floor)
                    * flex_series_alignment_shape_k
                )
                # As load rises, a wider tooth set carries the transmitted
                # torque. The local two-lobe nonuniformity therefore follows
                # the per-engaged-zone load rather than total torque linearly.
                flex_series_tau_abs_k = abs(flex_series_state_tau_k)
                flex_series_load_share_over_k = (
                    flex_series_tau_abs_k - order2_flex_series_load_share_onset_Nm
                )
                if flex_series_load_share_over_k > 0.0:
                    flex_series_effective_tau_k = (
                        order2_flex_series_load_share_onset_Nm
                        + flex_series_load_share_over_k
                        / (
                            1.0
                            + flex_series_load_share_over_k
                            / order2_flex_series_load_share_torque_Nm
                        )
                    )
                else:
                    flex_series_effective_tau_k = flex_series_tau_abs_k
                flex_series_source_scale_k = flex_series_effective_tau_k * flex_series_alignment_k
                x0_flex_series_l_k = flex_series_source_scale_k * (
                    flex_series_source_sin_k * np.sin(flex_mesh_phase_k)
                    + flex_series_source_cos_k * np.cos(flex_mesh_phase_k)
                )
                dx0_flex_series_dtheta_m_k = 2.0 * flex_series_source_scale_k * (
                    flex_series_source_sin_k * np.cos(flex_mesh_phase_k)
                    - flex_series_source_cos_k * np.sin(flex_mesh_phase_k)
                )
                x0dot_flex_series_l_k = dx0_flex_series_dtheta_m_k * flex_mesh_speed_k
                if order2_flex_series_incremental_enable:
                    x_flex_series_qs_l_k = (
                        (tau_applied_l_k + tau_load_f_pre_k) / flex_series_stiffness_k
                    )
                    omega_x_flex_series_qs_l_k = (
                        x_flex_series_qs_l_k - x_flex_series_qs_prev_l_k
                    ) / Ts
                    # The stored state is q=x-x_qs. x_qs is diagnostic only;
                    # its finite difference is not a material velocity and
                    # must not enter the mesh damper.
                    x_flex_series_dynamic_l_k = x_flex_series_l_k
                    omega_x_flex_series_dynamic_l_k = omega_x_flex_series_l_k
                    flex_series_force_drive_l_k = flex_series_source_scale_k * (
                        flex_series_force_sin_k * np.sin(flex_mesh_phase_k)
                        + flex_series_force_cos_k * np.cos(flex_mesh_phase_k)
                    )
                    d_flex_series_force_dtheta_m_k = 2.0 * flex_series_source_scale_k * (
                        flex_series_force_sin_k * np.cos(flex_mesh_phase_k)
                        - flex_series_force_cos_k * np.sin(flex_mesh_phase_k)
                    )
                    x0_flex_series_l_k = x_flex_series_qs_l_k
                    x0dot_flex_series_l_k = omega_x_flex_series_qs_l_k
            o2_mesh_scale_k = 1.0 + order2_mesh_stiffness_mod_depth * np.sin(mesh_stiffness_phase_k)
            dmesh_scale_dtheta_m_k = 2.0 * order2_mesh_stiffness_mod_depth * np.cos(mesh_stiffness_phase_k)
            if order2_mesh_backbone_rest_error_enable:
                contact_delta_k = delta_h_k - o2_mesh_rest_error_l_k
                contact_delta_dot_k = (
                    delta_h_dot_k - dmesh_rest_dtheta_m_k * mesh_phase_speed_k
                )
                if backlash_enabled:
                    (
                        mesh_deflection_l_k,
                        o2_mesh_deflection_rate_l_k,
                        backlash_gap,
                        backlash_gap_rate,
                        backlash_contact_side,
                    ) = backlash_deflection(
                        contact_delta_k, contact_delta_dot_k, backlash_half_gap
                    )
                    delta_h_k = (
                        0.0
                        if backlash_contact_side == 0.0
                        else mesh_deflection_l_k + o2_mesh_rest_error_l_k
                    )
                    delta_h_dot_k = (
                        0.0 if backlash_contact_side == 0.0 else delta_h_dot_k
                    )
                else:
                    mesh_deflection_l_k = contact_delta_k
                    o2_mesh_deflection_rate_l_k = contact_delta_dot_k
            else:
                mesh_deflection_l_k = delta_h_k - o2_mesh_rest_error_l_k
                o2_mesh_deflection_rate_l_k = (
                    delta_h_dot_k - dmesh_rest_dtheta_m_k * mesh_phase_speed_k
                )
            if order2_flex_series_enable:
                mesh_deflection_l_k -= x_flex_series_dynamic_l_k
                o2_mesh_deflection_rate_l_k -= omega_x_flex_series_dynamic_l_k
            backbone_deflection_l_k = delta_h_k - x_flex_series_dynamic_l_k
            if order2_mesh_backbone_rest_error_enable:
                backbone_deflection_l_k = mesh_deflection_l_k
            mesh_base_torque_l_k = spring_speed_gain_k * _transmission_spring_torque_nb(
                backbone_deflection_l_k,
                spring_model,
                spring_k1, spring_k0, spring_h0,
                spring_k1_positive, spring_k1_negative,
                spring_k2_positive, spring_k2_negative,
                spring_k3_positive, spring_k3_negative,
                spring_h1_positive, spring_h2_positive,
                spring_h1_negative, spring_h2_negative,
            )
            mesh_base_potential_J_k = spring_speed_gain_k * _transmission_spring_potential_nb(
                backbone_deflection_l_k,
                spring_model,
                spring_k1, spring_k0, spring_h0,
                spring_k1_positive, spring_k1_negative,
                spring_k2_positive, spring_k2_negative,
                spring_k3_positive, spring_k3_negative,
                spring_h1_positive, spring_h2_positive,
                spring_h1_negative, spring_h2_negative,
            )
            tau_tb_k = o2_mesh_scale_k * mesh_base_torque_l_k
            o2_mesh_potential_J_k = o2_mesh_scale_k * mesh_base_potential_J_k
            tau_o2_mesh_config_m_k = dmesh_scale_dtheta_m_k * mesh_base_potential_J_k
            if order2_mesh_backbone_rest_error_enable:
                tau_o2_mesh_config_m_k -= (
                    o2_mesh_scale_k * mesh_base_torque_l_k * dmesh_rest_dtheta_m_k
                )
            tau_o2_mesh_load_delta_l_k = tau_tb_k - spring_speed_gain_k * _transmission_spring_torque_nb(
                delta_h_k,
                spring_model,
                spring_k1, spring_k0, spring_h0,
                spring_k1_positive, spring_k1_negative,
                spring_k2_positive, spring_k2_negative,
                spring_k3_positive, spring_k3_negative,
                spring_h1_positive, spring_h2_positive,
                spring_h1_negative, spring_h2_negative,
            )
            if order2_flex_series_enable:
                if order2_flex_series_incremental_enable:
                    tau_flex_series_internal_l_k = (
                        flex_series_stiffness_k * x_flex_series_l_k
                        + flex_series_damping_k * omega_x_flex_series_l_k
                    )
                    tau_flex_series_config_m_k = (
                        -x_flex_series_dynamic_l_k * d_flex_series_force_dtheta_m_k
                    )
                else:
                    tau_flex_series_internal_l_k = (
                        flex_series_stiffness_k * (x_flex_series_l_k - x0_flex_series_l_k)
                        + flex_series_damping_k
                        * (omega_x_flex_series_l_k - x0dot_flex_series_l_k)
                    )
                    tau_flex_series_config_m_k = (
                        -tau_flex_series_internal_l_k * dx0_flex_series_dtheta_m_k
                    )
                tau_o2_mesh_config_m_k += tau_flex_series_config_m_k
                if order2_flex_series_incremental_enable:
                    o2_mesh_potential_J_k += (
                        0.5 * flex_series_stiffness_k * x_flex_series_dynamic_l_k**2
                        - flex_series_force_drive_l_k * x_flex_series_dynamic_l_k
                    )
                else:
                    o2_mesh_potential_J_k += 0.5 * flex_series_stiffness_k * (
                        x_flex_series_l_k - x0_flex_series_l_k
                    ) ** 2
            if order2_mesh_damping_Nm_s_per_rad > 0.0:
                # Rayleigh dissipation: R=0.5*c*(delta_dot-e'(theta_m)*omega_m)^2.
                tau_o2_mesh_damp_l_k = (
                    order2_mesh_damping_Nm_s_per_rad * o2_mesh_deflection_rate_l_k
                )
                tau_o2_mesh_damp_config_m_k = (
                    -tau_o2_mesh_damp_l_k * dmesh_rest_dtheta_m_k
                )
            if order2_mesh_bulk_damping_Nm_s_per_rad > 0.0:
                # Bulk flexspline damping acts on transmission twist rate, not e_dot.
                tau_o2_mesh_bulk_damp_l_k = (
                    order2_mesh_bulk_damping_Nm_s_per_rad * delta_h_dot_k
                )
            if order2_flex_mode_enable:
                # Passive internal deformation mode. The total elastic
                # coordinate y is decomposed into modal shape x_flex and the
                # remaining local contact strain y-x_flex.
                flex_rel_l_k = mesh_deflection_l_k - x_flex_l_k
                flex_rel_rate_l_k = (
                    o2_mesh_deflection_rate_l_k - omega_x_flex_l_k
                )
                tau_flex_el_l_k = (
                    o2_mesh_scale_k
                    * order2_flex_mode_stiffness_Nm_per_rad
                    * flex_rel_l_k
                )
                tau_flex_damp_l_k = (
                    order2_flex_mode_damping_Nm_s_per_rad
                    * flex_rel_rate_l_k
                )
                flex_potential_J_k = (
                    0.5
                    * order2_flex_mode_stiffness_Nm_per_rad
                    * flex_rel_l_k
                    * flex_rel_l_k
                )
                o2_mesh_potential_J_k += o2_mesh_scale_k * flex_potential_J_k
                tau_flex_config_m_k = (
                    dmesh_scale_dtheta_m_k * flex_potential_J_k
                    - (tau_flex_el_l_k + tau_flex_damp_l_k)
                    * dmesh_rest_dtheta_m_k
                )
                tau_o2_mesh_config_m_k += tau_flex_config_m_k
                tau_o2_mesh_load_delta_l_k += (
                    tau_flex_el_l_k + tau_flex_damp_l_k
                )
                alpha_x_flex_l_k = (
                    tau_flex_el_l_k + tau_flex_damp_l_k
                ) / order2_flex_mode_inertance_kg_m2
        else:
            tau_tb_k = spring_speed_gain_k * _transmission_spring_torque_nb(
                delta_h_k,
                spring_model,
                spring_k1, spring_k0, spring_h0,
                spring_k1_positive, spring_k1_negative,
                spring_k2_positive, spring_k2_negative,
                spring_k3_positive, spring_k3_negative,
                spring_h1_positive, spring_h2_positive,
                spring_h1_negative, spring_h2_negative,
            )

        hms_coordinate_k = delta_h_k - x_flex_series_dynamic_l_k
        if order2_mesh_local_hms_enable:
            hms_coordinate_k = mesh_deflection_l_k
        tau_th_k = 0.0
        hms_event_sum = 0.0
        if hms_enable:
            dhms_coordinate = hms_coordinate_k - hms_coordinate_prev
            for i in range(Nhms):
                zi = z_hms[i] + hms_j[i] * dhms_coordinate
                if zi > hms_W[i]:
                    zi = hms_W[i]
                    hms_event_sum += 1.0
                elif zi < -hms_W[i]:
                    zi = -hms_W[i]
                    hms_event_sum += 1.0
                z_hms[i] = zi
                tau_th_k += zi
            if order2_mesh_local_hms_enable:
                tau_o2_hms_config_m_k = -tau_th_k * dmesh_rest_dtheta_m_k

            hms_drive_sum = 0.0
            hms_drive_count = 0
            for i in range(Nhms):
                hms_wi = hms_W[i]
                if hms_wi > EPS:
                    frac_i = abs(z_hms[i]) / hms_wi
                    if frac_i > 1.0:
                        frac_i = 1.0
                    hms_drive_sum += frac_i
                    hms_drive_count += 1
            if hms_drive_count > 0:
                q_hms_drive = hms_drive_sum / hms_drive_count
            else:
                q_hms_drive = 0.0
            if Nhms > 0:
                q_hms_event_drive = hms_event_sum / Nhms
            else:
                q_hms_event_drive = 0.0

        if order2_mesh_relative_phase:
            # Every phase-dependent mesh potential uses theta_m-theta_l.  Its
            # configurational action therefore appears on both generalized
            # coordinates; the motor equation subtracts this resisting term
            # while the load equation adds the equal-valued drive term.
            tau_o2_mesh_config_l_k = tau_o2_mesh_config_m_k
            tau_o2_mesh_damp_config_l_k = tau_o2_mesh_damp_config_m_k

        tau_tr_main_l_k = (
            tau_tb_k
            + tau_th_k
            + tau_o2_mesh_damp_l_k
            + tau_o2_mesh_bulk_damp_l_k
            + tau_flex_el_l_k
            + tau_flex_damp_l_k
            + tau_o2_mesh_config_l_k
            + tau_o2_mesh_damp_config_l_k
        )
        if order2_wg_potential_enable:
            wg_phase_k = 2.0 * theta_m_k
            wg_phase_sin_k = np.sin(wg_phase_k)
            wg_phase_cos_k = np.cos(wg_phase_k)
            if order2_wg_coordinate_law_enable:
                wg_orientation_k = theta_l_k - 0.5 * np.pi
                o2_wg_orientation_sin_k = np.sin(wg_orientation_k)
                wg_orientation_cos_k = np.cos(wg_orientation_k)
                o2_wg_coordinate_state_k = (
                    order2_wg_coordinate_stiffness_Nm_per_rad
                    * delta_h_k
                    / order2_wg_load_scale_Nm
                )
                tau_o2_wg_state_l_k = o2_wg_coordinate_state_k
            else:
                tau_o2_wg_state_l_k = tau_tr_main_l_k / order2_wg_load_scale_Nm
            wg_fixed_sin_torque_k = (
                (1.0 - source_recruitment_q_k) * order2_wg_noload_fixed_sin_torque_Nm
                + source_recruitment_q_k * order2_wg_fixed_sin_torque_Nm
            )
            wg_fixed_cos_torque_k = (
                (1.0 - source_recruitment_q_k) * order2_wg_noload_fixed_cos_torque_Nm
                + source_recruitment_q_k * order2_wg_fixed_cos_torque_Nm
            )
            wg_sin_torque_k = (
                wg_fixed_sin_torque_k
                + order2_wg_load_sin_torque_Nm * tau_o2_wg_state_l_k
                + order2_wg_orientation_sin_torque_Nm * o2_wg_orientation_sin_k
                + order2_wg_load_orientation_sin_torque_Nm
                * tau_o2_wg_state_l_k
                * o2_wg_orientation_sin_k
            )
            wg_cos_torque_k = (
                wg_fixed_cos_torque_k
                + order2_wg_load_cos_torque_Nm * tau_o2_wg_state_l_k
                + order2_wg_orientation_cos_torque_Nm * o2_wg_orientation_sin_k
                + order2_wg_load_orientation_cos_torque_Nm
                * tau_o2_wg_state_l_k
                * o2_wg_orientation_sin_k
            )
            tau_o2_wg_m_k = (
                wg_sin_torque_k * wg_phase_sin_k
                + wg_cos_torque_k * wg_phase_cos_k
            )
            relative_wg_phase_k = 2.0 * (theta_m_k - theta_l_k)
            relative_wg_pair_torque_k = (
                order2_wg_relative_sin_torque_Nm * np.sin(relative_wg_phase_k)
                + order2_wg_relative_cos_torque_Nm * np.cos(relative_wg_phase_k)
            )
            relative_wg_speed_k = omega_m_k - omega_l_k
            relative_wg_direction_k = np.tanh(
                relative_wg_speed_k / order2_wg_relative_loss_speed_eps_rad_s
            )
            relative_wg_pair_torque_k += relative_wg_direction_k * (
                order2_wg_relative_loss_sin_torque_Nm * np.sin(relative_wg_phase_k)
                + order2_wg_relative_loss_cos_torque_Nm * np.cos(relative_wg_phase_k)
            )
            # A source that depends on theta_m-theta_l is internal.  The load
            # receives the same drive torque that the motor equation subtracts.
            # tau_tr_m already contains tau_tr_main_l/Nkin, so add only the
            # remainder here to make the total motor reaction equal to the
            # load-side pair torque.
            tau_o2_wg_load_l_k += relative_wg_pair_torque_k
            tau_tr_main_l_k += relative_wg_pair_torque_k
            tau_o2_wg_m_k += (1.0 - 1.0 / Nkin) * relative_wg_pair_torque_k
            o2_wg_potential_J_k = (
                -0.5 * wg_sin_torque_k * wg_phase_cos_k
                + 0.5 * wg_cos_torque_k * wg_phase_sin_k
            )
            o2_wg_potential_J_k += (
                -0.5
                * order2_wg_relative_sin_torque_Nm
                * np.cos(relative_wg_phase_k)
                + 0.5
                * order2_wg_relative_cos_torque_Nm
                * np.sin(relative_wg_phase_k)
            )
            if order2_wg_coordinate_law_enable:
                wg_state_slope_per_rad = (
                    order2_wg_coordinate_stiffness_Nm_per_rad
                    / order2_wg_load_scale_Nm
                )
                d_wg_sin_ddelta = wg_state_slope_per_rad * (
                    order2_wg_load_sin_torque_Nm
                    + order2_wg_load_orientation_sin_torque_Nm * o2_wg_orientation_sin_k
                )
                d_wg_cos_ddelta = wg_state_slope_per_rad * (
                    order2_wg_load_cos_torque_Nm
                    + order2_wg_load_orientation_cos_torque_Nm * o2_wg_orientation_sin_k
                )
                d_wg_sin_dorientation = wg_orientation_cos_k * (
                    order2_wg_orientation_sin_torque_Nm
                    + order2_wg_load_orientation_sin_torque_Nm * tau_o2_wg_state_l_k
                )
                d_wg_cos_dorientation = wg_orientation_cos_k * (
                    order2_wg_orientation_cos_torque_Nm
                    + order2_wg_load_orientation_cos_torque_Nm * tau_o2_wg_state_l_k
                )
                d_wg_potential_ddelta = (
                    -0.5 * d_wg_sin_ddelta * wg_phase_cos_k
                    + 0.5 * d_wg_cos_ddelta * wg_phase_sin_k
                )
                d_wg_potential_dorientation = (
                    -0.5 * d_wg_sin_dorientation * wg_phase_cos_k
                    + 0.5 * d_wg_cos_dorientation * wg_phase_sin_k
                )
                tau_o2_wg_coordinate_load_l_k = (
                    d_wg_potential_ddelta - d_wg_potential_dorientation
                )
                tau_o2_wg_load_l_k += tau_o2_wg_coordinate_load_l_k
                # tau_tr_m is assembled as tau_tr_l/N + config. Adding U_chi/N
                # here cancels the orientation part already present in tau_tr_l/N.
                tau_o2_wg_m_k += d_wg_potential_dorientation / Nkin
                tau_tr_main_l_k += tau_o2_wg_coordinate_load_l_k
            if order2_wg_loss_enable:
                wg_loss_sin_torque_k = (
                    order2_wg_loss_fixed_sin_torque_Nm
                    + order2_wg_loss_load_sin_torque_Nm * tau_o2_wg_state_l_k
                    + order2_wg_loss_orientation_sin_torque_Nm * o2_wg_orientation_sin_k
                    + order2_wg_loss_load_orientation_sin_torque_Nm
                    * tau_o2_wg_state_l_k
                    * o2_wg_orientation_sin_k
                )
                wg_loss_cos_torque_k = (
                    order2_wg_loss_fixed_cos_torque_Nm
                    + order2_wg_loss_load_cos_torque_Nm * tau_o2_wg_state_l_k
                    + order2_wg_loss_orientation_cos_torque_Nm * o2_wg_orientation_sin_k
                    + order2_wg_loss_load_orientation_cos_torque_Nm
                    * tau_o2_wg_state_l_k
                    * o2_wg_orientation_sin_k
                )
                o2_wg_loss_envelope_k = order2_wg_loss_envelope_multiplier * np.sqrt(
                    wg_loss_sin_torque_k * wg_loss_sin_torque_k
                    + wg_loss_cos_torque_k * wg_loss_cos_torque_k
                )
                wg_loss_ripple_k = (
                    wg_loss_sin_torque_k * wg_phase_sin_k
                    + wg_loss_cos_torque_k * wg_phase_cos_k
                )
                wg_loss_direction_k = 0.0
                if omega_m_k > EPS:
                    wg_loss_direction_k = 1.0
                elif omega_m_k < -EPS:
                    wg_loss_direction_k = -1.0
                tau_o2_wg_loss_m_k = wg_loss_direction_k * (
                    o2_wg_loss_envelope_k + wg_loss_ripple_k
                )
                o2_wg_loss_power_k = tau_o2_wg_loss_m_k * omega_m_k
        if order2_mesh_energy_enable and order2_mesh_loss_mean_ratio > 0.0:
            loss_phase_k = 2.0 * theta_m_k + order2_mesh_loss_phase_rad
            o2_mesh_loss_ratio_k = order2_mesh_loss_mean_ratio + order2_mesh_loss_ripple_ratio * np.sin(loss_phase_k)
            o2_mesh_normal_load_l_k = np.sqrt(
                tau_tr_main_l_k * tau_tr_main_l_k
                + order2_mesh_loss_preload_Nm * order2_mesh_loss_preload_Nm
            )
            dir_sign_m_k = 0.0
            if omega_m_k > EPS:
                dir_sign_m_k = 1.0
            elif omega_m_k < -EPS:
                dir_sign_m_k = -1.0
            tau_o2_mesh_loss_m_k = (
                dir_sign_m_k * o2_mesh_loss_ratio_k * o2_mesh_normal_load_l_k / Nkin
            )
        hd_theta_l_k = theta_m_k
        if hd_l_theta_source == 1:
            hd_theta_l_k = theta_l_k
        elif hd_l_theta_source == 2:
            hd_theta_l_k = delta_h_k
        hd_base_theta_l_k = theta_m_k
        if hd_l_base_theta_source == 1:
            hd_base_theta_l_k = theta_l_k
        elif hd_l_base_theta_source == 2:
            hd_base_theta_l_k = delta_h_k
        hd_theta_m_k = theta_m_k
        if hd_m_theta_source == 1:
            hd_theta_m_k = theta_l_k
        elif hd_m_theta_source == 2:
            hd_theta_m_k = delta_h_k
        hd_base_theta_m_k = theta_m_k
        if hd_m_base_theta_source == 1:
            hd_base_theta_m_k = theta_l_k
        elif hd_m_base_theta_source == 2:
            hd_base_theta_m_k = delta_h_k

        if hd_enable and hd_use_prop and hd_l_orders.size > 0:
            hd_prop_sum_l = _sum_hd(hd_l_orders, hd_l_ratios, hd_l_phases, hd_theta_l_k)
            tau_hd_prop_l_k = abs(tau_tr_main_l_k) * hd_prop_sum_l
        else:
            tau_hd_prop_l_k = 0.0

        if hd_enable and hd_l_base_orders.size > 0:
            tau_hd_base_l_k = _sum_hd(hd_l_base_orders, hd_l_base_amps, hd_l_base_phases, hd_base_theta_l_k)
        else:
            tau_hd_base_l_k = 0.0

        if hd_enable and hd_use_prop and hd_m_orders.size > 0:
            hd_prop_sum_m = _sum_hd(hd_m_orders, hd_m_ratios, hd_m_phases, hd_theta_m_k)
            tau_hd_prop_m_k = abs(tau_tr_main_l_k / Nkin) * hd_prop_sum_m
        else:
            tau_hd_prop_m_k = 0.0

        if hd_enable and hd_m_base_orders.size > 0:
            tau_hd_base_m_k = _sum_hd(hd_m_base_orders, hd_m_base_amps, hd_m_base_phases, hd_base_theta_m_k)
        else:
            tau_hd_base_m_k = 0.0

        tau_hd_res_l_k = tau_hd_prop_l_k + tau_hd_base_l_k
        tau_hd_res_m_k = tau_hd_prop_m_k + tau_hd_base_m_k
        tau_tr_l_k = tau_tr_main_l_k + tau_hd_res_l_k
        mesh_config_motor_factor_k = 1.0
        if order2_mesh_relative_phase:
            # The relative-phase configurational term is already present in
            # tau_tr_main_l/Nkin.  Add only the remainder needed to obtain the
            # equal-magnitude phase-coordinate reaction on the motor.
            mesh_config_motor_factor_k = 1.0 - 1.0 / Nkin
        tau_tr_m_k = (
            tau_tr_main_l_k / Nkin
            + tau_hd_res_m_k
            + mesh_config_motor_factor_k * tau_o2_mesh_config_m_k
            + tau_o2_hms_config_m_k
            + mesh_config_motor_factor_k * tau_o2_mesh_damp_config_m_k
            + tau_o2_mesh_loss_m_k
            + tau_o2_wg_m_k
            + tau_o2_wg_loss_m_k
        )

        tau_fm_nl_k = _stribeck_friction_nb(
            omega_m_k, fm_Tc, fm_Ts, fm_ws, fm_p, fm_w_eps, fm_low_boost, fm_low_ws, fm_low_p, fm_low_w_eps
        )
        tau_load_for_o16_k = tau_applied_l_k + tau_load_f_pre_k
        tau_o16_load_source_l_k = 0.0
        tau_o16_load_l_k = 0.0
        if load_o16_enable:
            if load_o16_source == 1:
                tau_o16_load_source_l_k = abs(tau_g_l_k)
            elif load_o16_source == 2:
                tau_o16_load_source_l_k = abs(tau_load_f_pre_k)
            else:
                tau_o16_load_source_l_k = abs(tau_load_for_o16_k)

            theta_o16_load_k = theta_m_k
            if load_o16_theta_source == 1:
                theta_o16_load_k = theta_l_k
            elif load_o16_theta_source == 2:
                theta_o16_load_k = delta_h_k
            tau_o16_load_l_k = (
                tau_o16_load_source_l_k
                * load_o16_gain
                * np.sin(16.0 * theta_o16_load_k + load_o16_phase_rad)
            )

        if order2_contact_enable and (order2_contact_mode == 0 or order2_contact_mode == 2):
            if order2_contact_mode == 0:
                contact_torque_stiffness_l_k = contact_stiffness_l_k
                contact_torque_damping_l_k = contact_damping_l_k
            tau_o2_contact_l_k = (
                contact_torque_stiffness_l_k * e2_contact_drive_l_k
                + contact_torque_damping_l_k * de2_contact_drive_l_k
            )
            tau_tr_l_k += tau_o2_contact_l_k
            tau_tr_m_k += tau_o2_contact_l_k / Nkin

        if backlash_enabled:
            if backlash_contact_side == 0.0 or (not coax_enabled and backlash_contact_side*tau_tr_l_k <= 0.0):
                backlash_contact_side = 0.0
                tau_tb_k = 0.0
                tau_th_k = 0.0
                tau_tr_l_k = 0.0
                tau_tr_m_k = 0.0
                tau_tr_main_l_k = 0.0
                tau_tr_main_prev_l = 0.0
                tau_o2_contact_l_k = 0.0
                tau_o2_mesh_damp_l_k = 0.0
                tau_o2_mesh_bulk_damp_l_k = 0.0
                tau_o2_mesh_damp_config_m_k = 0.0
                tau_o2_mesh_config_m_k = 0.0
                tau_o2_hms_config_m_k = 0.0
                tau_flex_el_l_k = 0.0
                tau_flex_damp_l_k = 0.0
                flex_series_force_drive_l_k = 0.0
                z_hms[:] = 0.0
                q_hms_drive = 0.0
                q_hms_event_drive = 0.0
        # Public shaft deflection retains the real physical coordinates.
        delta_h_k = physical_delta_k
        delta_h_dot_k = physical_delta_dot_k

        e_rep_m = rho_rep_m * e_rep_m + sqrt_rep_m * noise_m_seq[k]
        if e_rep_m > e_rep_pk_m:
            e_rep_m = e_rep_pk_m
        elif e_rep_m < -e_rep_pk_m:
            e_rep_m = -e_rep_pk_m

        e_rep_l = rho_rep_l * e_rep_l + sqrt_rep_l * noise_l_seq[k]
        if e_rep_l > e_rep_pk_l:
            e_rep_l = e_rep_pk_l
        elif e_rep_l < -e_rep_pk_l:
            e_rep_l = -e_rep_pk_l

        e_m_o1 = 0.0
        if obs_menc_o1_enable:
            e_m_o1 = obs_menc_o1_sin_rad * np.sin(theta_m_k) + obs_menc_o1_cos_rad * np.cos(theta_m_k)
        e_m_o2 = 0.0
        if obs_menc_o2_enable:
            e_m_o2 = obs_menc_o2_sin_rad * np.sin(2.0 * theta_m_k) + obs_menc_o2_cos_rad * np.cos(2.0 * theta_m_k)
        e_m_o16 = 0.0
        if obs_menc_o16_enable:
            e_m_o16 = _obs_menc_o16_error_nb(
                theta_m_k,
                theta_l_k,
                omega_m_k,
                Nkin,
                dtheta_l_enc,
                obs_menc_o16_phase_rad,
                obs_menc_o16_base_rad,
                obs_menc_o16_load_phase_cos_rad,
                obs_menc_o16_load_phase_sin_rad,
                obs_menc_o16_load_phase_zero_rad,
                obs_menc_o16_low_speed_gain_rad,
                obs_menc_o16_low_speed_decay_count_s,
                tau_load_for_o16_k,
                obs_menc_o16_load_abs_gain_rad,
                obs_menc_o16_load_signed_gain_rad,
                obs_menc_o16_load_state_decay_count_s,
                obs_menc_o16_load_torque_scale_Nm,
            )
        motor_input = theta_m_k + e_rep_m + e_m_o1 + e_m_o2 + e_m_o16
        e_l_o1 = 0.
        if load_o1_sin != 0. or load_o1_cos != 0.:
            e_l_o1 = load_o1_sin*np.sin(theta_l_k) + load_o1_cos*np.cos(theta_l_k)
        load_input = theta_l_k + e_rep_l + e_l_o1
        if motor_mpc:
            if ic_mu_zeta > 0.0:
                motor_filtered, motor_filt_v = ic_mu_filt_2p(motor_input, motor_input_prev, motor_filtered, motor_filt_v, Ts, motor_mpc, motor_filt, ic_mu_zeta)
                load_filtered, load_filt_v = ic_mu_filt_2p(load_input, load_input_prev, load_filtered, load_filt_v, Ts, load_mpc, load_filt, ic_mu_zeta)
            else:
                motor_filtered = ic_mu_filt(motor_input, motor_input_prev, motor_filtered, Ts, motor_mpc, motor_filt)
                load_filtered = ic_mu_filt(load_input, load_input_prev, load_filtered, Ts, load_mpc, load_filt)
        else:
            motor_filtered, load_filtered = motor_input, load_input
        motor_input_prev, load_input_prev = motor_input, load_input
        theta_m_meas = _matlab_round_scalar_nb(motor_filtered / dtheta_m_enc) * dtheta_m_enc
        theta_l_meas = _matlab_round_scalar_nb(load_filtered / dtheta_l_enc) * dtheta_l_enc

        if nd_th > 0:
            buf_th[wth] = theta_l_meas
            rr = wth + 1
            if rr >= len_th:
                rr = 0
            theta_meas = buf_th[rr]
            wth = rr
        else:
            theta_meas = theta_l_meas

        if sample_index == 0:
            omega_m_diff_raw = 0.0
        else:
            omega_m_diff_raw = (theta_m_meas - theta_m_meas_prev) / Ts
        theta_m_meas_prev = theta_m_meas

        if nd_w > 0:
            buf_w[ww] = omega_m_diff_raw
            rr = ww + 1
            if rr >= len_w:
                rr = 0
            omega_meas = buf_w[rr]
            ww = rr
        else:
            omega_meas = omega_m_diff_raw

        omega_fb = Cfb[0] * xfb0 + Cfb[1] * xfb1 + Dfb * omega_meas + wbias_value
        xfb0_next = Afb[0, 0] * xfb0 + Afb[0, 1] * xfb1 + Bfb[0] * omega_meas
        xfb1_next = Afb[1, 0] * xfb0 + Afb[1, 1] * xfb1 + Bfb[1] * omega_meas
        xfb0 = xfb0_next
        xfb1 = xfb1_next

        if ctrl_mode == 1:
            e_theta = theta_ref[k] - theta_meas
            omega_p = Kp_theta * e_theta
            if sample_index == 0:
                omega_ff_raw = 0.0
            else:
                omega_ff_raw = (theta_ref[k] - theta_ref_prev) / Ts
            theta_ref_prev = theta_ref[k]

            omega_ff_f = Cff[0] * xff0 + Cff[1] * xff1 + Dff * omega_ff_raw
            xff0_next = Aff[0, 0] * xff0 + Aff[0, 1] * xff1 + Bff[0] * omega_ff_raw
            xff1_next = Aff[1, 0] * xff0 + Aff[1, 1] * xff1 + Bff[1] * omega_ff_raw
            xff0 = xff0_next
            xff1 = xff1_next

            omega_ref_l = omega_p + kff * omega_ff_f + omega_ref[k]
            omega_ref_m = Nkin * omega_ref_l
        elif ctrl_mode == 2:
            e_theta = 0.0
            omega_p = 0.0
            omega_ff_raw = 0.0
            omega_ff_f = 0.0
            omega_ref_l = omega_ref[k]
            omega_ref_m = Nkin * omega_ref_l
        else:
            e_theta = 0.0
            omega_p = 0.0
            omega_ff_raw = 0.0
            omega_ff_f = 0.0
            omega_ref_l = 0.0
            omega_ref_m = 0.0

        iq_ff_o2_active = 0.0
        if (ctrl_mode == 1 or ctrl_mode == 2) and o2ff_enable != 0:
            phi_e_o2ff = 2.0 * theta_m
            phi_r_o2ff = 2.0 * (theta_m - theta_l)
            iq_ff_o2_active = (
                o2ff_coefficients_A[0] * np.sin(phi_e_o2ff)
                + o2ff_coefficients_A[1] * np.cos(phi_e_o2ff)
                + o2ff_coefficients_A[2] * np.sin(phi_r_o2ff)
                + o2ff_coefficients_A[3] * np.cos(phi_r_o2ff)
            )
            if o2ff_fade_samples > 0 and sample_index < o2ff_fade_samples:
                o2ff_fade = float(sample_index) / float(o2ff_fade_samples)
                o2ff_fade = o2ff_fade * o2ff_fade * (3.0 - 2.0 * o2ff_fade)
                iq_ff_o2_active = iq_ff_o2_active * o2ff_fade
            if iq_ff_o2_active > o2ff_max_A:
                iq_ff_o2_active = o2ff_max_A
            elif iq_ff_o2_active < -o2ff_max_A:
                iq_ff_o2_active = -o2ff_max_A

        if ctrl_mode == 1 or ctrl_mode == 2:
            e_w = omega_ref_m - omega_fb
            if Ki_w != 0.0:
                I_w = I_w + e_w * Ki_w * Ts * Kp_w
                if np.isfinite(iWmax):
                    if I_w > iWmax:
                        I_w = iWmax
                    elif I_w < -iWmax:
                        I_w = -iWmax
            else:
                I_w = 0.0

            iq_pi = I_w + e_w * Kp_w
            iq_cmd_f = Cout[0] * xout0 + Cout[1] * xout1 + Dout * iq_pi
            xout0_next = Aout[0, 0] * xout0 + Aout[0, 1] * xout1 + Bout[0] * iq_pi
            xout1_next = Aout[1, 0] * xout0 + Aout[1, 1] * xout1 + Bout[1] * iq_pi
            xout0 = xout0_next
            xout1 = xout1_next

            if ctrl_mode == 1 and ffcur_enable:
                theta_ref_ff_f = Cposff[0] * xposff0 + Cposff[1] * xposff1 + Dposff * theta_ref[k]
                xposff0_next = Aposff[0, 0] * xposff0 + Aposff[0, 1] * xposff1 + Bposff[0] * theta_ref[k]
                xposff1_next = Aposff[1, 0] * xposff0 + Aposff[1, 1] * xposff1 + Bposff[1] * theta_ref[k]
                xposff0 = xposff0_next
                xposff1 = xposff1_next

                dpos_ff = theta_ref_ff_f - theta_ref_ff_prev
                ddpos_ff = theta_ref_ff_f - 2.0 * theta_ref_ff_prev + theta_ref_ff_prevprev
                iq_ff_vel = Kff_vel * dpos_ff
                iq_ff_acc = Kff_acc * ddpos_ff
                theta_ref_ff_prevprev = theta_ref_ff_prev
                theta_ref_ff_prev = theta_ref_ff_f
            else:
                theta_ref_ff_f = 0.0
                dpos_ff = 0.0
                ddpos_ff = 0.0
                iq_ff_vel = 0.0
                iq_ff_acc = 0.0

            iq_cmd_preSat = iq_cmd_f + iq_ff_vel + iq_ff_acc + iq_ff_target[k] + iq_ff_o2_active
            if np.isfinite(IqMax):
                if iq_cmd_preSat > IqMax:
                    iq_cmd = IqMax
                elif iq_cmd_preSat < -IqMax:
                    iq_cmd = -IqMax
                else:
                    iq_cmd = iq_cmd_preSat
            else:
                iq_cmd = iq_cmd_preSat
        else:
            e_w = 0.0
            I_w = 0.0
            iq_pi = 0.0
            iq_cmd_f = 0.0
            theta_ref_ff_f = 0.0
            dpos_ff = 0.0
            ddpos_ff = 0.0
            iq_ff_vel = 0.0
            iq_ff_acc = 0.0
            iq_cmd_preSat = iq_ref[k] + iq_ff_target[k]
            iq_cmd = iq_cmd_preSat

        iq_true_sample = iq_prev
        theta_e_sample = pole_pairs * theta_m_k + current_electrical_zero_rad
        iq_sampling_error = 0.0
        iq_meas = iq_true_sample
        if current_sampling_enable:
            iq_sampling_error = (
                current_error_sin_A * np.sin(theta_e_sample)
                + current_error_cos_A * np.cos(theta_e_sample)
            )
            iq_meas += iq_sampling_error
        e_i = iq_cmd - iq_meas
        if Ki_i != 0.0:
            I_i = I_i + e_i * Ki_i
            if np.isfinite(uImax):
                Iimax = uImax / (Kp_i if Kp_i > EPS else EPS)
                if I_i > Iimax:
                    I_i = Iimax
                elif I_i < -Iimax:
                    I_i = -Iimax
        else:
            I_i = 0.0

        u_qp = (I_i + e_i) * Kp_i
        v_q_unsat = u_qp
        if v_q_unsat > Vmax:
            v_q_sat = Vmax
        elif v_q_unsat < -Vmax:
            v_q_sat = -Vmax
        else:
            v_q_sat = v_q_unsat
        isVSat_now = abs(v_q_unsat - v_q_sat) > tol

        if nd_i > 0:
            buf_i[wi] = v_q_sat
            rr = wi + 1
            if rr >= len_i:
                rr = 0
            v_q_delay = buf_i[rr]
            wi = rr
        else:
            v_q_delay = v_q_sat

        omega_e_true = pole_pairs * omega_m_k
        v_bemf_true = omega_e_true * psi_f
        u_qp_eff = v_q_delay - v_bemf_true
        u_delay = u_qp_eff

        iq_k = a_i * iq_prev + b_i * u_delay
        iq_prev = iq_k
        if ctrl_mode == 3:
            y[k] = iq_k

        tau_em = Kt * iq_k
        # Remove the explicit reducer-damping action before applying the same
        # internal Rayleigh damping through the coupled implicit solve below.
        mesh_damp_motor_resist_k = (
            order2_mesh_damping_Nm_s_per_rad
            * o2_mesh_deflection_rate_l_k
            * o2_mesh_damp_a_m_k
            + order2_mesh_bulk_damping_Nm_s_per_rad * delta_h_dot_k / Nkin
        )
        mesh_damp_load_drive_k = (
            -order2_mesh_damping_Nm_s_per_rad
            * o2_mesh_deflection_rate_l_k
            * o2_mesh_damp_a_l_k
            + order2_mesh_bulk_damping_Nm_s_per_rad * delta_h_dot_k
        )
        # Remove the already-accounted explicit damping actions from the two
        # generalized drives; the same physical damping is applied implicitly
        # through its positive-semidefinite 2x2 Rayleigh matrix below.
        drive_m = (
            tau_em
            - tau_tr_m_k
            + mesh_damp_motor_resist_k
        )
        drive_l = (
            tau_tr_l_k
            - tau_applied_l_k
            + tau_o16_load_l_k
            - mesh_damp_load_drive_k
        )
        mesh_damp_mm_k = (
            order2_mesh_damping_Nm_s_per_rad * o2_mesh_damp_a_m_k**2
            + order2_mesh_bulk_damping_Nm_s_per_rad / (Nkin * Nkin)
        )
        mesh_damp_ml_k = (
            order2_mesh_damping_Nm_s_per_rad
            * o2_mesh_damp_a_m_k
            * o2_mesh_damp_a_l_k
            - order2_mesh_bulk_damping_Nm_s_per_rad / Nkin
        )
        mesh_damp_ll_k = (
            order2_mesh_damping_Nm_s_per_rad * o2_mesh_damp_a_l_k**2
            + order2_mesh_bulk_damping_Nm_s_per_rad
        )
        if backlash_enabled and backlash_contact_side == 0.0:
            # Open clearance carries neither port force nor cross-shaft damping.
            drive_m = tau_em
            drive_l = -tau_applied_l_k + tau_o16_load_l_k
            mesh_damp_motor_resist_k = 0.0
            mesh_damp_load_drive_k = 0.0
            mesh_damp_mm_k = 0.0
            mesh_damp_ml_k = 0.0
            mesh_damp_ll_k = 0.0
        # The coupled arm applies this internal generalized force in its shared Newton bias.
        # The bench applies the identical pair to its two independent shaft coordinates.
        if arm_port is None and stress_gain != 0.:
            twist = theta_m_k / Nkin - theta_l_k
            stress = stress_torque(twist, stress_previous, stress, stress_decay, stress_gain)
            stress_previous = twist
            drive_m -= stress / Nkin
            drive_l += stress
        port_static_m = tau_tr_m_k-mesh_damp_motor_resist_k
        port_static_l = tau_tr_l_k-mesh_damp_load_drive_k
        hm_port = 0.0
        hm_mesh_m = 0.0
        if arm_port is None:
            if hm_params[0] != 0.0:
                hm_port, hm_mesh_m = step_harmonic_mechanics_axis(
                    hm_state, contact_delta_k, backlash_half_gap if backlash_enabled else 0.0,
                    omega_m_k, port_static_l, Nkin, hm_params,
                )
            if hm_port != 0.0 or hm_mesh_m != 0.0:
                drive_m -= hm_port / Nkin + hm_mesh_m
                drive_l += hm_port
        port_damp_mm = mesh_damp_mm_k
        port_damp_ml = mesh_damp_ml_k
        port_damp_ll = mesh_damp_ll_k
        projected_port_torque = tau_tr_l_k
        # Eliminate the elastically connected payload velocity from the
        # implicit damping solve, preserving equal/opposite interface torque.
        if fixture_J > 0.0:
            fixture_force = fixture_K*(theta_l_k-theta_fixture)
        if fixture_J > 0.0 and coax_enabled:
            coax_fixture[0] = theta_fixture-theta_l_k
            coax_fixture[1] = omega_fixture-omega_l_k
            coax_fixture[5] = tau_g_l_k
        elif fixture_J > 0.0:
            fixture_denom = fixture_J/Ts + fixture_C
            fixture_rhs = fixture_J/Ts*omega_fixture + fixture_force - TauG*np.sin(theta_fixture)
            drive_l += tau_g_l_k-fixture_force+fixture_C*fixture_rhs/fixture_denom
            mesh_damp_ll_k += fixture_C-fixture_C*fixture_C/fixture_denom
        if coax_enabled:
            contact = recontact_data(
                contact_delta_k, backlash_half_gap if backlash_enabled else 0.,
                spring_speed_gain_k*o2_mesh_scale_k, spring_k1_positive, spring_k1_negative,
                spring_h1_positive, spring_h1_negative, backlash_side_previous)
        if arm_port is not None:
            # The servo, sensor and constitutive histories have advanced. Publish
            # the sampled force laws; the shared dynamics owns all shaft motion.
            arm_port[:6] = (omega_m_k, omega_l_k, x_flex_series_l_k, omega_x_flex_series_l_k, Bm, Bl)
            arm_port[6:15] = (fm_Tc, fm_Ts, fm_ws, fm_p, fm_w_eps, fm_low_boost, fm_low_ws, fm_low_p, fm_low_w_eps)
            arm_port[15:24] = (fl_Tc, fl_Ts, fl_ws, fl_p, fl_w_eps, fl_low_boost, fl_low_ws, fl_low_p, fl_low_w_eps)
            arm_port[24:35] = (tau_em, tau_applied_l_k, tau_o16_load_l_k, port_static_m, port_static_l,
                               tau_tb_k/Nkin+tau_o2_mesh_config_m_k, tau_tb_k+tau_o2_mesh_config_l_k,
                               tau_tb_k, tau_th_k, flex_series_force_drive_l_k, tau_applied_l_k+tau_load_f_pre_k)
            arm_port[35:44] = (order2_flex_series_inertance_kg_m2, flex_series_stiffness_k,
                               flex_series_damping_k, order2_mesh_damping_Nm_s_per_rad,
                               order2_mesh_bulk_damping_Nm_s_per_rad, o2_mesh_damp_a_m_k,
                               o2_mesh_damp_a_l_k, Nkin, backlash_contact_side)
            arm_port[44:48] = (iq_meas, iq_cmd_preSat, theta_m_meas, theta_l_meas)
            # Physical output-side clearance and the identified PWL onset branches.
            # Keep these available even when the sampled port begins in free motion.
            arm_port[48:55] = contact
            if arm_port.size > 55:
                arm_port[55] = iq_cmd
            omega_m_next, omega_l_next = omega_m_k, omega_l_k
            dtheta_m_step, dtheta_l_step = 0.0, 0.0
            tau_fm_nl_eff, tau_fl_nl_eff = tau_fm_nl_k, tau_fl_nl_k
            coax_z, coax_vz = x_flex_series_l_k, omega_x_flex_series_l_k
        elif coax_enabled:
            (omega_m_next, dtheta_m_step, tau_fm_nl_eff,
             omega_l_next, dtheta_l_step, tau_fl_nl_eff,
             backlash_contact_side, projected_port_torque, coax_z, coax_vz) = advance_coaxial(
                omega_m_k, omega_l_k, x_flex_series_l_k, omega_x_flex_series_l_k,
                Ts, max(1, event_substeps), coax_mass, Bm, Bl,
                (fm_Tc, fm_Ts, fm_ws, fm_p, fm_w_eps, fm_low_boost, fm_low_ws, fm_low_p, fm_low_w_eps),
                (fl_Tc, fl_Ts, fl_ws, fl_p, fl_w_eps, fl_low_boost, fl_low_ws, fl_low_p, fl_low_w_eps),
                tau_em - (stress + hm_port)/Nkin - hm_mesh_m, tau_applied_l_k, tau_o16_load_l_k + stress + hm_port, port_static_m, port_static_l,
                tau_tb_k/Nkin+tau_o2_mesh_config_m_k, tau_tb_k+tau_o2_mesh_config_l_k,
                tau_tb_k, tau_th_k, flex_series_force_drive_l_k, tau_applied_l_k+tau_load_f_pre_k,
                order2_flex_series_inertance_kg_m2, flex_series_stiffness_k, flex_series_damping_k,
                order2_mesh_damping_Nm_s_per_rad, order2_mesh_bulk_damping_Nm_s_per_rad,
                o2_mesh_damp_a_m_k, o2_mesh_damp_a_l_k, Nkin, backlash_contact_side, coax_work, contact,
                coax_events, coax_fixture)
        elif mesh_damp_mm_k > 0.0 or mesh_damp_ll_k > 0.0:
            (
                omega_m_next,
                dtheta_m_step,
                tau_fm_nl_eff,
                omega_l_next,
                dtheta_l_step,
                tau_fl_nl_eff,
                backlash_contact_side,
                projected_port_torque,
            ) = _advance_mech_pair_implicit_damping_nb(
                omega_m_k,
                omega_l_k,
                Ts,
                Jm,
                Jl,
                Bm,
                Bl,
                drive_m,
                drive_l,
                fm_Tc,
                fm_Ts,
                fm_ws,
                fm_p,
                fm_w_eps,
                fm_low_boost,
                fm_low_ws,
                fm_low_p,
                fm_low_w_eps,
                fl_Tc,
                fl_Ts,
                fl_ws,
                fl_p,
                fl_w_eps,
                fl_low_boost,
                fl_low_ws,
                fl_low_p,
                fl_low_w_eps,
                event_substeps,
                mesh_damp_mm_k,
                mesh_damp_ml_k,
                mesh_damp_ll_k,
                tau_fm_nl_k, tau_fl_nl_k,
                backlash_contact_side,
                port_static_m,
                port_static_l,
                port_damp_mm,
                port_damp_ml,
                port_damp_ll,
            )
        else:
            omega_m_next, dtheta_m_step, tau_fm_nl_eff, _cross_m = _advance_mech_axis_event_nb(
                omega_m_k, Ts, Jm, Bm, drive_m, fm_Tc, fm_Ts, fm_ws, fm_p, fm_w_eps,
                fm_low_boost, fm_low_ws, fm_low_p, fm_low_w_eps, event_substeps, tau_fm_nl_k
            )
            omega_l_next, dtheta_l_step, tau_fl_nl_eff, _cross_l = _advance_mech_axis_event_nb(
                omega_l_k, Ts, Jl, Bl, drive_l, fl_Tc, fl_Ts, fl_ws, fl_p, fl_w_eps,
                fl_low_boost, fl_low_ws, fl_low_p, fl_low_w_eps, event_substeps, tau_fl_nl_k
            )
        tau_fm_nl_k = tau_fm_nl_eff
        tau_fl_nl_k = tau_fl_nl_eff

        tau_vm_k = Bm * omega_m_next
        tau_vl_k = Bl * omega_l_next
        tau_f_m_k = tau_fm_nl_k + tau_vm_k
        tau_f_l_k = tau_fl_nl_k + tau_vl_k
        tau_load_l_k = tau_applied_l_k + tau_f_l_k

        alpha_m_k = (omega_m_next - omega_m_k) / Ts
        alpha_l_k = (omega_l_next - omega_l_k) / Ts
        theta_m_next = theta_m_k + dtheta_m_step
        theta_l_next = theta_l_k + dtheta_l_step
        if fixture_J > 0.0 and coax_enabled:
            theta_fixture = theta_l_next+coax_fixture[0]
            omega_fixture = omega_l_next+coax_fixture[1]
        elif fixture_J > 0.0:
            omega_fixture = (fixture_rhs+fixture_C*omega_l_next)/fixture_denom
            theta_fixture += Ts*omega_fixture
        omega_x_flex_l_next = omega_x_flex_l_k
        x_flex_l_next = x_flex_l_k
        if order2_flex_mode_enable:
            # Backward Euler for the passive internal mode:
            # M*v_dot = K*(y-x) + C*(y_dot-v), x_dot=v.
            # The fitted generalized damping is stiff at the servo sample
            # rate, so an explicit velocity update can create numerical
            # energy even though K, C and M are all positive.
            flex_k_eff_k = (
                o2_mesh_scale_k * order2_flex_mode_stiffness_Nm_per_rad
            )
            flex_update_denom_k = (
                order2_flex_mode_inertance_kg_m2 / Ts
                + order2_flex_mode_damping_Nm_s_per_rad
                + flex_k_eff_k * Ts
            )
            omega_x_flex_l_next = (
                order2_flex_mode_inertance_kg_m2 / Ts * omega_x_flex_l_k
                + flex_k_eff_k * (mesh_deflection_l_k - x_flex_l_k)
                + order2_flex_mode_damping_Nm_s_per_rad
                * o2_mesh_deflection_rate_l_k
            ) / flex_update_denom_k
            x_flex_l_next = x_flex_l_k + Ts * omega_x_flex_l_next

        omega_x_flex_series_l_next = omega_x_flex_series_l_k
        x_flex_series_l_next = x_flex_series_l_k
        if coax_enabled:
            x_flex_series_l_next, omega_x_flex_series_l_next = coax_z, coax_vz
            if order2_flex_series_enable and backlash_contact_side != 0.0:
                flex_series_balance_drive_k = tau_tb_k+tau_th_k-tau_applied_l_k-tau_load_f_pre_k
        elif order2_flex_series_enable:
            flex_series_update_denom_k = (
                order2_flex_series_inertance_kg_m2 / Ts
                + flex_series_damping_k
                + flex_series_stiffness_k * Ts
            )
            if order2_flex_series_incremental_enable:
                flex_series_external_qs_torque_l_k = tau_applied_l_k + tau_load_f_pre_k
                flex_series_balance_drive_k = tau_tr_main_prev_l-flex_series_external_qs_torque_l_k
                if backlash_enabled and backlash_contact_side == 0.0:
                    flex_series_balance_drive_k = 0.0
                omega_x_flex_series_l_next = (
                    order2_flex_series_inertance_kg_m2 / Ts * omega_x_flex_series_l_k
                    + flex_series_balance_drive_k
                    + flex_series_force_drive_l_k
                    - flex_series_stiffness_k * x_flex_series_l_k
                ) / flex_series_update_denom_k
            else:
                omega_x_flex_series_l_next = (
                    order2_flex_series_inertance_kg_m2 / Ts * omega_x_flex_series_l_k
                    + tau_tr_main_l_k
                    - flex_series_stiffness_k * (x_flex_series_l_k - x0_flex_series_l_k)
                    + flex_series_damping_k * x0dot_flex_series_l_k
                ) / flex_series_update_denom_k
            x_flex_series_l_next = (
                x_flex_series_l_k + Ts * omega_x_flex_series_l_next
            )

        theta_m = theta_m_next
        omega_m = omega_m_next
        theta_l = theta_l_next
        omega_l = omega_l_next
        x_flex_l = x_flex_l_next
        omega_x_flex_l = omega_x_flex_l_next
        x_flex_series_l = x_flex_series_l_next
        omega_x_flex_series_l = omega_x_flex_series_l_next
        x_flex_series_qs_prev_l = x_flex_series_qs_l_k
        tau_tr_main_prev_l = tau_tr_main_l_k
        flex_actual_main_torque_k = (
            tau_tr_main_l_k-mesh_damp_load_drive_k
            - order2_mesh_damping_Nm_s_per_rad
            * (o2_mesh_damp_a_m_k*omega_m_next+o2_mesh_damp_a_l_k*omega_l_next)
            * o2_mesh_damp_a_l_k
            + order2_mesh_bulk_damping_Nm_s_per_rad*(omega_m_next/Nkin-omega_l_next)
        )
        if coax_enabled:
            tau_tr_main_prev_l = projected_port_torque
            flex_actual_main_torque_k = projected_port_torque
        alpha_l_prev = alpha_l_k
        delta_h_prev = delta_h_k
        if hms_enable:
            hms_coordinate_prev = hms_coordinate_k

        if backlash_enabled and backlash_contact_side == 0.0:
            flex_actual_main_torque_k = 0.0
        backlash_transmitted_torque_l = flex_actual_main_torque_k
        if backlash_enabled:
            backlash_transmitted_torque_l = projected_port_torque
            if backlash_contact_side == 0.0 or coax_events[0, 0] > 0.:
                z_hms[:] = 0.0
                q_hms_drive = 0.0
                q_hms_event_drive = 0.0
            if backlash_contact_side == 0.0:
                tau_tr_main_prev_l = 0.0
            backlash_events = 1.0 if backlash_contact_side != backlash_side_previous else 0.0
            if backlash_contact_side*backlash_side_previous < 0.0:
                backlash_events = 2.0
            backlash_side_previous = backlash_contact_side

        core_hist[0, k] = theta_m_k
        core_hist[1, k] = omega_m_k
        core_hist[2, k] = theta_l_k
        core_hist[3, k] = omega_l_k
        core_hist[4, k] = iq_k
        core_hist[5, k] = transmission_deflection_l_k
        core_hist[6, k] = tau_em
        core_hist[7, k] = tau_tr_l_k + stress + hm_port
        core_hist[8, k] = tau_g_l_k
        is_vsat[k] = isVSat_now
        if capture_hms_history:
            for i in range(Nhms):
                z_hms_hist[k, i] = z_hms[i]

        for row in range(extra_field_indices.size):
            field_index = extra_field_indices[row]
            if field_index >= I_COAX_FIRST:
                extra_hist[row, k] = coax_work[field_index-I_COAX_FIRST]
            elif field_index == I_Y:
                extra_hist[row, k] = y[k]
            elif field_index == I_THETA_REF:
                extra_hist[row, k] = theta_ref[k]
            elif field_index == I_OMEGA_REF_IN:
                extra_hist[row, k] = omega_ref[k]
            elif field_index == I_IQ_REF:
                extra_hist[row, k] = iq_ref[k]
            elif field_index == I_THETA_MEAS:
                extra_hist[row, k] = theta_meas
            elif field_index == I_E_THETA:
                extra_hist[row, k] = e_theta
            elif field_index == I_OMEGA_P:
                extra_hist[row, k] = omega_p
            elif field_index == I_OMEGA_FF_RAW:
                extra_hist[row, k] = omega_ff_raw
            elif field_index == I_OMEGA_FF_F:
                extra_hist[row, k] = omega_ff_f
            elif field_index == I_OMEGA_REF_L:
                extra_hist[row, k] = omega_ref_l
            elif field_index == I_OMEGA_REF_M:
                extra_hist[row, k] = omega_ref_m
            elif field_index == I_THETA_REF_FF_F:
                extra_hist[row, k] = theta_ref_ff_f
            elif field_index == I_DPOS_FF:
                extra_hist[row, k] = dpos_ff
            elif field_index == I_DDPOS_FF:
                extra_hist[row, k] = ddpos_ff
            elif field_index == I_IQ_FF_VEL:
                extra_hist[row, k] = iq_ff_vel
            elif field_index == I_IQ_FF_ACC:
                extra_hist[row, k] = iq_ff_acc
            elif field_index == I_IQ_CMD_PRESAT:
                extra_hist[row, k] = iq_cmd_preSat
            elif field_index == I_E_W:
                extra_hist[row, k] = e_w
            elif field_index == I_I_W:
                extra_hist[row, k] = I_w
            elif field_index == I_IQ_PI:
                extra_hist[row, k] = iq_pi
            elif field_index == I_IQ_CMD_F:
                extra_hist[row, k] = iq_cmd_f
            elif field_index == I_IQ_CMD:
                extra_hist[row, k] = iq_cmd
            elif field_index == I_IQ_FF_O2_ACTIVE:
                extra_hist[row, k] = iq_ff_o2_active
            elif field_index == I_IQ_MEAS:
                extra_hist[row, k] = iq_meas
            elif field_index == I_IQ_TRUE_SAMPLE:
                extra_hist[row, k] = iq_true_sample
            elif field_index == I_IQ_SAMPLING_ERROR:
                extra_hist[row, k] = iq_sampling_error
            elif field_index == I_THETA_E_SAMPLE:
                extra_hist[row, k] = theta_e_sample
            elif field_index == I_IQ:
                extra_hist[row, k] = iq_k
            elif field_index == I_E_I:
                extra_hist[row, k] = e_i
            elif field_index == I_I_I:
                extra_hist[row, k] = I_i
            elif field_index == I_U_I_I:
                extra_hist[row, k] = Kp_i * I_i
            elif field_index == I_U_QP:
                extra_hist[row, k] = u_qp
            elif field_index == I_V_Q_UNSAT:
                extra_hist[row, k] = v_q_unsat
            elif field_index == I_V_Q_SAT:
                extra_hist[row, k] = v_q_sat
            elif field_index == I_V_Q_DELAY:
                extra_hist[row, k] = v_q_delay
            elif field_index == I_V_BEMF_TRUE:
                extra_hist[row, k] = v_bemf_true
            elif field_index == I_U_QP_EFF:
                extra_hist[row, k] = u_qp_eff
            elif field_index == I_U_DELAY:
                extra_hist[row, k] = u_delay
            elif field_index == I_TAU_EM:
                extra_hist[row, k] = tau_em
            elif field_index == I_THETA_M:
                extra_hist[row, k] = theta_m_k
            elif field_index == I_OMEGA_M:
                extra_hist[row, k] = omega_m_k
            elif field_index == I_THETA_L:
                extra_hist[row, k] = theta_l_k
            elif field_index == I_OMEGA_L:
                extra_hist[row, k] = omega_l_k
            elif field_index == I_ALPHA_M:
                extra_hist[row, k] = alpha_m_k
            elif field_index == I_ALPHA_L:
                extra_hist[row, k] = alpha_l_k
            elif field_index == I_DELTA_H:
                extra_hist[row, k] = transmission_deflection_l_k
            elif field_index == I_DELTA_H_DOT:
                extra_hist[row, k] = transmission_deflection_rate_l_k
            elif field_index == I_THETA_L_IDEAL:
                extra_hist[row, k] = theta_l_ideal_k
            elif field_index == I_OMEGA_L_IDEAL:
                extra_hist[row, k] = omega_l_ideal_k
            elif field_index == I_TAU_TB:
                extra_hist[row, k] = tau_tb_k
            elif field_index == I_TAU_TH:
                extra_hist[row, k] = tau_th_k
            elif field_index == I_TAU_TR_MAIN_L:
                extra_hist[row, k] = tau_tr_main_l_k
            elif field_index == I_TAU_TR_L:
                extra_hist[row, k] = tau_tr_l_k + stress + hm_port
            elif field_index == I_TAU_HD_PROP_L:
                extra_hist[row, k] = tau_hd_prop_l_k
            elif field_index == I_TAU_HD_BASE_L:
                extra_hist[row, k] = tau_hd_base_l_k
            elif field_index == I_TAU_HD_RES_L:
                extra_hist[row, k] = tau_hd_res_l_k
            elif field_index == I_TAU_HD_PROP_M:
                extra_hist[row, k] = tau_hd_prop_m_k
            elif field_index == I_TAU_HD_BASE_M:
                extra_hist[row, k] = tau_hd_base_m_k
            elif field_index == I_TAU_HD_RES_M:
                extra_hist[row, k] = tau_hd_res_m_k
            elif field_index == I_THETA_M_MEAS:
                extra_hist[row, k] = theta_m_meas
            elif field_index == I_THETA_L_MEAS:
                extra_hist[row, k] = theta_l_meas
            elif field_index == I_OMEGA_M_DIFF_RAW:
                extra_hist[row, k] = omega_m_diff_raw
            elif field_index == I_OMEGA_MEAS:
                extra_hist[row, k] = omega_meas
            elif field_index == I_OMEGA_FB:
                extra_hist[row, k] = omega_fb
            elif field_index == I_TAU_F_M:
                extra_hist[row, k] = tau_f_m_k
            elif field_index == I_TAU_F_L:
                extra_hist[row, k] = tau_f_l_k
            elif field_index == I_TAU_G_L:
                extra_hist[row, k] = tau_g_l_k
            elif field_index == I_TAU_LOAD_L:
                extra_hist[row, k] = tau_load_l_k
            elif field_index == I_TAU_TR_M:
                extra_hist[row, k] = tau_tr_m_k + (stress + hm_port) / Nkin + hm_mesh_m
            elif field_index == I_TAU_FM_NL:
                extra_hist[row, k] = tau_fm_nl_k
            elif field_index == I_TAU_FL_NL:
                extra_hist[row, k] = tau_fl_nl_k
            elif field_index == I_TAU_VM:
                extra_hist[row, k] = tau_vm_k
            elif field_index == I_TAU_VL:
                extra_hist[row, k] = tau_vl_k
            elif field_index == I_DOMEGA_CMD:
                if sample_index == 0:
                    extra_hist[row, k] = 0.0
                else:
                    extra_hist[row, k] = omega_ref_m - omega_ref_prev_for_dbg
            elif field_index == I_TAU_O16_LOAD_L:
                extra_hist[row, k] = tau_o16_load_l_k
            elif field_index == I_TAU_O16_LOAD_SOURCE_L:
                extra_hist[row, k] = tau_o16_load_source_l_k
            elif field_index == I_TAU_O2_CONTACT_L:
                extra_hist[row, k] = tau_o2_contact_l_k
            elif field_index == I_TAU_O2_CONTACT_STATE_L:
                extra_hist[row, k] = tau_o2_contact_state_l_k
            elif field_index == I_E2_CONTACT_L:
                extra_hist[row, k] = e2_contact_l_k
            elif field_index == I_DE2_CONTACT_L:
                extra_hist[row, k] = de2_contact_l_k
            elif field_index == I_Q_O2_CONTACT:
                extra_hist[row, k] = q_o2_contact_k
            elif field_index == I_U_O2_ENGAGE:
                extra_hist[row, k] = u_o2_engage_k
            elif field_index == I_HMS_O2_RELEASE_DRIVE:
                extra_hist[row, k] = hms_o2_release_drive_k
            elif field_index == I_O2_ENGAGE_EVENT:
                extra_hist[row, k] = o2_engage_event_k
            elif field_index == I_O2_HARDZONE_WINDOW:
                extra_hist[row, k] = o2_hardzone_window_k
            elif field_index == I_O2_CONTACT_COUNT_EVENT:
                extra_hist[row, k] = o2_contact_count_event_k
            elif field_index == I_Q_O2_COUNT:
                extra_hist[row, k] = q_o2_count_k
            elif field_index == I_U_O2_COUNT:
                extra_hist[row, k] = u_o2_count_k
            elif field_index == I_O2_MESH_SCALE:
                extra_hist[row, k] = o2_mesh_scale_k
            elif field_index == I_O2_MESH_REST_ERROR_L:
                extra_hist[row, k] = o2_mesh_rest_error_l_k
            elif field_index == I_O2_MESH_POTENTIAL_J:
                extra_hist[row, k] = o2_mesh_potential_J_k
            elif field_index == I_TAU_O2_MESH_CONFIG_M:
                extra_hist[row, k] = tau_o2_mesh_config_m_k
            elif field_index == I_TAU_O2_MESH_LOAD_DELTA_L:
                extra_hist[row, k] = tau_o2_mesh_load_delta_l_k
            elif field_index == I_O2_MESH_LOSS_RATIO:
                extra_hist[row, k] = o2_mesh_loss_ratio_k
            elif field_index == I_O2_MESH_NORMAL_LOAD_L:
                extra_hist[row, k] = o2_mesh_normal_load_l_k
            elif field_index == I_TAU_O2_MESH_LOSS_M:
                extra_hist[row, k] = tau_o2_mesh_loss_m_k
            elif field_index == I_O2_MESH_DEFLECTION_RATE_L:
                extra_hist[row, k] = o2_mesh_deflection_rate_l_k
            elif field_index == I_TAU_O2_MESH_DAMP_L:
                extra_hist[row, k] = tau_o2_mesh_damp_l_k
            elif field_index == I_TAU_O2_MESH_DAMP_CONFIG_M:
                extra_hist[row, k] = tau_o2_mesh_damp_config_m_k
            elif field_index == I_TAU_O2_MESH_BULK_DAMP_L:
                extra_hist[row, k] = tau_o2_mesh_bulk_damp_l_k
            elif field_index == I_O2_WG_POTENTIAL_J:
                extra_hist[row, k] = o2_wg_potential_J_k
            elif field_index == I_TAU_O2_WG_M:
                extra_hist[row, k] = tau_o2_wg_m_k
            elif field_index == I_TAU_O2_WG_STATE_L:
                extra_hist[row, k] = tau_o2_wg_state_l_k
            elif field_index == I_TAU_O2_WG_LOAD_L:
                extra_hist[row, k] = tau_o2_wg_load_l_k
            elif field_index == I_O2_WG_ORIENTATION_SIN:
                extra_hist[row, k] = o2_wg_orientation_sin_k
            elif field_index == I_O2_WG_COORDINATE_STATE:
                extra_hist[row, k] = o2_wg_coordinate_state_k
            elif field_index == I_TAU_O2_WG_LOSS_M:
                extra_hist[row, k] = tau_o2_wg_loss_m_k
            elif field_index == I_O2_WG_LOSS_ENVELOPE:
                extra_hist[row, k] = o2_wg_loss_envelope_k
            elif field_index == I_O2_WG_LOSS_POWER:
                extra_hist[row, k] = o2_wg_loss_power_k
            elif field_index == I_X_FLEX_L:
                extra_hist[row, k] = x_flex_l_k
            elif field_index == I_OMEGA_X_FLEX_L:
                extra_hist[row, k] = omega_x_flex_l_k
            elif field_index == I_ALPHA_X_FLEX_L:
                extra_hist[row, k] = alpha_x_flex_l_k
            elif field_index == I_TAU_FLEX_EL_L:
                extra_hist[row, k] = tau_flex_el_l_k
            elif field_index == I_TAU_FLEX_DAMP_L:
                extra_hist[row, k] = tau_flex_damp_l_k
            elif field_index == I_X_FLEX_SERIES_L:
                extra_hist[row, k] = x_flex_series_l_k
            elif field_index == I_OMEGA_X_FLEX_SERIES_L:
                extra_hist[row, k] = omega_x_flex_series_l_k
            elif field_index == I_X0_FLEX_SERIES_L:
                extra_hist[row, k] = x0_flex_series_l_k
            elif field_index == I_TAU_FLEX_SERIES_INTERNAL_L:
                extra_hist[row, k] = tau_flex_series_internal_l_k
            elif field_index == I_TAU_FLEX_SERIES_CONFIG_M:
                extra_hist[row, k] = tau_flex_series_config_m_k
            elif field_index == I_FLEX_SERIES_SIDE_STATE:
                extra_hist[row, k] = flex_series_side_state_k
            elif field_index == I_FLEX_SERIES_ALIGNMENT:
                extra_hist[row, k] = flex_series_alignment_k
            elif field_index == I_TAU_EXT_L:
                extra_hist[row, k] = tau_ext_l_k
            elif field_index == I_THETA_FIXTURE:
                extra_hist[row, k] = theta_fixture
            elif field_index == I_OMEGA_FIXTURE:
                extra_hist[row, k] = omega_fixture
            elif field_index == I_TAU_FIXTURE_SPRING:
                extra_hist[row, k] = fixture_force
            elif field_index == I_FORCE_FLEX_O2:
                extra_hist[row, k] = flex_series_force_drive_l_k
            elif field_index == I_FLEX_SOURCE_STATE_TAU:
                extra_hist[row, k] = flex_series_state_tau_k
            elif field_index == I_FLEX_BALANCE_DRIVE:
                extra_hist[row, k] = flex_series_balance_drive_k
            elif field_index == I_FLEX_ACTUAL_MAIN_TORQUE:
                extra_hist[row, k] = flex_actual_main_torque_k
            elif field_index == I_BACKLASH_GAP_L:
                extra_hist[row, k] = backlash_gap
            elif field_index == I_BACKLASH_GAP_RATE_L:
                extra_hist[row, k] = backlash_gap_rate
            elif field_index == I_BACKLASH_CONTACT_SIDE:
                extra_hist[row, k] = backlash_contact_side
            elif field_index == I_BACKLASH_TRANSMITTED_TORQUE_L:
                extra_hist[row, k] = backlash_transmitted_torque_l
            elif field_index == I_BACKLASH_EVENTS:
                extra_hist[row, k] = backlash_events
        omega_ref_prev_for_dbg = omega_ref_m

    state_values[S_XFB0] = xfb0
    state_values[S_XFB1] = xfb1
    state_values[S_XOUT0] = xout0
    state_values[S_XOUT1] = xout1
    state_values[S_XFF0] = xff0
    state_values[S_XFF1] = xff1
    state_values[S_XPOSFF0] = xposff0
    state_values[S_XPOSFF1] = xposff1
    state_values[S_THETA_M] = theta_m
    state_values[S_OMEGA_M] = omega_m
    state_values[S_THETA_L] = theta_l
    state_values[S_OMEGA_L] = omega_l
    state_values[S_DELTA_H_PREV] = delta_h_prev
    state_values[S_HMS_COORDINATE_PREV] = hms_coordinate_prev
    state_values[S_THETA_M_MEAS_PREV] = theta_m_meas_prev
    state_values[S_MEMORY_TWIST] = stress_previous
    state_values[S_MEMORY_TORQUE] = stress
    for _si in range(HARMONIC_MECH_STATE_DIM):
        state_values[S_HARMONIC_MECH + _si] = hm_state[_si]
    state_values[S_ENCODER_FILTER] = motor_input_prev
    state_values[S_ENCODER_FILTER + 1] = motor_filtered
    state_values[S_ENCODER_FILTER + 2] = load_input_prev
    state_values[S_ENCODER_FILTER + 3] = load_filtered
    state_values[S_ENCODER_FILTER_V] = motor_filt_v
    state_values[S_ENCODER_FILTER_V + 1] = load_filt_v
    state_values[S_E_REP_M] = e_rep_m
    state_values[S_E_REP_L] = e_rep_l
    state_values[S_I_W] = I_w
    state_values[S_I_I] = I_i
    state_values[S_THETA_REF_PREV] = theta_ref_prev
    state_values[S_OMEGA_REF_PREV_FOR_DBG] = omega_ref_prev_for_dbg
    state_values[S_THETA_REF_FF_PREV] = theta_ref_ff_prev
    state_values[S_THETA_REF_FF_PREVPREV] = theta_ref_ff_prevprev
    state_values[S_IQ_PREV] = iq_prev
    state_values[S_ALPHA_L_PREV] = alpha_l_prev
    state_values[S_Q_O2_CONTACT] = q_o2_contact
    state_values[S_Q_O2_COUNT] = q_o2_count
    state_values[S_Q_HMS_DRIVE] = q_hms_drive
    state_values[S_Q_HMS_EVENT_DRIVE] = q_hms_event_drive
    state_values[S_X_FLEX_L] = x_flex_l
    state_values[S_OMEGA_X_FLEX_L] = omega_x_flex_l
    state_values[S_X_FLEX_SERIES_L] = x_flex_series_l
    state_values[S_OMEGA_X_FLEX_SERIES_L] = omega_x_flex_series_l
    state_values[S_X_FLEX_SERIES_QS_PREV_L] = x_flex_series_qs_prev_l
    state_values[S_TAU_TR_MAIN_PREV_L] = tau_tr_main_prev_l
    state_values[S_FLEX_SERIES_LOAD_ENVELOPE_NM] = flex_series_load_envelope_Nm
    state_values[S_SOURCE_RECRUITMENT_Q_PREV] = source_recruitment_q_prev
    state_values[S_TRANSMISSION_DEFLECTION_L] = theta_m / Nkin - theta_l
    state_values[S_TRANSMISSION_DEFLECTION_RATE_L] = omega_m / Nkin - omega_l
    state_values[S_BACKLASH_GAP] = backlash_gap
    state_values[S_BACKLASH_GAP_RATE] = backlash_gap_rate
    state_values[S_BACKLASH_CONTACT_SIDE] = backlash_side_previous
    state_values[S_THETA_FIXTURE] = theta_fixture
    state_values[S_OMEGA_FIXTURE] = omega_fixture
    state_indices[SI_WI] = wi
    state_indices[SI_WW] = ww
    state_indices[SI_WTH] = wth
    state_indices[SI_SAMPLE_INDEX] = sample_base + Nsamples

    return y, core_hist, extra_hist, is_vsat, z_hms_hist


def empty_hd_side() -> SimpleNamespace:
    return ns(
        orders=np.array([], dtype=np.float64),
        ratios=np.array([], dtype=np.float64),
        phases=np.array([], dtype=np.float64),
        base_orders=np.array([], dtype=np.float64),
        base_amps=np.array([], dtype=np.float64),
        base_phases=np.array([], dtype=np.float64),
        theta_source=0,
        base_theta_source=0,
    )


def parse_hd_theta_source(value: object, field_name: str) -> int:
    if value is None:
        return 0
    if isinstance(value, (int, np.integer)):
        iv = int(value)
        if iv in (0, 1, 2):
            return iv
        raise ValueError(f"{field_name} must be 0/motor, 1/load, or 2/relative")
    text = str(value).strip().lower()
    if text in ("", "motor", "theta_m", "m"):
        return 0
    if text in ("load", "theta_l", "l"):
        return 1
    if text in ("relative", "delta_h", "rel", "transmission"):
        return 2
    raise ValueError(f"{field_name} unsupported theta_source: {value!r}")


def parse_load_o16_source(value: object, field_name: str) -> int:
    if value is None:
        return 0
    if isinstance(value, (int, np.integer)):
        iv = int(value)
        if iv in (0, 1, 2):
            return iv
        raise ValueError(f"{field_name} must be 0/tau_load_abs, 1/tau_g_abs, or 2/tau_f_load_abs")
    text = str(value).strip().lower()
    if text in ("", "tau_load_abs", "load_torque_abs", "abs_tau_load", "load"):
        return 0
    if text in ("tau_g_abs", "gravity_abs", "abs_tau_g", "gravity"):
        return 1
    if text in ("tau_f_load_abs", "load_friction_abs", "friction_abs", "abs_tau_f_l"):
        return 2
    raise ValueError(f"{field_name} unsupported source: {value!r}")


def parse_hd_side(hd: SimpleNamespace, side_name: str, allow_legacy_top: bool) -> SimpleNamespace:
    side = empty_hd_side()
    src = None
    side_name_l = side_name.lower()
    if side_name_l == "load":
        if hasattr(hd, "load"):
            src = hd.load
        elif hasattr(hd, "l"):
            src = hd.l
    elif side_name_l == "motor":
        if hasattr(hd, "motor"):
            src = hd.motor
        elif hasattr(hd, "m"):
            src = hd.m
    else:
        raise ValueError(f"Unknown HD side name: {side_name}")

    if src is None and allow_legacy_top:
        src = hd
    if src is None:
        return side

    side.theta_source = parse_hd_theta_source(getattr(src, "theta_source", None), f"P.hd.{side_name}.theta_source")
    side.base_theta_source = parse_hd_theta_source(
        getattr(src, "base_theta_source", getattr(src, "theta_source", None)),
        f"P.hd.{side_name}.base_theta_source",
    )

    if hasattr(src, "orders") and np.asarray(src.orders).size > 0:
        side.orders = as_row(src.orders)
        if not hasattr(src, "ratios") or np.asarray(src.ratios).size == 0:
            raise ValueError(f"P.hd.{side_name}.ratios is required when P.hd.{side_name}.orders is present")
        side.ratios = as_row(src.ratios)
        side.phases = as_row(src.phases) if hasattr(src, "phases") and np.asarray(src.phases).size > 0 else np.zeros_like(side.orders)
        if side.orders.size != side.ratios.size:
            raise ValueError(f"P.hd.{side_name}.orders and P.hd.{side_name}.ratios must have the same length")
        if side.orders.size != side.phases.size:
            raise ValueError(f"P.hd.{side_name}.orders and P.hd.{side_name}.phases must have the same length")

    if hasattr(src, "base_orders") and np.asarray(src.base_orders).size > 0:
        side.base_orders = as_row(src.base_orders)
        if not hasattr(src, "base_amps") or np.asarray(src.base_amps).size == 0:
            raise ValueError(f"P.hd.{side_name}.base_amps is required when P.hd.{side_name}.base_orders is present")
        side.base_amps = as_row(src.base_amps)
        side.base_phases = as_row(src.base_phases) if hasattr(src, "base_phases") and np.asarray(src.base_phases).size > 0 else np.zeros_like(side.base_orders)
        if side.base_orders.size != side.base_amps.size:
            raise ValueError(f"P.hd.{side_name}.base_orders and P.hd.{side_name}.base_amps must have the same length")
        if side.base_orders.size != side.base_phases.size:
            raise ValueError(f"P.hd.{side_name}.base_orders and P.hd.{side_name}.base_phases must have the same length")
    return side


def validate_friction_model(fric: SimpleNamespace, name_str: str) -> None:
    for field in ("Tc", "Ts", "ws", "p", "w_eps"):
        if not hasattr(fric, field):
            raise ValueError(f"{name_str} is missing required field {field}")
    if fric.ws <= 0 or fric.p <= 0 or fric.w_eps <= 0:
        raise ValueError(f"{name_str} requires ws > 0, p > 0, and w_eps > 0")


def friction_low_speed_params(fric: SimpleNamespace, name_str: str) -> tuple[float, float, float, float]:
    low_boost = float(getattr(fric, "low_speed_boost", 0.0))
    low_ws = float(getattr(fric, "low_speed_ws", getattr(fric, "ws", 1.0)))
    low_p = float(getattr(fric, "low_speed_p", getattr(fric, "p", 1.0)))
    low_w_eps = float(getattr(fric, "low_speed_w_eps", getattr(fric, "w_eps", 1.0)))
    if low_boost != 0.0 and (low_ws <= 0.0 or low_p <= 0.0 or low_w_eps <= 0.0):
        raise ValueError(f"{name_str} low_speed_ws, low_speed_p, low_speed_w_eps must be > 0 when low_speed_boost is enabled")
    return low_boost, low_ws, low_p, low_w_eps


def as_row(x: Any) -> np.ndarray:
    return np.asarray(x, dtype=np.float64).reshape(-1)


def matlab_round_scalar(x: float) -> int:
    x = float(x)
    if x >= 0:
        return int(np.floor(x + 0.5))
    return int(np.ceil(x - 0.5))

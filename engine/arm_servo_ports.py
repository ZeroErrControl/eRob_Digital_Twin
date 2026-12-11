"""Six V4 servo/electrical/transmission ports for one common mechanical step.

begin samples each encoder, runs the actual controller/current plant, and exposes
the same sampled mechanical laws as the single-module rig. commit accepts the
only integrated solution, expressed in motor/output angles relative to housing.
"""
from dataclasses import replace as _dc_replace
import os
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
os.environ.setdefault("NUMBA_CACHE_DIR", str(ROOT / ".cache" / "armnb"))

import numpy as np
from numba import njit, prange
from numba.typed import List

from . import joint as dt
from parameters import _controller_vector_for_runtime
from parameters.installed import apply_axis, apply_board_filters, board_controller
from .runtime import fast_core as _fast_core
from .runtime import two_inertia as kernel
from .runtime.coupled_mechanics import relaxation_coefficients
from .runtime.harmonic_mechanics import pack_six_axis_harmonic_mechanics
from .runtime.two_inertia import (
    S_ALPHA_L_PREV, S_BACKLASH_CONTACT_SIDE, S_OMEGA_L, S_OMEGA_M,
    S_OMEGA_X_FLEX_SERIES_L, S_Q_HMS_DRIVE, S_Q_HMS_EVENT_DRIVE,
    S_TAU_TR_MAIN_PREV_L, S_THETA_L, S_THETA_M, S_TRANSMISSION_DEFLECTION_L,
    S_TRANSMISSION_DEFLECTION_RATE_L, S_X_FLEX_SERIES_L, _joint_servo_core_numba,
)


@njit(cache=True)
def _prepare_six(arguments, ports, initialize, saturation):
    """Sample the installed encoders and evaluate each servo and O2 contact before the mechanical tick."""
    for i in range(6):
        out = _joint_servo_core_numba(*(arguments[i] + (initialize, ports[i])))
        saturation[i] = out[3][0]


@njit(cache=True, parallel=True)
def _prepare_six_parallel(arguments, ports, initialize, saturation):
    """Solve independent local electrical states before the shared mechanical step."""
    for slot in prange(6):
        i = np.int64(slot)
        out = _joint_servo_core_numba(*(arguments[i] + (initialize, ports[i])))
        saturation[i] = out[3][0]


@njit(cache=True)
def _commit_six(values, hms, ports, end, fs, closures):
    """Finish the mechanical boundary and contact-dependent material histories."""
    for i in range(6):
        s = values[i]
        p = ports[i]
        e = end[i]
        s[S_THETA_M] += e[1]
        s[S_THETA_L] += e[4]
        s[S_OMEGA_M], s[S_OMEGA_L] = e[0], e[3]
        s[S_ALPHA_L_PREV] = (e[3] - p[1])*fs
        s[S_TRANSMISSION_DEFLECTION_L] = s[S_THETA_M]/p[42] - s[S_THETA_L]
        s[S_TRANSMISSION_DEFLECTION_RATE_L] = e[0]/p[42] - e[3]
        s[S_X_FLEX_SERIES_L], s[S_OMEGA_X_FLEX_SERIES_L] = e[8], e[9]
        s[S_TAU_TR_MAIN_PREV_L] = e[7]
        if e[6] != 2.0:
            s[S_BACKLASH_CONTACT_SIDE] = e[6]
        new_contact = closures is not None and closures[i] > 0.
        if e[6] == 0.0 or new_contact:
            hms[i][:] = 0.0
            s[S_Q_HMS_DRIVE] = 0.0
            s[S_Q_HMS_EVENT_DRIVE] = 0.0
        if e[6] == 0.0:
            s[S_TAU_TR_MAIN_PREV_L] = 0.0


_BANK_TEMPLATE_CACHE: dict = {}


def _bank_cache_key(mode, backlash_arcsec, arm_calibration, external_velocity_ff, board_gains, temp_vec):
    cal_key = None
    if arm_calibration is not None:
        cp = Path(arm_calibration).resolve()
        st = cp.stat()
        cal_key = (str(cp), st.st_mtime_ns, st.st_size)
    c110 = dt.default_controller("erob110_120")
    c70 = dt.default_controller("erob70_100")
    return (
        int(mode),
        None if backlash_arcsec is None else float(backlash_arcsec),
        cal_key,
        bool(external_velocity_ff),
        json.dumps(board_gains, sort_keys=True, default=str),
        None if temp_vec is None else tuple(float(x) for x in temp_vec),
        repr(c110),
        repr(c70),
    )


class FullServoBank:
    """Complete sampled controllers for three 110/120 and three 70/100 modules."""

    def __init__(self, q0_local, mode=1, seed=1, *, backlash_arcsec=None,
                 arm_calibration=None, external_velocity_ff=False, board_gains=None,
                 operating_temperatures_c=None):
        if mode not in (1, 2, 3):
            raise ValueError("mode must be 1 (position), 2 (speed) or 3 (current)")
        self.mode = mode
        self._seed = seed
        self.rng = np.random.default_rng(seed)
        self.ports = np.zeros((6, 60))
        self._external_load = np.zeros((6, 1))
        self._values = np.zeros((6, kernel.N_RUNTIME_STATE_FLOATS))
        self._signals = np.zeros((6, 6, 1))  # position, speed, current, feedforward, motor/load noise
        self._ref = self._signals[:, mode-1, 0]
        self._arguments_cache = None
        self._prepared_list = []
        self._fast_pack = None
        self._states = []
        self._hms = List()
        self._initial = 1
        self._pending = False
        self.voltage_saturated = np.zeros(6, dtype=np.bool_)
        self.measured_motor = self.ports[:, 46]
        self.measured_output = self.ports[:, 47]
        self.current_measured = self.ports[:, 44]
        self.current_command_prelimit = self.ports[:, 45]
        self.current_limits = np.empty(6)
        self.kt = np.empty(6)
        # Per-axis relaxation state: ratio, decay, incremental stiffness, last twist, torque.
        self.transmission_memory = np.zeros((6, 5))
        self.alpha = self._values[:, S_THETA_M]
        self.beta = self._values[:, S_THETA_L]
        self.vm = self._values[:, S_OMEGA_M]
        self.vl = self._values[:, S_OMEGA_L]
        self.ratios = np.empty(6)
        self.backlash_total_gap_rad = np.empty(6)
        self.geom_o2_a = np.zeros(6, dtype=np.float64)
        self.geom_o2_b = np.zeros(6, dtype=np.float64)
        self.geom_o4_a = np.zeros(6, dtype=np.float64)
        self.geom_o4_b = np.zeros(6, dtype=np.float64)
        self.geom_rel_phase = np.ones(6, dtype=np.int64)
        self._harmonic_mech_specs = []
        temp_vec = None if operating_temperatures_c is None else np.broadcast_to(
            np.asarray(operating_temperatures_c, dtype=float), (6,)
        )
        cache_key = _bank_cache_key(
            mode, backlash_arcsec, arm_calibration, external_velocity_ff, board_gains, temp_vec,
        )
        tmpl = _BANK_TEMPLATE_CACHE.get(cache_key)
        if tmpl is not None:
            self.fs = tmpl["fs"]
            self.ratios[:] = tmpl["ratios"]
            self.backlash_total_gap_rad[:] = tmpl["backlash_total_gap_rad"]
            self.kt[:] = tmpl["kt"]
            self.current_limits[:] = tmpl["current_limits"]
            self.ports[:, 56:58] = tmpl["presliding"]
            self.transmission_memory[:] = tmpl["transmission_memory"]
            self.geom_o2_a[:] = tmpl["geom_o2_a"]
            self.geom_o2_b[:] = tmpl["geom_o2_b"]
            self.geom_o4_a[:] = tmpl["geom_o4_a"]
            self.geom_o4_b[:] = tmpl["geom_o4_b"]
            self.geom_rel_phase[:] = tmpl["geom_rel_phase"]
            self.harmonic_mechanics = (tmpl["harmonic_mechanics"][0], tmpl["harmonic_mechanics"][1].copy())
            for i, pr_t in enumerate(tmpl["prepared_list"]):
                sc_copy = pr_t.solver_args[0].copy()
                sc_copy[43] = float(q0_local[i])
                pr_i = _dc_replace(pr_t, solver_args=(sc_copy,) + pr_t.solver_args[1:])
                st_i = kernel._new_runtime_state(pr_i.flags, pr_i.hms_orders)
                self._prepared_list.append(pr_i)
                self._states.append(st_i)
        else:
            axes = {}
            mechanical_low_orders = False
            if arm_calibration is not None:
                with Path(arm_calibration).open(encoding='utf-8-sig') as file:
                    calibration = json.load(file)
                axes = calibration['joints']
                schema = calibration.get('schema')
                mechanical_low_orders = schema in ('installed_six_v3', 'installed_six_v4')
                if schema in ('installed_six_v2', 'installed_six_v3', 'installed_six_v4'):
                    required = {'model_id', 'rest_error_amp_rad', 'rest_error_phase_rad', 'friction_m_scale',
                                'friction_l_scale'}
                    if schema in ('installed_six_v2', 'installed_six_v3'):
                        required.add('load_viscous_delta_Nms_per_rad')
                    encoder_keys = {'motor_encoder_o1_sincos_rad', 'motor_encoder_o2_sincos_rad', 'load_encoder_o1_sincos_rad'}
                    if mechanical_low_orders and any(encoder_keys.intersection(v) for v in axes.values()):
                        raise ValueError(f'Use mechanical parameters for {schema} low-order ripple')
                    if schema == 'installed_six_v2':
                        required.update(encoder_keys)
                    if set(axes) != {f'J{j}' for j in range(1, 7)} or any(required - set(v) for v in axes.values()):
                        raise ValueError('Installed six-axis profile requires the common parameter set for J1 through J6')
                    if schema == 'installed_six_v4' and any(
                        ('output_viscous_Nms_per_rad' not in v and 'load_viscous_delta_Nms_per_rad' not in v)
                        for v in axes.values()
                    ):
                        raise ValueError('installed_six_v4 requires output_viscous_Nms_per_rad for J1 through J6')
            for i, model in enumerate(("erob110_120",)*3 + ("erob70_100",)*3):
                t_axis = None if temp_vec is None else float(temp_vec[i])
                p = dt.make_parameters(
                    model,
                    condition=dt.OperatingCondition(initial_load_angle_rad=float(q0_local[i]), temperature_c=t_axis),
                )
                mount = axes.get(f'J{i+1}')
                if mount is not None:
                    apply_axis(p, model, mount, mechanical_low_orders=mechanical_low_orders, operating_temp_c=t_axis)
                    drag = mount.get('load_presliding_Nm', 0.)
                    travel = mount.get('load_presliding_travel_rad', .001)
                    if not np.isfinite(drag) or not np.isfinite(travel) or drag < 0. or travel <= 0.:
                        raise ValueError('Presliding capacity must be nonnegative and travel positive')
                    self.ports[i, 56:58] = drag, travel
                if backlash_arcsec is not None:
                    p.trans.backlash.total_gap_rad = np.deg2rad(backlash_arcsec / 3600)
                self.backlash_total_gap_rad[i] = p.trans.backlash.total_gap_rad
                controller = dt.default_controller(model)
                if external_velocity_ff:
                    p.filt.FF_pct = 0.
                registers = board_gains.get(f"J{i+1}") if board_gains is not None else None
                if registers is None and mode == 1 and mount is not None:
                    registers = mount.get("csp_servo")
                if registers is not None:
                    apply_board_filters(p, registers)
                    controller = board_controller(controller, registers)
                gains = _controller_vector_for_runtime(controller, p, mode)
                prepared = kernel.prepare_runtime(gains, p, mode)
                state = kernel._new_runtime_state(prepared.flags, prepared.hms_orders)
                self.fs = float(prepared.sample_rate_hz)
                self.ratios[i] = p.phys.Nkin
                relaxation = getattr(p.trans, "relaxation", None)
                if relaxation is not None:
                    decay, gain = relaxation_coefficients(
                        relaxation.tau_s, relaxation.stiffness_Nm_per_rad, 1./self.fs)
                    if gain:
                        self.transmission_memory[i] = self.ratios[i], decay, gain, np.nan, 0.
                self.kt[i] = kernel.effective_motor_kt(p.phys)
                self.current_limits[i] = p.lim.IqMax
                mesh = p.order2_mesh_energy
                if bool(getattr(mesh, 'enable', False)):
                    amp = float(getattr(mesh, 'rest_error_amp_rad', 0.0))
                    ph = float(getattr(mesh, 'rest_error_phase_rad', 0.0))
                    self.geom_o2_a[i] = amp * np.cos(ph)
                    self.geom_o2_b[i] = amp * np.sin(ph)
                    self.geom_o4_a[i] = float(getattr(mesh, 'rest_error_o4_sin_rad', 0.0))
                    self.geom_o4_b[i] = float(getattr(mesh, 'rest_error_o4_cos_rad', 0.0))
                    self.geom_rel_phase[i] = 1 if bool(getattr(mesh, 'relative_mesh_phase', True)) else 0
                self._harmonic_mech_specs.append(getattr(p, 'harmonic_mechanics', None))
                self._prepared_list.append(prepared)
                self._states.append(state)
            self.harmonic_mechanics = pack_six_axis_harmonic_mechanics(self._harmonic_mech_specs, fs=self.fs)
            if len(_BANK_TEMPLATE_CACHE) < 32:
                _BANK_TEMPLATE_CACHE[cache_key] = {
                    "fs": self.fs,
                    "ratios": self.ratios.copy(),
                    "backlash_total_gap_rad": self.backlash_total_gap_rad.copy(),
                    "kt": self.kt.copy(),
                    "current_limits": self.current_limits.copy(),
                    "presliding": self.ports[:, 56:58].copy(),
                    "transmission_memory": self.transmission_memory.copy(),
                    "geom_o2_a": self.geom_o2_a.copy(),
                    "geom_o2_b": self.geom_o2_b.copy(),
                    "geom_o4_a": self.geom_o4_a.copy(),
                    "geom_o4_b": self.geom_o4_b.copy(),
                    "geom_rel_phase": self.geom_rel_phase.copy(),
                    "harmonic_mechanics": (self.harmonic_mechanics[0], self.harmonic_mechanics[1].copy()),
                    "prepared_list": [
                        _dc_replace(pr, solver_args=(pr.solver_args[0].copy(),) + pr.solver_args[1:])
                        for pr in self._prepared_list
                    ],
                }
        if all(_fast_core.can_use_arm_port_fast(pr) for pr in self._prepared_list):
            self._fast_pack = _fast_core.pack_arm_port_six(self._prepared_list, self._states, self._values)
        for state in self._states:
            self._hms.append(state.hms)
        self.beta[:] = q0_local
        self.alpha[:] = self.ratios*self.beta

    @property
    def _arguments(self):
        if self._arguments_cache is None:
            args = List()
            for i, (prepared, state) in enumerate(zip(self._prepared_list, self._states)):
                pos, speed, current, ff, noise_motor, noise_output = self._signals[i]
                args.append((
                    pos, speed, current, ff, self._external_load[i], np.zeros(4), 0, 1.e300, 0,
                    *prepared.constitutive_args, noise_motor, noise_output, *prepared.solver_args,
                    self._values[i], state.indices, state.voltage_delay,
                    state.velocity_delay, state.position_delay, state.hms,
                ))
            self._arguments_cache = args
        return self._arguments_cache

    def snapshot_state(self):
        """Capture exact Markov state of all six servo controllers & transmissions."""
        return {
            "values": self._values.copy(),
            "indices": [s.indices.copy() for s in self._states],
            "voltage_delay": [s.voltage_delay.copy() for s in self._states],
            "velocity_delay": [s.velocity_delay.copy() for s in self._states],
            "position_delay": [s.position_delay.copy() for s in self._states],
            "hms": [s.hms.copy() for s in self._states],
            "ports": self.ports.copy(),
            "voltage_saturated": self.voltage_saturated.copy(),
            "transmission_memory": self.transmission_memory.copy(),
            "initial": int(self._initial),
        }

    def restore_state(self, snap):
        """Restore exact Markov state in-place, preserving all Numba array pointers."""
        self._values[:] = snap["values"]
        for i, s in enumerate(self._states):
            s.indices[:] = snap["indices"][i]
            s.voltage_delay[:] = snap["voltage_delay"][i]
            s.velocity_delay[:] = snap["velocity_delay"][i]
            s.position_delay[:] = snap["position_delay"][i]
            s.hms[:] = snap["hms"][i]
        self.ports[:] = snap["ports"]
        self.voltage_saturated[:] = snap["voltage_saturated"]
        self.transmission_memory[:] = snap["transmission_memory"]
        self._initial = int(snap["initial"])

    @property
    def currents(self):
        """Actual sampled electrical state used to drive this mechanical tick, A."""
        current = self._values[:, kernel.S_IQ_PREV]
        if self.ports.shape[1] >= 62:
            return np.where(self.ports[:, 60] > 0., 0., current)
        return current.copy()

    @property
    def current_command(self):
        if self.mode == 3:
            return self.current_command_prelimit
        return np.clip(self.current_command_prelimit, -self.current_limits, self.current_limits)

    def begin(self, references_local, gravity_local, current_ff=None, *, external_load_local=None):
        """Sample one 20 kHz tick. External resisting torques feed the constitutive laws;
        the caller includes the same loads in the spatial bias for the common solve.
        """
        if self._pending:
            raise RuntimeError("Commit the pending mechanical step before preparing another.")
        self._ref[:] = references_local
        self._signals[:, 3, 0] = 0.0 if current_ff is None else current_ff
        self._signals[:, 4:, 0] = self.rng.standard_normal((6, 2))
        self.ports[:, 25] = gravity_local
        self._external_load[:, 0] = 0. if external_load_local is None else external_load_local
        if self._fast_pack is not None:
            _fast_core.step_arm_port_six(
                self._fast_pack, self._signals, self._external_load,
                self.ports, self._initial, self.voltage_saturated,
            )
        else:
            _prepare_six(self._arguments, self.ports, self._initial, self.voltage_saturated)
        self._initial = 0
        self._pending = True
        return self.ports

    def commit(self, end, work, closures=None):
        """Commit a common solve; end has the ten advance_coaxial return fields."""
        if not self._pending:
            raise RuntimeError("Prepare a servo tick before committing its mechanical solution.")
        _commit_six(self._values, self._hms, self.ports, end, self.fs, closures)
        self._pending = False

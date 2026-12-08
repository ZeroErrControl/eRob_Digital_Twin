"""Advance the six position servos with the unified pure-mechanistic solver between Newton evaluations."""
import numpy as np
from numba import njit

from .arm_servo_ports import _prepare_six, _prepare_six_parallel, _commit_six
from .runtime import two_inertia as servo
from .runtime.coupled_mechanics import (
    _advance_condensed, _condense, apply_transmission_memory,
)
from .runtime.harmonic_mechanics import (
    HARMONIC_MECH_STATE_DIM, geometric_harmonic_torque, step_harmonic_mechanics_six,
)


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
    """Advance encoder observations, position servos, geometric harmonics, harmonic mechanics and contacts."""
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
            current = states[j, servo.S_IQ_PREV]
            if ports.shape[1] >= 62 and ports[j, 60] > 0.0:
                current = 0.0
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


def replay(terms, arm, bank, prehold, demand, hold, fs, substeps, stride, boundaries,
           intervals, flex_q, flex_v, flex_force, steps, work, peaks, events,
           hold_peak, hold_speed, residual_max, servo_threads=1, online=None, board_velocity_ff=None):
    total = hold + len(demand)
    noise = bank.rng.standard_normal((total, 6, 2))
    targets = np.zeros((total, 6 if board_velocity_ff is None else 12))
    targets[:hold, :6] = prehold
    targets[hold:, :6] = demand
    if board_velocity_ff is not None:
        targets[hold:, 6:] = board_velocity_ff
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
    hm_state = np.zeros((6, HARMONIC_MECH_STATE_DIM), dtype=np.float64)
    hm_out = np.zeros((6, 2), dtype=np.float64)
    try:
        while first < total:
            mass, coriolis, gravity = terms(bank.beta, bank.vm, bank.vl, flex_q, flex_v)
            stop = min(first + stride, total)
            adaptive_reference = None
            if online is not None and stride > 1:
                adaptive_reference = (bank.beta.copy(), bank.vm.copy(), bank.vl.copy(),
                                      flex_q.copy(), flex_v.copy())
            while True:
                boundary = -1 if online is None else online.before(first, hold, targets)
                first, refresh = advance_ticks(
                    first, stop, hold, fs, substeps, arm.sign, bank.kt, bank.ratios,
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

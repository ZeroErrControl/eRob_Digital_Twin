"""Replay the V4 CANopen absolute CSP receive path at the firmware's 20 kHz.

The 20261029 release implements this path in both ServoDriver_2837x and
ServoDriver_2838x, UserApp/Source/PWM_Loop.c:958–1143. DefineGeneral.h
sets the interpolation counter ceiling to 200 ticks. CspMode.c provides
the static initial values. Output is glPosRef (before the Jerk filter; its
firmware default is zero). The drive starts enabled and stationary, and
remains in normal operation inside the software position limits.
"""
import numpy as np
from numba import njit


def interpolation_state(initial):
    """Firmware delay line at a settled initial target; reuse across incoming batches."""
    state = np.zeros((len(initial), 11), dtype=np.int64)
    state[:, :4] = np.asarray(initial)[:, None]
    state[:, 6:8] = (200, 1)
    state[:, 10] = 1
    return state, np.full(len(initial), 80, dtype=np.float32)


@njit(cache=True)
def interpolate_chunk(slots, frame_at_tick, state, periods):
    refs = np.empty((len(slots), len(state)), dtype=np.int32)
    limit = 200
    for axis in range(len(state)):
        target, previous, older, demand, delta, previous_delta, elapsed, measured, previous_error, handshake_error, phase = state[axis]
        period = periods[axis]

        for tick in range(len(slots)):
            incoming = frame_at_tick[tick] if slots[tick] == axis else target
            if incoming != target:
                measured = elapsed
                period = np.float32(measured)*np.float32(0.01) + period*np.float32(0.99)
                error = measured - int(period + np.float32(0.5))
                if previous_error == 0:
                    handshake_error = error
                    previous_error = error
                elif previous_error == 1:
                    handshake_error = 0 if error == -1 else 1
                    previous_error = handshake_error
                elif previous_error == -1:
                    handshake_error = 0 if error == 1 else -1
                    previous_error = handshake_error
                # Other error values retain their state in the released code.
                phase = 0 if handshake_error == 1 else (-2 if handshake_error == -1 else -1)
                older, previous = previous, target
                previous_delta, delta = delta, incoming - target
                target = incoming
                elapsed = 1
                # The receive branch computes glAbsTrgtITP but writes glAbsTrgt
                # only on a subsequent tick without a changed target.
            else:
                elapsed += 1
                if elapsed > limit:
                    elapsed = limit
                    demand = target
                elif phase < 0:
                    increment = np.float32(previous_delta*(measured+phase)) / period
                    demand = np.int64(np.float32(older) + increment)
                    phase += 1
                elif phase == 0:
                    demand = older + previous_delta
                    phase = 1
                else:
                    increment = np.float32(delta*(elapsed-3)) / period
                    if abs(increment) >= abs(delta):
                        demand = previous + delta
                    else:
                        demand = np.int64(np.float32(previous) + increment)
            refs[tick, axis] = demand
        state[axis, 0] = target
        state[axis, 1] = previous
        state[axis, 2] = older
        state[axis, 3] = demand
        state[axis, 4] = delta
        state[axis, 5] = previous_delta
        state[axis, 6] = elapsed
        state[axis, 7] = measured
        state[axis, 8] = previous_error
        state[axis, 9] = handshake_error
        state[axis, 10] = phase
        periods[axis] = period

    return refs


@njit
def _apply_profile(demands, initial, speed, accel, decel):
    """Firmware ControlBit != 0 profile, PWM_Loop.c:1144–1232."""
    dt = np.float32(0.00005)
    for axis in range(len(initial)):
        reference = np.int64(initial[axis])
        position_sum = reference*20_000
        velocity = np.float32(0)
        acc_tick = accel[axis]*dt
        dec_tick = decel[axis]*dt
        dec_sq = decel[axis]*decel[axis]*np.float32(2.5e-9)
        for tick in range(len(demands)):
            distance = np.int64(demands[tick, axis]) - reference
            direction = np.float32(1 if distance >= 0 else -1)
            brake_speed = np.sqrt(dec_sq + np.float32(2)*decel[axis]*np.float32(abs(distance))) - dec_tick
            along = direction*velocity
            if along <= speed[axis]:
                along = min(along + acc_tick, speed[axis])
            else:
                along = max(along - dec_tick, speed[axis])
            velocity = direction*max(np.float32(0), min(along, brake_speed))
            position_sum += np.int64(velocity)
            reference = np.int64(np.float32(position_sum)*dt)
            demands[tick, axis] = reference


def v4_csp_reference(received_counts, bus_axis, initial_counts, *, control_bit,
                     profile_speed=0, profile_accel=100_000, profile_decel=100_000):
    """Return glPosRef counts per servo tick and axis from applied 0x607A frames.

    received_counts holds one signed count per transmitted frame, in wire order.
    bus_axis holds one zero-based axis or -1 per 50 µs servo tick. initial_counts
    contains each drive's settled starting target. A repeated target counts as
    a bus transmission while the drive continues its current interpolation.
    Select ControlBit explicitly: 0 passes the interpolated reference; 1 uses
    0x6081 (count/s), 0x6083 and 0x6084 (count/s²), scalar or per axis. Their
    defaults here come from the generic firmware table, not an installed arm.
    """
    slots = np.asarray(bus_axis)
    initial = np.asarray(initial_counts, dtype=np.int32)
    values = np.asarray(received_counts, dtype=np.int32)
    occupied = slots >= 0
    if np.any(slots < -1) or np.any(slots >= len(initial)) or np.count_nonzero(occupied) != len(values):
        raise ValueError("Each occupied bus slot must match one frame and one valid axis.")
    frame_at_tick = np.zeros(len(slots), dtype=np.int32)
    frame_at_tick[occupied] = values
    demands = interpolate_chunk(slots, frame_at_tick, *interpolation_state(initial))
    if control_bit:
        speed, accel, decel = (
            np.broadcast_to(np.asarray(x, dtype=np.float32), initial.shape)
            for x in (np.abs(profile_speed), profile_accel, profile_decel)
        )
        _apply_profile(demands, initial, speed, accel, decel)
    return demands


if __name__ == "__main__":
    # Two changed targets, one repeated frame, and an untouched second drive.
    slots = np.full(620, -1, dtype=np.int8)
    slots[[0, 20, 300]] = 0
    packets = [1000, 1000, 500]
    refs = v4_csp_reference(packets, slots, [0, -19], control_bit=0)
    # First frame: 200 stored ticks -> EMA = 81.2. New-value tick holds.
    # At tick 3 the firmware divisor produces trunc(1000 / 81.2).
    np.testing.assert_array_equal(refs[[0, 1, 2, 3, 4, 20, 199, 200, 299, 300], 0],
                                  [0, 0, 0, 12, 24, 221, 1000, 1000, 1000, 1000])
    # Next change: historical delta correction, endpoint, negative ramp.
    # The previous-segment correction is intentionally *unclamped* in firmware.
    assert refs[301, 0] == int(np.float32(199000) / np.float32(82.388))
    np.testing.assert_array_equal(refs[[302, 303, 304, 500, 619], 0], [1000, 993, 987, 500, 500])
    assert np.all(refs[:, 1] == -19)
    # Source defaults (Speed=0) hold. Explicit 1 Mcnt/s² and 100 kcnt/s
    # give 50 cnt/s per tick, integrated using the integer velocity.
    assert np.all(v4_csp_reference(packets, slots, [0, 0], control_bit=1) == 0)
    profiled = v4_csp_reference(packets, slots, [0, 0], control_bit=1,
                                profile_speed=100_000, profile_accel=1_000_000,
                                profile_decel=1_000_000)
    np.testing.assert_array_equal(profiled[[29, 30, 41, 42], 0], [0, 1, 1, 2])
    print("V4 absolute CSP receive/change/duplicate/interpolation/hold checks passed")



@njit(cache=True)
def board_position_filter(raw, coefficients, shift_twice):
    """Mirror MotorCtrl.c fixed-point recurrence, history and float32 conversion."""
    _, b, c, d, e = coefficients
    previous = older = output_previous = output_older = int(raw[0]) * 20000
    result = np.empty(len(raw), dtype=np.int32)
    for i, value in enumerate(raw):
        x = int(value) * 20000
        y = x + ((b*(previous-x) + c*(older-x) - d*(output_previous-x)
                  - e*(output_older-x)) >> 16)
        older, previous = previous, x
        output_older, output_previous = (y if shift_twice else output_previous), y
        result[i] = int(np.float32(y) * np.float32(1/20000))
    return result


@njit(cache=True)
def board_csp_setpoints(raw, coefficients, enabled, ff_gain, ff_filter):
    """Native position counts and velocity feedforward in count/s at 20 kHz."""
    state = np.full(5, int(raw[0])*20000, dtype=np.int64)
    state[4] = 0
    return board_csp_setpoints_chunk(raw, coefficients, enabled, ff_gain, ff_filter, state)


@njit(cache=True)
def board_csp_setpoints_chunk(raw, coefficients, enabled, ff_gain, ff_filter, state):
    """Continue both native register filters with the previous four samples and FF state."""
    position = np.empty(len(raw), np.int32)
    velocity = np.empty(len(raw), np.int32)
    x1, x2, y1, y2, ff = state
    for i, value in enumerate(raw):
        x = int(value) * 20000
        y = x
        if enabled:
            y += (coefficients[1]*(x1-x) + coefficients[2]*(x2-x)
                  - coefficients[3]*(y1-x) - coefficients[4]*(y2-x)) >> 16
        feed = ((y-y1)*ff_gain) >> 14
        ff = (feed*ff_filter + ff*(64-ff_filter)) >> 6
        position[i] = int(np.float32(y) * np.float32(.00005))
        velocity[i] = ff
        x2, x1, y2, y1 = x1, x, y1, y
    state[0], state[1], state[2], state[3], state[4] = x1, x2, y1, y2, ff
    return position, velocity


@njit(cache=True)
def board_csp_six_sync(counts, stride, zeros, signs, enabled_arr, coeff_mat,
                       ff_gains, ff_filters, arm_signs, rpc):
    """Fused bit-exact 6-axis V4 CSP interpolator + native board biquad/FF filter (zero intermediate arrays)."""
    n_groups = counts.shape[0]
    tick_count = n_groups * stride
    ref = np.empty((tick_count + 1, 6), dtype=np.float64)
    feed = np.empty((tick_count, 6), dtype=np.float64)
    limit = 200
    inv_20k = np.float32(0.00005)
    p01 = np.float32(0.01)
    p99 = np.float32(0.99)
    p05 = np.float32(0.5)
    for j in range(6):
        z_j = np.int64(zeros[j])
        s_j = np.int64(signs[j])
        en_j = enabled_arr[j] != 0
        c1 = np.int64(coeff_mat[j, 1])
        c2 = np.int64(coeff_mat[j, 2])
        c3 = np.int64(coeff_mat[j, 3])
        c4 = np.int64(coeff_mat[j, 4])
        fg = np.int64(ff_gains[j])
        fflt = np.int64(ff_filters[j])
        fflt_c = np.int64(64) - fflt
        scale_feed = float(s_j) * rpc
        scale_ref = scale_feed * arm_signs[j]

        native0 = np.int64(np.int32(z_j + s_j * np.int64(counts[0, j])))
        target = native0
        previous = native0
        older = native0
        demand = native0
        delta = np.int64(0)
        previous_delta = np.int64(0)
        elapsed = np.int64(200)
        measured = np.int64(1)
        previous_error = np.int64(0)
        handshake_error = np.int64(0)
        phase = np.int64(1)
        period = np.float32(80.0)

        x1 = native0 * np.int64(20000)
        x2 = x1
        y1 = x1
        y2 = x1
        ff = np.int64(0)

        tick = 0
        for g in range(n_groups):
            incoming_g = np.int64(np.int32(z_j + s_j * np.int64(counts[g, j])))
            for s in range(stride):
                incoming = incoming_g if s == 0 else target
                if incoming != target:
                    measured = elapsed
                    period = np.float32(measured) * p01 + period * p99
                    err = measured - np.int64(period + p05)
                    if previous_error == 0:
                        handshake_error = err
                        previous_error = err
                    elif previous_error == 1:
                        handshake_error = np.int64(0) if err == -1 else np.int64(1)
                        previous_error = handshake_error
                    elif previous_error == -1:
                        handshake_error = np.int64(0) if err == 1 else np.int64(-1)
                        previous_error = handshake_error
                    phase = np.int64(0) if handshake_error == 1 else (np.int64(-2) if handshake_error == -1 else np.int64(-1))
                    older = previous
                    previous = target
                    previous_delta = delta
                    delta = incoming - target
                    target = incoming
                    elapsed = np.int64(1)
                else:
                    elapsed += 1
                    if elapsed > limit:
                        elapsed = limit
                        demand = target
                    elif phase < 0:
                        inc = np.float32(previous_delta * (measured + phase)) / period
                        demand = np.int64(np.float32(older) + inc)
                        phase += 1
                    elif phase == 0:
                        demand = older + previous_delta
                        phase = np.int64(1)
                    else:
                        inc = np.float32(delta * (elapsed - 3)) / period
                        if abs(inc) >= abs(delta):
                            demand = previous + delta
                        else:
                            demand = np.int64(np.float32(previous) + inc)

                raw_i32 = np.int64(np.int32(demand))
                x = raw_i32 * np.int64(20000)
                y = x
                if en_j:
                    y += (c1 * (x1 - x) + c2 * (x2 - x) - c3 * (y1 - x) - c4 * (y2 - x)) >> 16
                feed_v = ((y - y1) * fg) >> 14
                ff = (feed_v * fflt + ff * fflt_c) >> 6
                pos_i32 = np.int64(np.int32(np.float32(y) * inv_20k))
                x2 = x1
                x1 = x
                y2 = y1
                y1 = y
                feed[tick, j] = float(np.int32(ff)) * scale_feed
                ref[tick, j] = float(pos_i32 - z_j) * scale_ref
                tick += 1
        ref[tick_count, j] = ref[tick_count - 1, j]
    return ref, feed

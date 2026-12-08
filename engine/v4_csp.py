"""Simulate a V4 CANopen CSP position reference at 20 kHz.

The output is the per-axis reference before jerk filtering. Start with a
stationary axis and a target inside the software position limits.
"""
import numpy as np
from numba import njit


def interpolation_state(initial):
    """Initialize the interpolation history from a stationary target."""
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
                # Other errors leave the current phase correction unchanged.
                phase = 0 if handshake_error == 1 else (-2 if handshake_error == -1 else -1)
                older, previous = previous, target
                previous_delta, delta = delta, incoming - target
                target = incoming
                elapsed = 1
                # Apply the new interpolated position on a subsequent tick with an unchanged target.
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
    """Limit reference velocity, acceleration and deceleration to the selected profile."""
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
    """Return each axis position reference in encoder counts at every servo tick.

    received_counts holds one signed count per transmitted frame, in wire order.
    bus_axis holds one zero-based axis or -1 per 50 µs servo tick. initial_counts
    contains each drive's settled starting target. A repeated target counts as
    a bus transmission while the drive continues its current interpolation.
    Set control_bit to 0 for the interpolated reference or to 1 for the profile.
    Supply the profile speed in count/s and the acceleration and deceleration
    in count/s² using the axis settings for objects 0x6081, 0x6083 and 0x6084.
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


@njit(cache=True)
def board_position_filter(raw, coefficients, shift_twice):
    """Apply the quantized position filter and return position in encoder counts."""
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

"""Shared low-speed friction and implicit shaft velocity integration for both twin runtimes."""
import numpy as np
from numba import njit

from .backlash_equivalent import project_unilateral_port

EPS = np.finfo(float).eps


@njit(cache=True, inline='always')
def _friction_component(omega, offset, amplitude, ws, power, w_eps, with_slope):
    if amplitude == 0.0:
        x = 0.0
        decay = 0.0
    else:
        u = abs(omega) / ws
        if power == 1.0:
            x = u
        elif power == 1.5:
            x = u * np.sqrt(u)
        elif power == 2.0:
            x = u * u
        elif power == 0.5:
            x = np.sqrt(u)
        else:
            x = u ** power
        if x > 80.0:
            decay = 0.0
        elif x < 1.0e-7:
            # Exact to < 2e-22 (0 ULP in float64); avoids 48 exp() calls/tick when low_ws=1e12.
            decay = amplitude * (1.0 - x + 0.5 * x * x)
        else:
            decay = amplitude * np.exp(-x)
    shape = offset + decay
    z = omega / w_eps
    if z > 19.5:
        smooth_sign = 1.0
        sech2 = 0.0
    elif z < -19.5:
        smooth_sign = -1.0
        sech2 = 0.0
    else:
        smooth_sign = np.tanh(z)
        sech2 = 1.0 - smooth_sign * smooth_sign
    torque = shape * smooth_sign
    slope = 0.0
    if with_slope:
        slope = shape * sech2 / w_eps
        # At zero the derivative of the envelope times smooth_sign is zero
        # for every positive power, including fractional powers below one.
        if omega != 0.0 and decay != 0.0:
            slope -= decay * power * x * (smooth_sign / omega)
    return torque, slope


@njit(cache=True, inline='always')
def _friction_value_slope(omega, Tc, Ts_f, ws, p, w_eps,
                          low_boost, low_ws, low_p, low_w_eps, with_slope):
    torque, slope = _friction_component(
        omega, Tc, Ts_f - Tc, max(ws, EPS), p, max(w_eps, EPS), with_slope)
    if low_boost != 0.0:
        extra, extra_slope = _friction_component(
            omega, 0.0, low_boost, max(low_ws, EPS), max(low_p, EPS),
            max(low_w_eps, EPS), with_slope)
        torque += extra
        slope += extra_slope
    return torque, slope


@njit(cache=True, inline='always')
def _stribeck_friction_nb(omega, Tc, Ts_f, ws, p, w_eps, low_boost, low_ws, low_p, low_w_eps):
    torque, _ = _friction_value_slope(omega, Tc, Ts_f, ws, p, w_eps,
                                       low_boost, low_ws, low_p, low_w_eps, False)
    return torque


@njit(cache=True)
def _advance_mech_axis_implicit_smooth_nb(
    omega0: float,
    dt: float,
    J: float,
    B: float,
    drive: float,
    Tc: float,
    Ts_f: float,
    ws: float,
    p: float,
    w_eps: float,
    low_boost: float,
    low_ws: float,
    low_p: float,
    low_w_eps: float,
) -> tuple[float, float]:
    """Implicit Euler step with friction evaluated at the next velocity."""
    lhs_linear = J / dt + B
    rhs = J / dt * omega0 + drive

    lo = -1.0
    hi = 1.0
    # |friction| is bounded by the largest main-curve torque plus the boost.
    # Keep the original bracket; evaluate its endpoints only if the bound
    # alone cannot establish their signs.
    bound = max(abs(Tc), abs(Ts_f)) + abs(low_boost)
    if -lhs_linear + bound > rhs:
        for _ in range(80):
            rlo = lhs_linear * lo + _stribeck_friction_nb(lo, Tc, Ts_f, ws, p, w_eps, low_boost, low_ws, low_p, low_w_eps) - rhs
            if rlo <= 0.0:
                break
            lo *= 2.0
    if lhs_linear - bound < rhs:
        for _ in range(80):
            rhi = lhs_linear * hi + _stribeck_friction_nb(hi, Tc, Ts_f, ws, p, w_eps, low_boost, low_ws, low_p, low_w_eps) - rhs
            if rhi >= 0.0:
                break
            hi *= 2.0

    mid = min(hi, max(lo, rhs/lhs_linear))
    for _ in range(36):
        fric, deriv = _friction_value_slope(mid, Tc, Ts_f, ws, p, w_eps,
                                            low_boost, low_ws, low_p, low_w_eps, True)
        rmid = lhs_linear * mid + fric - rhs
        if abs(rmid) <= lhs_linear*1e-12:
            return mid, fric
        if rmid >= 0.0:
            hi = mid
        else:
            lo = mid
        slope = lhs_linear + deriv
        trial = mid-rmid/slope if slope>0 else 0.5*(lo+hi)
        mid = trial if lo<trial<hi else 0.5*(lo+hi)

    omega_next = mid
    fric_next = _stribeck_friction_nb(omega_next, Tc, Ts_f, ws, p, w_eps, low_boost, low_ws, low_p, low_w_eps)
    return omega_next, fric_next


@njit(cache=True)
def _advance_mech_axis_event_nb(
    omega0: float,
    dt: float,
    J: float,
    B: float,
    drive: float,
    Tc: float,
    Ts_f: float,
    ws: float,
    p: float,
    w_eps: float,
    low_boost: float,
    low_ws: float,
    low_p: float,
    low_w_eps: float,
    event_substeps: int,
    fric0: float,
) -> tuple[float, float, float, bool]:
    """Advance one mechanical axis, refining only when velocity crosses zero.

    Returns omega_next, theta_delta, average nonlinear friction, crossed_zero.
    The normal path intentionally matches the previous fast implicit-viscous step.
    """
    denom = J / dt + B
    omega_fast = (J / dt * omega0 + drive - fric0) / denom
    event_speed = 2.0 * w_eps
    if event_speed < 1e-12:
        event_speed = 1e-12

    # Fast path: no zero crossing predicted during this mechanical sample.
    if abs(omega0) > event_speed and omega0 * omega_fast >= 0.0:
        return omega_fast, dt * omega_fast, fric0, False

    n_sub = event_substeps
    if n_sub < 1:
        n_sub = 1

    h = dt / n_sub
    omega = omega0
    theta_delta = 0.0
    fric_time = 0.0

    for _ in range(n_sub):
        omega_next, fric = _advance_mech_axis_implicit_smooth_nb(
            omega, h, J, B, drive, Tc, Ts_f, ws, p, w_eps, low_boost, low_ws, low_p, low_w_eps
        )
        theta_delta += h * omega_next
        fric_time += h * fric
        omega = omega_next

    return omega, theta_delta, fric_time / dt, True


@njit(cache=True)
def _advance_mech_pair_implicit_damping_nb(
    omega_m0: float,
    omega_l0: float,
    dt: float,
    Jm: float,
    Jl: float,
    Bm: float,
    Bl: float,
    drive_m: float,
    drive_l: float,
    fm_Tc: float,
    fm_Ts: float,
    fm_ws: float,
    fm_p: float,
    fm_w_eps: float,
    fm_low_boost: float,
    fm_low_ws: float,
    fm_low_p: float,
    fm_low_w_eps: float,
    fl_Tc: float,
    fl_Ts: float,
    fl_ws: float,
    fl_p: float,
    fl_w_eps: float,
    fl_low_boost: float,
    fl_low_ws: float,
    fl_low_p: float,
    fl_low_w_eps: float,
    event_substeps: int,
    damp_mm: float,
    damp_ml: float,
    damp_ll: float,
    fric_m0: float,
    fric_l0: float,
    contact_side: float = 2.0,
    port_static_m: float = 0.0,
    port_static_l: float = 0.0,
    port_damp_mm: float = 0.0,
    port_damp_ml: float = 0.0,
    port_damp_ll: float = 0.0,
) -> tuple[float, float, float, float, float, float, float, float]:
    """Advance both inertias with the internal damping matrix implicit.

    The transmission Rayleigh damping is positive semidefinite but can be
    numerically unstable when evaluated explicitly against a small unloaded
    ``Jl``.  The fast path solves its 2x2 linear system in one step.  Near a
    velocity reversal, Gauss-Seidel substeps retain the existing implicit
    smooth-friction treatment while keeping the coupling damping implicit.
    """
    lhs_m = Jm / dt + Bm + damp_mm
    lhs_l = Jl / dt + Bl + damp_ll
    rhs_m = Jm / dt * omega_m0 + drive_m - fric_m0
    rhs_l = Jl / dt * omega_l0 + drive_l - fric_l0
    det = lhs_m * lhs_l - damp_ml * damp_ml
    if det <= EPS:
        raise ValueError("implicit transmission damping matrix must be positive definite")
    omega_m_fast = (rhs_m * lhs_l - damp_ml * rhs_l) / det
    omega_l_fast = (lhs_m * rhs_l - damp_ml * rhs_m) / det

    event_speed_m = max(2.0 * fm_w_eps, 1e-12)
    event_speed_l = max(2.0 * fl_w_eps, 1e-12)
    if (
        abs(omega_m0) > event_speed_m
        and omega_m0 * omega_m_fast >= 0.0
        and abs(omega_l0) > event_speed_l
        and omega_l0 * omega_l_fast >= 0.0
    ):
        omega_m_fast, omega_l_fast, resolved_side, port_torque = project_unilateral_port(
            omega_m_fast, omega_l_fast, contact_side, port_static_m, port_static_l,
            port_damp_mm, port_damp_ml, port_damp_ll,
            Jm/dt+Bm, Jl/dt+Bl+damp_ll-port_damp_ll)
        return (
            omega_m_fast,
            dt * omega_m_fast,
            fric_m0,
            omega_l_fast,
            dt * omega_l_fast,
            fric_l0,
            resolved_side,
            port_torque,
        )

    n_sub = max(event_substeps, 1)
    h = dt / n_sub
    omega_m = omega_m0
    omega_l = omega_l0
    theta_delta_m = 0.0
    theta_delta_l = 0.0
    fric_time_m = 0.0
    fric_time_l = 0.0
    for _ in range(n_sub):
        omega_m_base = omega_m
        omega_l_base = omega_l
        omega_m_next = omega_m_base
        omega_l_next = omega_l_base
        # A diagonal system is solved in one sweep. In a coupled system
        # only the load velocity feeds the next motor solve; once that input
        # repeats exactly, every remaining sweep would be identical.
        for _ in range(1 if damp_ml == 0.0 else 8):
            previous_l = omega_l_next
            omega_m_next, fric_m = _advance_mech_axis_implicit_smooth_nb(
                omega_m_base,
                h,
                Jm,
                Bm + damp_mm,
                drive_m - damp_ml * omega_l_next,
                fm_Tc,
                fm_Ts,
                fm_ws,
                fm_p,
                fm_w_eps,
                fm_low_boost,
                fm_low_ws,
                fm_low_p,
                fm_low_w_eps,
            )
            omega_l_next, fric_l = _advance_mech_axis_implicit_smooth_nb(
                omega_l_base,
                h,
                Jl,
                Bl + damp_ll,
                drive_l - damp_ml * omega_m_next,
                fl_Tc,
                fl_Ts,
                fl_ws,
                fl_p,
                fl_w_eps,
                fl_low_boost,
                fl_low_ws,
                fl_low_p,
                fl_low_w_eps,
            )
            if omega_l_next == previous_l:
                break
        omega_m_next, omega_l_next, resolved_side, port_torque = project_unilateral_port(
            omega_m_next, omega_l_next, contact_side, port_static_m, port_static_l,
            port_damp_mm, port_damp_ml, port_damp_ll,
            Jm/h+Bm, Jl/h+Bl+damp_ll-port_damp_ll)
        # The unilateral release changes the velocities after the friction
        # solve. Only in that case must the two torques be evaluated again.
        if contact_side != resolved_side:
            fric_m = _stribeck_friction_nb(omega_m_next, fm_Tc, fm_Ts, fm_ws, fm_p, fm_w_eps,
                                           fm_low_boost, fm_low_ws, fm_low_p, fm_low_w_eps)
            fric_l = _stribeck_friction_nb(omega_l_next, fl_Tc, fl_Ts, fl_ws, fl_p, fl_w_eps,
                                           fl_low_boost, fl_low_ws, fl_low_p, fl_low_w_eps)
        theta_delta_m += h * omega_m_next
        theta_delta_l += h * omega_l_next
        fric_time_m += h * fric_m
        fric_time_l += h * fric_l
        omega_m = omega_m_next
        omega_l = omega_l_next

    return (
        omega_m,
        theta_delta_m,
        fric_time_m / dt,
        omega_l,
        theta_delta_l,
        fric_time_l / dt,
        resolved_side,
        port_torque,
    )

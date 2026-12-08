"""Output-side shaft clearance and placement of its two elastic flanks.

The constitutive stage samples geometry on each servo tick. Coupled V4 ports
also publish the two onset branches for event localization by the mechanical
integrator between servo samples.
"""
from numba import njit


@njit(cache=True, inline='always')
def recontact_data(twist, half_gap, backbone_scale, k_pos, k_neg, h1_pos, h1_neg, previous_side):
    """Output-referred gap geometry, PWL first branches, and the last accepted side."""
    return (twist, half_gap, backbone_scale*k_pos, backbone_scale*k_neg, h1_pos, h1_neg, previous_side)


@njit(cache=True, inline='always')
def backlash_deflection(delta, rate, half_gap):
    if delta > half_gap:
        return delta-half_gap, rate, half_gap, 0.0, 1.0
    if delta < -half_gap:
        return delta+half_gap, rate, -half_gap, 0.0, -1.0
    return 0.0, 0.0, delta, rate, 0.0


@njit(cache=True, inline='always')
def project_unilateral_port(vm, vl, side, static_m, static_l,
                            cmm, cml, cll, free_mm, free_ll):
    """Release a tensile contact by the closed-form free-velocity correction.

    Friction and elastic drives are frozen for the existing velocity substep.
    free_mm/free_ll include inertia and local/fixture damping, so the released
    solution keeps those forces while removing every cross-port contribution.
    """
    if side == 2.0 or side == 0.0:
        return vm, vl, side, 0.0
    torque_l = static_l-cml*vm-cll*vl
    if side*torque_l <= 0.0:
        torque_m = static_m+cmm*vm+cml*vl
        return vm+torque_m/free_mm, vl-torque_l/free_ll, 0.0, 0.0
    return vm, vl, side, torque_l

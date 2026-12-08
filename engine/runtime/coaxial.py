"""Single coaxial module. Solve Newton's condensed shaft inertia and the
incremental flexspline mode together at each mechanical substep. Angles and
friction use housing-relative coordinates. Work channels integrate over one
servo tick; the motor-port torque resists the rotor, the load-port torque drives
the hub. Free housing operation is torque-free about the common axis.
"""
import numpy as np
from numba import njit

from .coupled_mechanics import _advance_mechanics, _modal_row, _NO_FLEX, _NO_STIFFNESS
from .friction import _advance_mech_axis_implicit_smooth_nb, _friction_value_slope


COAX_FIELDS = (
    "coax_port_m", "coax_port_l", "coax_friction_m", "coax_friction_l",
    "coax_drive_work_J", "coax_external_work_J", "coax_friction_loss_J",
    "coax_mesh_loss_J", "coax_modal_loss_J", "coax_empirical_work_J",
    "coax_elastic_work_J", "coax_integration_loss_J", "coax_port_work_J",
    "coax_modal_kinetic_J", "coax_modal_spring_J", "coax_mesh_modal_impulse",
)


def pack_coaxial(parameters):
    """Use fixed housing by default; optional Newton reduction has the same shaft coordinates."""
    solver = getattr(parameters.sim, "mechanics_solver", "coaxial")
    if solver == "legacy":
        return np.zeros(4)
    if solver != "coaxial":
        raise ValueError("sim.mechanics_solver must be coaxial or legacy")
    mass = getattr(parameters, "coaxial_mass_matrix", None)
    if mass is None:
        mass = np.diag([parameters.phys.Jm, parameters.phys.Jl])
    mass = np.asarray(mass, dtype=float)
    if mass.shape != (2, 2) or not np.all(np.isfinite(mass)) or not np.allclose(mass, mass.T, atol=1e-12, rtol=1e-8):
        raise ValueError("coaxial_mass_matrix must be a finite symmetric 2x2 matrix")
    np.linalg.cholesky(mass)
    if mass[0, 1] != 0. and getattr(getattr(parameters, "trend", None), "fixture_inertia", 0.0):
        raise ValueError("elastic bench fixture requires fixed housing")
    if mass[0, 1] != 0.0 and parameters.phys.TauG != 0.0:
        raise ValueError("free coaxial housing requires zero external gravity torque")
    if parameters.order2_flex_series.enable and not parameters.order2_flex_series.incremental_about_quasistatic:
        raise ValueError("enabled coaxial series flexspline must use the incremental formulation")
    if getattr(getattr(parameters, "order2_flex_mode", None), "enable", False):
        raise ValueError("coaxial mechanics supports the single series flexspline mode")
    return np.array([1., mass[0, 0], mass[0, 1], mass[1, 1]])


@njit(cache=True, nogil=True)
def _friction(omega, f, slope):
    return _friction_value_slope(omega, f[0], f[1], f[2], f[3], f[4],
                                 f[5], f[6], f[7], f[8], slope)


@njit(cache=True, nogil=True, inline="always")
def _bracketed_shaft(linear, rhs, f):
    return _advance_mech_axis_implicit_smooth_nb(
        0., 1., linear, 0., rhs, f[0], f[1], f[2], f[3], f[4], f[5], f[6], f[7], f[8])


@njit(cache=True, nogil=True)
def _shaft_velocities(mm, ml, ll, rhs_m, rhs_l, vm, vl, fm, fl):
    """Damped Newton on the two exact coupled Stribeck residuals."""
    scale = 1.0 + max(abs(rhs_m), abs(rhs_l))
    for iteration in range(48):
        tm, sm = _friction(vm, fm, True)
        tl, sl = _friction(vl, fl, True)
        rm = mm*vm + ml*vl + tm - rhs_m
        rl = ml*vm + ll*vl + tl - rhs_l
        residual = max(abs(rm), abs(rl))
        if residual <= 2e-12*scale:
            return vm, vl, tm, tl
        # The positive linear part gives a descent fallback if Stribeck's
        # declining branch makes the nonlinear tangent indefinite.
        a, d = mm + sm, ll + sl
        det = a*d - ml*ml
        if a <= 0.0 or d <= 0.0 or det <= 0.0:
            a, d, det = mm, ll, mm*ll-ml*ml
        dm = (-d*rm + ml*rl)/det
        dl = (ml*rm - a*rl)/det
        step = 1.0
        for backtrack in range(22):
            trial_m, trial_l = vm + step*dm, vl + step*dl
            trial_fm, _ = _friction(trial_m, fm, False)
            trial_fl, _ = _friction(trial_l, fl, False)
            nm = mm*trial_m + ml*trial_l + trial_fm - rhs_m
            nl = ml*trial_m + ll*trial_l + trial_fl - rhs_l
            if max(abs(nm), abs(nl)) < residual:
                break
            step *= 0.5
        if max(abs(nm), abs(nl)) >= residual:
            break
        vm, vl = trial_m, trial_l
    # A nonmonotone Stribeck branch can have a stationary, nonzero residual.
    # Pick admissible scalar roots with the existing bracketed shaft solver,
    # retaining the other axis in each right-hand side, and verify both laws.
    for _ in range(80):
        vm, tm = _bracketed_shaft(mm, rhs_m-ml*vl, fm)
        vl, tl = _bracketed_shaft(ll, rhs_l-ml*vm, fl)
        if max(abs(mm*vm + ml*vl + tm - rhs_m), abs(ml*vm + ll*vl + tl - rhs_l)) <= 2e-10*scale:
            return vm, vl, tm, tl
    raise ValueError("coaxial friction solve did not converge")


@njit(cache=True, nogil=True)
def advance_coaxial(vm, vl, z, vz, dt, substeps, mass, bm, bl, fm, fl,
                    em, applied, o16, static_m, static_l, elastic_m, elastic_l,
                    spring, hms, modal_source, modal_qs, jz, kz, bz,
                    mesh_c, bulk_c, am, al, ratio, side, work, contact=None, events=None, fixture=None):
    """Advance the two shaft coordinates and the incremental flexspline.

    Positive clearance with geometry uses the common event-resolved solver.
    Bilateral loading and fixed port laws use the two-shaft elimination below.
    """
    _, m, cross, l = mass
    if jz == 0.0:
        z, vz = 0.0, 0.0
    if contact is not None:
        # A one-joint mass matrix and the full arm use the same unilateral
        # contact solve. The shaft resisting load occupies the output bias.
        ports = np.empty((1, 55))
        p = ports[0]
        p[:6] = (vm, vl, z, vz, bm, bl)
        p[6:15] = fm
        p[15:24] = fl
        p[24:35] = (em, applied, o16, static_m, static_l, elastic_m, elastic_l,
                    spring, hms, modal_source, modal_qs)
        p[35:44] = (jz, kz, bz, mesh_c, bulk_c, am, al, ratio, side)
        p[48:55] = contact
        end = np.empty((1, 10))
        w = np.empty((1, work.size))
        if fixture is not None and fixture[2] > 0.:
            # y = q_fixture - q_hub. Gravity on the payload acts on both
            # generalized coordinates. The y spring and damper are internal.
            jf, kf, cf = fixture[2], fixture[3], fixture[4]
            extended_mass = np.empty((3, 3))
            extended_mass[0, 0], extended_mass[0, 1], extended_mass[0, 2] = m, cross, 0.
            extended_mass[1, 0], extended_mass[1, 1], extended_mass[1, 2] = cross, l+jf, jf
            extended_mass[2, 0], extended_mass[2, 1], extended_mass[2, 2] = 0., jf, jf
            extended_bias = np.empty(3)
            extended_bias[0], extended_bias[1], extended_bias[2] = 0., applied, fixture[5]
            k_mat = np.empty((1, 1))
            k_mat[0, 0] = kf
            _advance_mechanics(ports, extended_mass, extended_bias, dt, substeps, end, w, None,
                               fixture[0:1], fixture[1:2], k_mat, None, events, cf/kf)
        else:
            inertia = np.empty((2, 2))
            inertia[0, 0], inertia[0, 1] = m, cross
            inertia[1, 0], inertia[1, 1] = cross, l
            bias = np.empty(2)
            bias[0], bias[1] = 0., applied
            _advance_mechanics(ports, inertia, bias, dt, substeps, end, w,
                               None, _NO_FLEX.copy(), _NO_FLEX.copy(), _NO_STIFFNESS.copy(), None, events, 0.0)
        for i in range(work.size):
            work[i] = w[0, i]
        e = end[0]
        return (e[0], e[1], e[2], e[3], e[4], e[5], e[6], e[7], e[8], e[9])
    work[:] = 0.0
    delta_m = delta_l = 0.0
    nonlinear_m = nonlinear_l = 0.0
    h = dt / substeps
    for _ in range(substeps):
        for candidate in range(2):
            engaged = side != 0.0
            c = mesh_c if engaged else 0.0
            bulk = bulk_c if engaged else 0.0
            pm0 = static_m if engaged else 0.0
            pl0 = static_l if engaged else 0.0
            # The quasi-static force was subtracted when defining z as the
            # incremental flexspline coordinate. Account for its work explicitly.
            modal_port = spring + hms - modal_qs if engaged else 0.0
            modal_excitation = modal_source if engaged else 0.0
            rz, zz, mz, lz = _modal_row(jz, kz, bz, c, am, al, z, vz,
                                         modal_port + modal_excitation, h)
            mm = m/h + bm + c*am*am + bulk/(ratio*ratio)
            ml = cross/h + c*am*al - bulk/ratio
            ll = l/h + bl + c*al*al + bulk
            rm = (m*vm+cross*vl)/h + em - pm0
            rl = (cross*vm+l*vl)/h + pl0 - applied + o16
            # Eliminate the modal row exactly; recover its velocity below.
            next_m, next_l, tfm, tfl = _shaft_velocities(
                mm-mz*mz/zz, ml-mz*lz/zz, ll-lz*lz/zz,
                rm-mz*rz/zz, rl-lz*rz/zz, vm, vl, fm, fl)
            next_z = (rz - mz*next_m - lz*next_l)/zz
            mesh_rate = am*next_m + al*next_l - next_z
            bulk_rate = next_m/ratio-next_l
            pm = pm0 + c*am*mesh_rate + bulk*bulk_rate/ratio
            pl = pl0 - c*al*mesh_rate + bulk*bulk_rate
            if side == 2.0 or side == 0.0 or side*pl > 0.0:
                break
            side = 0.0
        z += h*next_z
        dm, dl, dz = next_m-vm, next_l-vl, next_z-vz
        delta_m += h*next_m
        delta_l += h*next_l
        nonlinear_m += h*tfm
        nonlinear_l += h*tfl
        fr_m, fr_l = tfm+bm*next_m, tfl+bl*next_l
        work[0] += h*pm
        work[1] += h*pl
        work[2] += h*fr_m
        work[3] += h*fr_l
        work[4] += h*em*next_m
        work[5] -= h*applied*next_l
        work[6] += h*(fr_m*next_m+fr_l*next_l)
        work[7] += h*(c*mesh_rate**2+bulk*bulk_rate**2)
        work[8] += h*bz*next_z**2
        elastic_power = -kz*z*next_z
        empirical_power = o16*next_l
        if engaged:
            elastic_power += -elastic_m*next_m + elastic_l*next_l + spring*next_z
            empirical_power += ((elastic_m-pm0)*next_m + (pl0-elastic_l)*next_l
                                + (hms-modal_qs+modal_excitation)*next_z)
        work[9] += h*empirical_power
        work[10] += h*elastic_power
        work[11] += 0.5*(m*dm*dm+2*cross*dm*dl+l*dl*dl+jz*dz*dz)
        work[12] += h*(-pm*next_m+pl*next_l)
        work[15] += h*c*mesh_rate
        vm, vl, vz = next_m, next_l, next_z
    for i in range(4):
        work[i] /= dt
    work[13] = 0.5*jz*vz*vz
    work[14] = 0.5*kz*z*z
    return (vm, delta_m, nonlinear_m/dt, vl, delta_l, nonlinear_l/dt,
            side, pl, z, vz)

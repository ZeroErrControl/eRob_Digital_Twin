"""Common implicit shaft, flexspline and optional structural step for all six V4 modules.

The 12 shaft coordinates are housing-relative motor angles followed by
housing-relative flange angles. Newton supplies their spatial inertia and
bias, including any trailing structural coordinates. Positive-clearance gear
ports localize flank crossings inside the common shaft/structure step.
"""
import numpy as np
from numba import njit

from .friction import _friction_value_slope


@njit(cache=True, inline="always")
def _modal_row(inertance, stiffness, damping, mesh_damping, motor_ratio, load_ratio,
               displacement, velocity, force, step):
    """Return the modal row for implicit elimination. Zero inertance locks the absent mode."""
    if inertance == 0.0:
        return 0.0, 1.0, 0.0, 0.0
    rhs = inertance/step*velocity + force - stiffness*displacement
    diagonal = inertance/step + damping + stiffness*step + mesh_damping
    return rhs, diagonal, -mesh_damping*motor_ratio, -mesh_damping*load_ratio


@njit(cache=True, nogil=True)
def _smooth_friction(velocity, ports, axis, column, with_slope):
    p = ports[axis]
    torque, slope = _friction_value_slope(
        velocity, p[column], p[column+1], p[column+2], p[column+3],
        p[column+4], p[column+5], p[column+6], p[column+7], p[column+8], with_slope)
    if column==15 and len(p)>=60 and p[56]>0.:
        drag, tangent=_presliding_torque(velocity,p[56],p[57],p[58],p[59])
        torque+=drag
        if with_slope:slope+=tangent
    return torque,slope


@njit(cache=True,inline='always')
def _presliding_torque(v,capacity,travel,previous,h):
    """Implicit first-order Dahl friction. The internal torque can remain nonzero at rest."""
    ratio=h/travel
    den=1.+ratio*abs(v)
    torque=(previous+capacity*ratio*v)/den
    tangent=ratio*(capacity-np.sign(v)*previous)/(den*den)
    return torque,tangent


@njit(cache=True, nogil=True)
def _residual(matrix, rhs, initial, increment, ports, residual, slope, torque, with_slope):
    n = ports.shape[0]
    peak = 0.0
    for i in range(2*n):
        axis, offset = (i, 6) if i < n else (i-n, 15)
        friction, derivative = _smooth_friction(initial[i]+increment[i], ports, axis, offset, with_slope)
        value = friction-rhs[i]
        for j in range(2*n):
            value += matrix[i, j]*increment[j]
        torque[i], slope[i], residual[i] = friction, derivative, value
        peak = max(peak, abs(value))
    return peak


@njit(cache=True, nogil=True)
def _newton_direction(matrix, slope, residual, factor, step, with_slope):
    """Small SPD factorization; the constant linear operator is the fallback tangent."""
    n = len(residual)
    for i in range(n):
        for j in range(i+1):
            value = matrix[i, j]
            for k in range(j):
                value -= factor[i, k]*factor[j, k]
            if i == j:
                value += slope[i] if with_slope else 0.
                if value <= 0.:
                    return False
                factor[i, j] = np.sqrt(value)
            else:
                factor[i, j] = value/factor[j, j]
        value = -residual[i]
        for k in range(i):
            value -= factor[i, k]*step[k]
        step[i] = value/factor[i, i]
    for i in range(n-1, -1, -1):
        value = step[i]
        for k in range(i+1, n):
            value -= factor[k, i]*step[k]
        step[i] = value/factor[i, i]
    return True


@njit(cache=True, nogil=True)
def _matvec(A, x):
    """Pure-Numba small matrix-vector product (avoids BLAS/shape-context compile overhead)."""
    m = A.shape[0]
    n = A.shape[1]
    out = np.empty(m)
    for i in range(m):
        s = 0.0
        for j in range(n):
            s += A[i, j] * x[j]
        out[i] = s
    return out


@njit(cache=True, nogil=True)
def _matmul_sub_inplace(C, A, B):
    """Pure-Numba C -= A @ B for small dense matrices."""
    m = A.shape[0]
    k_dim = A.shape[1]
    n = B.shape[1]
    for i in range(m):
        for j in range(n):
            s = 0.0
            for k in range(k_dim):
                s += A[i, k] * B[k, j]
            C[i, j] -= s


@njit(cache=True, nogil=True)
def _solve_dense_2d(A, B):
    """Pure-Numba dense linear solve A X = B (Gaussian elimination with partial pivoting)."""
    n = A.shape[0]
    m = B.shape[1]
    M = A.copy()
    X = B.copy()
    for k in range(n):
        piv = k
        best = abs(M[k, k])
        for i in range(k + 1, n):
            v = abs(M[i, k])
            if v > best:
                best = v
                piv = i
        if best == 0.0:
            raise ValueError("Singular matrix in coupled mechanics solve")
        if piv != k:
            for j in range(k, n):
                tmp = M[k, j]
                M[k, j] = M[piv, j]
                M[piv, j] = tmp
            for j in range(m):
                tmp = X[k, j]
                X[k, j] = X[piv, j]
                X[piv, j] = tmp
        inv_diag = 1.0 / M[k, k]
        for i in range(k + 1, n):
            fac = M[i, k] * inv_diag
            if fac != 0.0:
                for j in range(k + 1, n):
                    M[i, j] -= fac * M[k, j]
                for j in range(m):
                    X[i, j] -= fac * X[k, j]
    for i in range(n - 1, -1, -1):
        inv_diag = 1.0 / M[i, i]
        for j in range(m):
            s = X[i, j]
            for k in range(i + 1, n):
                s -= M[i, k] * X[k, j]
            X[i, j] = s * inv_diag
    return X


@njit(cache=True, nogil=True)
def _bracketed_direction(matrix, initial, increment, ports, residual, slope, friction, tolerance):
    """Solve the dominant friction coordinate across a Stribeck fold.

    Keep the other rows' nonnegative friction tangents and eliminate them.
    For the selected shaft this leaves k*(v-v_free)+f(v)=0. The envelope of
    the actual friction curve bounds a root; bisection also works where its
    tangent changes sign. Back-substitution transmits the impulse to every
    shaft. The caller then checks the full nonlinear residual.
    """
    axis = np.argmax(np.abs(residual))
    n_tot = len(initial)
    tangent = matrix.copy()
    for j in range(n_tot):
        if j != axis:
            tangent[j, j] += max(slope[j], 0.)
    rhs2 = np.zeros((n_tot, 2))
    rhs2[axis, 0] = 1.0
    for j in range(n_tot):
        rhs2[j, 1] = -residual[j]
    sol2 = _solve_dense_2d(tangent, rhs2)
    mobility = sol2[:, 0]
    linear_step = sol2[:, 1]
    k = 1./mobility[axis]
    velocity = initial[axis]+increment[axis]
    free = velocity+linear_step[axis]+friction[axis]/k
    n = ports.shape[0]
    row, col = (axis, 6) if axis < n else (axis-n, 15)
    p = ports[row]
    envelope = max(abs(p[col]), abs(p[col+1])) + abs(p[col+5])
    if col==15 and len(p)>=60:envelope+=p[56]
    lo, hi = free-envelope/k, free+envelope/k
    trial = min(hi, max(lo, velocity))
    for j in range(80):
        value, derivative = _smooth_friction(trial, ports, row, col, True)
        error = k*(trial-free)+value
        if abs(error) <= tolerance:
            break
        if error > 0.:
            hi = trial
        else:
            lo = trial
        if k+derivative > 0.:
            candidate = trial-error/(k+derivative)
            if lo < candidate < hi:
                trial = candidate
                continue
        trial = .5*(lo+hi)
    # The scalar residual equals zero by construction to the requested tolerance.
    return linear_step + mobility*((trial-velocity-linear_step[axis])*k)


@njit(cache=True, nogil=True)
def _solve_shafts(matrix, rhs, initial, ports):
    size = len(rhs)
    increment = np.zeros(size)
    residual = np.empty(size)
    slope = np.empty(size)
    torque = np.empty(size)
    factor = np.empty_like(matrix)
    step = np.empty(size)
    trial = np.empty(size)
    tolerance = 2.e-12*(1. + np.max(np.abs(rhs)))
    peak = _residual(matrix, rhs, initial, increment, ports, residual, slope, torque, True)
    for iteration in range(48):
        if peak <= tolerance:
            return initial+increment, torque
        if not _newton_direction(matrix, slope, residual, factor, step, True):
            if not _newton_direction(matrix, slope, residual, factor, step, False):
                raise ValueError("Shaft mass/damping operator must be positive definite")
        scale = 1.
        for backtrack in range(24):
            for i in range(size):
                trial[i] = increment[i]+scale*step[i]
            trial_peak = _residual(matrix, rhs, initial, trial, ports, residual, slope, torque, True)
            if trial_peak < peak:
                break
            scale *= .5
        if trial_peak < peak:
            increment, trial = trial, increment
            peak = trial_peak
        else:
            # Neither a descending step nor a root is reachable along this
            # local direction at the fold; solve across it with the full curve.
            _residual(matrix, rhs, initial, increment, ports, residual, slope, torque, True)
            increment += _bracketed_direction(matrix, initial, increment, ports, residual, slope, torque, tolerance)
            peak = _residual(matrix, rhs, initial, increment, ports, residual, slope, torque, True)
    raise ValueError("Coupled shaft friction solve failed to converge")


_NO_FLEX = np.empty(0)
_NO_STIFFNESS = np.empty((0, 0))


def advance_arm_mechanics(ports, mass, bias, dt, substeps, end, work, substep_ports=None,
                          flex_q=None, flex_v=None, flex_K=None, flex_force=None,
                          contact_events=None):
    """Advance one control tick, retaining the starting M and rigid-body bias.

    ports[:, :44]: vm,vl,z,vz,Bm,Bl, motor/load friction (9 each), em,applied,
    o16,static_m,static_l,elastic_m,elastic_l,spring,hms,modal_source,modal_qs,
    jz,kz,bz,mesh_c,bulk_c,am,al,ratio,side. Additional columns are diagnostics.
    The 'applied' scalar helps build the constitutive law upstream. The bias
    supplied here already includes all mechanical loads, including gravity.
    The full spatial mass has order [m1..mn,l1..ln,structural DOFs]. Flexspline
    modes and the structural block are eliminated at the same implicit endpoint.
    flex_q, flex_v are integrated in place, and flex_K is the symmetric bending/
    twisting stiffness in those coordinates. Material damping is set to zero.
    flex_force receives the signed control-tick mean of -K q at the endpoints.

    end columns match advance_coaxial: vm,dtheta_m,fric_m,vl,dtheta_l,fric_l,
    side,terminal_output_torque,z,vz. Work uses COAX_FIELDS; column 5 contains
    minus rigid-body bias work, including Coriolis. Column 11 sums to the BE
    integration loss of the shaft/modal rows. With structural coordinates,
    material strain energy and structural-row kinetic work are separate.
    Optional contact_events columns hold load-bearing closures, start of the
    first accepted compressive segment (seconds from tick start), and end of
    the segment giving the largest absolute terminal output torque (seconds).
    """
    if flex_q is None:
        flex_q, flex_v, flex_K = _NO_FLEX.copy(), _NO_FLEX.copy(), _NO_STIFFNESS.copy()
    if len(bias) != 2*len(ports)+len(flex_q):
        raise ValueError("Structural mass coordinates require displacement, velocity and stiffness")
    _advance_mechanics(ports, mass, bias, dt, substeps, end, work, substep_ports,
                       flex_q, flex_v, flex_K, flex_force, contact_events, 0.0)


def relaxation_coefficients(tau_s, stiffness_nm_rad, period_s):
    """Exact exponential stress relaxation for a linearly changing shaft twist."""
    if tau_s < 0.0 or stiffness_nm_rad < 0.0:
        raise ValueError("Relaxation time constant and stiffness must be nonnegative")
    if tau_s == 0.0 or stiffness_nm_rad == 0.0:
        return 0.0, 0.0
    ticks = tau_s / period_s
    return np.exp(-1. / ticks), stiffness_nm_rad * ticks * -np.expm1(-1. / ticks)


@njit(cache=True)
def stress_torque(twist, previous_twist, torque, decay, gain):
    """Advance output-referred stress torque at a servo boundary."""
    if np.isfinite(previous_twist):
        return decay * torque + gain * (twist - previous_twist)
    return torque


@njit(cache=True)
def apply_transmission_memory(bias, motor_angle, load_angle, memory):
    """Advance relaxing stress once per servo tick and apply equal output-referred reactions."""
    for j in range(len(memory)):
        ratio, decay, gain, previous_twist, torque = memory[j]
        if ratio == 0.:
            continue
        twist = motor_angle[j] / ratio - load_angle[j]
        torque = stress_torque(twist, previous_twist, torque, decay, gain)
        memory[j, 3] = twist
        memory[j, 4] = torque
        bias[j] += torque / ratio
        bias[len(memory) + j] -= torque


@njit(cache=True, nogil=True)
def _condense(mass, bias, shafts, flex_q, flex_K, h, damping_time):
    inv_h = 1.0 / h
    inertia_rate = np.empty((shafts, shafts))
    for i in range(shafts):
        for j in range(shafts):
            inertia_rate[i, j] = mass[i, j] * inv_h
    flex_count = len(bias)-shafts
    if flex_count:
        # B_ff Δv_f + B_fs Δv_s = -b_f - K(q_f + h v_f).
        # B_ff = M_ff/h + h K is constant over a control tick, including
        # contact retries. Eliminate using B_ff, which also supports massless
        # elastic coordinates in the spatial model.
        coupling = np.empty((shafts, flex_count))
        for i in range(shafts):
            for j in range(flex_count):
                coupling[i, j] = mass[i, shafts+j] * inv_h
        # Generalized structural damping = damping_time * flex_K.
        structural = np.empty((flex_count, flex_count))
        hd = h + damping_time
        for i in range(flex_count):
            for j in range(flex_count):
                structural[i, j] = mass[shafts+i, shafts+j] * inv_h + hd * flex_K[i, j]
        columns = np.empty((flex_count, shafts+flex_count+1))
        for i in range(flex_count):
            for j in range(shafts):
                columns[i, j] = coupling[j, i]
            for j in range(flex_count):
                columns[i, shafts+j] = flex_K[i, j]
            columns[i, shafts+flex_count] = bias[shafts+i]
        solved = _solve_dense_2d(structural, columns)
        velocity_transfer = np.empty((flex_count, shafts))
        displacement_transfer = np.empty((flex_count, flex_count))
        bias_transfer = np.empty(flex_count)
        for i in range(flex_count):
            for j in range(shafts):
                velocity_transfer[i, j] = solved[i, j]
            for j in range(flex_count):
                displacement_transfer[i, j] = solved[i, shafts+j]
            bias_transfer[i] = solved[i, shafts+flex_count]
        _matmul_sub_inplace(inertia_rate, coupling, velocity_transfer)
    else:
        coupling, velocity_transfer, displacement_transfer = flex_K, flex_K, flex_K
        bias_transfer = flex_q
    return inertia_rate, coupling, velocity_transfer, displacement_transfer, bias_transfer


@njit(cache=True, inline="always")
def _flank(x, g, rate):
    """Region immediately ahead of the start, with a roundoff-sized boundary tolerance."""
    eps = 2e-14
    if x > g+eps or (x >= g-eps and rate > 0.):
        return 1.
    if x < -g-eps or (x <= -g+eps and rate < 0.):
        return -1.
    return 0.


@njit(cache=True, nogil=True)
def _advance_mechanics(ports, mass, bias, dt, substeps, end, work, substep_ports,
                       flex_q, flex_v, flex_K, flex_force, contact_events=None, damping_time=0.):
    standard = _condense(mass, bias, 2*len(ports), flex_q, flex_K, dt/substeps, damping_time)
    _advance_condensed(ports, mass, bias, dt, substeps, end, work, substep_ports, flex_q,
                       flex_v, flex_K, flex_force, contact_events, damping_time, standard)


@njit(cache=True, nogil=True)
def _advance_condensed(ports, mass, bias, dt, substeps, end, work, substep_ports,
                       flex_q, flex_v, flex_K, flex_force, contact_events, damping_time, standard):
    """Use the factored structural equations for this mass, bias and base step."""
    n = ports.shape[0]
    base_h = dt/substeps
    shafts = 2*n
    flex_count = len(flex_q)
    if flex_force is not None:
        flex_force[:] = 0.
    velocity = np.concatenate((ports[:, 0], ports[:, 1]))
    # Optional ideal rotor brakes. Keep flange, transmission and structural
    # coordinates free; core ports 60/61 hold brake state and mean reaction.
    brakes = ports.shape[1] >= 62
    locked_rows = np.empty((n if brakes else 0, shafts))
    locked_rhs = np.empty(n if brakes else 0)
    if brakes:
        ports[:, 61] = 0.
    z, vz = ports[:, 2].copy(), ports[:, 3].copy()
    for i in range(ports.shape[0]):
        if ports[i, 35] == 0.0:
            z[i], vz[i] = 0.0, 0.0
    sides = ports[:, 43].copy()
    dynamic = np.zeros(n, dtype=np.bool_)
    x = np.zeros(n)
    last_side = sides.copy()
    if ports.shape[1] >= 54:
        for i in range(n):
            dynamic[i] = ports[i, 49] > 0.
            x[i] = ports[i, 48]
            if dynamic[i] and ports.shape[1] >= 55:
                last_side[i] = ports[i, 54]
    region = np.empty(n)
    boundary_rate = np.full(n, np.nan)
    anchor_side = last_side.copy()
    recruitment = np.ones(n)
    material = np.ones(n)
    bone = np.zeros(n)
    peak_tick = np.zeros(n)
    if contact_events is not None:
        contact_events[:] = 0.
        contact_events[:, 1:] = np.nan
    rhs = np.empty(2*n)
    matrix = np.empty((shafts, shafts))
    mode_rhs, mode_diag = np.empty(n), np.empty(n)
    mode_m, mode_l = np.empty(n), np.empty(n)
    local_mesh_rate, local_bulk_rate, local_kin_rate = np.empty(n), np.empty(n), np.empty(n)
    pm, pl, next_vz = np.empty(n), np.empty(n), np.empty(n)
    work[:] = 0.
    end[:] = 0.
    sub = 0
    elapsed = 0.
    remaining = base_h
    h = remaining
    low, high = 0., remaining
    target_axis = -1
    target_boundary = 0.
    if substep_ports is not None:
        substep_ports[:] = 0.
    while sub < substeps:
        if ports.shape[1]>=60:ports[:,59]=h
        if h == base_h:
            inertia_rate, coupling, velocity_transfer, displacement_transfer, bias_transfer = standard
        else:
            inertia_rate, coupling, velocity_transfer, displacement_transfer, bias_transfer = _condense(
                mass, bias, shafts, flex_q, flex_K, h, damping_time)
        for i in range(n):
            if dynamic[i]:
                p = ports[i]
                rate = p[40]*velocity[i] + p[41]*velocity[n+i]
                if np.isfinite(boundary_rate[i]):
                    rate = boundary_rate[i]
                side = _flank(x[i], p[49], rate)
                region[i] = side
                sides[i] = side
                recruitment[i], material[i], bone[i] = 0., 0., 0.
                if side != 0.:
                    k = p[50] if side > 0. else p[51]
                    depth = p[52] if side > 0. else p[53]
                    # Lag only the recruitment coefficient in the dashpot:
                    # the shaft speeds, spine spring and internal mode are implicit.
                    w = min(1., max(0., side*(x[i]+h*rate)-p[49])/depth)
                    recruitment[i] = w
                    material[i] = w if side == p[43] and side == anchor_side[i] else 0.
                    bone[i] = (1.-material[i])*k
        free_flex, shaft_reaction = bias_transfer, bias_transfer
        if flex_count:
            free_flex = -bias_transfer - _matvec(displacement_transfer, flex_q+(h+damping_time)*flex_v)
            shaft_reaction = _matvec(coupling, free_flex)
        # Re-solve the full system for the most tensile closed port before
        # releasing another one. No velocity or history is committed in trials.
        for attempt in range(n+1):
            matrix[:] = inertia_rate
            for i in range(n):
                p = ports[i]
                j = i+n
                engaged = sides[i] != 0.
                c = recruitment[i]*p[38] if engaged else 0.
                bulk = recruitment[i]*p[39] if engaged else 0.
                spring_k = bone[i] if engaged else 0.
                c_implicit = c + spring_k*h
                spring_start = spring_k*(x[i]-sides[i]*p[49]) if dynamic[i] else 0.
                modal_force = material[i]*(p[31]+p[32]+p[33]-p[34]) if engaged else 0.
                am, al, ratio = p[40], p[41], p[42]
                rz, zz, mz, lz = _modal_row(p[35], p[36], p[37], c, am, al,
                                            z[i], vz[i], modal_force, h)
                mode_rhs[i], mode_diag[i], mode_m[i], mode_l[i] = rz, zz, mz, lz
                # Schur complement of the independent modal equation.
                dmm = p[4]+c_implicit*am*am+bulk/(ratio*ratio)-mz*mz/zz
                dml = c_implicit*am*al-bulk/ratio-mz*lz/zz
                dll = p[5]+c_implicit*al*al+bulk-lz*lz/zz
                matrix[i, i] += dmm
                matrix[i, j] += dml
                matrix[j, i] += dml
                matrix[j, j] += dll
                em = p[24] - (material[i]*p[27]+spring_start*am if engaged else 0.)
                flange = p[26] + (material[i]*p[28]-spring_start*al if engaged else 0.)
                # Form equations in increments to avoid subtracting two large
                # inertial holding torques when shafts already move quickly.
                rhs[i] = em-bias[i]-mz*rz/zz-dmm*velocity[i]-dml*velocity[j]
                rhs[j] = flange-bias[j]-lz*rz/zz-dml*velocity[i]-dll*velocity[j]
            if flex_count:
                rhs -= shaft_reaction
            if brakes:
                for i in range(n):
                    if ports[i,60] > 0.:
                        locked_rows[i] = matrix[i]
                        locked_rhs[i] = rhs[i]
                for i in range(n):
                    if ports[i,60] > 0.:
                        # At closure, enforce Δv_m = -v_m. Apply the reaction
                        # by eliminating the coordinate from every free row.
                        rhs += matrix[:,i]*velocity[i]
                        matrix[:,i] = 0.
                        matrix[i,:] = 0.
                        matrix[i,i] = 1.
                        rhs[i] = -velocity[i]
            next_v, nonlinear = _solve_shafts(matrix, rhs, velocity, ports)
            release, worst = -1, 0.
            for i in range(n):
                p = ports[i]
                vm, vl = next_v[i], next_v[i+n]
                next_vz[i] = (mode_rhs[i]-mode_m[i]*vm-mode_l[i]*vl)/mode_diag[i]
                kin_rate = p[40]*vm + p[41]*vl
                rate = kin_rate - next_vz[i]
                bulk_rate = vm/p[42]-vl
                local_mesh_rate[i], local_bulk_rate[i], local_kin_rate[i] = rate, bulk_rate, kin_rate
                if sides[i] == 0.:
                    pm[i], pl[i] = 0., 0.
                else:
                    spring_end = bone[i]*(x[i]+h*kin_rate-sides[i]*p[49]) if dynamic[i] else 0.
                    pm[i] = (material[i]*p[27] + spring_end*p[40] +
                             recruitment[i]*(p[38]*p[40]*rate+p[39]*bulk_rate/p[42]))
                    pl[i] = (material[i]*p[28] - spring_end*p[41] +
                             recruitment[i]*(-p[38]*p[41]*rate+p[39]*bulk_rate))
                    signed_force = sides[i]*pl[i]
                    if sides[i] != 2. and signed_force <= worst:
                        worst, release = signed_force, i
            if release == -1:
                break
            sides[release] = 0.

        # Locate the first boundary reached by ANY axis under the coupled
        # backward-Euler free/closed solve. Retry it on a shorter interval
        # before committing positions, nonlinear states, work or impulses.
        fraction = 1.
        cross_axis = -1
        cross_boundary = 0.
        retry_boundary = False
        for i in range(n):
            if not dynamic[i]:
                continue
            g = ports[i, 49]
            delta = h*local_kin_rate[i]
            ahead = x[i]+delta
            if (abs(abs(x[i])-g) <= 2e-14 and abs(delta) > 2e-14 and
                    not np.isfinite(boundary_rate[i]) and
                    _flank(x[i], g, local_kin_rate[i]) != region[i]):
                # A shaft initially at rest on the flank may start inward
                # under the applied acceleration during this very interval.
                boundary_rate[i] = local_kin_rate[i]
                retry_boundary = True
            if delta > 0.:
                boundary = -g if region[i] < 0. else g
                crossed = region[i] <= 0. and ahead > boundary
            else:
                boundary = g if region[i] > 0. else -g
                crossed = region[i] >= 0. and ahead < boundary
            if crossed and abs(boundary-x[i]) > 2e-14:
                trial = (boundary-x[i])/delta
                if 0. < trial < fraction:
                    fraction = trial
                    cross_axis = i
                    cross_boundary = boundary
        if retry_boundary:
            continue
        if fraction < 1. and (1.-fraction)*h > 1e-13:
            target_axis, target_boundary = cross_axis, cross_boundary
            high = h
            estimate = h*fraction
            h = estimate if low+1e-14 < estimate < high-1e-14 else .5*(low+high)
            continue
        if target_axis >= 0:
            rate = local_kin_rate[target_axis]
            error = target_boundary-(x[target_axis]+h*rate)
            if abs(error) > 2e-14 and high-h > 1e-13:
                low = h
                estimate = h+error/rate if rate != 0. else high
                h = estimate if low+1e-14 < estimate < high-1e-14 else .5*(low+high)
                continue
        increment = next_v-velocity
        if flex_count:
            delta_flex = free_flex - _matvec(velocity_transfer, increment)
            flex_v[:] += delta_flex
            flex_q[:] += h*flex_v
            if flex_force is not None:
                flex_force[:] -= _matvec(flex_K, flex_q)*(h/dt)
            # In full coordinates M_ss Δv_s + M_sf Δv_f equals the
            # condensed inertia impulse plus the inhomogeneous reaction.
            delta_p = h*(_matvec(inertia_rate, increment) + shaft_reaction)
        else:
            delta_p = _matvec(mass, increment)
        for i in range(n):
            p = ports[i]
            j = i+n
            vm, vl, new_vz = next_v[i], next_v[j], next_vz[i]
            if len(p)>=60 and p[56]>0.:
                p[58]=_presliding_torque(vl,p[56],p[57],p[58],h)[0]
            delta_vz = new_vz-vz[i]
            if dynamic[i]:
                x[i] += h*local_kin_rate[i]
            if substep_ports is not None and abs(pl[i]) > abs(substep_ports[sub, i]):
                substep_ports[sub, i] = pl[i]
            if contact_events is not None:
                if dynamic[i] and sides[i] != 0. and last_side[i] != sides[i]:
                    if contact_events[i, 0] == 0.:
                        contact_events[i, 1] = elapsed
                    contact_events[i, 0] += 1.
                if abs(pl[i]) > peak_tick[i]:
                    peak_tick[i] = abs(pl[i])
                    contact_events[i, 2] = elapsed+h
            if dynamic[i] and sides[i] != anchor_side[i]:
                anchor_side[i] = 0.
            last_side[i] = sides[i]
            z[i] += h*new_vz
            fm, fl = nonlinear[i]+p[4]*vm, nonlinear[j]+p[5]*vl
            if brakes and ports[i,60] > 0.:
                reaction = nonlinear[i]-locked_rhs[i]
                for m in range(shafts):
                    reaction += locked_rows[i,m]*(next_v[m]-velocity[m])
                ports[i,61] += h/dt*reaction
            end[i, 1] += h*vm
            end[i, 4] += h*vl
            end[i, 2] += h*nonlinear[i]
            end[i, 5] += h*nonlinear[j]
            work[i, 0] += h*pm[i]
            work[i, 1] += h*pl[i]
            work[i, 2] += h*fm
            work[i, 3] += h*fl
            work[i, 4] += h*p[24]*vm
            work[i, 5] -= h*(bias[i]*vm+bias[j]*vl)
            work[i, 6] += h*(fm*vm+fl*vl)
            work[i, 8] += h*p[37]*new_vz*new_vz
            elastic = -p[36]*z[i]*new_vz
            empirical = p[26]*vl
            if sides[i] != 0.:
                mesh_rate = local_mesh_rate[i]
                work[i, 7] += h*recruitment[i]*(p[38]*mesh_rate**2+p[39]*local_bulk_rate[i]**2)
                work[i, 15] += h*recruitment[i]*p[38]*mesh_rate
                elastic += material[i]*(-p[29]*vm + p[30]*vl + p[31]*new_vz)
                if dynamic[i]:
                    elastic -= bone[i]*(x[i]-sides[i]*p[49])*local_kin_rate[i]
                empirical += material[i]*((p[29]-p[27])*vm+(p[28]-p[30])*vl+(p[32]+p[33]-p[34])*new_vz)
            work[i, 9] += h*empirical
            work[i, 10] += h*elastic
            work[i, 11] += .5*(increment[i]*delta_p[i]+increment[j]*delta_p[j]+p[35]*delta_vz**2)
            work[i, 12] += h*(-pm[i]*vm+pl[i]*vl)
        velocity[:] = next_v
        vz[:] = next_vz
        elapsed += h
        remaining -= h
        if remaining <= 1.e-17:
            sub += 1
            elapsed = sub*base_h
            remaining = base_h
        low, high, h = 0., remaining, remaining
        target_axis = -1
        boundary_rate[:] = np.nan
    for i in range(n):
        work[i, :4] /= dt
        work[i, 13] = .5*ports[i, 35]*vz[i]**2
        work[i, 14] = .5*ports[i, 36]*z[i]**2
        end[i, 0], end[i, 3] = velocity[i], velocity[i+n]
        end[i, 2] /= dt
        end[i, 5] /= dt
        end[i, 6], end[i, 7], end[i, 8], end[i, 9] = sides[i], pl[i], z[i], vz[i]


# ---------------------------------------------------------------------------
# Zero-allocation, warm-started, SPD-Cholesky accelerated coupled mechanics
# ---------------------------------------------------------------------------

def pack_sparse_stiffness(flex_K):
    """Extract CSR sparsity of structural stiffness flex_K (46/484 nnz for 6-axis arm)."""
    n = flex_K.shape[0]
    starts = [0]
    cols = []
    vals = []
    for i in range(n):
        for j in range(n):
            v = float(flex_K[i, j])
            if v != 0.0:
                cols.append(j)
                vals.append(v)
        starts.append(len(cols))
    return (
        np.array(starts, dtype=np.int32),
        np.array(cols, dtype=np.int32),
        np.array(vals, dtype=np.float64),
    )


def make_compact_coupled_scratch(n_axes: int, flex_count: int):
    """Compact 14-array scratch tuple minimizing Numba unboxing and LLVM SSA register pressure.

    Layout:
      0: sh_buf   (12, shafts)  rows: 0=vel, 1=next_v, 2=inc, 3=warm_inc, 4=res, 5=slope,
                                      6=nl, 7=step, 8=trial, 9=rhs, 10=shaft_rxn, 11=inv_L
      1: ax_buf   (22, n_axes)  rows: 0=z, 1=vz, 2=next_vz, 3=sides, 4=x, 5=last_side,
                                      6=region, 7=bd_rate, 8=anchor, 9=rec, 10=mat, 11=bone,
                                      12=peak_tick, 13=m_rhs, 14=m_diag, 15=m_m, 16=m_l,
                                      17=l_mrate, 18=l_brate, 19=l_krate, 20=pm, 21=pl
      2: fl_buf   (5, fc)       rows: 0=free_flex, 1=flex_tmp, 2=bias_tr, 3=dbias_tr, 4=inv_s
      3: dyn_mask (n_axes,)     bool
      4: mat_pair (2, shafts, shafts)  [0]=matrix, [1]=factor
      5: locked_rows (n_axes, shafts)
      6: locked_rhs  (n_axes,)
      7: std_inertia_rate (shafts, shafts)
      8: std_coupling     (shafts, fc)
      9: std_vel_tr       (fc, shafts)
     10: std_disp_tr      (fc, fc)
     11: chol_f           (fc, fc)
     12: cond_rhs         (fc, shafts + fc + 2)
     13: flags            (2,) int8
    """
    shafts = 2 * n_axes
    fc = max(0, int(flex_count))
    return (
        np.zeros((14, shafts), dtype=np.float64),
        np.zeros((30, n_axes), dtype=np.float64),
        np.zeros((5, fc), dtype=np.float64),
        np.zeros(n_axes, dtype=np.bool_),
        np.zeros((2, shafts, shafts), dtype=np.float64),
        np.zeros((n_axes, shafts), dtype=np.float64),
        np.zeros(n_axes, dtype=np.float64),
        np.zeros((shafts, shafts), dtype=np.float64),
        np.zeros((shafts, fc), dtype=np.float64),
        np.zeros((fc, shafts), dtype=np.float64),
        np.zeros((fc, fc), dtype=np.float64),
        np.zeros((fc, fc), dtype=np.float64),
        np.zeros((fc, shafts + fc + 2), dtype=np.float64),
        np.zeros(2, dtype=np.int8),
        np.zeros((shafts, shafts), dtype=np.float64),
        np.zeros((shafts, fc), dtype=np.float64),
        np.zeros((fc, shafts), dtype=np.float64),
    )


@njit(cache=True, nogil=True, fastmath={"contract"})
def _condense_alt_13(
    mass, bias, shafts, flex_q, flex_v, flex_K, k_starts, k_cols, k_vals, h, damping_time,
    alt_inertia_rate, alt_coupling, alt_vel_tr, fl_buf, sh_buf, chol_f, cond_rhs,
):
    """Zero-allocation 13-column SPD Cholesky condensation for one-off substep size h != base_h.

    Solves B_ff [V_tr, free_flex] = [C^T, -(b_f + K (flex_q + hd*flex_v))] directly,
    avoiding forming the 22x22 displacement_transfer matrix and all heap allocations.
    """
    inv_h = 1.0 / h
    for i in range(shafts):
        for j in range(shafts):
            alt_inertia_rate[i, j] = mass[i, j] * inv_h
    fc = len(flex_q)
    if fc == 0:
        return
    hd = h + damping_time
    for i in range(fc):
        fl_buf[1, i] = flex_q[i] + hd * flex_v[i]
    for i in range(shafts):
        for j in range(fc):
            alt_coupling[i, j] = mass[i, shafts + j] * inv_h
    for i in range(fc):
        diag_i = mass[shafts + i, shafts + i] * inv_h + hd * flex_K[i, i]
        fl_buf[4, i] = 1.0 / np.sqrt(diag_i) if diag_i > 0.0 else 1.0
    for i in range(fc):
        si = fl_buf[4, i]
        for j in range(i + 1):
            a_ij = 0.5 * (mass[shafts + i, shafts + j] + mass[shafts + j, shafts + i]) * inv_h + hd * flex_K[i, j]
            chol_f[i, j] = a_ij * si * fl_buf[4, j]
        for j in range(shafts):
            cond_rhs[i, j] = alt_coupling[j, i] * si
        kv = bias[shafts + i]
        for p in range(k_starts[i], k_starts[i + 1]):
            kv += k_vals[p] * fl_buf[1, k_cols[p]]
        cond_rhs[i, shafts] = -kv * si
    if _chol_factor_spd(chol_f, chol_f):
        _chol_solve_mat_inplace(chol_f, cond_rhs, shafts + 1)
        for i in range(fc):
            si = fl_buf[4, i]
            for j in range(shafts):
                alt_vel_tr[i, j] = cond_rhs[i, j] * si
            fl_buf[0, i] = cond_rhs[i, shafts] * si
    else:
        structural = np.empty((fc, fc))
        rhs_fb = np.empty((fc, shafts + 1))
        for i in range(fc):
            for j in range(fc):
                structural[i, j] = mass[shafts + i, shafts + j] * inv_h + hd * flex_K[i, j]
            for j in range(shafts):
                rhs_fb[i, j] = alt_coupling[j, i]
            kv = bias[shafts + i]
            for p in range(k_starts[i], k_starts[i + 1]):
                kv += k_vals[p] * fl_buf[1, k_cols[p]]
            rhs_fb[i, shafts] = -kv
        solved = _solve_dense_2d(structural, rhs_fb)
        for i in range(fc):
            for j in range(shafts):
                alt_vel_tr[i, j] = solved[i, j]
            fl_buf[0, i] = solved[i, shafts]
    for i in range(shafts):
        for j in range(shafts):
            s = 0.0
            for k in range(fc):
                s += alt_coupling[i, k] * alt_vel_tr[k, j]
            alt_inertia_rate[i, j] -= s
        sr = 0.0
        for k in range(fc):
            sr += alt_coupling[i, k] * fl_buf[0, k]
        sh_buf[10, i] = sr


@njit(cache=True, nogil=True, fastmath={"contract"})
def _condense_into_extrap(
    mass, bias, bias_slope, shafts, flex_K, h, damping_time,
    inertia_rate, coupling, velocity_transfer, displacement_transfer,
    fl_buf, chol_f, cond_rhs, has_slope,
):
    """Zero-allocation diagonally-scaled SPD Cholesky condensation with linear bias-slope transfer."""
    inv_h = 1.0 / h
    for i in range(shafts):
        for j in range(shafts):
            inertia_rate[i, j] = mass[i, j] * inv_h
    flex_count = len(bias) - shafts
    if flex_count == 0:
        return
    hd = h + damping_time
    for i in range(shafts):
        for j in range(flex_count):
            coupling[i, j] = mass[i, shafts + j] * inv_h
    for i in range(flex_count):
        diag_i = mass[shafts + i, shafts + i] * inv_h + hd * flex_K[i, i]
        fl_buf[4, i] = 1.0 / np.sqrt(diag_i) if diag_i > 0.0 else 1.0
    n_cols = shafts + flex_count + (2 if has_slope else 1)
    for i in range(flex_count):
        si = fl_buf[4, i]
        for j in range(i + 1):
            a_ij = 0.5 * (mass[shafts + i, shafts + j] + mass[shafts + j, shafts + i]) * inv_h + hd * flex_K[i, j]
            chol_f[i, j] = a_ij * si * fl_buf[4, j]
        for j in range(shafts):
            cond_rhs[i, j] = coupling[j, i] * si
        for j in range(flex_count):
            cond_rhs[i, shafts + j] = flex_K[i, j] * si
        cond_rhs[i, shafts + flex_count] = bias[shafts + i] * si
        if has_slope:
            cond_rhs[i, shafts + flex_count + 1] = bias_slope[shafts + i] * si
    if _chol_factor_spd(chol_f, chol_f):
        _chol_solve_mat_inplace(chol_f, cond_rhs, n_cols)
        for i in range(flex_count):
            si = fl_buf[4, i]
            for j in range(shafts):
                velocity_transfer[i, j] = cond_rhs[i, j] * si
            for j in range(flex_count):
                displacement_transfer[i, j] = cond_rhs[i, shafts + j] * si
            fl_buf[2, i] = cond_rhs[i, shafts + flex_count] * si
            fl_buf[3, i] = (cond_rhs[i, shafts + flex_count + 1] * si) if has_slope else 0.0
    else:
        structural = np.empty((flex_count, flex_count))
        rhs_fb = np.empty((flex_count, n_cols))
        for i in range(flex_count):
            for j in range(flex_count):
                structural[i, j] = mass[shafts + i, shafts + j] * inv_h + hd * flex_K[i, j]
            for j in range(shafts):
                rhs_fb[i, j] = coupling[j, i]
            for j in range(flex_count):
                rhs_fb[i, shafts + j] = flex_K[i, j]
            rhs_fb[i, shafts + flex_count] = bias[shafts + i]
            if has_slope:
                rhs_fb[i, shafts + flex_count + 1] = bias_slope[shafts + i]
        solved = _solve_dense_2d(structural, rhs_fb)
        for i in range(flex_count):
            for j in range(shafts):
                velocity_transfer[i, j] = solved[i, j]
            for j in range(flex_count):
                displacement_transfer[i, j] = solved[i, shafts + j]
            fl_buf[2, i] = solved[i, shafts + flex_count]
            fl_buf[3, i] = solved[i, shafts + flex_count + 1] if has_slope else 0.0
    for i in range(shafts):
        for j in range(shafts):
            s = 0.0
            for k in range(flex_count):
                s += coupling[i, k] * velocity_transfer[k, j]
            inertia_rate[i, j] -= s


@njit(cache=True, nogil=True, fastmath={"contract"})
def _solve_shafts_compact(matrix, rhs_row, vel_row, ports, has_presliding, sh_buf, factor):
    """Fallback multi-iteration damped Newton + Stribeck-fold solver operating directly on sh_buf."""
    n = ports.shape[0]
    size = 2 * n
    rhs_max = 0.0
    for i in range(size):
        av = abs(sh_buf[rhs_row, i])
        if av > rhs_max:
            rhs_max = av
    tolerance = 2.0e-12 * (1.0 + rhs_max)
    # Start from sh_buf[2] (increment, already best guess from caller)
    peak = 0.0
    for i in range(size):
        ax = i if i < n else i - n
        col = 6 if i < n else 15
        fr, dr = _smooth_friction_2d(sh_buf[vel_row, i] + sh_buf[2, i], ports, ax, col, has_presliding, True)
        val = fr - sh_buf[rhs_row, i]
        for j in range(size):
            val += matrix[i, j] * sh_buf[2, j]
        sh_buf[6, i] = fr
        sh_buf[5, i] = dr
        sh_buf[4, i] = val
        av = abs(val)
        if av > peak:
            peak = av

    for _it in range(48):
        if peak <= tolerance:
            for i in range(size):
                sh_buf[3, i] = sh_buf[2, i]
                sh_buf[1, i] = sh_buf[vel_row, i] + sh_buf[2, i]
            return
        ok = True
        for i in range(size):
            for j in range(i + 1):
                val = matrix[i, j]
                for k in range(j):
                    val -= factor[i, k] * factor[j, k]
                if i == j:
                    val += sh_buf[5, i]
                    if val <= 0.0:
                        ok = False
                        break
                    d_i = np.sqrt(val)
                    factor[i, j] = d_i
                    sh_buf[11, i] = 1.0 / d_i
                else:
                    factor[i, j] = val * sh_buf[11, j]
            if not ok:
                break
            val = -sh_buf[4, i]
            for k in range(i):
                val -= factor[i, k] * sh_buf[7, k]
            sh_buf[7, i] = val * sh_buf[11, i]
        if not ok:
            for i in range(size):
                for j in range(i + 1):
                    val = matrix[i, j]
                    for k in range(j):
                        val -= factor[i, k] * factor[j, k]
                    if i == j:
                        if val <= 0.0:
                            raise ValueError("Shaft mass/damping operator must be positive definite")
                        d_i = np.sqrt(val)
                        factor[i, j] = d_i
                        sh_buf[11, i] = 1.0 / d_i
                    else:
                        factor[i, j] = val * sh_buf[11, j]
                val = -sh_buf[4, i]
                for k in range(i):
                    val -= factor[i, k] * sh_buf[7, k]
                sh_buf[7, i] = val * sh_buf[11, i]
        for i in range(size - 1, -1, -1):
            val = sh_buf[7, i]
            for k in range(i + 1, size):
                val -= factor[k, i] * sh_buf[7, k]
            sh_buf[7, i] = val * sh_buf[11, i]

        scale = 1.0
        trial_peak = peak
        for _bt in range(24):
            for i in range(size):
                sh_buf[8, i] = sh_buf[2, i] + scale * sh_buf[7, i]
            tp = 0.0
            for i in range(size):
                ax = i if i < n else i - n
                col = 6 if i < n else 15
                fr, dr = _smooth_friction_2d(sh_buf[vel_row, i] + sh_buf[8, i], ports, ax, col, has_presliding, True)
                val = fr - sh_buf[rhs_row, i]
                for j in range(size):
                    val += matrix[i, j] * sh_buf[8, j]
                sh_buf[6, i] = fr
                sh_buf[5, i] = dr
                sh_buf[4, i] = val
                av = abs(val)
                if av > tp:
                    tp = av
            trial_peak = tp
            if trial_peak < peak:
                break
            scale *= 0.5
        if trial_peak < peak:
            for i in range(size):
                sh_buf[2, i] = sh_buf[8, i]
            peak = trial_peak
        else:
            for i in range(size):
                ax = i if i < n else i - n
                col = 6 if i < n else 15
                fr, dr = _smooth_friction_2d(sh_buf[vel_row, i] + sh_buf[2, i], ports, ax, col, has_presliding, True)
                val = fr - sh_buf[rhs_row, i]
                for j in range(size):
                    val += matrix[i, j] * sh_buf[2, j]
                sh_buf[6, i] = fr
                sh_buf[5, i] = dr
                sh_buf[4, i] = val
            bstep = _bracketed_direction(
                matrix, sh_buf[vel_row], sh_buf[2], ports, sh_buf[4], sh_buf[5], sh_buf[6], tolerance
            )
            for i in range(size):
                sh_buf[2, i] += bstep[i]
            peak = 0.0
            for i in range(size):
                ax = i if i < n else i - n
                col = 6 if i < n else 15
                fr, dr = _smooth_friction_2d(sh_buf[vel_row, i] + sh_buf[2, i], ports, ax, col, has_presliding, True)
                val = fr - sh_buf[rhs_row, i]
                for j in range(size):
                    val += matrix[i, j] * sh_buf[2, j]
                sh_buf[6, i] = fr
                sh_buf[5, i] = dr
                sh_buf[4, i] = val
                av = abs(val)
                if av > peak:
                    peak = av
    raise ValueError("Coupled shaft friction solve failed to converge")


def make_coupled_scratch(n_axes: int, flex_count: int):
    """Pre-allocate all scratch buffers for zero-allocation 40 kHz coupled steps."""
    shafts = 2 * n_axes
    fc = max(0, int(flex_count))
    return (
        np.zeros(shafts),                    # 0: velocity
        np.zeros(shafts),                    # 1: next_v
        np.zeros(shafts),                    # 2: increment
        np.zeros(shafts),                    # 3: warm_inc
        np.zeros(shafts),                    # 4: residual
        np.zeros(shafts),                    # 5: slope
        np.zeros(shafts),                    # 6: nl_torque
        np.zeros((shafts, shafts)),          # 7: factor (cached 12x12 L)
        np.zeros(shafts),                    # 8: step
        np.zeros(shafts),                    # 9: trial
        np.zeros((shafts, shafts)),          # 10: matrix
        np.zeros(shafts),                    # 11: rhs
        np.zeros(n_axes),                    # 12: z
        np.zeros(n_axes),                    # 13: vz
        np.zeros(n_axes),                    # 14: next_vz
        np.zeros(n_axes),                    # 15: sides
        np.zeros(n_axes, dtype=np.bool_),    # 16: dynamic
        np.zeros(n_axes),                    # 17: x
        np.zeros(n_axes),                    # 18: last_side
        np.zeros(n_axes),                    # 19: region
        np.zeros(n_axes),                    # 20: boundary_rate
        np.zeros(n_axes),                    # 21: anchor_side
        np.zeros(n_axes),                    # 22: recruitment
        np.zeros(n_axes),                    # 23: material
        np.zeros(n_axes),                    # 24: bone
        np.zeros(n_axes),                    # 25: peak_tick
        np.zeros(n_axes),                    # 26: mode_rhs
        np.zeros(n_axes),                    # 27: mode_diag
        np.zeros(n_axes),                    # 28: mode_m
        np.zeros(n_axes),                    # 29: mode_l
        np.zeros(n_axes),                    # 30: local_mesh_rate
        np.zeros(n_axes),                    # 31: local_bulk_rate
        np.zeros(n_axes),                    # 32: local_kin_rate
        np.zeros(n_axes),                    # 33: pm
        np.zeros(n_axes),                    # 34: pl
        np.zeros(fc),                        # 35: free_flex
        np.zeros(shafts),                    # 36: shaft_reaction
        np.zeros(fc),                        # 37: flex_tmp
        np.zeros((n_axes, shafts)),          # 38: locked_rows
        np.zeros(n_axes),                    # 39: locked_rhs
        np.zeros((shafts, shafts)),          # 40: inertia_rate (standard)
        np.zeros((shafts, fc)),              # 41: coupling (standard)
        np.zeros((fc, shafts)),              # 42: velocity_transfer (standard)
        np.zeros((fc, fc)),                  # 43: displacement_transfer (fallback)
        np.zeros(fc),                        # 44: bias_transfer (fallback)
        np.zeros((fc, fc)),                  # 45: chol_f (standard L_flex)
        np.zeros((fc, shafts + fc + 1)),     # 46: cond_rhs
        np.ones(fc),                         # 47: inv_s (standard flex diagonal scaling)
        np.ones(fc),                         # 48: inv_L_diag (standard 1/diag(L_flex))
        np.zeros(shafts),                    # 49: shaft_inv_L (1/diag(L_shaft))
        np.zeros(2, dtype=np.int8),          # 50: flags [0]=chol_ok, [1]=shaft_factor_valid
    )


@njit(cache=True, inline="always")
def _smooth_friction_2d_split(velocity, ports, axis, column, has_presliding, with_slope):
    """Return (stribeck_torque, presliding_drag, total_slope) for caching Stribeck across substeps."""
    sb, slope = _friction_value_slope(
        velocity,
        ports[axis, column],
        ports[axis, column + 1],
        ports[axis, column + 2],
        ports[axis, column + 3],
        ports[axis, column + 4],
        ports[axis, column + 5],
        ports[axis, column + 6],
        ports[axis, column + 7],
        ports[axis, column + 8],
        with_slope,
    )
    drag = 0.0
    if column == 15 and has_presliding and ports[axis, 56] > 0.0:
        drag, tangent = _presliding_torque(
            velocity, ports[axis, 56], ports[axis, 57], ports[axis, 58], ports[axis, 59]
        )
        if with_slope:
            slope += tangent
    return sb, drag, slope


@njit(cache=True, inline="always")
def _smooth_friction_2d(velocity, ports, axis, column, has_presliding, with_slope):
    """Zero-slice 2D-indexed smooth Stribeck + optional Dahl presliding friction."""
    torque, slope = _friction_value_slope(
        velocity,
        ports[axis, column],
        ports[axis, column + 1],
        ports[axis, column + 2],
        ports[axis, column + 3],
        ports[axis, column + 4],
        ports[axis, column + 5],
        ports[axis, column + 6],
        ports[axis, column + 7],
        ports[axis, column + 8],
        with_slope,
    )
    if column == 15 and has_presliding and ports[axis, 56] > 0.0:
        drag, tangent = _presliding_torque(
            velocity, ports[axis, 56], ports[axis, 57], ports[axis, 58], ports[axis, 59]
        )
        torque += drag
        if with_slope:
            slope += tangent
    return torque, slope


@njit(cache=True, nogil=True, fastmath={"contract"})
def _chol_factor_spd(A, L):
    """In-place lower-triangular Cholesky A = L L^T. Returns False if not SPD."""
    n = A.shape[0]
    for i in range(n):
        for j in range(i + 1):
            s = A[i, j]
            for k in range(j):
                s -= L[i, k] * L[j, k]
            if i == j:
                if s <= 0.0:
                    return False
                L[i, j] = np.sqrt(s)
            else:
                L[i, j] = s / L[j, j]
    return True


@njit(cache=True, nogil=True, fastmath={"contract"})
def _chol_solve_mat_inplace(L, X, n_cols):
    """Row-major SAXPY solve (L L^T) X[:, :n_cols] = B in place."""
    n = L.shape[0]
    for i in range(n):
        for k in range(i):
            fac = L[i, k]
            if fac != 0.0:
                for j in range(n_cols):
                    X[i, j] -= fac * X[k, j]
        inv_d = 1.0 / L[i, i]
        for j in range(n_cols):
            X[i, j] *= inv_d
    for i in range(n - 1, -1, -1):
        inv_d = 1.0 / L[i, i]
        for j in range(n_cols):
            X[i, j] *= inv_d
        for k in range(i):
            fac = L[i, k]
            if fac != 0.0:
                for j in range(n_cols):
                    X[k, j] -= fac * X[i, j]


@njit(cache=True, inline="always")
def _chol_solve_flex_vec(L, inv_s, inv_L_diag, k_starts, k_cols, k_vals,
                         bias, shafts, flex_tmp, free_flex):
    """Solve B_ff free_flex = -(bias_f + K flex_tmp) using factored scaled L and sparse K."""
    fc = len(inv_s)
    for i in range(fc):
        kv = bias[shafts + i]
        for p in range(k_starts[i], k_starts[i + 1]):
            kv += k_vals[p] * flex_tmp[k_cols[p]]
        s = -kv * inv_s[i]
        for k in range(i):
            s -= L[i, k] * free_flex[k]
        free_flex[i] = s * inv_L_diag[i]
    for i in range(fc - 1, -1, -1):
        s = free_flex[i]
        for k in range(i + 1, fc):
            s -= L[k, i] * free_flex[k]
        free_flex[i] = s * inv_L_diag[i]
    for i in range(fc):
        free_flex[i] *= inv_s[i]


@njit(cache=True, nogil=True, fastmath={"contract"})
def _condense_into_chol(
    mass, bias, shafts, flex_K, h, damping_time,
    inertia_rate, coupling, velocity_transfer, displacement_transfer,
    bias_transfer, chol_f, cond_rhs, inv_s, inv_L_diag, flags,
):
    """Fast SPD-Cholesky condensation solving only 12 shaft columns (3x faster than 35 cols)."""
    inv_h = 1.0 / h
    for i in range(shafts):
        for j in range(shafts):
            inertia_rate[i, j] = mass[i, j] * inv_h
    flags[1] = 0  # invalidate cached 12x12 shaft Cholesky factor
    flex_count = len(bias) - shafts
    if flex_count == 0:
        flags[0] = 0
        return
    hd = h + damping_time
    for i in range(shafts):
        for j in range(flex_count):
            coupling[i, j] = mass[i, shafts + j] * inv_h
    for i in range(flex_count):
        diag_i = mass[shafts + i, shafts + i] * inv_h + hd * flex_K[i, i]
        inv_s[i] = 1.0 / np.sqrt(diag_i) if diag_i > 0.0 else 1.0
    for i in range(flex_count):
        si = inv_s[i]
        for j in range(i + 1):
            a_ij = 0.5 * (mass[shafts + i, shafts + j] + mass[shafts + j, shafts + i]) * inv_h + hd * flex_K[i, j]
            chol_f[i, j] = a_ij * si * inv_s[j]
        for j in range(shafts):
            cond_rhs[i, j] = coupling[j, i] * si
    if _chol_factor_spd(chol_f, chol_f):
        for i in range(flex_count):
            inv_L_diag[i] = 1.0 / chol_f[i, i]
        _chol_solve_mat_inplace(chol_f, cond_rhs, shafts)
        for i in range(flex_count):
            si = inv_s[i]
            for j in range(shafts):
                velocity_transfer[i, j] = cond_rhs[i, j] * si
        flags[0] = 1
    else:
        structural = np.empty((flex_count, flex_count))
        for i in range(flex_count):
            for j in range(flex_count):
                structural[i, j] = mass[shafts + i, shafts + j] * inv_h + hd * flex_K[i, j]
            for j in range(shafts):
                cond_rhs[i, j] = coupling[j, i]
            for j in range(flex_count):
                cond_rhs[i, shafts + j] = flex_K[i, j]
            cond_rhs[i, shafts + flex_count] = bias[shafts + i]
        solved = _solve_dense_2d(structural, cond_rhs)
        for i in range(flex_count):
            for j in range(shafts):
                velocity_transfer[i, j] = solved[i, j]
            for j in range(flex_count):
                displacement_transfer[i, j] = solved[i, shafts + j]
            bias_transfer[i] = solved[i, shafts + flex_count]
        flags[0] = 0
    for i in range(shafts):
        for j in range(shafts):
            s = 0.0
            for k in range(flex_count):
                s += coupling[i, k] * velocity_transfer[k, j]
            inertia_rate[i, j] -= s


@njit(cache=True, nogil=True, fastmath={"contract"})
def _condense_into(mass, bias, shafts, flex_K, h, damping_time,
                   inertia_rate, coupling, velocity_transfer, displacement_transfer,
                   bias_transfer, chol_f, cond_rhs):
    """Zero-allocation diagonally-scaled SPD-Cholesky structural condensation (full 35-col compat)."""
    inv_h = 1.0 / h
    for i in range(shafts):
        for j in range(shafts):
            inertia_rate[i, j] = mass[i, j] * inv_h
    flex_count = len(bias) - shafts
    if flex_count == 0:
        return
    hd = h + damping_time
    for i in range(shafts):
        for j in range(flex_count):
            coupling[i, j] = mass[i, shafts + j] * inv_h
    inv_s = np.empty(flex_count)
    for i in range(flex_count):
        diag_i = mass[shafts + i, shafts + i] * inv_h + hd * flex_K[i, i]
        inv_s[i] = 1.0 / np.sqrt(diag_i) if diag_i > 0.0 else 1.0
    for i in range(flex_count):
        si = inv_s[i]
        for j in range(i + 1):
            a_ij = 0.5 * (mass[shafts + i, shafts + j] + mass[shafts + j, shafts + i]) * inv_h + hd * flex_K[i, j]
            chol_f[i, j] = a_ij * si * inv_s[j]
        for j in range(shafts):
            cond_rhs[i, j] = coupling[j, i] * si
        for j in range(flex_count):
            cond_rhs[i, shafts + j] = flex_K[i, j] * si
        cond_rhs[i, shafts + flex_count] = bias[shafts + i] * si
    if _chol_factor_spd(chol_f, chol_f):
        _chol_solve_mat_inplace(chol_f, cond_rhs, shafts + flex_count + 1)
        for i in range(flex_count):
            si = inv_s[i]
            for j in range(shafts):
                velocity_transfer[i, j] = cond_rhs[i, j] * si
            for j in range(flex_count):
                displacement_transfer[i, j] = cond_rhs[i, shafts + j] * si
            bias_transfer[i] = cond_rhs[i, shafts + flex_count] * si
    else:
        structural = np.empty((flex_count, flex_count))
        for i in range(flex_count):
            for j in range(flex_count):
                structural[i, j] = mass[shafts + i, shafts + j] * inv_h + hd * flex_K[i, j]
            for j in range(shafts):
                cond_rhs[i, j] = coupling[j, i]
            for j in range(flex_count):
                cond_rhs[i, shafts + j] = flex_K[i, j]
            cond_rhs[i, shafts + flex_count] = bias[shafts + i]
        solved = _solve_dense_2d(structural, cond_rhs)
        for i in range(flex_count):
            for j in range(shafts):
                velocity_transfer[i, j] = solved[i, j]
            for j in range(flex_count):
                displacement_transfer[i, j] = solved[i, shafts + j]
            bias_transfer[i] = solved[i, shafts + flex_count]
    _matmul_sub_inplace(inertia_rate, coupling, velocity_transfer)


@njit(cache=True, nogil=True, fastmath={"contract"})
def _solve_shafts_fast(
    matrix, rhs, initial, ports, has_presliding, increment, warm_inc,
    residual, slope, torque, factor, shaft_inv_L, flags, step, trial, next_v,
):
    """Zero-allocation, cached-Cholesky quasi-Newton + exact Newton shaft friction solver (2e-12 tol)."""
    n = ports.shape[0]
    size = 2 * n
    rhs_max = 0.0
    for i in range(size):
        v = abs(rhs[i])
        if v > rhs_max:
            rhs_max = v
    tolerance = 2.0e-12 * (1.0 + rhs_max)
    for i in range(size):
        increment[i] = warm_inc[i]

    # Fast initial residual check (skip slope if cached factor is available!)
    use_cached = flags[1] != 0
    peak = 0.0
    for i in range(size):
        ax = i if i < n else i - n
        col = 6 if i < n else 15
        fr, dr = _smooth_friction_2d(initial[i] + increment[i], ports, ax, col, has_presliding, not use_cached)
        val = fr - rhs[i]
        for j in range(size):
            val += matrix[i, j] * increment[j]
        torque[i] = fr
        slope[i] = dr
        residual[i] = val
        av = abs(val)
        if av > peak:
            peak = av

    if peak <= tolerance:
        for i in range(size):
            warm_inc[i] = increment[i]
            next_v[i] = initial[i] + increment[i]
        return

    # Quasi-Newton fast path: reuse cached L (144 FMAs instead of 576-flop Cholesky!)
    if use_cached:
        for _qn in range(3):
            for i in range(size):
                s = -residual[i]
                for k in range(i):
                    s -= factor[i, k] * step[k]
                step[i] = s * shaft_inv_L[i]
            for i in range(size - 1, -1, -1):
                s = step[i]
                for k in range(i + 1, size):
                    s -= factor[k, i] * step[k]
                step[i] = s * shaft_inv_L[i]
            t_peak = 0.0
            for i in range(size):
                trial[i] = increment[i] + step[i]
            for i in range(size):
                ax = i if i < n else i - n
                col = 6 if i < n else 15
                fr, dr = _smooth_friction_2d(initial[i] + trial[i], ports, ax, col, has_presliding, False)
                val = fr - rhs[i]
                for j in range(size):
                    val += matrix[i, j] * trial[j]
                torque[i] = fr
                residual[i] = val
                av = abs(val)
                if av > t_peak:
                    t_peak = av
            if t_peak <= tolerance:
                for i in range(size):
                    warm_inc[i] = trial[i]
                    increment[i] = trial[i]
                    next_v[i] = initial[i] + trial[i]
                return
            if t_peak < 0.2 * peak:
                for i in range(size):
                    increment[i] = trial[i]
                peak = t_peak
            else:
                break
        # Refresh exact residual + slope at current increment before exact Newton refactorization
        peak = 0.0
        for i in range(size):
            ax = i if i < n else i - n
            col = 6 if i < n else 15
            fr, dr = _smooth_friction_2d(initial[i] + increment[i], ports, ax, col, has_presliding, True)
            val = fr - rhs[i]
            for j in range(size):
                val += matrix[i, j] * increment[j]
            torque[i] = fr
            slope[i] = dr
            residual[i] = val
            av = abs(val)
            if av > peak:
                peak = av

    # Exact Newton with SPD Cholesky + backtracking + Stribeck-fold fallback
    for iteration in range(48):
        if peak <= tolerance:
            for i in range(size):
                warm_inc[i] = increment[i]
                next_v[i] = initial[i] + increment[i]
            return
        # Inline Cholesky with slope
        ok = True
        for i in range(size):
            for j in range(i + 1):
                val = matrix[i, j]
                for k in range(j):
                    val -= factor[i, k] * factor[j, k]
                if i == j:
                    val += slope[i]
                    if val <= 0.0:
                        ok = False
                        break
                    d_i = np.sqrt(val)
                    factor[i, j] = d_i
                    shaft_inv_L[i] = 1.0 / d_i
                else:
                    factor[i, j] = val * shaft_inv_L[j]
            if not ok:
                break
            val = -residual[i]
            for k in range(i):
                val -= factor[i, k] * step[k]
            step[i] = val * shaft_inv_L[i]
        if ok:
            flags[1] = 1
            for i in range(size - 1, -1, -1):
                val = step[i]
                for k in range(i + 1, size):
                    val -= factor[k, i] * step[k]
                step[i] = val * shaft_inv_L[i]
        else:
            # Fallback tangent without friction slope
            flags[1] = 0
            ok2 = True
            for i in range(size):
                for j in range(i + 1):
                    val = matrix[i, j]
                    for k in range(j):
                        val -= factor[i, k] * factor[j, k]
                    if i == j:
                        if val <= 0.0:
                            ok2 = False
                            break
                        d_i = np.sqrt(val)
                        factor[i, j] = d_i
                        shaft_inv_L[i] = 1.0 / d_i
                    else:
                        factor[i, j] = val * shaft_inv_L[j]
                if not ok2:
                    raise ValueError("Shaft mass/damping operator must be positive definite")
                val = -residual[i]
                for k in range(i):
                    val -= factor[i, k] * step[k]
                step[i] = val * shaft_inv_L[i]
            for i in range(size - 1, -1, -1):
                val = step[i]
                for k in range(i + 1, size):
                    val -= factor[k, i] * step[k]
                step[i] = val * shaft_inv_L[i]

        scale = 1.0
        trial_peak = peak
        for backtrack in range(24):
            for i in range(size):
                trial[i] = increment[i] + scale * step[i]
            t_peak = 0.0
            for i in range(size):
                ax = i if i < n else i - n
                col = 6 if i < n else 15
                fr, dr = _smooth_friction_2d(initial[i] + trial[i], ports, ax, col, has_presliding, True)
                val = fr - rhs[i]
                for j in range(size):
                    val += matrix[i, j] * trial[j]
                torque[i] = fr
                slope[i] = dr
                residual[i] = val
                av = abs(val)
                if av > t_peak:
                    t_peak = av
            trial_peak = t_peak
            if trial_peak < peak:
                break
            scale *= 0.5
        if trial_peak < peak:
            for i in range(size):
                increment[i] = trial[i]
            peak = trial_peak
        else:
            # Re-evaluate at increment and solve across Stribeck fold
            for i in range(size):
                ax = i if i < n else i - n
                col = 6 if i < n else 15
                fr, dr = _smooth_friction_2d(initial[i] + increment[i], ports, ax, col, has_presliding, True)
                val = fr - rhs[i]
                for j in range(size):
                    val += matrix[i, j] * increment[j]
                torque[i] = fr
                slope[i] = dr
                residual[i] = val
            bstep = _bracketed_direction(matrix, initial, increment, ports, residual, slope, torque, tolerance)
            for i in range(size):
                increment[i] += bstep[i]
            peak = 0.0
            for i in range(size):
                ax = i if i < n else i - n
                col = 6 if i < n else 15
                fr, dr = _smooth_friction_2d(initial[i] + increment[i], ports, ax, col, has_presliding, True)
                val = fr - rhs[i]
                for j in range(size):
                    val += matrix[i, j] * increment[j]
                torque[i] = fr
                slope[i] = dr
                residual[i] = val
                av = abs(val)
                if av > peak:
                    peak = av
    raise ValueError("Coupled shaft friction solve failed to converge")


@njit(cache=True, nogil=True, fastmath={"contract"})
def _advance_condensed_fast(
    ports, mass, bias, dt, substeps, end, work, substep_ports,
    flex_q, flex_v, flex_K, k_starts, k_cols, k_vals,
    flex_force, contact_events, damping_time,
    scratch, compute_work_energy, compute_flex_force,
):
    """Zero-allocation, cached-Cholesky 40 kHz coupled shaft + structural integrator."""
    (
        velocity, next_v, increment, warm_inc, residual, slope, nonlinear,
        factor, step_buf, trial, matrix, rhs,
        z, vz, next_vz, sides, dynamic, x, last_side, region,
        boundary_rate, anchor_side, recruitment, material, bone, peak_tick,
        mode_rhs, mode_diag, mode_m, mode_l,
        local_mesh_rate, local_bulk_rate, local_kin_rate, pm, pl,
        free_flex, shaft_reaction, flex_tmp, locked_rows, locked_rhs,
        std_inertia_rate, std_coupling, std_vel_tr, std_disp_tr, std_bias_tr,
        std_chol_f, std_cond_rhs, std_inv_s, std_inv_L_diag, shaft_inv_L, flags,
    ) = scratch

    n = ports.shape[0]
    base_h = dt / substeps
    shafts = 2 * n
    flex_count = len(flex_q)
    if compute_flex_force and flex_force is not None:
        for i in range(flex_count):
            flex_force[i] = 0.0
    for i in range(n):
        velocity[i] = ports[i, 0]
        velocity[i + n] = ports[i, 1]
    brakes = ports.shape[1] >= 62
    if brakes:
        for i in range(n):
            ports[i, 61] = 0.0
    has_dyn_cols = ports.shape[1] >= 54
    has_side_col = ports.shape[1] >= 55
    has_presliding_col = ports.shape[1] >= 60
    for i in range(n):
        if ports[i, 35] == 0.0:
            z[i] = 0.0
            vz[i] = 0.0
        else:
            z[i] = ports[i, 2]
            vz[i] = ports[i, 3]
        s_i = ports[i, 43]
        sides[i] = s_i
        last_side[i] = s_i
        if has_dyn_cols:
            dyn_i = ports[i, 49] > 0.0
            dynamic[i] = dyn_i
            x[i] = ports[i, 48]
            if dyn_i and has_side_col:
                last_side[i] = ports[i, 54]
        else:
            dynamic[i] = False
            x[i] = 0.0
        anchor_side[i] = last_side[i]
        boundary_rate[i] = np.nan
        recruitment[i] = 1.0
        material[i] = 1.0
        bone[i] = 0.0
        peak_tick[i] = 0.0
        if compute_work_energy:
            for col in range(16):
                work[i, col] = 0.0
        else:
            work[i, 0] = 0.0
            work[i, 1] = 0.0
            work[i, 2] = 0.0
            work[i, 3] = 0.0
        for col in range(10):
            end[i, col] = 0.0
    if contact_events is not None:
        for i in range(n):
            contact_events[i, 0] = 0.0
            contact_events[i, 1] = np.nan
            contact_events[i, 2] = np.nan
    if substep_ports is not None:
        for s_idx in range(substeps):
            for i in range(n):
                substep_ports[s_idx, i] = 0.0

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
            bias_transfer = std_bias_tr
        else:
            flags[1] = 0
            inertia_rate, coupling, velocity_transfer, displacement_transfer, bias_transfer = _condense(
                mass, bias, shafts, flex_q, flex_K, h, damping_time
            )
        for i in range(n):
            if dynamic[i]:
                rate = ports[i, 40] * velocity[i] + ports[i, 41] * velocity[n + i]
                if np.isfinite(boundary_rate[i]):
                    rate = boundary_rate[i]
                g_i = ports[i, 49]
                side = _flank(x[i], g_i, rate)
                region[i] = side
                sides[i] = side
                recruitment[i] = 0.0
                material[i] = 0.0
                bone[i] = 0.0
                if side != 0.0:
                    k_st = ports[i, 50] if side > 0.0 else ports[i, 51]
                    depth = ports[i, 52] if side > 0.0 else ports[i, 53]
                    w_rec = min(1.0, max(0.0, side * (x[i] + h * rate) - g_i) / depth)
                    recruitment[i] = w_rec
                    material[i] = w_rec if (side == ports[i, 43] and side == anchor_side[i]) else 0.0
                    bone[i] = (1.0 - material[i]) * k_st
        if flex_count:
            hd = h + damping_time
            for i in range(flex_count):
                flex_tmp[i] = flex_q[i] + hd * flex_v[i]
            if is_std and flags[0] != 0:
                _chol_solve_flex_vec(
                    std_chol_f, std_inv_s, std_inv_L_diag,
                    k_starts, k_cols, k_vals,
                    bias, shafts, flex_tmp, free_flex,
                )
            else:
                for i in range(flex_count):
                    s_val = -bias_transfer[i]
                    for j in range(flex_count):
                        s_val -= displacement_transfer[i, j] * flex_tmp[j]
                    free_flex[i] = s_val
            for i in range(shafts):
                s_val = 0.0
                for j in range(flex_count):
                    s_val += coupling[i, j] * free_flex[j]
                shaft_reaction[i] = s_val

        for attempt in range(n + 1):
            for i in range(shafts):
                for j in range(shafts):
                    matrix[i, j] = inertia_rate[i, j]
            for i in range(n):
                j = i + n
                s_i = sides[i]
                engaged = s_i != 0.0
                rec_i = recruitment[i]
                mat_i = material[i]
                c_m = rec_i * ports[i, 38] if engaged else 0.0
                bulk = rec_i * ports[i, 39] if engaged else 0.0
                spring_k = bone[i] if engaged else 0.0
                c_implicit = c_m + spring_k * h
                spring_start = spring_k * (x[i] - s_i * ports[i, 49]) if dynamic[i] else 0.0
                modal_force = mat_i * (ports[i, 31] + ports[i, 32] + ports[i, 33] - ports[i, 34]) if engaged else 0.0
                am = ports[i, 40]
                al = ports[i, 41]
                ratio = ports[i, 42]
                rz, zz, mz, lz = _modal_row(
                    ports[i, 35], ports[i, 36], ports[i, 37], c_m, am, al, z[i], vz[i], modal_force, h
                )
                mode_rhs[i] = rz
                mode_diag[i] = zz
                mode_m[i] = mz
                mode_l[i] = lz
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
                rhs[i] = em - bias[i] - mz * rz * inv_zz - dmm * velocity[i] - dml * velocity[j]
                rhs[j] = flange - bias[j] - lz * rz * inv_zz - dml * velocity[i] - dll * velocity[j]
            if flex_count:
                for i in range(shafts):
                    rhs[i] -= shaft_reaction[i]
            if brakes:
                any_brake = False
                for i in range(n):
                    if ports[i, 60] > 0.0:
                        any_brake = True
                        for col in range(shafts):
                            locked_rows[i, col] = matrix[i, col]
                        locked_rhs[i] = rhs[i]
                if any_brake:
                    flags[1] = 0
                    for i in range(n):
                        if ports[i, 60] > 0.0:
                            vi = velocity[i]
                            for row in range(shafts):
                                rhs[row] += matrix[row, i] * vi
                                matrix[row, i] = 0.0
                                matrix[i, row] = 0.0
                            matrix[i, i] = 1.0
                            rhs[i] = -vi

            _solve_shafts_fast(
                matrix, rhs, velocity, ports, has_presliding_col, increment, warm_inc,
                residual, slope, nonlinear, factor, shaft_inv_L, flags, step_buf, trial, next_v,
            )
            release = -1
            worst = 0.0
            for i in range(n):
                vm = next_v[i]
                vl = next_v[i + n]
                nvz = (mode_rhs[i] - mode_m[i] * vm - mode_l[i] * vl) / mode_diag[i]
                next_vz[i] = nvz
                am = ports[i, 40]
                al = ports[i, 41]
                ratio = ports[i, 42]
                kin_rate = am * vm + al * vl
                rate = kin_rate - nvz
                bulk_rate = vm / ratio - vl
                local_mesh_rate[i] = rate
                local_bulk_rate[i] = bulk_rate
                local_kin_rate[i] = kin_rate
                s_i = sides[i]
                if s_i == 0.0:
                    pm[i] = 0.0
                    pl[i] = 0.0
                else:
                    spring_end = bone[i] * (x[i] + h * kin_rate - s_i * ports[i, 49]) if dynamic[i] else 0.0
                    rec_i = recruitment[i]
                    mat_i = material[i]
                    c38 = ports[i, 38]
                    c39 = ports[i, 39]
                    pm[i] = mat_i * ports[i, 27] + spring_end * am + rec_i * (c38 * am * rate + c39 * bulk_rate / ratio)
                    pl[i] = mat_i * ports[i, 28] - spring_end * al + rec_i * (-c38 * al * rate + c39 * bulk_rate)
                    signed_force = s_i * pl[i]
                    if s_i != 2.0 and signed_force <= worst:
                        worst = signed_force
                        release = i
            if release == -1:
                break
            sides[release] = 0.0
            flags[1] = 0

        fraction = 1.0
        cross_axis = -1
        cross_boundary = 0.0
        retry_boundary = False
        for i in range(n):
            if not dynamic[i]:
                continue
            g_lim = ports[i, 49]
            delta = h * local_kin_rate[i]
            ahead = x[i] + delta
            if (
                abs(abs(x[i]) - g_lim) <= 2e-14
                and abs(delta) > 2e-14
                and not np.isfinite(boundary_rate[i])
                and _flank(x[i], g_lim, local_kin_rate[i]) != region[i]
            ):
                boundary_rate[i] = local_kin_rate[i]
                retry_boundary = True
            if delta > 0.0:
                boundary = -g_lim if region[i] < 0.0 else g_lim
                crossed = region[i] <= 0.0 and ahead > boundary
            else:
                boundary = g_lim if region[i] > 0.0 else -g_lim
                crossed = region[i] >= 0.0 and ahead < boundary
            if crossed and abs(boundary - x[i]) > 2e-14:
                tr_f = (boundary - x[i]) / delta
                if 0.0 < tr_f < fraction:
                    fraction = tr_f
                    cross_axis = i
                    cross_boundary = boundary
        if retry_boundary:
            continue
        if fraction < 1.0 and (1.0 - fraction) * h > 1e-13:
            target_axis = cross_axis
            target_boundary = cross_boundary
            high = h
            estimate = h * fraction
            h = estimate if low + 1e-14 < estimate < high - 1e-14 else 0.5 * (low + high)
            continue
        if target_axis >= 0:
            rate = local_kin_rate[target_axis]
            error = target_boundary - (x[target_axis] + h * rate)
            if abs(error) > 2e-14 and high - h > 1e-13:
                low = h
                estimate = h + error / rate if rate != 0.0 else high
                h = estimate if low + 1e-14 < estimate < high - 1e-14 else 0.5 * (low + high)
                continue

        if flex_count:
            for i in range(flex_count):
                s_val = free_flex[i]
                for j in range(shafts):
                    s_val -= velocity_transfer[i, j] * increment[j]
                flex_v[i] += s_val
                flex_q[i] += h * flex_v[i]
            if compute_flex_force and flex_force is not None:
                fac = h / dt
                for i in range(flex_count):
                    s_val = 0.0
                    for p_idx in range(k_starts[i], k_starts[i + 1]):
                        s_val += k_vals[p_idx] * flex_q[k_cols[p_idx]]
                    flex_force[i] -= s_val * fac

        for i in range(n):
            j = i + n
            vm = next_v[i]
            vl = next_v[j]
            new_vz = next_vz[i]
            if has_presliding_col and ports[i, 56] > 0.0:
                ports[i, 58] = _presliding_torque(vl, ports[i, 56], ports[i, 57], ports[i, 58], h)[0]
            if dynamic[i]:
                x[i] += h * local_kin_rate[i]
            if substep_ports is not None and abs(pl[i]) > abs(substep_ports[sub, i]):
                substep_ports[sub, i] = pl[i]
            if contact_events is not None:
                if dynamic[i] and sides[i] != 0.0 and last_side[i] != sides[i]:
                    if contact_events[i, 0] == 0.0:
                        contact_events[i, 1] = elapsed
                    contact_events[i, 0] += 1.0
                if abs(pl[i]) > peak_tick[i]:
                    peak_tick[i] = abs(pl[i])
                    contact_events[i, 2] = elapsed + h
            if dynamic[i] and sides[i] != anchor_side[i]:
                anchor_side[i] = 0.0
            last_side[i] = sides[i]
            delta_vz = new_vz - vz[i]
            z[i] += h * new_vz
            fm = nonlinear[i] + ports[i, 4] * vm
            fl = nonlinear[j] + ports[i, 5] * vl
            if brakes and ports[i, 60] > 0.0:
                reaction = nonlinear[i] - locked_rhs[i]
                for m_idx in range(shafts):
                    reaction += locked_rows[i, m_idx] * increment[m_idx]
                ports[i, 61] += (h / dt) * reaction
            end[i, 1] += h * vm
            end[i, 4] += h * vl
            end[i, 2] += h * nonlinear[i]
            end[i, 5] += h * nonlinear[j]
            work[i, 0] += h * pm[i]
            work[i, 1] += h * pl[i]
            work[i, 2] += h * fm
            work[i, 3] += h * fl
            if compute_work_energy:
                if flex_count:
                    dp_i = h * shaft_reaction[i]
                    dp_j = h * shaft_reaction[j]
                    for m_idx in range(shafts):
                        dp_i += h * inertia_rate[i, m_idx] * increment[m_idx]
                        dp_j += h * inertia_rate[j, m_idx] * increment[m_idx]
                else:
                    dp_i = 0.0
                    dp_j = 0.0
                    for m_idx in range(shafts):
                        dp_i += mass[i, m_idx] * increment[m_idx]
                        dp_j += mass[j, m_idx] * increment[m_idx]
                work[i, 4] += h * ports[i, 24] * vm
                work[i, 5] -= h * (bias[i] * vm + bias[j] * vl)
                work[i, 6] += h * (fm * vm + fl * vl)
                work[i, 8] += h * ports[i, 37] * new_vz * new_vz
                elastic = -ports[i, 36] * z[i] * new_vz
                empirical = ports[i, 26] * vl
                if sides[i] != 0.0:
                    mesh_rate = local_mesh_rate[i]
                    work[i, 7] += h * recruitment[i] * (
                        ports[i, 38] * mesh_rate * mesh_rate
                        + ports[i, 39] * local_bulk_rate[i] * local_bulk_rate[i]
                    )
                    work[i, 15] += h * recruitment[i] * ports[i, 38] * mesh_rate
                    elastic += material[i] * (-ports[i, 29] * vm + ports[i, 30] * vl + ports[i, 31] * new_vz)
                    if dynamic[i]:
                        elastic -= bone[i] * (x[i] - sides[i] * ports[i, 49]) * local_kin_rate[i]
                    empirical += material[i] * (
                        (ports[i, 29] - ports[i, 27]) * vm
                        + (ports[i, 28] - ports[i, 30]) * vl
                        + (ports[i, 32] + ports[i, 33] - ports[i, 34]) * new_vz
                    )
                work[i, 9] += h * empirical
                work[i, 10] += h * elastic
                work[i, 11] += 0.5 * (increment[i] * dp_i + increment[j] * dp_j + ports[i, 35] * delta_vz * delta_vz)
                work[i, 12] += h * (-pm[i] * vm + pl[i] * vl)
        for i in range(shafts):
            velocity[i] = next_v[i]
        for i in range(n):
            vz[i] = next_vz[i]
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
            boundary_rate[i] = np.nan

    inv_dt = 1.0 / dt
    for i in range(n):
        work[i, 0] *= inv_dt
        work[i, 1] *= inv_dt
        work[i, 2] *= inv_dt
        work[i, 3] *= inv_dt
        if compute_work_energy:
            work[i, 13] = 0.5 * ports[i, 35] * vz[i] * vz[i]
            work[i, 14] = 0.5 * ports[i, 36] * z[i] * z[i]
        end[i, 0] = velocity[i]
        end[i, 3] = velocity[i + n]
        end[i, 2] *= inv_dt
        end[i, 5] *= inv_dt
        end[i, 6] = sides[i]
        end[i, 7] = pl[i]
        end[i, 8] = z[i]
        end[i, 9] = vz[i]

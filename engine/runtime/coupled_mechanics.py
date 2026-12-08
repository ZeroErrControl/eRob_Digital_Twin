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
        raise ValueError("Transmission relaxation time and stiffness must be nonnegative")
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

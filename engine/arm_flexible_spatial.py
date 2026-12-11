"""Newton spatial model for six compliant flanges and two CAD-section beams.

Coordinates are module-local [motor(6), output(6), flange tilt(12), beam(10)].
Each beam has five end coordinates. Its distributed CAD masses follow the
interpolated section translations and rotations. Newton evaluates the full
tree, with independent section coordinates constrained by the shape matrix.
"""
from pathlib import Path
import json
import os

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
os.environ.setdefault("NUMBA_CACHE_DIR", str(ROOT / ".cache" / "armnb"))
from numba import njit
from .arm_spatial_dynamics import ArmSpatial, _rotation
from .arm_structure import beam_elements
from .zeroerr_plant import newton, wp
from .newton_dynamics_cache import CachedNewtonDynamics


NQ = 34
XYZ = np.eye(3)


@njit(cache=True)
def _section_poses(states, parents, offsets, axes, cardinal, linear, select, tip):
    """World transforms for the selected frames of the chain (double precision)."""
    count, nodes = states.shape
    points = np.empty((count, len(select), 3))
    frames = np.empty((count, len(select), 3, 3))
    p = np.zeros((nodes + 1, 3))
    r = np.empty((nodes + 1, 3, 3))
    r[0] = np.eye(3)
    for k in range(count):
        for j in range(nodes):
            parent = parents[j] + 1
            displacement = offsets[j]
            if linear[j]:
                displacement = displacement + axes[j] * states[k, j]
                r[j+1] = r[parent]
            else:
                axis = cardinal[j]
                if axis >= 0:
                    a, b = (axis+1) % 3, (axis+2) % 3
                    angle = states[k,j]
                    c, s = np.cos(angle), axes[j,axis]*np.sin(angle)
                    for row in range(3):
                        r[j+1,row,axis] = r[parent,row,axis]
                        r[j+1,row,a] = r[parent,row,a]*c + r[parent,row,b]*s
                        r[j+1,row,b] = r[parent,row,b]*c - r[parent,row,a]*s
                else:
                    r[j+1] = r[parent] @ _rotation(axes[j], states[k,j])
            for row in range(3):
                delta = 0.
                for d in range(3):
                    delta += r[parent,row,d]*displacement[d]
                p[j+1,row] = p[parent,row] + delta
        for i, j in enumerate(select):
            points[k, i] = p[j+1] + r[j+1] @ tip
            frames[k, i] = r[j+1]
    return points, frames


def _parallel_axis(offset):
    return np.inner(offset, offset) * np.eye(3) - np.outer(offset, offset)


@njit(cache=True, fastmath={"contract"})
def _scatter_q_qd_sparse(beta, vm, vl, flex_q, flex_v, row_starts, cols, vals, joint_q, joint_qd):
    """Sparse S @ coords and S @ speeds directly into Newton float32 joint arrays (142 nnz)."""
    n_rows = len(row_starts) - 1
    for r in range(n_rows):
        sq = 0.0
        sqd = 0.0
        for p in range(row_starts[r], row_starts[r + 1]):
            c = cols[p]
            w = vals[p]
            if c < 6:
                sqd += w * vm[c]
            elif c < 12:
                idx = c - 6
                sq += w * beta[idx]
                sqd += w * vl[idx]
            else:
                idx = c - 12
                sq += w * flex_q[idx]
                sqd += w * flex_v[idx]
        joint_q[r] = np.float32(sq)
        joint_qd[r] = np.float32(sqd)


@njit(cache=True, fastmath={"contract"})
def _contract_newton_sparse(
    jac, inertia, bias_view, body_ids, gravity_weights,
    S_row_starts, S_cols, S_vals,
    anc_starts, ancestors, body_coord_starts, body_coords,
    J_buf, H_out, c_out, g_out,
):
    """Fused sparse Jacobian projection, upper-triangle symmetric H = J^T I J, g, and sparse c = bias @ S."""
    for i in range(NQ):
        g_out[i] = 0.0
        c_out[i] = 0.0
        for j in range(NQ):
            H_out[i, j] = 0.0

    # Sparse c = bias_view @ S (142 nonzeros instead of 2,380!)
    n_rows = len(S_row_starts) - 1
    for r in range(n_rows):
        bv = float(bias_view[r])
        if bv != 0.0:
            for p in range(S_row_starts[r], S_row_starts[r + 1]):
                c_out[S_cols[p]] += bv * S_vals[p]

    # Per massive body: project only its active coords, apply 6x6 block inertia, accumulate upper-tri H & g
    nb = len(body_ids)
    for b in range(nb):
        body = body_ids[b]
        cs0 = body_coord_starts[b]
        cs1 = body_coord_starts[b + 1]
        for p in range(cs0, cs1):
            col = body_coords[p]
            J_buf[col, 0] = 0.0
            J_buf[col, 1] = 0.0
            J_buf[col, 2] = 0.0
            J_buf[col, 3] = 0.0
            J_buf[col, 4] = 0.0
            J_buf[col, 5] = 0.0
        for a in range(anc_starts[b], anc_starts[b + 1]):
            joint = ancestors[a]
            j0 = float(jac[body, 0, joint])
            j1 = float(jac[body, 1, joint])
            j2 = float(jac[body, 2, joint])
            j3 = float(jac[body, 3, joint])
            j4 = float(jac[body, 4, joint])
            j5 = float(jac[body, 5, joint])
            for p in range(S_row_starts[joint], S_row_starts[joint + 1]):
                col = S_cols[p]
                w = S_vals[p]
                J_buf[col, 0] += j0 * w
                J_buf[col, 1] += j1 * w
                J_buf[col, 2] += j2 * w
                J_buf[col, 3] += j3 * w
                J_buf[col, 4] += j4 * w
                J_buf[col, 5] += j5 * w

        gw = gravity_weights[b]
        m_b = float(inertia[body, 0, 0])
        I33 = float(inertia[body, 3, 3]); I34 = float(inertia[body, 3, 4]); I35 = float(inertia[body, 3, 5])
        I43 = float(inertia[body, 4, 3]); I44 = float(inertia[body, 4, 4]); I45 = float(inertia[body, 4, 5])
        I53 = float(inertia[body, 5, 3]); I54 = float(inertia[body, 5, 4]); I55 = float(inertia[body, 5, 5])

        for pi in range(cs0, cs1):
            ci = body_coords[pi]
            x0 = J_buf[ci, 0]; x1 = J_buf[ci, 1]; x2 = J_buf[ci, 2]
            x3 = J_buf[ci, 3]; x4 = J_buf[ci, 4]; x5 = J_buf[ci, 5]
            g_out[ci] += gw * x2
            # Apply COM world spatial inertia to column ci
            y0 = m_b * x0
            y1 = m_b * x1
            y2 = m_b * x2
            y3 = I33 * x3 + I34 * x4 + I35 * x5
            y4 = I43 * x3 + I44 * x4 + I45 * x5
            y5 = I53 * x3 + I54 * x4 + I55 * x5
            for pj in range(pi, cs1):
                cj = body_coords[pj]
                H_out[ci, cj] += (
                    y0 * J_buf[cj, 0] + y1 * J_buf[cj, 1] + y2 * J_buf[cj, 2]
                    + y3 * J_buf[cj, 3] + y4 * J_buf[cj, 4] + y5 * J_buf[cj, 5]
                )

    for i in range(NQ):
        for j in range(i + 1, NQ):
            H_out[j, i] = H_out[i, j]


@njit(cache=True,fastmath={'contract'})
def _project_massive_jacobians(jac,body_ids,projection,columns,starts,ancestors,projected):
    """Project only ancestor Jacobian columns with nonzero modal weights, in native column order."""
    projected.fill(0.)
    for b in range(len(body_ids)):
        body=body_ids[b]
        for a in range(starts[b],starts[b+1]):
            joint=ancestors[a]
            for k in range(columns.shape[1]):
                coord=columns[joint,k]
                if coord<0:break
                weight=projection[joint,coord]
                for row in range(6):
                    projected[b,row,coord]+=jac[body,row,joint]*weight


@njit(cache=True, fastmath={"contract"})
def _apply_com_inertia(inertia, bodies, jac, result):
    """Multiply the COM Jacobians by Newton's block-diagonal world inertias."""
    for i, body in enumerate(bodies):
        tensor = inertia[body]
        for row in range(3):
            for j in range(NQ):
                result[i, row, j] = tensor[0, 0] * jac[i, row, j]
        for row in range(3, 6):
            for j in range(NQ):
                value = 0.
                for axis in range(3, 6):
                    value += tensor[row, axis] * jac[i, axis, j]
                result[i, row, j] = value


class FlexibleArmSpatial:
    """A native CPU Newton articulation with modal projections for the hollow beams."""

    def __init__(self, payload_kg=0.0, *, include_tool_adapter=None, payload_com_link6=None, payload_inertia_link6=None, arm_calibration=None):
        rigid = ArmSpatial(payload_kg, include_tool_adapter=include_tool_adapter, arm_calibration=arm_calibration)
        self.robot, self.sign = rigid.robot, rigid.sign
        self.beams = beam_elements()
        self.stiffness = np.zeros((22, 22))
        self.flex_names = []
        self._parents, self._origins, self._axes, self._rows = [], [], [], []
        self._linear, self._labels, self._attached = [], [], []
        self._links = []
        self._housings = []
        self._beam_end = {}
        joints = self.robot.data["joints"]
        origins = np.array([j["origin_world_zero_m"] for j in joints])
        roots = {}
        parent = -1
        for j, joint in enumerate(joints):
            axis = self.robot.axes[j]
            # At zero, the housing and output share a triad; theta describes
            # output motion relative to housing. Traverse the inverse transform
            # in reversed order for an output that is attached upstream.
            transverse = np.flatnonzero(np.abs(axis) < .5)
            t0 = 2*j
            self.stiffness[t0:t0+2, t0:t0+2] = np.eye(2)*joint["output_flange_tilt_stiffness_Nm_rad"]
            self.flex_names.extend(f"J{j+1}_tilt_{'xyz'[i]}_rad" for i in transverse)
            entries = [(6+j, axis)] + [(12+t0+i, XYZ[a]) for i, a in enumerate(transverse)]
            mount = self.sign[j]
            upstream = parent
            for coordinate, direction in (entries if mount > 0 else reversed(entries)):
                row = np.zeros(NQ)
                row[coordinate] = mount
                parent = self._joint(parent, origins[j], direction, False, row,
                                     f"J{j+1}_{coordinate}")
            self._links.append(parent)
            self._housings.append(upstream if mount > 0 else parent)
            link = j+1
            if link in self.beams:
                beam = self.beams[link]
                roots[link] = parent
                i = 12 + 5*(link-2)
                self.stiffness[i:i+5, i:i+5] = beam.stiffness
                self.flex_names.extend(f"link{link}_{name}" for name in ("ux_m","uy_m","rx_rad","ry_rad","rz_rad"))
                tip = beam.root_world0_m + XYZ[2]*beam.length_m
                parent = self._beam_joints(parent, tip, link, np.eye(5), "end")
                self._beam_end[link] = parent
        # Rearrange names to match coordinate layout (all flanges before beams).
        self.flex_names = np.array([s for s in self.flex_names if s.startswith("J")] +
                                   [s for s in self.flex_names if s.startswith("link")])
        self._main_count = len(self._parents)
        for link, beam in self.beams.items():
            for k, (s, m, center, inertia) in enumerate(beam.mass_stations(3)):
                section = beam.root_world0_m + XYZ[2]*s
                body = self._beam_joints(roots[link], section, link, beam.shape(s), f"section{k}")
                self._mass(body, m, center, inertia)
        for part in self.robot.data["components"]:
            link = int(part["link"][4:])
            name = part["name"]
            if not link or name.startswith(("2-091-002", "2-091-005")):
                continue
            owner = self._housings[int(name[1])-1] if name.startswith("J") else self._links[link-1]
            self._mass(owner, part["mass_kg"], part["com_world_zero_m"], part["inertia_com_world_zero_kg_m2"])
        com = self.robot.tool if payload_com_link6 is None else np.asarray(payload_com_link6)
        inertia = np.zeros((3,3)) if payload_inertia_link6 is None else np.asarray(payload_inertia_link6)
        self._mass(self._links[-1], payload_kg, origins[-1]+com, inertia)
        # Only axial spin inertia is identified. The spherical inertia and
        # point mass used for each virtual spin are subtracted on the same
        # housing at the bearing centre. Both branches turn only about the
        # housing spin axis, so all auxiliary transverse motion cancels even
        # while the physical flange tilts. CAD output-side parts retain their
        # own measured transverse inertia and follow that tilting flange.
        auxiliary = .001
        for j, center in enumerate(origins):
            housing = self._housings[j]
            for label, coordinate, axial in (("rotor", j, rigid.jr[j]), ("hub", 6+j, rigid.jl[j])):
                inertia = axial*np.eye(3)
                self._mass(housing, -auxiliary, center, -inertia)
                row = np.zeros(NQ)
                row[coordinate] = 1.0
                shaft = self._joint(housing, center, self.robot.axes[j], False, row, f"{label}{j+1}")
                self._mass(shaft, auxiliary, center, inertia)
        self._project = np.array(self._rows)
        self._inertial_scales = np.ones(len(self._attached))
        self.damping_time_s = 0.0
        if arm_calibration is not None:
            cal_doc = json.loads(Path(arm_calibration).read_text(encoding="utf-8-sig"))
            mounts = cal_doc["joints"]
            structural = cal_doc.get("structural")
            if structural:
                from parameters.installed import apply_structural_stiffness
                apply_structural_stiffness(self, structural)
                self.damping_time_s = float(structural.get("damping_time_s", 0.0))
            for axis in range(6):
                scale = mounts.get(f"J{axis+1}", {}).get("downstream_body_inertia_scale", 1.)
                if scale == 1.:
                    continue
                for body, parts in enumerate(self._attached):
                    if not parts or self._labels[body].startswith(("rotor", "hub")):
                        continue
                    ancestor = body
                    while ancestor >= 0 and self._project[ancestor, 6+axis] == 0:
                        ancestor = self._parents[ancestor]
                    if ancestor >= 0:
                        self._attached[body] = [(m*scale, c, inertia*scale) for m,c,inertia in parts]
                        self._inertial_scales[body] *= scale
        self._offsets = np.array([p - (self._origins[parent] if parent >= 0 else 0.0)
                                  for p, parent in zip(self._origins, self._parents)])
        self._parents = np.array(self._parents)
        self._axes = np.array(self._axes)
        self._cardinal = np.where((np.count_nonzero(self._axes, axis=1) == 1)
                                  & (abs(self._axes).max(axis=1) == 1.),
                                  abs(self._axes).argmax(axis=1), -1)
        self._linear = np.array(self._linear)
        self._model = None

    def _joint(self, parent, point, axis, linear, row, label):
        i = len(self._parents)
        self._parents.append(parent)
        self._origins.append(np.asarray(point))
        self._axes.append(axis)
        self._rows.append(row)
        self._labels.append(label)
        self._linear.append(linear)
        self._attached.append([])
        return i

    def _beam_joints(self, parent, point, link, shape, label):
        for i, axis in enumerate((0, 1, 0, 1, 2)):
            row = np.zeros(NQ)
            start = 24 + (link-2)*5
            row[start:start+5] = shape[i]
            parent = self._joint(parent, point, XYZ[axis], i < 2, row, f"beam{link}_{label}_{i}")
        return parent

    def _mass(self, body, mass, point, inertia):
        if body >= 0 and mass != 0.0:
            self._attached[body].append((mass, np.asarray(point), np.asarray(inertia)))

    def _newton_tree(self):
        builder = newton.ModelBuilder(gravity=(0., 0., -9.80665))
        joints = []
        with_mass = []
        for i, parts in enumerate(self._attached):
            m, com, inertia = 0.0, np.zeros(3), np.zeros((3, 3))
            if parts:
                m = sum(x[0] for x in parts)
                center = sum(mass*point for mass, point, _ in parts) / m
                inertia = sum(tensor + mass*_parallel_axis(point-center) for mass, point, tensor in parts)
                com = center-self._origins[i]
                with_mass.append(i)
            body = builder.add_link(mass=m, com=wp.vec3(*com), inertia=wp.mat33(*inertia.ravel()),
                                    lock_inertia=True, label=self._labels[i])
            joint = builder.add_joint_prismatic if self._linear[i] else builder.add_joint_revolute
            joints.append(joint(int(self._parents[i]), body, axis=wp.vec3(*self._axes[i]),
                                parent_xform=wp.transform(wp.vec3(*self._offsets[i]), wp.quat_identity()),
                                target_ke=0., target_kd=0., damping=0., armature=0.,
                                limit_ke=0., limit_kd=0., label=self._labels[i]))
        builder.add_articulation(joints, label="six_modules_with_elastic_structure")
        return builder, with_mass

    def _build(self):
        builder, with_mass = self._newton_tree()
        self._model = builder.finalize(device="cpu")
        self._state = self._model.state()
        n = self._model.body_count
        self._jac = wp.zeros((1, 6*n, n), dtype=wp.float32, device="cpu")
        self._motion = wp.zeros(n, dtype=wp.spatial_vector, device="cpu")
        self._body_i = wp.zeros(n, dtype=wp.spatial_matrix, device="cpu")
        self._velocity_bias = wp.zeros(n, dtype=wp.float32, device="cpu")
        self._massive = np.array(with_mass)
        self._m = self._model.body_mass.numpy()[self._massive].astype(float)
        self._joint_q = self._state.joint_q.numpy()
        self._joint_qd = self._state.joint_qd.numpy()
        self._jac_view = self._jac.numpy().reshape(self._model.body_count, 6, -1)
        self._inertia_view = self._body_i.numpy()
        self._bias_view = self._velocity_bias.numpy()
        # The section-mode map and the Newton tree are fixed for the life of this model.
        S=self._project
        self._columns=np.full((len(S),np.count_nonzero(S,axis=1).max()),-1,dtype=np.int32)
        for i,row in enumerate(S):
            cols=np.flatnonzero(row)
            self._columns[i,:len(cols)]=cols
        paths=[]
        for body in self._massive:
            chain=[]
            while body>=0:
                chain.append(body)
                body=self._parents[body]
            paths.append(chain[::-1])
        self._ancestor_starts=np.cumsum([0]+[len(path) for path in paths])
        self._ancestors=np.concatenate(paths)
        # Precompute CSR sparsity of S (142 nnz) and per-massive-body active coordinates
        s_starts = [0]
        s_cols, s_vals = [], []
        for row in S:
            nz = np.flatnonzero(row)
            s_cols.extend(nz.tolist())
            s_vals.extend(row[nz].tolist())
            s_starts.append(len(s_cols))
        self._S_row_starts = np.array(s_starts, dtype=np.int32)
        self._S_cols = np.array(s_cols, dtype=np.int32)
        self._S_vals = np.array(s_vals, dtype=np.float64)
        bc_starts = [0]
        bc_cols = []
        for path in paths:
            active = sorted({int(c) for jnt in path for c in np.flatnonzero(S[jnt])})
            bc_cols.extend(active)
            bc_starts.append(len(bc_cols))
        self._body_coord_starts = np.array(bc_starts, dtype=np.int32)
        self._body_coords = np.array(bc_cols, dtype=np.int32)
        self._J_scratch = np.zeros((NQ, 6), dtype=np.float64)
        self._H_out = np.zeros((NQ, NQ), dtype=np.float64)
        self._c_out = np.zeros(NQ, dtype=np.float64)
        self._g_out = np.zeros(NQ, dtype=np.float64)
        self._projected_jac=np.empty((len(paths),6,NQ))
        self._mass_jac=np.empty_like(self._projected_jac)
        self._coordinates=np.zeros(NQ)
        self._speeds=np.zeros(NQ)
        self._gravity_weights=self._m*9.80665/self._inertial_scales[self._massive]
        self._dynamics = CachedNewtonDynamics(self._model, self._state,
            jacobian=self._jac, body_spatial_inertia=self._body_i,
            coriolis_force=self._velocity_bias)

    def newton_terms(self, beta, vm, vl, flex_q, flex_v):
        """Evaluate all 34 coordinates with cached Newton kernels and fused sparse contraction."""
        if self._model is None:
            self._build()
        _scatter_q_qd_sparse(
            beta, vm, vl, flex_q, flex_v,
            self._S_row_starts, self._S_cols, self._S_vals,
            self._joint_q, self._joint_qd,
        )
        self._dynamics.step()
        _contract_newton_sparse(
            self._jac_view, self._inertia_view, self._bias_view,
            self._massive, self._gravity_weights,
            self._S_row_starts, self._S_cols, self._S_vals,
            self._ancestor_starts, self._ancestors,
            self._body_coord_starts, self._body_coords,
            self._J_scratch, self._H_out, self._c_out, self._g_out,
        )
        return self._H_out, self._c_out, self._g_out

    def newton_terms_reference(self, beta, vm, vl, flex_q, flex_v):
        """M, c and g for the 34 coordinates (M*qdd + c + g = applied).

        Newton COM Jacobians are projected before multiplication to avoid
        forming a dense mass matrix for redundant section coordinates.
        """
        from newton._src.sim.articulation import compute_body_spatial_inertia
        if self._model is None:
            self._build()
        m, state = self._model, self._state
        S = self._project
        state.joint_q.assign((S @ np.r_[np.zeros(6), beta, flex_q]).astype(np.float32))
        state.joint_qd.assign((S @ np.r_[vm, vl, flex_v]).astype(np.float32))
        newton.eval_fk(m, state.joint_q, state.joint_qd, state)
        newton.eval_jacobian(m, state, J=self._jac, joint_S_s=self._motion)
        newton.eval_inverse_dynamics_passive(m, state, coriolis_force=self._velocity_bias)
        wp.launch(compute_body_spatial_inertia, dim=m.body_count, device="cpu",
                  inputs=[m.body_inertia, m.body_mass, state.body_q], outputs=[self._body_i])
        J = self._jac.numpy().reshape(m.body_count, 6, -1)[self._massive] @ S
        I = self._body_i.numpy()[self._massive]
        H = J.reshape(-1, NQ).T @ (I @ J).reshape(-1, NQ)
        g = self._gravity_weights @ J[:, 2, :]
        return H, self._velocity_bias.numpy() @ S, g

    def _poses(self, q_urdf, flex, selection, tip):
        q, f = np.atleast_2d(q_urdf), np.atleast_2d(flex)
        start = self._main_count
        points = np.empty((len(q), len(selection), 3))
        rotations = np.empty((len(q), len(selection), 3, 3))
        # Keep workspace bounded for full-rate (200k sample) traces.
        for begin in range(0, len(q), 4096):
            chunk = slice(begin, begin+4096)
            angles = np.column_stack((q[chunk]*self.sign, f[chunk]))
            values = np.ascontiguousarray(angles @ self._project[:start, 6:].T)
            points[chunk], rotations[chunk] = _section_poses(values, self._parents[:start],
                    self._offsets[:start], self._axes[:start], self._cardinal[:start],
                    self._linear[:start], selection, tip)
        return points, rotations

    def gravity_equilibrium(self, beta, terms=None):
        """Static structural displacement at fixed measured output angles (module-local rad)."""
        terms = self.newton_terms if terms is None else terms
        flex = np.zeros(len(self.flex_names))
        rest = np.zeros(6)
        rest_flex = np.zeros_like(flex)
        for _ in range(12):
            gravity = terms(beta, rest, rest, flex, rest_flex)[2]
            imbalance = self.stiffness @ flex + gravity[12:]
            if np.max(np.abs(imbalance)) < 1e-4:
                return flex
            flex -= np.linalg.solve(self.stiffness, imbalance)
        raise ArithmeticError("Structural gravity equilibrium did not converge.")

    def poses(self, q_urdf, flex):
        """Batch TCP world positions and final CAD link-frame rotations."""
        p, r = self._poses(q_urdf, flex, np.array(self._links[-1:]), self.robot.tool)
        if np.ndim(q_urdf) == 1:
            return p[0, 0], r[0, 0]
        return p[:, 0], r[:, 0]

    def link_poses(self, q_urdf, flex):
        """CAD link origins/rotations; beam meshes use their proximal frame."""
        p, r = self._poses(q_urdf, flex, np.array(self._links), np.zeros(3))
        if np.ndim(q_urdf) == 1:
            return p[0], r[0]
        return p, r

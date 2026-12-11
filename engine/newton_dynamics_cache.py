"""Persistent Warp launch plan for Newton 1.7 passive articulated dynamics.

Bind one model, state, and output arrays, then call step() after updating joint_q
and joint_qd in place. Every step evaluates the same Newton FK, Jacobian, mass,
gravity and Coriolis kernels at the current state. Workspace allocation, kernel
argument packing, and constant body-frame inertias are prepared once.

The binding owns its scratch arrays. Rebuild it when topology, mass/inertia, or
the bound state/output array objects change. This adapter uses Newton 1.7's
internal kernels; validation against its public API lives in
06_experiments/test_newton_dynamics_cache.py. Kernel call conventions follow
Newton's Apache-2.0 inverse_dynamics.py and articulation.py implementations.
"""
import numpy as np
import warp as wp

from newton._src.sim import articulation as articulation
from newton._src.sim.enums import BodyFlags, JointType
from newton._src.sim.inverse_dynamics import (
    _InverseDynamicsScratchBuffer,
    _compute_body_q_com_kernel,
)
from newton._src.solvers.featherstone.kernels import (
    compute_spatial_inertia,
    convert_free_distance_joint_f_internal_to_public,
    convert_free_distance_joint_qd_public_to_internal,
    eval_rigid_id,
    eval_rigid_tau,
)


class CachedNewtonDynamics:
    """A fixed-model CPU or CUDA graph with optional M/g/c/J/world-inertia outputs."""

    def __init__(self, model, state, *, mass_matrix=None, gravity_force=None,
                 coriolis_force=None, jacobian=None, body_spatial_inertia=None):
        self.model, self.state = model, state
        self.scratch = s = _InverseDynamicsScratchBuffer(
            model.body_count, model.articulation_count, model.joint_dof_count,
            model.joint_target_q.shape[0], model.max_dofs_per_articulation,
            model.max_joints_per_articulation, model.world_count, model.device,
        )
        self._commands = []
        self._launches = []
        jtypes = model.joint_type.numpy()
        self._has_free_or_dist = bool(np.any((jtypes == int(JointType.FREE)) | (jtypes == int(JointType.DISTANCE))))
        self._fk = self._record(
            articulation.eval_articulation_fk, model.articulation_count,
            [model.articulation_start, model.articulation_end, model.articulation_count,
             None, None, model.joint_articulation, state.joint_q, state.joint_qd,
             model.joint_q_start, model.joint_qd_start, model.joint_type,
             model.joint_parent, model.joint_child, model.joint_X_p, model.joint_X_c,
             model.joint_axis, model.joint_dof_dim, model.body_com, model.body_flags,
             BodyFlags.ALL], [state.body_q, state.body_qd], append=False,
        )
        if jacobian is not None or mass_matrix is not None:
            self.jacobian = J = s.J if jacobian is None else jacobian
            self._commands.append(J.zero_)
            self._record(
                articulation.eval_articulation_jacobian, model.articulation_count,
                [model.articulation_start, model.articulation_end, model.articulation_count,
                 None, model.joint_type, model.joint_parent, model.joint_child,
                 model.joint_ancestor, model.joint_q_start, model.joint_qd_start,
                 model.joint_X_p, model.joint_axis, state.joint_q, model.joint_dof_dim,
                 state.body_q, model.body_com], [J, s.joint_S_s],
            )
        if mass_matrix is not None or body_spatial_inertia is not None:
            # This COM/world tensor is kept separate from RNEA's solve-origin
            # tensor, so a flexible model can project it after step() returns.
            self.body_spatial_inertia = inertia = (
                wp.empty(model.body_count, dtype=wp.spatial_matrix, device=model.device)
                if body_spatial_inertia is None else body_spatial_inertia
            )
            self._record(
                articulation.compute_body_spatial_inertia, model.body_count,
                [model.body_inertia, model.body_mass, state.body_q], [inertia],
            )
        if mass_matrix is not None:
            self._commands.append(mass_matrix.zero_)
            self._record(
                articulation.eval_articulation_mass_matrix, model.articulation_count,
                [model.articulation_start, model.articulation_end, model.articulation_count,
                 None, model.joint_child, model.joint_qd_start, inertia, J], [mass_matrix],
            )
        if gravity_force is not None or coriolis_force is not None:
            # Material body-frame spatial inertia is invariant for a bound model.
            self._record(compute_spatial_inertia, model.body_count,
                         [model.body_inertia, model.body_mass], [s.body_I_m],
                         append=False).launch()
            self._record(_compute_body_q_com_kernel, model.body_count,
                         [state.body_q, model.body_com], [s.body_q_com])
        if gravity_force is not None:
            self._rnea(s.zeros_dof, model.gravity, gravity_force)
        if coriolis_force is not None:
            self._rnea(state.joint_qd, s.zero_gravity, coriolis_force)
        # Bind the same kernels and buffer clears into one native graph replay.
        # FK still reads the live coordinates and velocities on every call.
        with wp.ScopedCapture(device=model.device, force_module_load=False) as capture:
            self.eval_fk()
            self.eval_dynamics()
        self._step_graph = capture.graph

    def _record(self, kernel, dim, inputs, outputs, *, append=True):
        command = wp.launch(kernel, dim=dim, inputs=inputs, outputs=outputs,
                            device=self.model.device, record_cmd=True)
        self._launches.append(command)
        if append:
            self._commands.append(command.launch)
        return command

    def _rnea(self, joint_qd, gravity, output):
        m, state, s = self.model, self.state, self.scratch
        self._commands.extend((s.body_ft_s.zero_, output.zero_))
        if self._has_free_or_dist:
            self._record(
                convert_free_distance_joint_qd_public_to_internal, m.joint_count,
                [m.joint_type, m.joint_parent, m.joint_child, m.joint_qd_start,
                 m.joint_X_p, state.body_q, m.body_com, joint_qd], [s.joint_qd_internal],
            )
            qd_in = s.joint_qd_internal
        else:
            qd_in = joint_qd
        self._record(
            eval_rigid_id, m.articulation_count,
            [None, m.articulation_start, m.articulation_end, m.joint_type,
             m.joint_parent, m.joint_child, m.joint_q_start, m.joint_qd_start,
             state.joint_q, qd_in, m.joint_axis, m.joint_dof_dim,
             s.body_I_m, state.body_q, s.body_q_com, m.joint_X_p, m.body_world, gravity],
            [s.body_qd_fk, s.joint_S_s, s.body_solve_origin, s.body_I_s,
             s.body_v_s, s.body_f_s, s.body_a_s],
        )
        self._record(
            eval_rigid_tau, m.articulation_count,
            [None, m.articulation_start, m.articulation_end, m.joint_type,
             m.joint_parent, m.joint_child, m.joint_q_start, m.joint_qd_start,
             m.joint_target_q_start, m.joint_dof_dim, s.zeros_target_q, s.zeros_dof,
             state.joint_q, qd_in, s.zeros_dof, s.zeros_dof, s.zeros_dof,
             m.joint_limit_lower, m.joint_limit_upper, s.zeros_dof, s.zeros_dof,
             s.zeros_dof, s.joint_S_s, s.body_q_com, s.body_solve_origin,
             s.body_f_s, s.zeros_body], [s.body_ft_s, output],
        )
        # Note: convert_free_distance_joint_f_internal_to_public also flips RNEA's
        # internal -bias sign to public +bias for revolute/prismatic joints.
        self._record(
            convert_free_distance_joint_f_internal_to_public, m.joint_count,
            [m.joint_type, m.joint_parent, m.joint_child, m.joint_qd_start,
             m.joint_articulation, None, m.joint_X_p, state.body_q, s.body_q_com,
             m.body_mass, joint_qd], [output],
        )

    def eval_fk(self):
        """Update bound state body poses/velocities from its current q and qd."""
        self._fk.launch()

    def eval_dynamics(self):
        """Evaluate requested outputs using already synchronized body poses."""
        for command in self._commands:
            command()

    def step(self):
        """Evaluate FK and every requested dynamic quantity at this control tick."""
        wp.capture_launch(self._step_graph)

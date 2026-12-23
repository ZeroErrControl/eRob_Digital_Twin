"""Replay Newton's public dynamics calls in a Warp graph for a fixed tree.

Update joint_q and joint_qd in place between steps. Rebuild the graph when
the topology or the bound arrays change.
"""
import newton
import warp as wp


@wp.kernel
def _world_com_inertia(
    mass: wp.array(dtype=float),
    inertia: wp.array(dtype=wp.mat33),
    pose: wp.array(dtype=wp.transform),
    out: wp.array(dtype=wp.spatial_matrix),
):
    # Newton's COM Jacobian stacks linear then angular velocity. Its metric
    # is diag(m I, R I_com R^T), with no parallel-axis shift.
    b = wp.tid()
    rotation = wp.quat_to_matrix(wp.transform_get_rotation(pose[b]))
    tensor = rotation * inertia[b] * wp.transpose(rotation)
    spatial = wp.spatial_matrix()
    for row in range(3):
        spatial[row, row] = mass[b]
        for col in range(3):
            spatial[row + 3, col + 3] = tensor[row, col]
    out[b] = spatial


def eval_world_com_inertia(model, state, out):
    """Form the per-body blocks for sparse projection without building a dense joint matrix."""
    wp.launch(
        _world_com_inertia, dim=model.body_count,
        inputs=[model.body_mass, model.body_inertia, state.body_q],
        outputs=[out], device=model.device,
    )


class CachedNewtonDynamics:
    """Bind public Newton evaluations to live state and requested output buffers."""

    def __init__(self, model, state, *, mass_matrix=None, gravity_force=None,
                 coriolis_force=None, jacobian=None, body_spatial_inertia=None):
        self.model, self.state = model, state
        self.jacobian = jacobian
        self.body_spatial_inertia = body_spatial_inertia
        self.mass_matrix = mass_matrix
        self.gravity_force = gravity_force
        self.coriolis_force = coriolis_force
        # Record the public operations once. Newton supplies the kernel arguments
        # and temporary buffers for the installed version.
        with wp.ScopedCapture(device=model.device, force_module_load=False) as capture:
            self.eval_fk()
            self.eval_dynamics()
        self._step_graph = capture.graph

    def eval_fk(self):
        """Update body poses and velocities from the current joint state."""
        state = self.state
        newton.eval_fk(self.model, state.joint_q, state.joint_qd, state)

    def eval_dynamics(self):
        """Evaluate requested quantities with synchronized body poses."""
        model, state = self.model, self.state
        if self.jacobian is not None:
            newton.eval_jacobian(model, state, J=self.jacobian)
        if self.body_spatial_inertia is not None:
            eval_world_com_inertia(model, state, self.body_spatial_inertia)
        if self.mass_matrix is not None:
            newton.eval_mass_matrix(model, state, H=self.mass_matrix, J=self.jacobian)
        if self.gravity_force is not None or self.coriolis_force is not None:
            newton.eval_inverse_dynamics_passive(
                model, state, gravity_force=self.gravity_force, coriolis_force=self.coriolis_force,
            )

    def step(self):
        """Evaluate FK and all requested dynamics at the current coordinates."""
        wp.capture_launch(self._step_graph)

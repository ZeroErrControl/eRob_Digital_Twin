"""Compare the cached six-axis dynamics with Newton's dense public API.

Run from the repository root with python -m unittest discover -s tests.
"""
import unittest

import numpy as np

from engine.arm_flexible_spatial import FlexibleArmSpatial
from engine.zeroerr_plant import newton, wp


class NewtonDynamicsTest(unittest.TestCase):
    def test_changing_state_and_payload(self):
        for kg in (0.0, 1.0, 5.0):
            arm = FlexibleArmSpatial(payload_kg=kg)
            arm._build()
            model, projection = arm._model, arm._project
            state = model.state()
            n = model.joint_dof_count
            mass = wp.empty((1, n, n), dtype=float, device=model.device)
            gravity = wp.empty(n, dtype=float, device=model.device)
            bias = wp.empty_like(gravity)

            # Reuse the same graph through motion, reversal and a return to rest.
            rng = np.random.default_rng(42)
            q = rng.uniform(-1.5, 1.5, 6)
            vm = rng.uniform(-100.0, 100.0, 6)
            vl = rng.uniform(-1.0, 1.0, 6)
            flex = rng.normal(0.0, 0.0003, 22)
            flex_rate = rng.normal(0.0, 0.01, 22)
            for pose, speed in ((0, 0), (1, 1), (-1, -1), (1, 0), (0, 0)):
                with self.subTest(payload_kg=kg, pose=pose, speed=speed):
                    args = (q * pose, vm * speed, vl * speed, flex * pose, flex_rate * speed)
                    h, c, g = arm.newton_terms(*args)

                    # Independently project the full joint tree after Newton's solve.
                    coords = np.r_[np.zeros(6), args[0], args[3]]
                    speeds = np.r_[args[1], args[2], args[4]]
                    state.joint_q.assign((projection @ coords).astype(np.float32))
                    state.joint_qd.assign((projection @ speeds).astype(np.float32))
                    newton.eval_fk(model, state.joint_q, state.joint_qd, state)
                    newton.eval_inverse_dynamics_passive(
                        model, state, mass_matrix=mass, gravity_force=gravity, coriolis_force=bias,
                    )
                    # The dense tree sums in float32. The sparse path projects in float64.
                    np.testing.assert_allclose(h, projection.T @ mass.numpy()[0] @ projection,
                                               rtol=5e-6, atol=2e-6)
                    np.testing.assert_allclose(c, bias.numpy() @ projection, rtol=5e-6, atol=1e-7)
                    np.testing.assert_allclose(g, gravity.numpy() @ projection, rtol=5e-6, atol=5e-6)

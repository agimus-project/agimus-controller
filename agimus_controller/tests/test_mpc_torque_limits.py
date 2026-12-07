import unittest

import numpy as np
from agimus_controller.mpc import MPC, clamp_torques


class TestClampTorques(unittest.TestCase):
    def test_within_limits_unchanged(self):
        u = np.array([1.0, -2.0, 3.0])
        out, clamped = clamp_torques(u, np.array([5.0, 5.0, 5.0]))
        np.testing.assert_array_equal(out, u)
        self.assertFalse(clamped)

    def test_clamps_per_joint(self):
        u = np.array([43718.6, -120.0, 3.0])
        out, clamped = clamp_torques(u, np.array([40.0, 60.0, 2.0]))
        np.testing.assert_array_equal(out, [40.0, -60.0, 2.0])
        self.assertTrue(clamped)

    def test_column_vector_shape_kept(self):
        u = np.array([[100.0], [-100.0]])
        out, clamped = clamp_torques(u, np.array([10.0, 20.0]))
        self.assertEqual(out.shape, (2, 1))
        np.testing.assert_array_equal(out, [[10.0], [-20.0]])
        self.assertTrue(clamped)

    def test_non_finite_sanitized(self):
        u = np.array([np.nan, np.inf, -np.inf])
        out, clamped = clamp_torques(u, np.array([10.0, 20.0, 30.0]))
        np.testing.assert_array_equal(out, [0.0, 20.0, -30.0])
        self.assertTrue(clamped)

    def test_no_limits_only_sanitizes(self):
        u = np.array([1e6, np.nan])
        out, clamped = clamp_torques(u, None)
        np.testing.assert_array_equal(out, [1e6, 0.0])
        self.assertTrue(clamped)
        out, clamped = clamp_torques(np.array([1e6]), None)
        self.assertFalse(clamped)

    def test_input_not_modified(self):
        u = np.array([100.0])
        clamp_torques(u, np.array([1.0]))
        self.assertEqual(u[0], 100.0)


class TestMPCWarmStartClamp(unittest.TestCase):
    def test_clamp_controls(self):
        mpc = MPC()
        mpc.set_torque_limits([10.0, 20.0])
        us = [np.array([5.0, 5.0]), np.array([2e5, -2e5])]
        out, clamped = mpc.clamp_controls(us)
        self.assertTrue(clamped)
        np.testing.assert_array_equal(out[0], [5.0, 5.0])
        np.testing.assert_array_equal(out[1], [10.0, -20.0])

    def test_disabled(self):
        mpc = MPC()
        mpc.set_torque_limits(None)
        out, clamped = mpc.clamp_controls([np.array([2e5])])
        self.assertFalse(clamped)
        np.testing.assert_array_equal(out[0], [2e5])

    def test_invalid_limits_rejected(self):
        mpc = MPC()
        for bad in ([0.0, 1.0], [-1.0], [np.nan]):
            with self.assertRaises(ValueError):
                mpc.set_torque_limits(bad)

    def test_run_clamps_warm_start(self):
        """run() hands the clamped warm start controls to the solver."""

        class FakeOCP:
            dt = 0.01
            n_controls = 2
            debug_data = None

            def set_reference_weighted_trajectory(self, ref):
                pass

            def solve(self, x0, x_init, u_init):
                self.u_init = u_init

            ocp_results = None

        class FakeWarmStart:
            def generate(self, initial_state, ref):
                return (
                    np.zeros(2),
                    [np.zeros(2)] * 3,
                    [np.array([1e4, -1e4]), np.array([np.nan, 1.0])],
                )

            def update_previous_solution(self, res):
                pass

        class FakePoint:
            id = 0

        class FakeWeightedPoint:
            point = FakePoint()

        class FakeBuffer(list):
            def clear_past(self):
                pass

        mpc = MPC()
        ocp = FakeOCP()
        mpc.setup(ocp=ocp, warm_start=FakeWarmStart(), buffer=FakeBuffer())
        mpc._extract_horizon_from_buffer = lambda: [FakeWeightedPoint()] * 3
        mpc._buffer.extend([FakeWeightedPoint()] * 3)
        mpc.set_torque_limits([50.0, 60.0])
        mpc.run(initial_state=None, current_time_ns=0)
        np.testing.assert_array_equal(ocp.u_init[0], [50.0, -60.0])
        np.testing.assert_array_equal(ocp.u_init[1], [0.0, 1.0])
        self.assertTrue(mpc.warm_start_clamped)


if __name__ == "__main__":
    unittest.main()

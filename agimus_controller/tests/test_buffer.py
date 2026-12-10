from copy import deepcopy
import numpy as np
from random import randint
import unittest

from agimus_controller.ocp_param_base import DTFactorsNSeq
from agimus_controller.trajectory import (
    ConstantTrajectoryBuffer,
    RollingTrajectoryBuffer,
    TrajectoryBuffer,
    TrajectoryPoint,
    TrajectoryPointWeights,
    WeightedTrajectoryPoint,
    interpolate_weights,
    rolling_terminal_factor,
)


class TestTrajectoryBuffer(unittest.TestCase):
    """
    TestOCPParamsCrocoBase unittests parameters settters and getters of OCPParamsBaseCrocoCroco class.
    """

    def __init__(self, methodName="runTest"):
        super().__init__(methodName)
        self.nv = randint(10, 100)  # Number of dof in the robot velocity
        self.nq = self.nv + 1  # Number of dof in the robot configuration

        self.trajectory_size = 100
        self.n_controls = 10
        self.dt_factor_n_seq = DTFactorsNSeq(factors=[1], n_steps=[self.n_controls])
        self.dt = 0.01
        self.dt_ns = int(1e9 * self.dt)

    def generate_random_weighted_states(self, time_ns):
        """
        Generate random data for the TrajectoryPointWeights.
        """
        return WeightedTrajectoryPoint(
            point=TrajectoryPoint(
                time_ns=time_ns,
                robot_configuration=np.random.random(self.nq),
                robot_velocity=np.random.random(self.nv),
                robot_acceleration=np.random.random(self.nv),
                robot_effort=np.random.random(self.nv),
            ),
            weights=TrajectoryPointWeights(
                w_robot_configuration=np.random.random(self.nv),
                w_robot_velocity=np.random.random(self.nv),
                w_robot_acceleration=np.random.random(self.nv),
                w_robot_effort=np.random.random(self.nv),
            ),
        )

    def test_append_data(self):
        """
        Test adding points to the buffer.
        """
        obj = TrajectoryBuffer(self.dt_factor_n_seq)
        times_ns = np.arange(
            0, 30 * self.trajectory_size * self.dt_ns, self.dt_ns, dtype=int
        )
        for time_ns in times_ns:
            obj.append(self.generate_random_weighted_states(time_ns))

        self.assertEqual(len(obj), times_ns.size)

    def test_clear_past(self):
        """
        Test clearing the past of the buffer.
        """
        obj = TrajectoryBuffer(self.dt_factor_n_seq)
        times_ns = np.arange(
            0, 30 * self.trajectory_size * self.dt_ns, self.dt_ns, dtype=int
        )
        for time_ns in times_ns:
            obj.append(self.generate_random_weighted_states(time_ns))

        obj.clear_past()
        self.assertEqual(len(obj), times_ns.size - 1)
        obj.clear_past()
        self.assertEqual(len(obj), times_ns.size - 2)
        obj.clear_past()
        self.assertEqual(len(obj), times_ns.size - 3)

    def test_compute_horizon_index(self):
        """
        Test computing the time indexes from dt_factor_n_seq.
        """
        dt_factor_n_seq = DTFactorsNSeq(
            factors=[1, 2, 3, 4, 5], n_steps=[2, 2, 2, 2, 2]
        )
        obj = TrajectoryBuffer(dt_factor_n_seq)

        indexes_out = obj.compute_horizon_indexes()
        indexes_test = [0, 1, 2, 4, 6, 9, 12, 16, 20, 25, 30]
        np.testing.assert_equal(indexes_out, indexes_test)

    def test_horizon(self):
        """
        Test computing the horizon from the dt_factor_n_seq format.
        """
        obj = TrajectoryBuffer(self.dt_factor_n_seq)
        times_ns = np.arange(
            0, 30 * self.trajectory_size * self.dt_ns, self.dt_ns, dtype=int
        )
        for time_ns in times_ns:
            obj.append(self.generate_random_weighted_states(time_ns))

        horizon = obj.horizon
        self.assertEqual(len(horizon), self.n_controls + 1)
        np.testing.assert_array_equal(
            deepcopy(horizon),
            obj[: self.n_controls + 1],
        )

    def test_horizon_with_more_complex_dt_factor_n_seq(self):
        """
        Test computing the horizon from complex dt_factor_n_seq.
        """
        dt_factor_n_seq = DTFactorsNSeq(
            factors=[1, 2, 3, 4, 5], n_steps=[2, 2, 2, 2, 2]
        )
        horizon_indexes = [0, 1, 2, 4, 6, 9, 12, 16, 20, 25, 30]

        obj = TrajectoryBuffer(dt_factor_n_seq)
        self.assertEqual(horizon_indexes, obj.horizon_indexes)

        # Fill the data in
        times_ns = np.arange(
            0, 30 * self.trajectory_size * self.dt_ns, self.dt_ns, dtype=int
        )
        for time_ns in times_ns:
            obj.append(self.generate_random_weighted_states(time_ns))

        # Get the horizon
        horizon = obj.horizon
        self.assertEqual(len(horizon), self.n_controls + 1)
        np.testing.assert_array_equal(
            deepcopy(obj.horizon),
            [obj[index] for index in horizon_indexes],
        )


class TestConstantTrajectoryBuffer(unittest.TestCase):
    """Unit tests for ConstantTrajectoryBuffer."""

    def __init__(self, methodName="runTest"):
        super().__init__(methodName)
        self.nv = randint(10, 100)
        self.nq = self.nv + 1
        self.n_controls = 10
        self.dt_factor_n_seq = DTFactorsNSeq(factors=[1], n_steps=[self.n_controls])
        self.dt = 0.01
        self.dt_ns = int(1e9 * self.dt)

    def _make_point(self, time_ns=0):
        return WeightedTrajectoryPoint(
            point=TrajectoryPoint(
                time_ns=time_ns,
                robot_configuration=np.random.random(self.nq),
                robot_velocity=np.random.random(self.nv),
                robot_acceleration=np.random.random(self.nv),
                robot_effort=np.random.random(self.nv),
            ),
            weights=TrajectoryPointWeights(
                w_robot_configuration=np.random.random(self.nv),
                w_robot_velocity=np.random.random(self.nv),
                w_robot_acceleration=np.random.random(self.nv),
                w_robot_effort=np.random.random(self.nv),
            ),
        )

    def test_empty_buffer_raises_on_horizon(self):
        """Accessing .horizon before any append must raise AssertionError."""
        obj = ConstantTrajectoryBuffer(self.dt_factor_n_seq)
        with self.assertRaises(AssertionError):
            _ = obj.horizon

    def test_empty_buffer_len_is_zero(self):
        """len() of an empty buffer must be 0."""
        obj = ConstantTrajectoryBuffer(self.dt_factor_n_seq)
        self.assertEqual(len(obj), 0)

    def test_len_sufficient_after_one_append(self):
        """After a single append, len() must satisfy buffer_has_enough_data for any ratio <= 3."""
        obj = ConstantTrajectoryBuffer(self.dt_factor_n_seq)
        obj.append(self._make_point())
        # len must be > horizon_indexes[-1]
        self.assertGreater(len(obj), obj.horizon_indexes[-1])

    def test_horizon_length(self):
        """horizon must return exactly n_controls + 1 elements."""
        obj = ConstantTrajectoryBuffer(self.dt_factor_n_seq)
        obj.append(self._make_point())
        self.assertEqual(len(obj.horizon), self.n_controls + 1)

    def test_horizon_all_same_object(self):
        """All elements of horizon must be the same object (no copies)."""
        obj = ConstantTrajectoryBuffer(self.dt_factor_n_seq)
        point = self._make_point()
        obj.append(point)
        horizon = obj.horizon
        for h in horizon:
            self.assertIs(h, point)

    def test_append_replaces_latest_point(self):
        """Each append replaces the stored point; horizon reflects the most recent one."""
        obj = ConstantTrajectoryBuffer(self.dt_factor_n_seq)
        for i in range(5):
            pt = self._make_point(time_ns=i * self.dt_ns)
            obj.append(pt)
        last_pt = self._make_point(time_ns=99 * self.dt_ns)
        obj.append(last_pt)
        for h in obj.horizon:
            self.assertIs(h, last_pt)

    def test_clear_past_is_noop(self):
        """clear_past must not change len() or the stored point."""
        obj = ConstantTrajectoryBuffer(self.dt_factor_n_seq)
        pt = self._make_point()
        obj.append(pt)
        length_before = len(obj)
        obj.clear_past()
        self.assertEqual(len(obj), length_before)
        self.assertIs(obj.horizon[0], pt)

    def test_getitem_always_returns_latest(self):
        """__getitem__ with any index must return the latest point."""
        obj = ConstantTrajectoryBuffer(self.dt_factor_n_seq)
        pt = self._make_point()
        obj.append(pt)
        for idx in [0, 5, 100, -1]:
            self.assertIs(obj[idx], pt)

    def test_setitem_updates_latest_point(self):
        """__setitem__ must update the stored point regardless of the index used."""
        obj = ConstantTrajectoryBuffer(self.dt_factor_n_seq)
        obj.append(self._make_point())
        new_pt = self._make_point(time_ns=42)
        obj[0] = new_pt
        for h in obj.horizon:
            self.assertIs(h, new_pt)

    def test_pop_returns_latest_point(self):
        """pop() must return the latest point (no removal occurs)."""
        obj = ConstantTrajectoryBuffer(self.dt_factor_n_seq)
        pt = self._make_point()
        obj.append(pt)
        result = obj.pop()
        self.assertIs(result, pt)
        # Point must still be accessible after pop
        self.assertIs(obj.horizon[0], pt)

    def test_complex_dt_factor_n_seq_horizon_length(self):
        """horizon length must equal sum(n_steps) + 1 for non-trivial dt_factor_n_seq."""
        dt_factor_n_seq = DTFactorsNSeq(factors=[1, 2, 3], n_steps=[3, 3, 3])
        obj = ConstantTrajectoryBuffer(dt_factor_n_seq)
        pt = self._make_point()
        obj.append(pt)
        expected_len = sum(dt_factor_n_seq.n_steps) + 1
        self.assertEqual(len(obj.horizon), expected_len)


class TestInterpolateWeights(unittest.TestCase):
    def test_end_effector_frame_missing_on_one_side(self):
        """A frame present in one point only is interpolated against zero weights."""
        w_a = np.array([2.0, 4.0])
        w_b = np.array([6.0, 8.0])
        zeros = np.zeros(2)
        kwargs = dict(
            w_robot_configuration=zeros,
            w_robot_velocity=zeros,
            w_robot_acceleration=zeros,
            w_robot_effort=zeros,
            w_forces={},
            w_end_effector_velocities={},
            w_collision_avoidance=0.0,
        )
        p1 = TrajectoryPointWeights(w_end_effector_poses={"a": w_a}, **kwargs)
        p2 = TrajectoryPointWeights(w_end_effector_poses={"b": w_b}, **kwargs)
        res = interpolate_weights(p1, p2, 0.25)
        self.assertEqual(set(res.w_end_effector_poses), {"a", "b"})
        np.testing.assert_allclose(res.w_end_effector_poses["a"], 0.75 * w_a)
        np.testing.assert_allclose(res.w_end_effector_poses["b"], 0.25 * w_b)


class TestRollingTrajectoryBuffer(unittest.TestCase):
    """Unit tests for RollingTrajectoryBuffer and rolling_terminal_factor."""

    def _make_point(self, time_ns):
        return WeightedTrajectoryPoint(
            point=TrajectoryPoint(time_ns=time_ns, robot_configuration=np.zeros(2)),
            weights=TrajectoryPointWeights(),
        )

    def test_uniform_factors(self):
        """Uniform factor 1: terminal factor is 1 (demo 07 layout)."""
        obj = RollingTrajectoryBuffer(DTFactorsNSeq(factors=[1], n_steps=[10]))
        self.assertTrue(obj.is_rolling)
        self.assertEqual(obj.terminal_factor, 1)
        self.assertEqual(obj.horizon_indexes, list(range(11)))

    def test_larger_terminal_factor(self):
        """Only the last interval is longer: indexes [0..N-1, N-1+F]."""
        obj = RollingTrajectoryBuffer(DTFactorsNSeq(factors=[1, 5], n_steps=[9, 1]))
        self.assertEqual(obj.terminal_factor, 5)
        self.assertEqual(obj.horizon_indexes, list(range(10)) + [14])

    def test_single_interval_larger_factor(self):
        """A single interval is also the last one, so any factor is allowed."""
        dt_factor_n_seq = DTFactorsNSeq(factors=[3], n_steps=[1])
        self.assertEqual(rolling_terminal_factor(dt_factor_n_seq), 3)

    def test_invalid_layouts_raise(self):
        """Any factor != 1 before the last interval cannot be rolled."""
        for factors, n_steps in (
            ([2], [10]),  # every interval is long
            ([1, 5], [8, 2]),  # the last two intervals are long
            ([2, 1], [1, 9]),  # the first interval is long
            ([1, 2, 1], [4, 1, 5]),  # a long interval in the middle
        ):
            with self.subTest(factors=factors, n_steps=n_steps):
                with self.assertRaises(ValueError):
                    RollingTrajectoryBuffer(
                        DTFactorsNSeq(factors=factors, n_steps=n_steps)
                    )

    def test_standard_and_constant_are_not_rolling(self):
        dt_factor_n_seq = DTFactorsNSeq(factors=[1], n_steps=[10])
        self.assertFalse(TrajectoryBuffer(dt_factor_n_seq).is_rolling)
        self.assertFalse(ConstantTrajectoryBuffer(dt_factor_n_seq).is_rolling)

    def test_horizon_shifts_by_one_slot_per_clear_past(self):
        """After clear_past, running node k gets what node k+1 had, which is
        what the OCP relies on when it rolls its running models, and the
        terminal node reads F slots after the last running node."""
        n, factor = 5, 4
        obj = RollingTrajectoryBuffer(
            DTFactorsNSeq(factors=[1, factor], n_steps=[n - 1, 1])
        )
        for t in range(30):
            obj.append(self._make_point(t))
        before = [wp.point.time_ns for wp in obj.horizon]
        self.assertEqual(before, list(range(n)) + [n - 1 + factor])
        obj.clear_past()
        after = [wp.point.time_ns for wp in obj.horizon]
        self.assertEqual(after[:-2], before[1:-1])
        self.assertEqual(after[-2], before[-2] + 1)
        self.assertEqual(after[-1], after[-2] + factor)

    def test_horizon_pads_until_n_plus_factor_points(self):
        n, factor = 5, 4
        obj = RollingTrajectoryBuffer(
            DTFactorsNSeq(factors=[1, factor], n_steps=[n - 1, 1])
        )
        for t in range(n - 1 + factor):
            obj.append(self._make_point(t))
        # One point short: the terminal node falls back on the last point.
        self.assertEqual(obj.horizon[-1].point.time_ns, n - 2 + factor)
        obj.append(self._make_point(n - 1 + factor))
        self.assertEqual(len(obj.horizon), n + 1)
        self.assertEqual(obj.horizon[-1].point.time_ns, n - 1 + factor)


if __name__ == "__main__":
    unittest.main()

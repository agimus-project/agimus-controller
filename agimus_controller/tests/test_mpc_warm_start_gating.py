"""Warm start gating of MPC.run: a failed solution is not used as warm start,
the last accepted one is shifted again instead."""

import unittest

import numpy as np

from agimus_controller.mpc import MPC
from agimus_controller.mpc_data import OCPResults

N = 4  # controls
NX = 2


def results(tag: float, nan: bool = False) -> OCPResults:
    """Solution whose node i state is [tag, i] and control [tag + i]."""
    xs = [np.array([tag, float(i)]) for i in range(N + 1)]
    us = [np.array([tag + i]) for i in range(N)]
    if nan:
        us[1] = np.array([np.nan])
    return OCPResults(
        states=xs, ricatti_gains=[np.zeros((1, NX))] * N, feed_forward_terms=us
    )


class FakeOCP:
    dt = 0.01
    n_controls = N
    debug_data = None

    def __init__(self, solutions):
        # (OCPResults, kkt) returned by the successive solves.
        self._solutions = list(solutions)
        self.ocp_results = None
        self.last_kkt = None
        self.warm_starts = []

    def set_reference_weighted_trajectory(self, ref):
        pass

    def solve(self, x0, x_init, u_init):
        self.warm_starts.append(
            ([x.copy() for x in x_init], [u.copy() for u in u_init])
        )
        self.ocp_results, self.last_kkt = self._solutions.pop(0)


class ShiftingWarmStart:
    """Like WarmStartShiftPreviousSolution with a constant time step: the
    stored solution is shifted in place by one node at every generate()."""

    def __init__(self, initial: OCPResults):
        self._previous_solution = initial

    def update_previous_solution(self, solution):
        self._previous_solution = solution

    def generate(self, initial_state, reference):
        xs, us = (
            self._previous_solution.states,
            self._previous_solution.feed_forward_terms,
        )
        for i in range(N):
            xs[i] = xs[i + 1]
            if i < N - 1:
                us[i] = us[i + 1]
        return np.zeros(NX), list(xs), list(us)


class FakePoint:
    id = 0


class FakeWeightedPoint:
    point = FakePoint()


class FakeBuffer(list):
    def clear_past(self):
        pass


def make_mpc(solutions, gating=True, max_kkt=0.1):
    mpc = MPC()
    ocp = FakeOCP(solutions)
    mpc.setup(ocp=ocp, warm_start=ShiftingWarmStart(results(0.0)), buffer=FakeBuffer())
    mpc._extract_horizon_from_buffer = lambda: [FakeWeightedPoint()] * (N + 1)
    mpc._buffer.extend([FakeWeightedPoint()] * (N + 1))
    if gating:
        mpc.set_warm_start_gating(True, max_kkt)
    return mpc, ocp


def run(mpc):
    mpc.run(initial_state=None, current_time_ns=0)


class TestWarmStartGating(unittest.TestCase):
    def test_failed_solutions_are_not_warm_starts(self):
        mpc, ocp = make_mpc(
            [
                (results(1.0), 1e-4),  # accepted
                (results(2.0), 5.0),  # KKT too high: rejected
                (results(3.0), 1e-4),  # accepted
                (results(4.0, nan=True), 1e-4),  # non finite: rejected
                (results(5.0), 1e-4),
            ]
        )
        run(mpc)
        self.assertFalse(mpc.warm_start_rejected)
        run(mpc)  # warm start: solution 1 shifted once
        np.testing.assert_array_equal(ocp.warm_starts[1][1][0], [1.0 + 1])
        self.assertTrue(mpc.warm_start_rejected)
        self.assertEqual(mpc.warm_start_rejections, 1)
        run(mpc)  # solution 2 rejected: solution 1 shifted once more
        np.testing.assert_array_equal(ocp.warm_starts[2][1][0], [1.0 + 2])
        np.testing.assert_array_equal(ocp.warm_starts[2][0][0], [1.0, 2.0])
        self.assertFalse(mpc.warm_start_rejected)
        self.assertEqual(mpc.warm_start_rejections, 0)
        run(mpc)  # warm start from solution 3
        np.testing.assert_array_equal(ocp.warm_starts[3][1][0], [3.0 + 1])
        self.assertTrue(mpc.warm_start_rejected)  # solution 4 has a NaN
        run(mpc)  # solution 3 shifted twice
        np.testing.assert_array_equal(ocp.warm_starts[4][1][0], [3.0 + 2])

    def test_consecutive_rejections_keep_shifting(self):
        mpc, ocp = make_mpc(
            [(results(1.0), 1e-4)] + [(results(9.0), 10.0)] * 3 + [(results(2.0), 0.0)]
        )
        for _ in range(5):
            run(mpc)
        self.assertEqual(
            [w[1][0][0] for w in ocp.warm_starts[1:]], [2.0, 3.0, 4.0, 4.0]
        )
        self.assertEqual(mpc.warm_start_rejections, 0)

    def test_accepted_solution_is_copied(self):
        mpc, ocp = make_mpc([(results(1.0), 1e-4), (results(2.0), 1e-4)])
        run(mpc)
        ocp.ocp_results.feed_forward_terms[2][:] = 123.0  # solver memory reused
        run(mpc)
        np.testing.assert_array_equal(ocp.warm_starts[1][1][1], [1.0 + 2])

    def test_disabled_keeps_every_solution(self):
        mpc, ocp = make_mpc(
            [(results(1.0), 1e-4), (results(2.0), 50.0), (results(3.0), 1e-4)],
            gating=False,
        )
        for _ in range(3):
            run(mpc)
        np.testing.assert_array_equal(ocp.warm_starts[2][1][0], [2.0 + 1])
        self.assertFalse(mpc.warm_start_rejected)

    def test_invalid_threshold(self):
        mpc = MPC()
        for bad in (0.0, -1.0, float("nan")):
            with self.assertRaises(ValueError):
                mpc.set_warm_start_gating(True, bad)


if __name__ == "__main__":
    unittest.main()

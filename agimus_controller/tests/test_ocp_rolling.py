"""Rolling reference update of OCPCrocoGeneric (expect_rolling_buffer=True)
fed by a RollingTrajectoryBuffer, including a terminal interval with a larger
factor than the running ones.

The OCP's shooting problem is replaced by a minimal stand-in so the test checks,
node by node, which reference and which dt every running model holds after
each MPC iteration, without building a robot model.
"""

import unittest

import numpy as np

from agimus_controller.ocp.ocp_croco_generic import OCPCrocoGeneric
from agimus_controller.ocp_param_base import DTFactorsNSeq, OCPParamsBaseCroco
from agimus_controller.trajectory import (
    RollingTrajectoryBuffer,
    TrajectoryPoint,
    TrajectoryPointWeights,
    WeightedTrajectoryPoint,
)


class _FakeModel:
    def __init__(self, dt):
        self.dt = dt
        self.ref_id = None


class _FakeProblem:
    """Mimics crocoddyl.ShootingProblem.circularAppend: drop the first running
    model and append the given one (which keeps its own dt)."""

    def __init__(self, timesteps):
        self.runningModels = [_FakeModel(dt) for dt in timesteps]
        self.terminalModel = _FakeModel(0.0)

    def circularAppend(self, model):
        self.runningModels = self.runningModels[1:] + [model]


class _RecordingUpdater:
    """Stands for ShootingProblem.running_model / terminal_model: records the
    reference id set on each model and counts the updates."""

    def __init__(self):
        self.n_updates = 0

    def update(self, build_data, model, pt):
        model.ref_id = pt.point.id
        self.n_updates += 1


class _Namespace:
    pass


def _make_ocp(params: OCPParamsBaseCroco) -> OCPCrocoGeneric:
    ocp = OCPCrocoGeneric.__new__(OCPCrocoGeneric)
    ocp._ocp_params = params
    ocp._expect_rolling_buffer = True
    ocp._first_call = True
    ocp._solver = _Namespace()
    ocp._solver.problem = _FakeProblem(params.timesteps)
    ocp._data = _Namespace()
    ocp._data.running_model = _RecordingUpdater()
    ocp._data.terminal_model = _RecordingUpdater()
    ocp._build_data_obj = None
    ocp._check_rolling_horizon()
    return ocp


def _point(i):
    return WeightedTrajectoryPoint(
        point=TrajectoryPoint(id=i, time_ns=i, robot_configuration=np.zeros(1)),
        weights=TrajectoryPointWeights(),
    )


class TestOCPRolling(unittest.TestCase):
    dt = 0.01

    def _run(self, n, factor, n_iterations=12):
        if factor == 1:
            dt_factor_n_seq = DTFactorsNSeq(factors=[1], n_steps=[n])
        else:
            dt_factor_n_seq = DTFactorsNSeq(factors=[1, factor], n_steps=[n - 1, 1])
        params = OCPParamsBaseCroco(
            dt=self.dt,
            solver_iters=1,
            dt_factor_n_seq=dt_factor_n_seq,
            horizon_size=n,
        )
        ocp = _make_ocp(params)
        buffer = RollingTrajectoryBuffer(dt_factor_n_seq)
        for i in range(n_iterations + n + factor + 1):
            buffer.append(_point(i))

        problem = ocp._solver.problem
        for it in range(n_iterations):
            horizon = buffer.horizon
            ocp.set_reference_weighted_trajectory(horizon)
            expected_ids = [wp.point.id for wp in horizon]
            # Running node k holds the reference of horizon index k, the
            # terminal node the one F slots after the last running node.
            self.assertEqual(
                [m.ref_id for m in problem.runningModels], expected_ids[:-1]
            )
            self.assertEqual(problem.terminalModel.ref_id, expected_ids[-1])
            self.assertEqual(expected_ids[-1] - expected_ids[-2], factor)
            # The long interval stays at the end of the horizon.
            np.testing.assert_allclose(
                [m.dt for m in problem.runningModels], params.timesteps
            )
            buffer.clear_past()
        return ocp, n_iterations

    def test_uniform_factor(self):
        """Demo 07 layout: behaviour of the rolling buffer is unchanged."""
        self._run(n=6, factor=1)

    def test_larger_terminal_factor(self):
        ocp, n_iterations = self._run(n=6, factor=5)
        # Full update on the first call, then only the recycled running node.
        self.assertEqual(ocp._data.running_model.n_updates, 6 + (n_iterations - 1))
        self.assertEqual(ocp._data.terminal_model.n_updates, n_iterations)

    def test_single_running_node(self):
        self._run(n=1, factor=3)

    def test_reset_rolling_sets_every_node(self):
        n, factor = 4, 3
        dt_factor_n_seq = DTFactorsNSeq(factors=[1, factor], n_steps=[n - 1, 1])
        params = OCPParamsBaseCroco(
            dt=self.dt, solver_iters=1, dt_factor_n_seq=dt_factor_n_seq, horizon_size=n
        )
        ocp = _make_ocp(params)
        buffer = RollingTrajectoryBuffer(dt_factor_n_seq)
        for i in range(20):
            buffer.append(_point(i))
        ocp.set_reference_weighted_trajectory(buffer.horizon)

        # A new trajectory replaces the buffer content: rolling would keep
        # stale references, reset_rolling makes the next call set them all.
        buffer.clear()
        for i in range(100, 120):
            buffer.append(_point(i))
        ocp.reset_rolling()
        horizon = buffer.horizon
        ocp.set_reference_weighted_trajectory(horizon)
        problem = ocp._solver.problem
        self.assertEqual(
            [m.ref_id for m in problem.runningModels],
            [wp.point.id for wp in horizon[:-1]],
        )

    def test_unrollable_layout_raises(self):
        params = OCPParamsBaseCroco(
            dt=self.dt,
            solver_iters=1,
            dt_factor_n_seq=DTFactorsNSeq(factors=[1, 2], n_steps=[3, 2]),
            horizon_size=5,
        )
        with self.assertRaises(ValueError):
            _make_ocp(params)


if __name__ == "__main__":
    unittest.main()

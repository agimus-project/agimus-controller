"""Wall-clock playback of the MPC reference (MPC.run with current_time_ns > 0).

Covers the behaviour on reference underrun (the publisher falls behind the
playback clock) and the locking of the buffer shared with the reference
subscriber thread.
"""

import threading
import unittest
import warnings

import numpy as np

from agimus_controller.mpc import MPC
from agimus_controller.ocp_param_base import DTFactorsNSeq
from agimus_controller.trajectory import (
    TrajectoryBuffer,
    TrajectoryPoint,
    TrajectoryPointWeights,
    WeightedTrajectoryPoint,
)

DT = 0.01
DT_NS = int(DT * 1e9)
N_CONTROLS = 10
NQ = 2


def make_point(index: int) -> WeightedTrajectoryPoint:
    """Reference point `index` of the trajectory, at time index * DT."""
    return WeightedTrajectoryPoint(
        point=TrajectoryPoint(
            id=index,
            time_ns=index * DT_NS,
            robot_configuration=np.zeros(NQ),
            robot_velocity=np.zeros(NQ),
            robot_acceleration=np.zeros(NQ),
            robot_effort=np.zeros(NQ),
        ),
        weights=TrajectoryPointWeights(),
    )


class FakeOCP:
    dt = DT
    n_controls = N_CONTROLS
    debug_data = None
    ocp_results = None

    def __init__(self):
        self.reference_ids = []
        self.on_solve = None

    def set_reference_weighted_trajectory(self, ref):
        self.reference_ids.append(ref[0].point.id)

    def solve(self, x0, x_init, u_init):
        if self.on_solve is not None:
            self.on_solve()


class FakeWarmStart:
    def generate(self, initial_state, ref):
        return (
            np.zeros(2 * NQ),
            [np.zeros(2 * NQ)] * (N_CONTROLS + 1),
            [np.zeros(NQ)] * N_CONTROLS,
        )

    def update_previous_solution(self, res):
        pass


class TestMPCPlayback(unittest.TestCase):
    def setUp(self):
        self.buffer = TrajectoryBuffer(DTFactorsNSeq(factors=[1], n_steps=[N_CONTROLS]))
        self.ocp = FakeOCP()
        self.mpc = MPC()
        self.mpc.setup(ocp=self.ocp, warm_start=FakeWarmStart(), buffer=self.buffer)
        # Arbitrary wall clock origin, unrelated to the trajectory time.
        self.wall0_ns = 1_000_000_000_000

    def fill(self, first: int, last: int):
        for i in range(first, last + 1):
            self.buffer.append(make_point(i))

    def run_at(self, wall_s: float) -> int:
        """Runs the MPC at wall time wall0 + wall_s, returns the reference id."""
        with warnings.catch_warnings():
            warnings.simplefilter("ignore", RuntimeWarning)
            self.mpc.run(
                initial_state=None,
                current_time_ns=self.wall0_ns + int(round(wall_s * 1e9)),
            )
        return self.ocp.reference_ids[-1]

    def test_playback_follows_wall_clock(self):
        self.fill(0, 100)
        self.assertEqual(self.run_at(0.0), 0)
        self.assertEqual(self.run_at(0.05), 5)
        self.assertEqual(self.run_at(0.37), 37)
        self.assertFalse(self.mpc.playback_frozen)

    def test_shallow_buffer_is_not_an_underrun(self):
        """A buffer shorter than the horizon (tail nodes past the last point)
        must not slow down the playback: only node 0 matters."""
        self.fill(0, 30)
        self.run_at(0.0)
        self.assertEqual(self.run_at(0.25), 25)  # horizon reaches id 35 > 30
        self.assertFalse(self.mpc.playback_frozen)
        self.assertEqual(self.run_at(0.28), 28)

    def test_no_catch_up_after_underrun(self):
        """Regression: the publisher stalls, the clock runs past the last
        buffered point, then the late points arrive. The reference must resume
        right after the point it was held at, not jump ahead to the wall-clock
        position (which skipped a whole force-release ramp on the robot)."""
        self.fill(0, 20)
        self.run_at(0.0)
        self.assertEqual(self.run_at(0.15), 15)
        # 1.2 s of underrun (last solve at 1.45 s): held at the last point.
        for wall_s in np.arange(0.25, 1.5, 0.1):
            self.assertEqual(self.run_at(wall_s), 20)
            self.assertTrue(self.mpc.playback_frozen)
        # The late points arrive: playback resumes from id 20 at the last
        # frozen solve (1.45 s), whereas catching up would give id 146.
        self.fill(21, 400)
        self.assertEqual(self.run_at(1.46), 21)
        self.assertFalse(self.mpc.playback_frozen)
        self.assertEqual(self.run_at(1.55), 30)

    def test_underrun_warns_once_per_episode(self):
        self.fill(0, 5)
        self.mpc.run(initial_state=None, current_time_ns=self.wall0_ns)
        with warnings.catch_warnings(record=True) as caught:
            warnings.simplefilter("always")
            for k in range(1, 5):
                self.mpc.run(
                    initial_state=None,
                    current_time_ns=self.wall0_ns + k * 10 * DT_NS,
                )
        frozen = [w for w in caught if "playback frozen" in str(w.message)]
        self.assertEqual(len(frozen), 1)

    def test_reset_during_solve_keeps_new_trajectory(self):
        """A new trajectory replacing the buffer while a solve is running must
        not be trimmed with the trajectory time of the old one."""
        self.fill(0, 500)
        self.run_at(0.0)

        def new_trajectory():
            with self.mpc.buffer_lock:
                self.buffer.clear()
                self.mpc.reset_playback()
                self.fill(0, 30)

        self.ocp.on_solve = new_trajectory
        self.run_at(3.0)  # old trajectory time 300 > every new point time
        self.ocp.on_solve = None
        self.assertEqual(len(self.buffer), 31)
        self.assertEqual(self.run_at(3.1), 0)  # re-anchored on the new one

    def test_buffer_lock_free_during_solve(self):
        """The reference subscriber thread must be able to append while the
        OCP is solving."""
        self.fill(0, 100)
        acquired = []

        def try_lock_from_other_thread():
            def worker():
                ok = self.mpc.buffer_lock.acquire(timeout=1.0)
                if ok:
                    self.buffer.append(make_point(101))
                    self.mpc.buffer_lock.release()
                acquired.append(ok)

            t = threading.Thread(target=worker)
            t.start()
            t.join()

        self.ocp.on_solve = try_lock_from_other_thread
        self.run_at(0.0)
        self.assertEqual(acquired, [True])
        self.assertEqual(self.buffer[-1].point.id, 101)


if __name__ == "__main__":
    unittest.main()

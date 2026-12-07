import unittest

import numpy as np
import pinocchio as pin

from agimus_controller.contact_release import (
    ContactReleaseGate,
    expects_contact_break,
)
from agimus_controller.trajectory import (
    TrajectoryPoint,
    TrajectoryPointWeights,
    WeightedTrajectoryPoint,
)

FRAME = "wrist_right_ft_sensor_link"
MS = 1_000_000


def point(force_ref: float, force_weight: float) -> WeightedTrajectoryPoint:
    f = pin.Force.Zero()
    f.linear[2] = -force_ref
    return WeightedTrajectoryPoint(
        point=TrajectoryPoint(
            time_ns=0,
            robot_configuration=np.zeros(2),
            robot_velocity=np.zeros(2),
            forces={FRAME: f},
        ),
        weights=TrajectoryPointWeights(
            w_forces={FRAME: np.array([force_weight] * 3 + [0.0] * 3)}
        ),
    )


def _requests_contact(pt: WeightedTrajectoryPoint) -> bool:
    """Same rule as ocp_croco_generic_force_feedback.node_requests_contact
    (which cannot be imported without crocoddyl)."""
    return bool(np.sum(np.abs(pt.weights.w_forces[FRAME][:3])) > 1e-9)


ENGAGE = point(force_ref=1.0, force_weight=5e-3)  # contact_force while ramping up
PUSH = point(force_ref=8.0, force_weight=5e-3)
RELEASE = point(force_ref=0.0, force_weight=5e-3)  # force released, weight on
FREE = point(force_ref=0.0, force_weight=0.0)


class TestExpectsContactBreak(unittest.TestCase):
    def test_classification(self):
        self.assertFalse(expects_contact_break(ENGAGE, FRAME))
        self.assertFalse(expects_contact_break(PUSH, FRAME))
        self.assertTrue(expects_contact_break(RELEASE, FRAME))
        self.assertFalse(expects_contact_break(FREE, FRAME))


class TestContactReleaseGate(unittest.TestCase):
    def setUp(self):
        self.gate = ContactReleaseGate(FRAME, force_threshold=1.0, hold_time_ns=50 * MS)

    def run_cycles(self, first, forces, t0=0, dt=10 * MS):
        out = []
        for i, f in enumerate(forces):
            out.append(self.gate.update(first, f, t0 + i * dt))
        return out

    def test_entering_contact_is_never_gated(self):
        # Contact force reference: even with no measured force (tool not yet
        # on the surface), the contact model stays on as the weights request.
        self.assertEqual(self.run_cycles(ENGAGE, [np.zeros(3)] * 20), [False] * 20)
        self.assertEqual(self.gate.apply([ENGAGE] * 3), [ENGAGE] * 3)

    def test_release_latched_after_hold_time(self):
        pressed = [np.array([-2.0, 0.0, 0.0])] * 5
        free = [np.array([0.3, 0.2, 0.0])] * 10
        states = self.run_cycles(RELEASE, pressed + free)
        self.assertEqual(states[:5], [False] * 5)
        # 50 ms below the threshold: 6th sample below (t = +50 ms) latches.
        self.assertEqual(states[5:10], [False] * 5)
        self.assertTrue(all(states[10:]))
        self.assertTrue(self.gate.released)

    def test_spike_restarts_the_hold_time(self):
        forces = [np.zeros(3)] * 4 + [np.array([0.0, 0.0, 1.5])] + [np.zeros(3)] * 5
        states = self.run_cycles(RELEASE, forces)
        self.assertFalse(any(states))
        self.assertTrue(self.gate.update(RELEASE, np.zeros(3), 10 * 10 * MS))

    def test_unknown_force_never_releases(self):
        self.assertFalse(any(self.run_cycles(RELEASE, [None] * 20)))

    def test_latched_until_first_node_no_longer_expects_break(self):
        self.run_cycles(RELEASE, [np.zeros(3)] * 10)
        self.assertTrue(self.gate.released)
        # Force measured again (e.g. tool touching while retracting): latched.
        self.assertTrue(self.gate.update(RELEASE, np.array([5.0, 0, 0]), 200 * MS))
        # Force weight down (end of the release) or a new contact: cleared.
        self.assertFalse(self.gate.update(FREE, np.zeros(3), 210 * MS))
        self.assertFalse(self.gate.released)
        self.run_cycles(RELEASE, [np.zeros(3)] * 10, t0=300 * MS)
        self.assertFalse(self.gate.update(ENGAGE, np.zeros(3), 500 * MS))

    def test_apply_switches_off_only_nodes_expecting_the_break(self):
        horizon = [RELEASE, RELEASE, FREE, ENGAGE, PUSH]
        self.assertEqual(self.gate.apply(horizon), horizon)  # not released
        self.run_cycles(RELEASE, [np.zeros(3)] * 10)
        gated = self.gate.apply(horizon)
        self.assertEqual(
            [_requests_contact(pt) for pt in gated], [False, False, False, True, True]
        )
        # Inputs untouched, references (point) shared.
        self.assertEqual(
            [_requests_contact(pt) for pt in horizon], [True, True, False, True, True]
        )
        self.assertIs(gated[0].point, RELEASE.point)
        self.assertIs(gated[3], ENGAGE)

    def test_disabled(self):
        gate = ContactReleaseGate(FRAME, enabled=False)
        for i in range(20):
            self.assertFalse(gate.update(RELEASE, np.zeros(3), i * 10 * MS))
        self.assertEqual(gate.apply([RELEASE]), [RELEASE])


if __name__ == "__main__":
    unittest.main()

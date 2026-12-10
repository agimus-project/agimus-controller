import types
import unittest
from unittest import mock

import numpy as np
import pinocchio
import pytest

force_feedback_mpc = pytest.importorskip("force_feedback_mpc")

from agimus_controller.ocp.ocp_croco_generic_force_feedback import (  # noqa: E402
    DAMSoftContactAugmentedFwdDynamics,
    IAMSoftContactAugmented,
)


class FakeIAM:
    """Stands in for the C++ IAM: bounds are infinite and the force constraint off."""

    def __init__(self, differential, step_time, with_cost_residual):
        self.g_lb = np.full(3, -np.inf)
        self.g_ub = np.full(3, np.inf)
        self.with_force_constraint = False
        self.force_lb = self.g_lb.copy()
        self.force_ub = self.g_ub.copy()


class TestIAMSoftContactAugmentedForceBounds(unittest.TestCase):
    def _model(self, **bounds):
        differential = types.SimpleNamespace(
            enabled_directions=(True, True, True),
            frame_id="ee",
            build=lambda data: types.SimpleNamespace(constraints=None),
            update=lambda data, obj, pt: None,
        )
        return IAMSoftContactAugmented(differential=differential, **bounds)

    def _build(self, **bounds):
        with mock.patch.object(
            force_feedback_mpc, "IAMSoftContactAugmented", FakeIAM, create=True
        ):
            return self._model(**bounds).build(None)

    def test_bounds_are_applied_without_dam_constraints(self):
        iam = self._build(force_lb=[-1.0, -2.0, 0.0], force_ub=[1.0, 2.0, 30.0])
        # Wired at build, but off until update() sees a node in contact.
        self.assertFalse(iam.with_force_constraint)
        np.testing.assert_array_equal(iam.force_lb, [-1.0, -2.0, 0.0])
        np.testing.assert_array_equal(iam.force_ub, [1.0, 2.0, 30.0])

    def test_force_constraint_follows_the_contact_of_the_node(self):
        model = self._model(force_lb=[-1.0, -2.0, 0.0], force_ub=[1.0, 2.0, 30.0])
        iam = types.SimpleNamespace(differential=None, with_force_constraint=False)
        for w_force, in_contact in ((np.ones(6), True), (np.zeros(6), False)):
            pt = types.SimpleNamespace(
                weights=types.SimpleNamespace(w_forces={"ee": w_force})
            )
            model.update(None, iam, pt)
            self.assertEqual(iam.with_force_constraint, in_contact)

    def test_no_bounds_leaves_force_constraint_off(self):
        iam = self._build()
        self.assertFalse(iam.with_force_constraint)


class TestIAMSoftContactAugmentedConstraintBounds(unittest.TestCase):
    def test_keeps_the_bounds_of_the_dam_constraints(self):
        # The real IAM, before any calc: its bounds are the constraint's, then
        # the force bounds.
        import crocoddyl

        model = pinocchio.buildSampleModelManipulator()
        state = crocoddyl.StateMultibody(model)
        actuation = crocoddyl.ActuationModelFull(state)
        constraints = crocoddyl.ConstraintModelManager(state, model.nv)
        constraints.addConstraint(
            "control",
            crocoddyl.ConstraintModelResidual(
                state,
                crocoddyl.ResidualModelControl(state, model.nv),
                -np.ones(model.nv),
                2 * np.ones(model.nv),
            ),
        )
        dam = force_feedback_mpc.DAMSoftContact3DAugmentedFwdDynamics(
            state,
            actuation,
            crocoddyl.CostModelSum(state, model.nv),
            model.nframes - 1,
            np.ones(3),
            np.ones(3),
            np.zeros(3),
            constraints,
        )
        differential = types.SimpleNamespace(
            enabled_directions=(True, True, True), build=lambda data: dam
        )
        iam = IAMSoftContactAugmented(
            differential=differential, force_ub=[1.0, 2.0, 3.0]
        ).build(None)
        np.testing.assert_array_equal(
            iam.g_lb, np.concatenate([-np.ones(model.nv), np.full(3, -np.inf)])
        )
        np.testing.assert_array_equal(
            iam.g_ub, np.concatenate([2 * np.ones(model.nv), [1.0, 2.0, 3.0]])
        )


class TestDAMSoftContactUpdate(unittest.TestCase):
    def _update(self, **kwargs):
        model = DAMSoftContactAugmentedFwdDynamics(
            costs=[],
            frame_id="tool",
            Kp=[1.0] * 3,
            Kv=[1.0] * 3,
            oPc=(0, 0, 0),
            **kwargs,
        )
        force = pinocchio.Force(np.array([1.0, 2.0, 3.0, 0.0, 0.0, 0.0]))
        pt = types.SimpleNamespace(
            point=types.SimpleNamespace(forces={"tool": force}),
            weights=types.SimpleNamespace(w_forces={"tool": np.array([4.0, 5.0, 6.0])}),
        )
        dam = types.SimpleNamespace(nc=model._dimension, with_gravity_torque_reg=False)
        model.update(None, dam, pt)
        return dam

    def test_default_enabled_directions_keeps_vector_shape(self):
        dam = self._update()
        np.testing.assert_array_equal(dam.f_des, [1.0, 2.0, 3.0])
        np.testing.assert_array_equal(dam.f_weight, [4.0, 5.0, 6.0])

    def test_single_enabled_direction_selects_axis(self):
        dam = self._update(enabled_directions=(False, False, True))
        np.testing.assert_array_equal(dam.f_des, [3.0])
        np.testing.assert_array_equal(dam.f_weight, [6.0])

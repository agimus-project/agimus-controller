"""Force-feedback OCP extensions for agimus_controller.

This module provides differential/integrated action model wrappers that
augment Crocoddyl dynamics with soft-contact force variables used by the
force-feedback MPC implementation. Two main building blocks are provided:

- `DAMSoftContactAugmentedFwdDynamics`: a differential action model that
    exposes contact forces as additional variables and builds the underlying
    force-feedback DAM from `force_feedback_mpc`.
- `IAMSoftContactAugmented`: an integrated action model wrapper that
    integrates the augmented DAM over the timestep and adapts force bounds.

The `OCPCrocoForceFeedbackGeneric` class assembles a full shooting problem
and solver (CSQP via `mim_solvers`) from a YAML specification similarly to
`OCPCrocoGeneric`, but adding the force variables to the state and exposing
helpers to update desired contact forces from `WeightedTrajectoryPoint`.
"""

import dataclasses
import typing as T
import yaml

import crocoddyl
import force_feedback_mpc
import mim_solvers
import numpy as np
import numpy.typing as npt
import pinocchio
from agimus_controller.contact_release import ContactReleaseGate
from agimus_controller.factory.robot_model import RobotModels
from agimus_controller.mpc_data import OCPDebugData, OCPResults
from agimus_controller.ocp.ocp_croco_generic import (
    BuildData,
    CostModelSumItem,
    ConstraintListItem,
    DifferentialActionModel,
    IntegratedActionModelAbstract,
    ResidualDistanceCollisionBase,
    OCPCrocoGeneric,
    ShootingProblem,
    create_nested_dataclass,
)
from agimus_controller.ocp_param_base import OCPParamsBaseCroco
from agimus_controller.trajectory import (
    WeightedTrajectoryPoint,
)

# A node is in contact (soft contact dynamics and force tracking cost) when
# the sum of the absolute linear force weights of its reference point is above
# this value, as in agimus_controller upstream (used by the Panda demo 07).
FORCE_WEIGHT_EPS = 1e-9


def node_requests_contact(pt: WeightedTrajectoryPoint, frame_id: str) -> bool:
    """Whether the reference point `pt` puts its node in contact."""
    f_weight = pt.weights.w_forces[frame_id][:3]
    return bool(np.sum(np.abs(f_weight)) > FORCE_WEIGHT_EPS)


@dataclasses.dataclass
class DAMSoftContactAugmentedFwdDynamics(DifferentialActionModel):
    class_: T.ClassVar[str] = "DAMSoftContactAugmentedFwdDynamics"
    costs: T.List[CostModelSumItem]
    frame_id: str
    Kp: list[float]
    Kv: list[float]
    oPc: tuple[float, float, float]
    constraints: T.List[ConstraintListItem] = dataclasses.field(default_factory=list)
    with_gravity_torque_reg: bool = False
    enabled_directions: tuple[bool, bool, bool] = (True, True, True)
    ref: str = "LOCAL"
    cost_ref: str = "LOCAL"

    def __post_init__(self):
        assert force_feedback_mpc is not None, "Module force_feedback_mpc not found"

        self._dimension = sum(self.enabled_directions)
        assert self._dimension in [1, 3], "Soft contact is either 1D or 3D."

        for param in ("ref", "cost_ref"):
            assert getattr(self, param) in ["WORLD", "LOCAL", "LOCAL_WORLD_ALIGNED"], (
                f"DAMSoftContactAugmentedFwdDynamics.{param} has to be one of: "
                "'WORLD', 'LOCAL', 'LOCAL_WORLD_ALIGNED'."
            )

    @classmethod
    def from_dict(cls, kwargs: T.Dict[str, T.Any]):
        costs = [
            create_nested_dataclass(CostModelSumItem, v)
            for v in kwargs.get("costs", [])
        ]
        kwargs["costs"] = costs
        constraints = [
            create_nested_dataclass(ConstraintListItem, v)
            for v in kwargs.get("constraints", [])
        ]
        kwargs["constraints"] = constraints
        return DAMSoftContactAugmentedFwdDynamics(**kwargs)

    @property
    def _dam_cls_and_kwargs(self) -> tuple[type, dict]:
        if self._dimension == 1:
            axis = "xyz"[self.enabled_directions.index(1)]
            return force_feedback_mpc.DAMSoftContact1DAugmentedFwdDynamics, {
                "type": getattr(force_feedback_mpc.Vector3MaskType, axis)
            }
        if self._dimension == 3:
            return force_feedback_mpc.DAMSoftContact3DAugmentedFwdDynamics, {}
        raise ValueError("Soft contact is either 1D or 3D.")

    def needs_colmpc_freefwd_dynamics(self) -> bool:
        msg = "DAMSoftContactAugmentedFwdDynamics does not support colmpc Free Forward Dynamics!"
        for cost in self.costs:
            r = cost.cost.residual
            if r.needs_colmpc_freefwd_dynamics():
                raise ValueError(msg)
        if self.constraints:
            for constraint in self.constraints:
                r = constraint.constraint.residual
                if r.needs_colmpc_freefwd_dynamics():
                    raise ValueError(msg)
        return False

    def build(self, data: BuildData):
        costs = crocoddyl.CostModelSum(data.state)
        for cost in self.costs:
            c = cost.cost.build(data)
            costs.addCost(cost.name, c, cost.weight, cost.active)

        fid = data.state.pinocchio.getFrameId(self.frame_id)
        dam_cls, extra_kwargs = self._dam_cls_and_kwargs

        manager = crocoddyl.ConstraintModelManager(data.state)
        if self.constraints is not None:
            for constraint in self.constraints:
                c = constraint.constraint.build(data)
                manager.addConstraint(constraint.name, c, constraint.active)
            extra_kwargs.update({"constraints": manager})

        dam = dam_cls(
            state=data.state,
            actuation=data.actuation,
            costs=costs,
            frameId=fid,
            Kp=np.asarray(self.Kp),
            Kv=np.asarray(self.Kv),
            oPc=np.asarray(self.oPc),
            **extra_kwargs,
        )
        dam.with_gravity_torque_reg = self.with_gravity_torque_reg
        dam.tau_grav_weight = 0.0
        dam.with_force_cost = True
        dam.f_des = np.zeros(dam.nc)
        dam.f_weight = np.zeros(dam.nc)

        dam.ref = getattr(pinocchio, self.ref)
        dam.cost_ref_ = getattr(pinocchio, self.cost_ref)

        return dam

    def update(self, data, dam, pt: WeightedTrajectoryPoint):
        for cost in self.costs:
            if cost.update:
                # collision avoidance cost activation use no vectors of weights,
                # so we directly modify the scalar weight
                if isinstance(cost.cost.residual, ResidualDistanceCollisionBase):
                    dam.costs.costs[cost.name].weight = pt.weights.w_collision_avoidance
                else:
                    cost.cost.update(data, dam.costs.costs[cost.name].cost, pt)

        # Update the desired force, per node, as in agimus_controller upstream
        # (Panda demo 07): a node whose reference has a non-zero force weight
        # is in contact and tracks the reference force with that weight.
        assert self.frame_id in pt.point.forces, (
            f"forces should contains key {self.frame_id}"
        )
        if node_requests_contact(pt, self.frame_id):
            f_weight = pt.weights.w_forces[self.frame_id][:3]
            dam.active_contact = True
            dam.with_force_cost = True
            mask = np.asarray(self.enabled_directions, dtype=bool)
            dam.f_des = pt.point.forces[self.frame_id].linear[mask]
            dam.f_weight = f_weight[mask]
        else:
            dam.active_contact = False
            dam.with_force_cost = False
            dam.f_des = np.zeros(dam.nc)
            dam.f_weight = np.zeros(dam.nc)

        if dam.with_gravity_torque_reg:
            dam.tau_grav_weight = pt.weights.w_robot_effort[0]

    """Differential action model that augments forward dynamics with soft-contact forces.

    The model adds contact force variables to the state and exposes them to
    costs/constraints. Internally it constructs the appropriate
    `force_feedback_mpc.DAMSoftContact*AugmentedFwdDynamics` depending on the
    configured dimension (1D or 3D). Update and build semantics mirror
    Crocoddyl's action models: `build(data)` returns the DAM instance and
    `update(data, dam, pt)` refreshes references and desired forces from the
    provided `WeightedTrajectoryPoint`.
    """


def _set_constraint_bounds(iam, constraints) -> None:
    """Put the bounds of the dynamics' constraints in the IAM's bounds.

    IAMSoftContactAugmented resets every bound to -inf/inf and keeps its own
    copy. The constraint manager's bounds (`differential.g_lb`) are only filled
    by its calc, so they are taken from the constraints themselves, in the
    manager's order: the active ones, by name.
    """
    if constraints is None or constraints.ng == 0:
        return
    items = sorted(constraints.constraints.todict().items())
    active = [item.constraint for _, item in items if item.active]
    g_lb, g_ub = iam.g_lb.copy(), iam.g_ub.copy()
    g_lb[: constraints.ng] = np.concatenate([c.lb for c in active])
    g_ub[: constraints.ng] = np.concatenate([c.ub for c in active])
    iam.g_lb, iam.g_ub = g_lb, g_ub


@dataclasses.dataclass
class IAMSoftContactAugmented(IntegratedActionModelAbstract):
    class_: T.ClassVar[str] = "IAMSoftContactAugmented"
    force_ub: T.Optional[npt.NDArray[np.float64]] = None
    force_lb: T.Optional[npt.NDArray[np.float64]] = None

    def __post_init__(self):
        assert force_feedback_mpc is not None, "Module force_feedback_mpc not found"
        # Whether the yaml asked for an explicit |f| box (force_lb/force_ub).
        self._user_force_box = self.force_ub is not None or self.force_lb is not None

        if self.force_ub is not None:
            fub_len = len(self.force_ub)
            assert fub_len == 3 or fub_len == 1, (
                f"Incorrect size of force upper bound! Is {fub_len}, should be 1 or 3!"
            )

        if self.force_lb is not None:
            flb_len = len(self.force_lb)
            assert flb_len == 3 or flb_len == 1, (
                f"Incorrect size of force lower bound!, Is {flb_len}, should be 1 or 3!"
            )

    def update(self, data, obj, pt: WeightedTrajectoryPoint):
        self.differential.update(data, obj.differential, pt)

        # The |f| box constraint (only if force_lb/force_ub are given) is on
        # for the nodes in contact only: f is then controllable (fdot != 0)
        # and the bound satisfiable. With f frozen (no contact) a noisy
        # x0.f > f_max is an unfixable infeasibility (bag 20260827_151542).
        if self._user_force_box:
            obj.with_force_constraint = node_requests_contact(
                pt, self.differential.frame_id
            )


    def build(self, data: BuildData):
        differential = self.differential.build(data)
        iam = force_feedback_mpc.IAMSoftContactAugmented(
            differential, self.step_time, self.with_cost_residual
        )
        _set_constraint_bounds(iam, differential.constraints)
        # If no bounds are set, use the default ones
        force_dimension = sum(self.differential.enabled_directions)
        # Whether the yaml asked for an explicit box constraint on the contact
        # force. If so, wire force_feedback_mpc's native force box constraint
        # (|f| kept within [force_lb, force_ub] over the horizon by SolverCSQP)
        # — this is the "force ceiling" of the guarded-move press, not a
        # setpoint. Left off (defaults from the IAM) when the yaml is silent,
        # so other demos are unaffected.
        if self.force_ub is None:
            self.force_ub = np.asarray(iam.g_ub[-force_dimension:])
        else:
            assert len(self.force_ub) == force_dimension, (
                "Upper bound for forces does not match number "
                "of enabled force directions in Differential Action Model! "
                f"Value has {len(self.force_ub)} elements, while should have {force_dimension}"
            )
            self.force_ub = np.asarray(self.force_ub, dtype=float)

        if self.force_lb is None:
            self.force_lb = np.asarray(iam.g_lb[-force_dimension:])
        else:
            assert len(self.force_lb) == force_dimension, (
                "Lower bound for forces does not match number "
                "of enabled force directions in Differential Action Model!"
                f"Value has {len(self.force_lb)} elements, while should have {force_dimension}"
            )
            self.force_lb = np.asarray(self.force_lb, dtype=float)

        if self._user_force_box:
            # Bounds wired in now; the constraint itself is toggled per-cycle
            # in update() for the nodes in contact (starts off).
            iam.with_force_constraint = False
            iam.force_lb = self.force_lb
            iam.force_ub = self.force_ub
        return iam

    """Integrated action model that wraps a soft-contact augmented DAM.

    This wrapper integrates the augmented differential action model using the
    chosen integrator (Euler by default). It also manages force bounds used
    by the underlying solver: when no explicit bounds are provided it uses the
    default ones produced by the underlying `force_feedback_mpc` object.
    """


class OCPCrocoForceFeedbackGeneric(OCPCrocoGeneric):
    """Force-feedback variant of `OCPCrocoGeneric`.

    This class builds a shooting problem that augments the robot state with
    contact forces and uses `mim_solvers.SolverCSQP` as a solver. It supports
    the same YAML-driven dataclass specification as `OCPCrocoGeneric` but
    expects differential/integrated action models that manage contact forces.
    """

    def __init__(
        self,
        robot_models: RobotModels,
        ocp_params: OCPParamsBaseCroco,
        yaml_file: T.Union[str, T.IO],
        expect_rolling_buffer: bool = False,
    ) -> None:
        with open(yaml_file, "r") as f:
            data = yaml.safe_load(f)
        self._data = ShootingProblem(**data)
        self._enabled_directions = (
            self._data.running_model.differential.enabled_directions
        )
        self._expect_rolling_buffer = expect_rolling_buffer

        # Setting the robot model
        self._robot_models = robot_models
        self._collision_model = self._robot_models.collision_model
        self._armature = self._robot_models.armature
        self._use_colmpc_state = False

        # Stat and actuation model
        self._state = crocoddyl.StateMultibody(self._robot_models.robot_model)
        self._actuation = crocoddyl.ActuationModelFull(self._state)

        # Setting the OCP parameters
        self._ocp_params = ocp_params
        self._solver = None
        self._ocp_results: OCPResults = None
        self._debug_data: OCPDebugData = OCPDebugData()

        # Create the running models
        self._running_model_list = self.create_running_model_list()
        # Create the terminal model
        self._terminal_model = self.create_terminal_model()
        # Create the shooting problem
        self._problem = crocoddyl.ShootingProblem(
            np.zeros(
                self._robot_models.robot_model.nq
                + self._robot_models.robot_model.nv
                + sum(self._enabled_directions)
            ),
            self._running_model_list,
            self._terminal_model,
        )
        self._problem.nthreads = ocp_params.n_threads
        # Create solver + callbacks
        self._solver = mim_solvers.SolverCSQP(self._problem)

        # Merit function
        self._solver.use_filter_line_search = self._ocp_params.use_filter_line_search

        # Parameters of the solver
        if self._ocp_params.max_solve_time is not None:
            self._solver.max_solve_time = self._ocp_params.max_solve_time
        self._solver.termination_tolerance = self._ocp_params.termination_tolerance
        self._solver.max_qp_iters = self._ocp_params.qp_iters
        self._solver.eps_abs = self._ocp_params.eps_abs
        self._solver.eps_rel = self._ocp_params.eps_rel

        if self._ocp_params.callbacks:
            self._solver.setCallbacks(
                [mim_solvers.CallbackVerbose(), mim_solvers.CallbackLogger()]
            )

        self._first_call = True
        self._check_rolling_horizon()
        self.init_debug_data_attributes()

        # Switches the contact model off from the measured force when the
        # contact is expected to break, see contact_release.py. Disabled until
        # configure_contact_release() is called.
        self._contact_release = ContactReleaseGate(self.frame_id, enabled=False)
        self._measured_force: np.ndarray | None = None
        self._measured_force_time_ns = 0

    def configure_contact_release(
        self, enabled: bool, force_threshold: float, hold_time: float
    ) -> None:
        """Enables switching the contact model off once the measured force
        stays below `force_threshold` [N] for `hold_time` [s] while the
        reference expects the contact to break (see contact_release.py)."""
        self._contact_release = ContactReleaseGate(
            self.frame_id,
            force_threshold=force_threshold,
            hold_time_ns=int(round(hold_time * 1e9)),
            enabled=enabled,
        )

    def set_measured_force(self, force: npt.ArrayLike | None, time_ns: int) -> None:
        """Measured contact force (linear part, in the frame of the force
        state) of the cycle, None if unknown. Used by the contact release,
        call before set_reference_weighted_trajectory()."""
        self._measured_force = None if force is None else np.asarray(force, dtype=float)
        self._measured_force_time_ns = time_ns

    @property
    def contact_released(self) -> bool:
        """Whether the contact release latched the break of the contact."""
        return self._contact_release.released

    @property
    def enabled_directions(self) -> int:
        return self._enabled_directions

    @property
    def frame_id(self) -> str:
        return self._data.running_model.differential.frame_id

    @property
    def oPc(self) -> npt.ArrayLike:
        return np.asarray(self._data.running_model.differential.oPc)

    @property
    def first_node_in_contact(self) -> bool:
        """Whether the first node of the last reference set is in contact
        (see node_requests_contact). Informative (published on /ocp_x0): each
        node switches on its own reference point in
        DAMSoftContactAugmentedFwdDynamics.update()."""
        return getattr(self, "_first_node_in_contact", False)

    def set_reference_weighted_trajectory(
        self, reference_weighted_trajectory: list[WeightedTrajectoryPoint]
    ):
        self._contact_release.update(
            reference_weighted_trajectory[0],
            self._measured_force,
            self._measured_force_time_ns,
        )
        reference_weighted_trajectory = self._contact_release.apply(
            reference_weighted_trajectory
        )
        self._first_node_in_contact = node_requests_contact(
            reference_weighted_trajectory[0], self.frame_id
        )
        super().set_reference_weighted_trajectory(reference_weighted_trajectory)


def get_globals():
    return globals()

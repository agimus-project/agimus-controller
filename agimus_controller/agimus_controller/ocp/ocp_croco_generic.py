"""ocp_croco_generic

High-level builder for Crocoddyl/CoLMPC optimal control problems used in
agimus_controller.

This module exposes dataclasses that describe residuals, activations, costs,
constraints and action models in a data-driven way (YAML -> dataclasses ->
Crocoddyl/CoLMPC objects). The resulting optimal control problem solved by
the controller has the usual form::

    minimize_{u_0..u_{N-1}}  sum_{k=0..N-1} L_k(x_k, u_k) + L_N(x_N)
    subject to x_{k+1} = f(x_k, u_k)

where each stage cost L_k is expressed using a residual r(x,u) and an
activation phi(r):

    L = phi(r(x,u))

Many small helper dataclasses below wrap Crocoddyl residuals and activations
and provide a `build()` method returning the corresponding Crocoddyl object.
The YAML-based factory `create_croco_dataclasses` instantiates these dataclasses
from a specification file and is used by `OCPCrocoGeneric` to assemble the
ShootingProblem.
"""

import pathlib
import crocoddyl
import numpy as np
import numpy.typing as npt
import pinocchio
import colmpc
import dataclasses
import yaml
import pinocchio as pin
import typing as T


from agimus_controller.ocp_base_croco import (
    OCPBaseCroco,
    RobotModels,
    OCPParamsBaseCroco,
)
from agimus_controller.trajectory import (
    WeightedTrajectoryPoint,
    rolling_terminal_factor,
)


def add_modules(values: dict):
    """Extends globals of this file with other custom globals. Enables importing of
    OCP components within `create_croco_dataclasses` from outside of this file.

    Args:
        values (dict): Dictionary with new globals to add.
    """
    globals().update(values)


def create_nested_dataclass(cls, values):
    kwargs = {k: create_croco_dataclasses(v) for k, v in values.items()}
    if hasattr(cls, "from_dict"):
        return cls.from_dict(kwargs)
    else:
        return cls(**kwargs)


def create_croco_dataclasses(values):
    if isinstance(values, dict) and "class" in values:
        cls = globals()[values["class"]]
        v = values.copy()
        v.pop("class")
        assert dataclasses.is_dataclass(cls)
        return create_nested_dataclass(cls, v)
    elif isinstance(values, (list, tuple)):
        return type(values)(create_croco_dataclasses(v) for v in values)
    elif isinstance(values, dict):
        return dict((k, create_croco_dataclasses(v)) for k, v in values.items())
    else:
        return values


def as_dict(obj):
    if dataclasses.is_dataclass(obj):
        d = {
            field.name: as_dict(getattr(obj, field.name))
            for field in dataclasses.fields(obj)
        }
        d["class"] = obj.class_
        return d
    elif isinstance(obj, (list, tuple)):
        return type(obj)(as_dict(v) for v in obj)
    else:
        return obj


def get_frame_id(state: crocoddyl.StateMultibody, id: T.Union[str, int]) -> int:
    rmodel: pinocchio.Model = state.pinocchio
    if isinstance(id, str):
        assert rmodel.existFrame(id), f"Frame '{id}' does not exist!"
        id = rmodel.getFrameId(id)
    assert isinstance(id, int) and id < rmodel.nframes
    return id


@dataclasses.dataclass
class BuildData:
    state: crocoddyl.StateMultibody
    actuation: crocoddyl.ActuationModelAbstract
    collision_model: T.Optional[pinocchio.GeometryModel] = None
    # Transforms requested by the OCP and that needs to be provided
    # externally, typically using TF2 when using ROS. The keys are created
    # at build time. The values should be set before updating the OCP references.
    transforms: T.Dict[T.Tuple[str, str], T.Optional[pinocchio.SE3]] = (
        dataclasses.field(default_factory=dict)
    )


@dataclasses.dataclass
class ActivationModel:
    pass


@dataclasses.dataclass
class ActivationModelWeightedQuad(ActivationModel):
    class_: T.ClassVar[str] = "ActivationModelWeightedQuad"
    weights: T.Union[None, float, npt.NDArray[np.float64]] = None
    """Weighted quadratic activation.

    The activation energy is a weighted quadratic form on the residual r:

        phi(r) = 0.5 * r^T diag(weights) r

    If `weights` is a scalar it will be broadcast to the residual size.
    """

    def update(self, data, obj, weights):
        obj.weights = weights

    def build(self, data: BuildData, residual: crocoddyl.CostModelResidual):
        if self.weights is None:
            weights = np.ones(residual.nr)
        else:
            try:
                weights = float(self.weights) * np.ones(residual.nr)
            except (ValueError, TypeError):
                weights = np.asarray(self.weights)
                assert weights.size == residual.nr
        return crocoddyl.ActivationModelWeightedQuad(weights)


@dataclasses.dataclass
class ActivationModelExp(ActivationModel):
    class_: T.ClassVar[str] = "ActivationModelExp"
    alpha: float = 1.0
    exponent: int = 1
    """Exponential-like activation.

    This activation uses the CoLMPC exponential activations. For `exponent`
    equal to 1 it produces an activation similar to `exp(alpha * |r|)` and for
    2 it uses a quadratic-exponential variant. The parameter `alpha` scales the
    activation intensity.
    """

    def build(self, data: BuildData, residual: crocoddyl.CostModelResidual):
        assert self.exponent in [1, 2]
        cls = (
            colmpc.ActivationModelExp
            if self.exponent == 1
            else colmpc.ActivationModelQuadExp
        )
        # float() is required to allow parsing a float in scientific notation.
        return cls(residual.nr, float(self.alpha))


# For backward compatibility
@dataclasses.dataclass
class ActivationModelQuadExp(ActivationModelExp):
    class_: T.ClassVar[str] = "ActivationModelQuadExp"
    exponent: int = 2

    def __post_init__(self):
        assert self.exponent == 2, (
            "ActivationModelQuadExp is provided for backward compatibility. exponent should not be 2 (the default)."
        )


@dataclasses.dataclass
class ResidualModel:
    """Base class for residual models.

    A residual maps a state (and optionally control) to a vector r(x,u) of
    dimension `nr`. Implementations must provide `build(data)` returning a
    Crocoddyl residual object and `update(...)` to update references from a
    `WeightedTrajectoryPoint`. The helper `needs_colmpc_freefwd_dynamics`
    indicates whether the residual requires the `colmpc` state/dynamics types.
    """

    @staticmethod
    def needs_colmpc_freefwd_dynamics() -> bool:
        return False


@dataclasses.dataclass
class ResidualModelState(ResidualModel):
    """State tracking residual.

    Computes the state error residual:

        r(x, u) = x - x_ref

    where x ∈ ℝⁿ is the current state and x_ref is the reference state.
    The residual dimension is nr = state.nx.

    This residual is commonly used with a quadratic activation to penalize
    deviations from a desired state trajectory.
    """

    class_: T.ClassVar[str] = "ResidualModelState"
    xref: T.Optional[npt.NDArray[np.float64]] = None

    def update(self, data, obj, pt: WeightedTrajectoryPoint):
        obj.reference = pt.point.robot_state
        return pt.weights.w_robot_state

    def build(self, data: BuildData):
        if self.xref is None:
            return crocoddyl.ResidualModelState(data.state)
        else:
            return crocoddyl.ResidualModelState(data.state, np.asarray(self.xref))


@dataclasses.dataclass
class ResidualModelControl(ResidualModel):
    """Control regularization residual.

    Computes the control input error:

        r(x, u) = u - u_ref

    where u ∈ ℝᵐ is the control input and u_ref is the reference control.
    The residual dimension is nr = actuation.nu.

    This residual is typically used with a quadratic activation to minimize
    control effort and smooth control trajectories.
    """

    class_: T.ClassVar[str] = "ResidualModelControl"
    uref: T.Optional[npt.NDArray[np.float64]] = None

    def update(self, data, obj, pt: WeightedTrajectoryPoint):
        obj.reference = pt.point.robot_effort
        return pt.weights.w_robot_effort

    def build(self, data: BuildData):
        if self.uref is None:
            return crocoddyl.ResidualModelControl(data.state)
        else:
            return crocoddyl.ResidualModelControl(data.state, np.asarray(self.uref))


@dataclasses.dataclass
class ResidualModelControlGrav(ResidualModel):
    """Gravity-compensated control residual.

    Computes the control residual with gravity compensation:

        r(x, u) = u - g(q)

    where g(q) ∈ ℝᵐ is the gravity torque vector computed from the robot
    configuration q. The residual dimension is nr = actuation.nu.

    This residual penalizes control inputs that deviate from gravity compensation,
    encouraging energy-efficient motions that naturally follow gravity.
    """

    class_: T.ClassVar[str] = "ResidualModelControlGrav"

    def update(self, data, obj, pt: WeightedTrajectoryPoint):
        # The residual is u - g(q) and has no reference: only the weights
        # are updated, pt.point.robot_effort is not used.
        return pt.weights.w_robot_effort

    def build(self, data: BuildData):
        return crocoddyl.ResidualModelControlGrav(data.state)


@dataclasses.dataclass
class ResidualModelFramePlacement(ResidualModel):
    """6D frame placement residual (SE(3)).

    Computes the pose error between the current and reference frame placement:

        r(x) = log(M_ref⁻¹ · M_current) ∈ ℝ⁶

    where M ∈ SE(3) is the frame placement (position + orientation),
    and log: SE(3) → se(3) ≃ ℝ⁶ is the SE(3) logarithm map.
    The residual has dimension nr = 6 (3 translation + 3 rotation).

    This residual is used for precise end-effector positioning tasks
    that require both position and orientation control.
    """

    class_: T.ClassVar[str] = "ResidualModelFramePlacement"
    id: T.Union[str, int]
    pref: T.Optional[npt.NDArray[np.float64]] = None

    def update(self, data, obj, pt: WeightedTrajectoryPoint):
        assert len(pt.point.end_effector_poses) == 1, (
            f"ResidualModelFramePlacement requires exactly one end-effector pose, current is {pt.point.end_effector_poses}."
        )
        ee_name, ee_pose = next(iter(pt.point.end_effector_poses.items()))
        obj.id = get_frame_id(data.state, ee_name)
        obj.reference = ee_pose
        return pt.weights.w_end_effector_poses[ee_name]

    def build(self, data: BuildData):
        id = get_frame_id(data.state, self.id)
        if self.pref is None:
            pref = pinocchio.SE3.Identity()
        else:
            assert self.pref
            pref = pinocchio.XYZQUATToSE3(self.pref)
        return crocoddyl.ResidualModelFramePlacement(data.state, id, pref)


@dataclasses.dataclass
class ResidualModelFramePlacementStatic(ResidualModel):
    """Variant of ResidualModelFramePlacement requiring statically
    defined frame, for multi end effector support"""

    class_: T.ClassVar[str] = "ResidualModelFramePlacementStatic"
    frame_id: T.Optional[str]
    pref: T.Optional[npt.NDArray[np.float64]] = None

    def update(self, data, obj, pt: WeightedTrajectoryPoint):
        # See ResidualModelFrameTranslationStatic.update() — same fix, same
        # reason (project_demo07_force_feedback_scoping memory).
        assert self.frame_id in pt.point.end_effector_poses, (
            f"ResidualModelFramePlacementStatic: end_effector_poses should contain the key {self.frame_id}"
        )
        obj.reference = pt.point.end_effector_poses[self.frame_id]
        return pt.weights.w_end_effector_poses[self.frame_id]

    def build(self, data: BuildData):
        id = get_frame_id(data.state, self.frame_id)
        if self.pref is None:
            pref = pinocchio.SE3.Identity()
        else:
            assert self.pref
            pref = pinocchio.XYZQUATToSE3(self.pref)
        return crocoddyl.ResidualModelFramePlacement(data.state, id, pref)


@dataclasses.dataclass
class ResidualModelFrameTranslation(ResidualModel):
    """3D frame translation residual.

    Computes the position error in Cartesian space:

        r(x) = p_current - p_ref ∈ ℝ³

    where p ∈ ℝ³ is the frame position (translation component of SE(3)).
    The residual dimension is nr = 3.

    This residual is used for position-only tracking tasks where orientation
    is free or controlled separately.
    """

    class_: T.ClassVar[str] = "ResidualModelFrameTranslation"
    id: T.Union[str, int]
    pref: T.Optional[npt.NDArray[np.float64]] = None

    def update(self, data, obj, pt: WeightedTrajectoryPoint):
        assert len(pt.point.end_effector_poses) == 1, (
            f"ResidualModelFrameTranslation requires exactly one end-effector pose, current is {pt.point.end_effector_poses}."
        )
        ee_name, ee_pose = next(iter(pt.point.end_effector_poses.items()))
        obj.id = get_frame_id(data.state, ee_name)
        obj.reference = ee_pose.translation
        return pt.weights.w_end_effector_poses[ee_name][:3]

    def build(self, data: BuildData):
        id = get_frame_id(data.state, self.id)
        if self.pref is None:
            pref = np.zeros(3)
        else:
            assert self.pref
            pref = self.pref[:3]
        return crocoddyl.ResidualModelFrameTranslation(data.state, id, pref)


@dataclasses.dataclass
class ResidualModelFrameTranslationStatic(ResidualModel):
    """Variant of ResidualModelFrameTranslation requiring statically
    defined frame, for multi end effector support"""

    class_: T.ClassVar[str] = "ResidualModelFrameTranslationStatic"
    frame_id: T.Optional[str]
    pref: T.Optional[npt.NDArray[np.float64]] = None

    def update(self, data, obj, pt: WeightedTrajectoryPoint):
        # Looked up by frame_id (not positional) — despite the class docstring
        # ("for multi end effector support"), this used to also assert
        # len(pt.point.end_effector_poses) == 1, which defeated that support
        # and broke as soon as a second, non-pose-tracked entry (e.g. a
        # force-only frame) appeared in end_effector_poses. See
        # project_demo07_force_feedback_scoping memory.
        assert self.frame_id in pt.point.end_effector_poses, (
            f"end_effector_poses should contains key {self.frame_id}"
        )
        obj.reference = pt.point.end_effector_poses[self.frame_id].translation
        return pt.weights.w_end_effector_poses[self.frame_id][:3]

    def build(self, data: BuildData):
        id = get_frame_id(data.state, self.frame_id)
        if self.pref is None:
            pref = np.zeros(3)
        else:
            assert self.pref
            pref = self.pref[:3]
        return crocoddyl.ResidualModelFrameTranslation(data.state, id, pref)


@dataclasses.dataclass
class ResidualModelFrameRotation(ResidualModel):
    """3D frame rotation residual (SO(3)).

    Computes the orientation error in rotation space:

        r(x) = log(R_ref^T · R_current) ∈ ℝ³

    where R ∈ SO(3) is the rotation matrix, and log: SO(3) → so(3) ≃ ℝ³
    is the SO(3) logarithm map. The residual dimension is nr = 3.

    This residual is used for orientation-only tracking tasks where position
    is free or controlled separately.
    """

    class_: T.ClassVar[str] = "ResidualModelFrameRotation"
    id: T.Union[str, int]
    pref: T.Optional[npt.NDArray[np.float64]] = None

    def update(self, data, obj, pt: WeightedTrajectoryPoint):
        assert len(pt.point.end_effector_poses) == 1, (
            f"ResidualModelFrameRotation requires exactly one end-effector pose, current is {pt.point.end_effector_poses}."
        )
        ee_name, ee_pose = next(iter(pt.point.end_effector_poses.items()))
        obj.id = get_frame_id(data.state, ee_name)
        obj.reference = ee_pose.rotation
        return pt.weights.w_end_effector_poses[ee_name][3:]

    def build(self, data: BuildData):
        id = get_frame_id(data.state, self.id)
        if self.pref is None:
            pref = np.eye(3)
        else:
            assert self.pref
            pref = pinocchio.Quaternion(self.pref[3:]).toRotationMatrix()
        return crocoddyl.ResidualModelFrameRotation(data.state, id, pref)


@dataclasses.dataclass
class ResidualModelFrameRotationStatic(ResidualModel):
    """Variant of ResidualModelFrameRotation requiring statically
    defined frame, for multi end effector support"""

    class_: T.ClassVar[str] = "ResidualModelFrameRotationStatic"
    frame_id: T.Optional[str]
    pref: T.Optional[npt.NDArray[np.float64]] = None

    def update(self, data, obj, pt: WeightedTrajectoryPoint):
        # See ResidualModelFrameTranslationStatic.update() — same fix, same
        # reason (project_demo07_force_feedback_scoping memory).
        assert self.frame_id in pt.point.end_effector_poses, (
            f"ResidualModelFrameRotationStatic: end_effector_poses should contain the key {self.frame_id}"
        )
        obj.reference = pt.point.end_effector_poses[self.frame_id].rotation
        return pt.weights.w_end_effector_poses[self.frame_id][3:]

    def build(self, data: BuildData):
        id = get_frame_id(data.state, self.frame_id)
        if self.pref is None:
            pref = np.eye(3)
        else:
            assert self.pref
            pref = pinocchio.Quaternion(self.pref[3:]).toRotationMatrix()
        return crocoddyl.ResidualModelFrameRotation(data.state, id, pref)


@dataclasses.dataclass
class ResidualModelFrameVelocity(ResidualModel):
    """6D frame velocity residual.

    Computes the velocity tracking error:

        r(x, v) = v_frame - v_ref ∈ ℝ⁶

    where v_frame = (v_linear, ω_angular) is the spatial velocity of the frame,
    expressed in the specified reference frame (WORLD, LOCAL, or LOCAL_WORLD_ALIGNED).
    The residual dimension is nr = 6 (3 linear + 3 angular).

    This residual is used for tasks requiring velocity tracking, such as
    following moving targets or imposing velocity constraints.
    """

    class_: T.ClassVar[str] = "ResidualModelFrameVelocity"
    id: T.Union[str, int]
    pref: T.Optional[npt.NDArray[np.float64]] = None
    reference_frame: T.Optional[str] = "WORLD"

    def __post_init__(self):
        assert self.reference_frame in [
            "WORLD",
            "LOCAL",
            "LOCAL_WORLD_ALIGNED",
        ], (
            "ResidualModelFrameVelocity.reference_frame has to be one of: 'WORLD', 'LOCAL', 'LOCAL_WORLD_ALIGNED'."
        )

    def update(self, data, obj, pt: WeightedTrajectoryPoint):
        assert len(pt.point.end_effector_velocities) == 1, (
            f"ResidualModelFrameVelocity requires exactly one end-effector velocity, current is {pt.point.end_effector_velocities}."
        )
        ee_name, ee_vel = next(iter(pt.point.end_effector_velocities.items()))
        obj.id = get_frame_id(data.state, ee_name)
        obj.reference = ee_vel
        return pt.weights.w_end_effector_velocities[ee_name]

    def build(self, data: BuildData):
        id = get_frame_id(data.state, self.id)
        if self.pref is None:
            pref = pinocchio.Motion(np.zeros(6))
        else:
            assert self.pref
            pref = pinocchio.Motion(self.pref)
        frame = getattr(pinocchio, self.reference_frame)
        return crocoddyl.ResidualModelFrameVelocity(data.state, id, pref, frame)


@dataclasses.dataclass
class ResidualModelFrameVelocityStatic(ResidualModel):
    """Variant of ResidualModelFrameVelocity requiring statically
    defined frame, for multi end effector support"""

    class_: T.ClassVar[str] = "ResidualModelFrameVelocityStatic"
    frame_id: T.Optional[str]
    pref: T.Optional[npt.NDArray[np.float64]] = None
    reference_frame: T.Optional[str] = "WORLD"

    def __post_init__(self):
        assert self.reference_frame in [
            "WORLD",
            "LOCAL",
            "LOCAL_WORLD_ALIGNED",
        ], (
            "ResidualModelFrameVelocity.reference_frame has to be one of: 'WORLD', 'LOCAL', 'LOCAL_WORLD_ALIGNED'."
        )

    def update(self, data, obj, pt: WeightedTrajectoryPoint):
        # See ResidualModelFrameTranslationStatic.update() — same fix, same
        # reason (project_demo07_force_feedback_scoping memory).
        assert self.frame_id in pt.point.end_effector_velocities, (
            f"ResidualModelFrameVelocityStatic: end_effector_velocities should contain the key {self.frame_id}"
        )
        obj.reference = pt.point.end_effector_velocities[self.frame_id]
        return pt.weights.w_end_effector_velocities[self.frame_id]

    def build(self, data: BuildData):
        id = get_frame_id(data.state, self.frame_id)
        if self.pref is None:
            pref = pinocchio.Motion(np.zeros(6))
        else:
            assert self.pref
            pref = pinocchio.Motion(self.pref)
        frame = getattr(pinocchio, self.reference_frame)
        return crocoddyl.ResidualModelFrameVelocity(data.state, id, pref, frame)


@dataclasses.dataclass
class ResidualModelVisualServoing(ResidualModel):
    """Visual servoing calculated as:
    wMf_target = wMo_vision * oMf_target
    where:
    - wMf_target is the target pose of the frame in the world frame
    - wMo_vision is the pose of an object frame in the world frame
    - oMf_target is the target pose of the frame in the object frame

    The frame f above is referred to as the robot frame below. It is the
    frame that will be controlled by MPC. It can be an end-effector frame,
    a camera frame (if the goal is to keep an object in the field of view)...
    """

    class_: T.ClassVar[str] = "ResidualModelVisualServoing"
    world_frame: str
    object_frame: str
    robot_frame: str

    def update(self, data: BuildData, obj, pt: WeightedTrajectoryPoint):
        # See ResidualModelFrameTranslationStatic.update() — same fix, same
        # reason (project_demo07_force_feedback_scoping memory).
        assert self.input_key in pt.point.end_effector_poses, (
            f"end_effector_poses should contains key {self.input_key}"
        )

        weights = pt.weights.w_end_effector_poses[self.input_key]
        active = any(np.array(weights) != 0)

        wMo_vision = data.transforms[self.transforms_key]
        assert not active or wMo_vision is not None, (
            f"Weights are not all zeros and no transform for {self.transforms_key}"
        )

        oMf_target = pt.point.end_effector_poses[self.input_key]

        if wMo_vision is None:
            obj.reference = oMf_target
        else:
            obj.reference = wMo_vision * oMf_target
        return weights

    def build(self, data: BuildData):
        world_frame_id = get_frame_id(data.state, self.world_frame)
        f = data.state.pinocchio.frames[world_frame_id]
        assert f.parentJoint == 0, (
            f"Parent joint of world frame ({self.world_frame}) should be 0"
        )
        assert f.placement.isIdentity(), (
            f"Placement of world frame ({self.world_frame}) should be identity"
        )

        self.transforms_key = (self.world_frame, self.object_frame)
        self.input_key = self.robot_frame + "_vs"

        data.transforms.setdefault(self.transforms_key, None)

        frame_id = get_frame_id(data.state, self.robot_frame)
        pref = pinocchio.SE3.Identity()
        return crocoddyl.ResidualModelFramePlacement(data.state, frame_id, pref)


@dataclasses.dataclass
class ResidualDistanceCollisionBase(ResidualModel):
    # Ideally, this should go with an activation of type
    # ActivationModelExp with exponent 1.
    collision_pair: T.Tuple[str, str]

    def _collision_pair_id(self, cmodel: pinocchio.GeometryModel) -> int:
        assert len(self.collision_pair) == 2
        # Check that the collision pair exist in the collision model
        # and find its index in the list of collision pairs.
        cp = []
        for name in self.collision_pair:
            assert cmodel.existGeometryName(name), (
                f"Geometry object '{name}' not found."
            )
            cp.append(cmodel.getGeometryId(name))
        cp = pinocchio.CollisionPair(*cp)
        if not cmodel.existCollisionPair(cp):
            cmodel.addCollisionPair(cp)
        assert cmodel.existCollisionPair(cp)
        id = cmodel.findCollisionPair(cp)
        assert id < len(cmodel.collisionPairs)
        return id


@dataclasses.dataclass
class ResidualDistanceCollision(ResidualDistanceCollisionBase):
    """Collision avoidance residual (basic).

    Computes the signed distance between a collision pair:

        r(x) = d(q) - d_safe

    where d(q) is the minimum distance between the two geometries at
    configuration q, and d_safe is a safety margin. The residual is scalar (nr = 1).

    When d < d_safe, the residual is negative, indicating potential collision.
    This residual should be used with an exponential activation to create
    a smooth repulsive barrier.
    """

    class_: T.ClassVar[str] = "ResidualDistanceCollision"

    def build(self, data: BuildData):
        cmodel = data.collision_model
        id = self._collision_pair_id(cmodel)
        # Build the residual
        return colmpc.ResidualDistanceCollision(
            data.state, data.actuation.nu, cmodel, id
        )


@dataclasses.dataclass
class ResidualDistanceCollision2(ResidualDistanceCollisionBase):
    """Collision avoidance residual (advanced with derivatives).

    Enhanced collision residual that provides accurate derivatives:

        r(x) = d(q) - d_safe

    Similar to ResidualDistanceCollision but requires ColMPC's StateMultibody
    for improved Jacobian computation. The residual is scalar (nr = 1).

    This variant provides more accurate gradient information, leading to
    better optimization performance for collision avoidance.
    """

    class_: T.ClassVar[str] = "ResidualDistanceCollision2"

    @staticmethod
    def needs_colmpc_freefwd_dynamics() -> bool:
        return True

    def build(self, data: BuildData):
        assert isinstance(data.state, colmpc.StateMultibody), (
            "The state should be of type colmpc.StateMultibody"
        )
        id = self._collision_pair_id(data.state.geometry)
        # Build the residual
        return colmpc.ResidualDistanceCollision2(data.state, data.actuation.nu, id)


class _NullspacePositionResidual(crocoddyl.ResidualModelAbstract):
    """r(x) = N(q) . (q - qref), with N = I - J^+ J the (damped) null-space
    projector of the given frame's 6D Jacobian.

    Position counterpart of _NullspaceVelocityResidual (see
    ResidualModelNullspaceVelocity, tested 2026-09-02, bag
    20260902_092617_u1_nullspaceVel): that one damped the redundant
    self-motion *velocity* toward 0 (or the plan velocity), which halved
    the phantom velocity at node 1 but doubled the redundant-DOF posture
    drift -- damping a velocity can't tell "wanted correction toward the
    reference posture" from "unwanted drift" apart, since both are
    self-motion velocities. This residual sidesteps that: instead of
    penalising a velocity, it gives the redundant DOF an explicit target
    -- the planned reference posture, projected into the null space -- so
    there's no ambiguity about which direction is "correction" vs "drift".

    Assumes a fixed-base state (no free-flyer): nq == nv, and configuration
    difference is plain subtraction. Works for BOTH the non-augmented
    [q, v] state (ocp_definition_file_nonaugmented.yaml) and the augmented
    [q, v, f] one (ocp_definition_file.yaml, force_feedback_mpc's
    StateSoftContact) -- checked against force_feedback_mpc/src/softcontact/
    state.cpp 2026-09-10: StateSoftContact sets nv_/nq_ to the plain robot's
    model->nv/model->nq (7 here), NOT the augmented ny_/ndy_ (15) -- so
    `state.nv`/`state.pinocchio.nq` used below already give the right,
    non-augmented sizes either way, and calc()/calcDiff() only ever touch
    x[:nq] and data.Rx[:, :nq], leaving whatever comes after (v, or v+f)
    alone. Untested against the actual augmented OCP though -- verified by
    reading the state class, not by running it.

    Jacobian: dr/dq ~= N (the dN/dq . (q - qref) term is dropped, the same
    approximation _NullspaceVelocityResidual makes for its own dr/dq)."""

    def __init__(self, state, frame_id: int, damping: float = 1e-3):
        nv = state.nv
        crocoddyl.ResidualModelAbstract.__init__(
            self, state, nv, state.nv, True, False, False
        )  # nr=nv, nu, q_dependent, v_dependent, u_dependent
        self._pin_model = state.pinocchio
        self._pin_data = self._pin_model.createData()
        self._frame_id = frame_id
        self._damp2 = damping * damping
        self._eye6 = np.eye(6)
        self._eye_nv = np.eye(nv)
        self.qref = np.zeros(nv)

    def _projector(self, q):
        J = pin.computeFrameJacobian(
            self._pin_model,
            self._pin_data,
            q,
            self._frame_id,
            pin.ReferenceFrame.LOCAL_WORLD_ALIGNED,
        )  # 6 x nv
        Jpinv = J.T @ np.linalg.solve(J @ J.T + self._damp2 * self._eye6, self._eye6)
        return self._eye_nv - Jpinv @ J

    def calc(self, data, x, u=None):
        nq = self._pin_model.nq
        q = x[:nq]
        data.r[:] = self._projector(q) @ (q - self.qref)

    def calcDiff(self, data, x, u=None):
        nq = self._pin_model.nq
        q = x[:nq]
        N = self._projector(q)
        data.Rx[:, :nq] = N
        data.Rx[:, nq:] = 0.0


@dataclasses.dataclass
class ResidualModelNullspacePosition(ResidualModel):
    """Config wrapper for _NullspacePositionResidual.

    yaml fields:
      frame_id : the task frame whose Jacobian defines the null space.
      damping  : pseudo-inverse regularisation (raise near singularities).
      weight   : fallback cost gain, used only when the live one
                 (pt.weights.w_nullspace_pos, set via MpcInput.w_nullspace_pos
                 -- same channel as w_qdot/w_frame_*, editable without a
                 rebuild) isn't provided (None). Keep the yaml cost with
                 `update: true` and a scalar `weights: 1.0` in the
                 activation; it is overwritten per cycle by whichever of
                 the two applies, same convention as
                 ResidualModelNullspaceVelocity.

    qref always tracks the planned reference posture (pt.point.robot_state's
    position part -- the same reference ResidualModelState already uses).
    There's no "track_plan_position" toggle the way the velocity residual
    has "track_plan_velocity": unlike 0 for velocity (a physically
    meaningful "stay still" target), there's no posture-independent target
    that would make sense here, so this residual only adds a second,
    independently-weighted pull toward that same reference, restricted to
    the null-space direction.
    """

    class_: T.ClassVar[str] = "ResidualModelNullspacePosition"
    frame_id: T.Union[str, int] = "gripper_right_tool_holder"
    damping: float = 1e-3
    weight: float = 30.0

    def update(self, data, obj, pt: WeightedTrajectoryPoint):
        obj.qref = np.asarray(pt.point.robot_state[: len(obj.qref)])
        w = pt.weights.w_nullspace_pos
        if w is None:
            w = self.weight
        return w * np.ones(len(obj.qref))

    def build(self, data: BuildData):
        return _NullspacePositionResidual(
            data.state, get_frame_id(data.state, self.frame_id), self.damping
        )


@dataclasses.dataclass
class CostModel:
    residual: ResidualModel
    activation: T.Optional[ActivationModel] = None


@dataclasses.dataclass
class CostModelResidual(CostModel):
    """Compose a residual and activation into a cost.

    The stage cost is computed as:

        L(x, u) = φ(r(x, u))

    where r: ℝⁿ × ℝᵐ → ℝⁿʳ is the residual and φ: ℝⁿʳ → ℝ is the activation.

    Common activations:
    - Quadratic: φ(r) = 0.5 * r^T W r (default if activation=None)
    - Weighted Quadratic: φ(r) = 0.5 * r^T diag(w) r
    - Exponential: ``φ(r) ≈ exp(α |r|)`` for smooth barrier functions

    The `build()` method creates the Crocoddyl cost, and `update()` sets
    the reference and weights from trajectory points.
    """

    class_: T.ClassVar[str] = "CostModelResidual"

    def build(self, data: BuildData):
        residual = self.residual.build(data)
        if self.activation is None:
            return crocoddyl.CostModelResidual(data.state, residual)
        else:
            activation = self.activation.build(data, residual)
            return crocoddyl.CostModelResidual(data.state, activation, residual)

    def update(self, data, obj, ref_w_pt: WeightedTrajectoryPoint):
        weights = self.residual.update(data, obj.residual, ref_w_pt)
        if self.activation is not None:
            self.activation.update(data, obj.activation, weights)


@dataclasses.dataclass
class CostModelSumItem:
    """Weighted cost term in the total stage cost.

    Represents a single term in the cost sum:

        L_total = Σᵢ weightᵢ * Lᵢ(x, u)

    where Lᵢ is the cost defined by `cost` and weightᵢ scales its contribution.

    Parameters:
        name: Identifier for this cost term
        cost: The cost model (residual + activation)
        weight: Scalar multiplier for this cost term
        active: Whether to include this cost in the optimization
        update: Whether to update references from trajectory points
        publish_residual: Whether to publish residual values for monitoring
    """

    class_: T.ClassVar[str] = "CostModelSumItem"
    name: str
    cost: CostModel
    weight: float = 1.0
    active: bool = True
    update: bool = False
    publish_residual: bool = False

    def __post_init__(self):
        # Collision costs update the scalar cost weight, not the activation.
        if (
            self.update
            and not isinstance(self.cost.residual, ResidualDistanceCollisionBase)
            and not hasattr(self.cost.activation, "update")
        ):
            raise ValueError(
                f"Cost '{self.name}' has update: true, so its activation must "
                "take weights (e.g. ActivationModelWeightedQuad), got "
                f"{type(self.cost.activation).__name__}."
            )


@dataclasses.dataclass
class ConstraintModel:
    residual: ResidualModel


@dataclasses.dataclass
class ConstraintModelResidual(ConstraintModel):
    class_: T.ClassVar[str] = "ConstraintModelResidual"
    lower: T.Optional[T.Union[float, npt.NDArray[np.float64]]] = None
    upper: T.Optional[T.Union[float, npt.NDArray[np.float64]]] = None
    active_on_terminal_node: bool = True

    def build(self, data: BuildData):
        residual = self.residual.build(data)
        if self.lower is None:
            lower = -np.inf * np.ones(residual.nr)
        else:
            try:
                lower = float(self.lower) * np.ones(residual.nr)
            except (ValueError, TypeError):
                lower = np.asarray(self.lower)
                assert lower.size == residual.nr
        if self.upper is None:
            upper = np.inf * np.ones(residual.nr)
        else:
            try:
                upper = float(self.upper) * np.ones(residual.nr)
            except (ValueError, TypeError):
                upper = np.asarray(self.upper)
                assert upper.size == residual.nr
        return crocoddyl.ConstraintModelResidual(
            data.state, residual, lower, upper, self.active_on_terminal_node
        )


@dataclasses.dataclass
class ConstraintModelControlLimit(ConstraintModelResidual):
    class_: T.ClassVar[str] = "ConstraintModelControlLimit"
    residual: T.Optional[ResidualModel] = dataclasses.field(default=None, init=False)
    lower: T.Optional[npt.NDArray[np.float64]] = dataclasses.field(
        default=None, init=False
    )
    upper: T.Optional[npt.NDArray[np.float64]] = dataclasses.field(
        default=None, init=False
    )

    def __post_init__(self):
        self.residual = ResidualModelControl()

    def build(self, data: BuildData):
        self.lower = -data.state.pinocchio.effortLimit
        self.upper = data.state.pinocchio.effortLimit
        return super().build(data)


@dataclasses.dataclass
class ConstraintListItem:
    name: str
    constraint: ConstraintModel
    active: bool = True


@dataclasses.dataclass
class DifferentialActionModel:
    pass


@dataclasses.dataclass
class DifferentialActionModelFreeFwdDynamics(DifferentialActionModel):
    class_: T.ClassVar[str] = "DifferentialActionModelFreeFwdDynamics"
    costs: T.List[CostModelSumItem]
    constraints: T.List[ConstraintListItem] = dataclasses.field(default_factory=list)

    """Differential action model using free forward dynamics.

    This dataclass aggregates stage `costs` and `constraints` and builds a
    Crocoddyl (or CoLMPC when required) `DifferentialActionModelFreeFwdDynamics`.
    The choice between `crocoddyl` and `colmpc` implementations is automatic
    and depends on whether any residuals require the specialized `colmpc`
    state/dynamics types (see `needs_colmpc_freefwd_dynamics`).
    """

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
        return DifferentialActionModelFreeFwdDynamics(**kwargs)

    def needs_colmpc_freefwd_dynamics(self) -> bool:
        for cost in self.costs:
            r = cost.cost.residual
            if r.needs_colmpc_freefwd_dynamics():
                return True
        if self.constraints:
            for constraint in self.constraints:
                r = constraint.constraint.residual
                if r.needs_colmpc_freefwd_dynamics():
                    return True
        return False

    def build(self, data: BuildData):
        costs = crocoddyl.CostModelSum(data.state)
        for cost in self.costs:
            c = cost.cost.build(data)
            costs.addCost(cost.name, c, cost.weight, cost.active)
        if self.needs_colmpc_freefwd_dynamics():
            DifferentialActionModelFreeFwdDynamics = (
                colmpc.DifferentialActionModelFreeFwdDynamics
            )
        else:
            DifferentialActionModelFreeFwdDynamics = (
                crocoddyl.DifferentialActionModelFreeFwdDynamics
            )
        if not self.constraints:
            return DifferentialActionModelFreeFwdDynamics(
                data.state, data.actuation, costs
            )
        else:
            manager = crocoddyl.ConstraintModelManager(data.state)
            for constraint in self.constraints:
                c = constraint.constraint.build(data)
                manager.addConstraint(constraint.name, c, constraint.active)
            return DifferentialActionModelFreeFwdDynamics(
                data.state, data.actuation, costs, manager
            )

    def update(self, data, obj, pt: WeightedTrajectoryPoint):
        for cost in self.costs:
            if cost.update:
                # collision avoidance cost activation use no vectors of weights,
                # so we directly modify the scalar weight
                if isinstance(cost.cost.residual, ResidualDistanceCollisionBase):
                    obj.costs.costs[cost.name].weight = pt.weights.w_collision_avoidance
                else:
                    cost.cost.update(data, obj.costs.costs[cost.name].cost, pt)

        # At the moment, we do not need to add support for
        # updating the constraints


@dataclasses.dataclass
class IntegratedActionModelAbstract:
    differential: DifferentialActionModel
    step_time: float = 0.0
    with_cost_residual: bool = True

    def update(self, data, obj, pt: WeightedTrajectoryPoint):
        self.differential.update(data, obj.differential, pt)


@dataclasses.dataclass
class IntegratedActionModelEuler(IntegratedActionModelAbstract):
    class_: T.ClassVar[str] = "IntegratedActionModelEuler"

    def build(self, data: BuildData):
        differential = self.differential.build(data)
        return crocoddyl.IntegratedActionModelEuler(
            differential, self.step_time, self.with_cost_residual
        )


@dataclasses.dataclass
class ShootingProblem:
    running_model: IntegratedActionModelAbstract
    terminal_model: IntegratedActionModelAbstract

    """Container describing the shooting problem structure.

    - `running_model` describes the stage model (applied at k=0..N-1)
    - `terminal_model` describes the terminal stage (k=N)

    Both fields are YAML-deserialized into the dataclass tree and later used
    to construct Crocoddyl models through `build()`.
    """

    def needs_colmpc_state(self) -> bool:
        return (
            self.running_model.differential.needs_colmpc_freefwd_dynamics()
            or self.terminal_model.differential.needs_colmpc_freefwd_dynamics()
        )

    def __post_init__(self):
        self.running_model = create_croco_dataclasses(self.running_model)
        self.terminal_model = create_croco_dataclasses(self.terminal_model)


class OCPCrocoGeneric(OCPBaseCroco):
    """Generic OCP builder that reads a YAML specification.

    `OCPCrocoGeneric` reads a YAML file describing the shooting problem
    (residuals, activations, costs, and integration scheme) and constructs a
    Crocoddyl `ShootingProblem` and solver via `OCPBaseCroco`.

    Key responsibilities / API:
    - parse the YAML and assemble `ShootingProblem` dataclasses
    - create running and terminal Crocoddyl models (`create_running_model_list`,
        `create_terminal_model`)
    - expose `input_transforms`: a dict of transforms (frame pairs) that
        must be provided externally (e.g. via TF2) before updating visual-servo
        residuals
    - `set_reference_weighted_trajectory(...)`: update references and
        activation weights from a list of `WeightedTrajectoryPoint` instances.
    """

    def __init__(
        self,
        robot_models: RobotModels,
        params: OCPParamsBaseCroco,
        yaml_file: T.Union[str, T.IO],
        expect_rolling_buffer: bool = False,
    ) -> None:
        with open(yaml_file, "r") as f:
            data = yaml.safe_load(f)
        self._data = ShootingProblem(**data)
        super().__init__(
            robot_models, params, use_colmpc_state=self._data.needs_colmpc_state()
        )
        self._expect_rolling_buffer = expect_rolling_buffer
        self._first_call = True
        self._check_rolling_horizon()
        self.init_debug_data_attributes()

    def _check_rolling_horizon(self) -> None:
        """With expect_rolling_buffer, check that the horizon can be rolled:
        every interval has a factor of 1 except the last one (ending on the
        terminal node), which may be larger. See RollingTrajectoryBuffer."""
        if self._expect_rolling_buffer:
            rolling_terminal_factor(self._ocp_params.dt_factor_n_seq)

    def reset_rolling(self) -> None:
        """Make the next set_reference_weighted_trajectory() call set the
        reference of every node instead of rolling them. Call it whenever the
        buffer stops being the continuation of the previous horizon (e.g. a
        new reference trajectory replaced the buffered one)."""
        self._first_call = True

    @property
    def _build_data(self) -> BuildData:
        if not hasattr(self, "_build_data_obj"):
            self._build_data_obj = BuildData(
                self._state, self._actuation, self._collision_model
            )
        return self._build_data_obj

    @property
    def input_transforms(self) -> T.Dict[T.Tuple[str, str], pinocchio.SE3]:
        """Returns a dictionary of transforms that the OCP needs as input.
        The keys are tuples of frame names. The first is the parent frame and
        the second is the child frame.
        The values are the current transform."""
        return self._build_data.transforms

    def create_running_model_list(self) -> list[crocoddyl.ActionModelAbstract]:
        running_model_list = []
        for dt in self._ocp_params.timesteps:
            running_model = self._data.running_model.build(self._build_data)
            running_model.differential.armature = self._robot_models.armature
            running_model.dt = dt
            running_model_list.append(running_model)
        assert len(running_model_list) == self.n_controls
        return running_model_list

    def create_terminal_model(self) -> crocoddyl.ActionModelAbstract:
        terminal_model = self._data.terminal_model.build(self._build_data)
        terminal_model.differential.armature = self._robot_models.armature
        terminal_model.dt = 0.0
        return terminal_model

    def init_debug_data_attributes(self) -> None:
        """
        Initialize references and residuals of dataclass OCPDebugData.
        """
        for cost in self._data.running_model.differential.costs:
            # Collision avoidance and gravity compensation costs only change
            # in weights, not references. ResidualModelNullspacePosition
            # carries its reference as `qref` (not the crocoddyl `.reference`
            # attribute this loop reads).
            if cost.update and not isinstance(
                cost.cost.residual,
                (
                    ResidualDistanceCollisionBase,
                    ResidualModelControlGrav,
                    ResidualModelNullspacePosition,
                ),
            ):
                self._debug_data.references.append((cost.name, None))
            if cost.publish_residual:
                self._debug_data.residuals.append((cost.name, None))

    def fill_debug_data(self, res, ocp_results) -> None:
        super().fill_debug_data(res=res, ocp_results=ocp_results)
        model = self._problem.runningModels[0]
        # fill references data only for first node because when resetting ocp, we are
        # shifting reference to next node, so we end up publishing all the references
        for reference_idx in range(len(self._debug_data.references)):
            name = self._debug_data.references[reference_idx][0]

            reference = model.differential.costs.costs[name].cost.residual.reference
            if isinstance(reference, pin.SE3):
                reference = pin.SE3ToXYZQUAT(reference)
            self._debug_data.references[reference_idx] = (name, reference)

        # fill residuals data
        for residual_idx in range(len(self._debug_data.residuals)):
            name = self._debug_data.residuals[residual_idx][0]
            residual_size = (
                self._problem.runningDatas[0]
                .differential.costs.costs[name]
                .residual.r.shape[0]
            )
            residual_prediction = np.zeros((self._ocp_params.n_controls, residual_size))
            for node_idx, data in enumerate(self._problem.runningDatas):
                residual_prediction[node_idx, :] = data.differential.costs.costs[
                    name
                ].residual.r
            self._debug_data.residuals[residual_idx] = (name, residual_prediction)

    def set_reference_weighted_trajectory(
        self, reference_weighted_trajectory: list[WeightedTrajectoryPoint]
    ):
        """Set the reference trajectory for the OCP.

        The method expects a list of `WeightedTrajectoryPoint` of length
        `n_controls + 1` (running stages + terminal). For each stage it updates
        the residual references and the activation weights. When
        `expect_rolling_buffer` is True the function supports shifting the
        running models in a circular buffer fashion used by MPC receding-horizon
        updates: on the first call it fills the running models, on subsequent
        calls it appends/rotates the models and updates only the last one.

        Args:
            reference_weighted_trajectory: list of `WeightedTrajectoryPoint`.
        """

        assert len(reference_weighted_trajectory) == self.n_controls + 1

        problem = self._solver.problem

        # Modify running costs reference and weights
        if self._expect_rolling_buffer:
            if self._first_call:
                for running_model, ref_weighted_pt in zip(
                    problem.runningModels, reference_weighted_trajectory[:-1]
                ):
                    self._data.running_model.update(
                        self._build_data, running_model, ref_weighted_pt
                    )
                self._first_call = False
            else:
                # The buffer advanced by one slot: running node k now needs the
                # reference node k+1 had, so move the first running model to
                # the end instead of re-setting every reference.
                problem.circularAppend(problem.runningModels[0])
                # circularAppend moves the model together with its dt. When the
                # last interval (to the terminal node) is longer than the
                # others, put the dts back: the model that held the long
                # interval is now second to last, the recycled one is last.
                timesteps = self._ocp_params.timesteps
                if self.n_controls > 1 and timesteps[-1] != timesteps[-2]:
                    problem.runningModels[-2].dt = timesteps[-2]
                    problem.runningModels[-1].dt = timesteps[-1]
                # Only the recycled model needs a new reference.
                self._data.running_model.update(
                    self._build_data,
                    problem.runningModels[-1],
                    reference_weighted_trajectory[-2],
                )
        else:
            for running_model, ref_weighted_pt in zip(
                problem.runningModels, reference_weighted_trajectory[:-1]
            ):
                self._data.running_model.update(
                    self._build_data, running_model, ref_weighted_pt
                )

        self._data.terminal_model.update(
            self._build_data, problem.terminalModel, reference_weighted_trajectory[-1]
        )

    @staticmethod
    def get_default_yaml_file(basename: str) -> pathlib.Path:
        file = pathlib.Path(__file__).parent / basename
        return file

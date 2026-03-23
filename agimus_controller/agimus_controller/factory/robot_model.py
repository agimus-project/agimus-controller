from copy import deepcopy
from dataclasses import dataclass, field
from pathlib import Path
from typing import Optional, Union, Tuple

import coal
import numpy as np
import numpy.typing as npt
import pinocchio as pin


@dataclass
class RobotModelParameters:
    q0: npt.NDArray[np.float64] = field(
        default_factory=lambda: np.array([], dtype=np.float64)
    )  # Initial full configuration of the robot
    free_flyer: bool = False  # True if the robot has a free flyer (SE3, 6 DoF)
    planar_base: bool = False  # True if the robot has a planar base (x, y, yaw — 3 DoF)
    moving_joint_names: list[str] = field(default_factory=list)
    robot_urdf: Union[Path, str] = (
        ""  # Path to the URDF file or string containing URDF as an XML
    )
    env_urdf: Union[None, Path, str] = (
        None  # Path to the environment URDF file or string containing URDF as an XML
    )
    srdf: Union[None, Path, str] = (
        None  # Path to the SRDF file or string containing SRDF as an XML
    )
    robot_attachment_frame: str = ""
    urdf_meshes_dir: Optional[Path] = (
        None  # Path to the directory containing the meshes and the URDF file.
    )
    collision_as_capsule: bool = (
        False  # True if the collision model should be reduced to capsules.
    )
    collision_pairs: list[Tuple[str, str]] = field(
        default_factory=list
    )  # list of collision pairs
    # By default, the collision model when convexified is a sum of spheres and cylinders, often representing capsules. Here, all the couples sphere cylinder sphere are replaced by coal capsules.
    # If True, the collision model takes into account collisions pairs written in the srdf file.
    self_collision: bool = False
    armature: npt.NDArray[np.float64] = field(
        default_factory=lambda: np.array([], dtype=np.float64)
    )  # Default empty NumPy array
    collision_color: npt.NDArray[np.float64] = field(
        default_factory=lambda: np.array([249.0, 136.0, 126.0, 125.0]) / 255.0
    )  # Red color for the collision model

    def __post_init__(self):
        if self.free_flyer and self.planar_base:
            raise ValueError("free_flyer and planar_base are mutually exclusive.")

        # Number of base DoFs added to the model before arm joints:
        #   free_flyer  → 6 (SE3 twist)
        #   planar_base → 3 (vx, vy, omega)
        #   none        → 0
        base_nv = 6 if self.free_flyer else (3 if self.planar_base else 0)
        expected_nv = base_nv + len(self.moving_joint_names)

        # Handle armature: default to zeros sized to the full nv.
        if self.armature.size == 0:
            self.armature = np.zeros(expected_nv, dtype=np.float64)

        if len(self.armature) != expected_nv:
            raise ValueError(
                f"Armature size mismatch. Expected {expected_nv} "
                f"({base_nv} base DoF + {len(self.moving_joint_names)} arm joints), "
                f"got {len(self.armature)}."
            )

        # Ensure URDF and SRDF are valid
        if not self.robot_urdf:
            raise ValueError("Robot URDF can not be an empty string.")
        elif isinstance(self.robot_urdf, Path) and not self.robot_urdf.is_file():
            raise ValueError(
                f"Robot URDF must be a valid file path. File: '{self.robot_urdf}' doesn't exist!"
            )

        if isinstance(self.env_urdf, Path) and not self.env_urdf.is_file():
            raise ValueError(
                f"Environment URDF must be a valid file path. File: '{self.env_urdf}' doesn't exist!"
            )
        if isinstance(self.srdf, Path) and not self.srdf.is_file():
            raise ValueError(
                f"SRDF must be a valid file path. File: '{self.srdf}' doesn't exist!"
            )

        if self.urdf_meshes_dir is not None and not self.urdf_meshes_dir.exists():
            raise ValueError(
                "urdf_meshes_dir must be a valid folder path. "
                f"Folder: '{self.urdf_meshes_dir}' doesn't exist!"
            )


class RobotModels:
    """Parse the robot model, reduce it and filter the collision model."""

    def __init__(self, param: RobotModelParameters):
        """Parse the robot model, reduce it and filter the collision model.

        Args:
            param (RobotModelParameters): Parameters to load the robot models.
        """
        self._params = param
        self._full_robot_model = None
        self._robot_model = None
        self._collision_model = None
        self._visual_model = None
        self.load_models()  # Populate models

    @property
    def params(self) -> RobotModelParameters:
        return self._params

    @property
    def full_robot_model(self) -> pin.Model:
        """Full robot model."""
        if self._full_robot_model is None:
            raise AttributeError("Full robot model has not been initialized yet.")
        return self._full_robot_model

    @property
    def robot_model(self) -> pin.Model:
        """Robot model, reduced if specified in the parameters."""
        if self._robot_model is None:
            raise AttributeError("Robot model has not been computed yet.")
        return self._robot_model

    @property
    def visual_model(self) -> pin.GeometryModel:
        """Visual model of the robot."""
        if self._visual_model is None:
            raise AttributeError("Visual model has not been computed yet.")
        return self._visual_model

    @property
    def collision_model(self) -> pin.GeometryModel:
        """Collision model of the robot."""
        if self._collision_model is None:
            raise AttributeError("Colision model has not been computed yet.")
        return self._collision_model

    def load_models(self) -> None:
        """Load and prepare robot models based on parameters."""
        self._q0 = deepcopy(self._params.q0)
        self._load_full_pinocchio_models()
        self._lock_joints()
        if self._params.collision_as_capsule:
            self._update_collision_model_to_capsules()
        if self._params.self_collision:
            self._update_collision_model_to_self_collision()
        self._add_collision_pairs()

    def _load_urdf(
        self,
        urdf: Path | str,
        use_free_flyer: bool,
        use_planar_base: bool,
        geometry_types: list[pin.GeometryType],
    ) -> tuple[pin.Model, pin.CollisionGeometry]:
        """Build pinocchio's models from URDF."""
        try:
            # load robot models
            if isinstance(urdf, Path):
                print(f"Loaded URDF from file: {str(urdf)}")
                with open(urdf, "r") as file:
                    urdf = file.read().replace("\n", "")
            else:
                urdf = urdf
                print("Loaded URDF from XML.")
            if use_free_flyer:
                robot_model = pin.buildModelFromXML(urdf, pin.JointModelFreeFlyer())
            elif use_planar_base:
                robot_model = pin.buildModelFromXML(urdf, pin.JointModelPlanar())
            else:
                robot_model = pin.buildModelFromXML(urdf)
            package_dirs = (
                self._params.urdf_meshes_dir.absolute().as_posix()
                if self._params.urdf_meshes_dir is not None
                else None
            )
            geometry_type_models = [
                (
                    pin.buildGeomFromUrdfString(
                        robot_model,
                        urdf,
                        geometry_type,
                        package_dirs=package_dirs,
                    )
                )
                for geometry_type in geometry_types
            ]
        except Exception as e:
            raise ValueError(f"Failed to load URDF models from {urdf}: {e}")
        return (robot_model, *geometry_type_models)

    def _load_full_pinocchio_models(self) -> None:
        """Load the full robot model, the visual model and the collision model."""
        geometry_types = [
            pin.GeometryType.COLLISION,
            pin.GeometryType.VISUAL,
        ]
        self._full_robot_model, self._collision_model, self._visual_model = (
            self._load_urdf(
                self._params.robot_urdf,
                self._params.free_flyer,
                self._params.planar_base,
                geometry_types,
            )
        )
        if self._params.env_urdf is not None:
            env_model, env_collision_model, env_visual_model = self._load_urdf(
                self._params.env_urdf,
                False,
                False,
                geometry_types,
            )

            # make robot models append environment models
            robot_attachment_frame_id = 0
            if self._params.robot_attachment_frame:
                robot_attachment_frame_id = env_model.getFrameId(
                    self._params.robot_attachment_frame
                )
            print(
                f"Attaching robot model to environment frame '{self._params.robot_attachment_frame}' (id={robot_attachment_frame_id})"
            )
            _, self._visual_model = pin.appendModel(
                env_model,
                self._full_robot_model,
                env_visual_model,
                self._visual_model,
                robot_attachment_frame_id,
                pin.SE3.Identity(),
            )
            self._full_robot_model, self._collision_model = pin.appendModel(
                env_model,
                self._full_robot_model,
                env_collision_model,
                self._collision_model,
                robot_attachment_frame_id,
                pin.SE3.Identity(),
            )

    def _lock_joints(self) -> None:
        """Apply locked joints."""
        # Sanity check.
        for jn in self._params.moving_joint_names:
            if jn not in self._full_robot_model.names:
                raise ValueError(
                    jn + " not in the model. Model is:" + str(self._full_robot_model)
                )
        # Find the joints to lock.
        # When a floating base (free_flyer) or planar base is used, the root
        # joint (index 1, typically named "root_joint") must NOT be locked so
        # that the base DoFs survive the reduction.
        has_base_joint = self._params.free_flyer or self._params.planar_base
        root_joint_id = 1 if has_base_joint else None
        joints_to_lock = []
        for jn in self._full_robot_model.names:
            if jn == "universe":
                continue
            jid = self._full_robot_model.getJointId(jn)
            if has_base_joint and jid == root_joint_id:
                continue
            if jn not in self._params.moving_joint_names:
                joints_to_lock.append(jid)
        if len(self._q0) == 0:
            self._q0 = pin.neutral(self._full_robot_model)
        (
            self._robot_model,
            [
                self._collision_model,
                self._visual_model,
            ],
        ) = pin.buildReducedModel(
            self._full_robot_model,
            [self._collision_model, self._visual_model],
            joints_to_lock,
            self._q0,
        )

    def _update_collision_model_to_capsules(self) -> None:
        """Update the collision model to capsules."""
        list_names_capsules = []
        geom_objects = self._collision_model.geometryObjects.copy()
        # Iterate through geometry objects in the collision model
        for geom_object in geom_objects:
            geometry = geom_object.geometry
            # Convert cylinders to capsules
            if isinstance(geometry, coal.Cylinder):
                # Remove superfluous suffix from the name
                split_name = geom_object.name.split("_")
                base_name = "_".join(split_name[:-1])
                if sum(1 for obj in geom_objects if base_name in obj.name) < 3:
                    continue
                id = int(split_name[-1])
                name = self._generate_capsule_name(base_name, list_names_capsules)
                list_names_capsules.append(name)
                capsule = pin.GeometryObject(
                    name=name,
                    parent_frame=geom_object.parentFrame,
                    parent_joint=geom_object.parentJoint,
                    collision_geometry=coal.Capsule(
                        geometry.radius, 2 * geometry.halfLength
                    ),
                    placement=geom_object.placement,
                )
                capsule.meshColor = self._params.collision_color
                self._collision_model.addGeometryObject(capsule)
                self._collision_model.removeGeometryObject(geom_object.name)
                self._collision_model.removeGeometryObject(
                    base_name + "_" + str(id + 1)
                )
                self._collision_model.removeGeometryObject(
                    base_name + "_" + str(id + 2)
                )
            # Remove useless meshes.
            elif (
                not isinstance(geometry, coal.Sphere)
                and not isinstance(geometry, coal.Box)
                and not isinstance(geometry, coal.Cylinder)
            ):
                self._collision_model.removeGeometryObject(geom_object.name)

        # removeGeometryObject (pinocchio) erases the pairs of the removed objects
        # from collisionPairs but not from collisionPairMapping, so
        # existCollisionPair and findCollisionPair go stale. Rebuild the mapping.
        pairs = [
            pin.CollisionPair(pair.first, pair.second)
            for pair in self._collision_model.collisionPairs
        ]
        self._collision_model.removeAllCollisionPairs()
        for pair in pairs:
            self._collision_model.addCollisionPair(pair)

    def _update_collision_model_to_self_collision(self) -> None:
        """Update the collision model to self collision."""
        self._collision_model.addAllCollisionPairs()
        if isinstance(self._params.srdf, Path):
            pin.removeCollisionPairs(
                self._robot_model,
                self._collision_model,
                str(self._params.srdf.absolute()),
            )
        elif isinstance(self._params.srdf, str):
            pin.removeCollisionPairsFromXML(
                self._robot_model,
                self._collision_model,
                self._params.srdf,
            )

    def _add_collision_pairs(self) -> None:
        """Add collision pairs to the collision model."""
        for geom1_name, geom2_name in self._params.collision_pairs:
            for geom in (geom1_name, geom2_name):
                if not self.collision_model.existGeometryName(geom):
                    raise ValueError(
                        f"Invalid collision pair with name {geom}{self.collision_model}"
                    )
            geom1_id = self.collision_model.getGeometryId(geom1_name)
            geom2_id = self.collision_model.getGeometryId(geom2_name)
            self.collision_model.addCollisionPair(pin.CollisionPair(geom1_id, geom2_id))

    def _generate_capsule_name(self, base_name: str, existing_names: list[str]) -> str:
        """Generates a unique capsule name for a geometry object.
        Args:
            base_name (str): The base name of the geometry object.
            existing_names (list): List of names already assigned to capsules.
        Returns:
            str: Unique capsule name.
        """
        i = 0
        while f"{base_name}_capsule_{i}" in existing_names:
            i += 1
        return f"{base_name}_capsule_{i}"

    @property
    def armature(self) -> npt.NDArray[np.float64]:
        """Armature of the robot.
        Returns:
            npt.NDArray[np.float64]: Armature of the robot, of size nv of the
            (reduced) robot model. The armature given in the parameters is
            ordered like moving_joint_names, with one value per joint; it is
            placed at each joint's velocity indices in the robot model.
        """
        if self._robot_model is None:
            raise RuntimeError(
                "A robot model must be loaded before getting the armature."
            )
        armature = np.zeros(self._robot_model.nv, dtype=np.float64)
        for name, value in zip(self._params.moving_joint_names, self._params.armature):
            joint = self._robot_model.joints[self._robot_model.getJointId(name)]
            armature[joint.idx_v : joint.idx_v + joint.nv] = value
        return armature

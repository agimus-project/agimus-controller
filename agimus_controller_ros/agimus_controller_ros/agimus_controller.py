#!/usr/bin/env python3
from copy import deepcopy
import numpy as np
import pinocchio as pin
import threading
import time
import os
import resource_retriever
import yaml
from functools import partial

import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

import rclpy.time
from std_msgs.msg import Int32, String
from geometry_msgs.msg import Pose, Twist, WrenchStamped
from agimus_msgs.msg import MpcInput, MpcDebug
from rcl_interfaces.srv import GetParameters
import builtin_interfaces

from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener

import linear_feedback_controller_msgs_py.lfc_py_types as lfc_py_types
from linear_feedback_controller_msgs_py.numpy_conversions import (
    sensor_msg_to_numpy,
    control_numpy_to_msg,
)
from linear_feedback_controller_msgs.msg import Contact, Control, Sensor
from sensor_msgs.msg import JointState

from agimus_controller.mpc import MPC, clamp_torques
from agimus_controller.mpc_data import OCPResults
from agimus_controller.ocp.ocp_croco_generic import OCPCrocoGeneric, add_modules
from agimus_controller.ocp_param_base import OCPParamsBaseCroco
from agimus_controller.warm_start_reference import WarmStartReference
from agimus_controller.warm_start_shift_previous_solution import (
    WarmStartShiftPreviousSolution,
)
from agimus_controller.factory.robot_model import RobotModels, RobotModelParameters


from agimus_controller_ros.ros_utils import (
    mpc_msg_to_weighted_traj_point,
    mpc_debug_data_to_msg,
    transform_msg_to_se3,
    ros_pose_to_se3,
    sensor_ff_to_planar_state,
)


from agimus_controller.trajectory import (
    ConstantTrajectoryBuffer,
    RollingTrajectoryBuffer,
    TrajectoryBuffer,
    TrajectoryPoint,
)
from agimus_controller_ros.agimus_controller_parameters import agimus_controller_params

# TODO(tiago-pro-force-feedback): promote to a declared ROS parameter (would
# require regenerating agimus_controller_parameters.py/.yaml via
# generate_parameter_library). Name of the contact entry added to the
# published /ocp_x0, the frame of the measured wrench (`wrench` topic).
_FORCE_CONTACT_NAME = "wrist_right_ft_sensor_link"
# Hard clamp on the measured contact force before it is fed as the augmented
# state's x0.f. Bounds the OCP's reaction to a sensor glitch or a hard slam.
_CONTACT_FORCE_CLAMP_N = 200.0
# Sign applied to the measured force (`wrench` topic, filtered and gravity
# compensated by force_sensor_filter) before it enters x0.f.
_CONTACT_FORCE_SIGN = 1.0
# A wrench older than this (time since its reception) is not used: x0.f
# falls back to zero.
_FORCE_TIMEOUT_S = 0.1


class RobotModelsMixin:
    def init_ros_robot_creation(self) -> None:
        self.q0 = None
        self.robot_description_msg = None
        self.environment_msg = None
        self.robot_srdf_description_msg = None

        # moving_joint_names is fetched asynchronously in initialization_callback
        # to avoid blocking __init__ when the LFC service is not yet available.
        self.moving_joint_names = None
        self._lfc_param_future = None
        self._lfc_param_client = self.create_client(
            GetParameters, "/linear_feedback_controller/get_parameters"
        )

        self.subscriber_robot_description = self.create_subscription(
            String,
            "/robot_description",
            self.robot_description_callback,
            qos_profile=QoSProfile(
                depth=1,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
                reliability=ReliabilityPolicy.RELIABLE,
            ),
        )
        self.subscriber_environment_description = self.create_subscription(
            String,
            "/environment_description",
            self.environment_description_callback,
            qos_profile=QoSProfile(
                depth=1,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
                reliability=ReliabilityPolicy.RELIABLE,
            ),
        )
        self.subscriber_robot_srdf_description = self.create_subscription(
            String,
            "/robot_srdf_description",
            self.robot_srdf_description_callback,
            qos_profile=QoSProfile(
                depth=1,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
                reliability=ReliabilityPolicy.RELIABLE,
            ),
        )
        self.state_subscriber = self.create_subscription(
            JointState,
            "joint_states",
            self.joint_states_callback,
            qos_profile=QoSProfile(
                depth=10,
                reliability=ReliabilityPolicy.BEST_EFFORT,
            ),
        )

    def robot_description_callback(self, msg: String) -> None:
        """Set robot description xml msg."""
        self.robot_description_msg = msg

    def environment_description_callback(self, msg: String) -> None:
        """Set environment description xml msg."""
        self.environment_msg = msg

    def robot_srdf_description_callback(self, msg: String) -> None:
        """Set robot srdf description xml msg."""
        self.robot_srdf_description_msg = msg

    def joint_states_callback(self, joint_states_msg: JointState) -> None:
        """Set joint state reference."""
        if (
            self.robot_description_msg is None
            or self.environment_msg is None
            or self.robot_srdf_description_msg is None
        ):
            return
        if self.q0 is None:
            self.q0 = np.array(joint_states_msg.position)
            self.q0_names = list(joint_states_msg.name)
            self.destroy_subscription(self.state_subscriber)
            self.destroy_subscription(self.subscriber_robot_description)
            self.destroy_subscription(self.subscriber_robot_srdf_description)
            self.destroy_subscription(self.subscriber_environment_description)

    def ros_robot_ready(self) -> bool:
        if self.robot_description_msg is None:
            self.get_logger().warn(
                "Waiting for robot descriptions...",
                throttle_duration_sec=5.0,
            )
        if self.environment_msg is None:
            self.get_logger().warn(
                "Waiting for environment description...",
                throttle_duration_sec=5.0,
            )
        if self.robot_srdf_description_msg is None:
            self.get_logger().warn(
                "Waiting for robot SRDF description...",
                throttle_duration_sec=5.0,
            )
        return self.q0 is not None

    def create_robot_models(self, **robot_model_parameters_kwargs) -> None:
        robot_params = RobotModelParameters(
            robot_urdf=self.robot_description_msg.data,
            env_urdf=self.environment_msg.data,
            srdf=self.robot_srdf_description_msg.data,
            moving_joint_names=self.moving_joint_names,
            **robot_model_parameters_kwargs,
        )
        self.robot_models = RobotModels(robot_params)
        self.rmodel = self.robot_models._robot_model

        self.get_logger().info("Robot Models initialized")


class AgimusController(Node, RobotModelsMixin):
    """Agimus controller's ROS 2 node class."""

    def __init__(self, node_name: str = "agimus_controller_node") -> None:
        """Get ROS parameters, initialize trajectory buffer and ros attributes."""
        super().__init__(node_name)
        self.param_listener = agimus_controller_params.ParamListener(self)
        self.params = self.param_listener.get_params()
        self.params.ocp.armature = np.array(self.params.ocp.armature)
        buffer_cls = {
            "standard": TrajectoryBuffer,
            "constant": ConstantTrajectoryBuffer,
            "rolling": RollingTrajectoryBuffer,
        }[self.params.trajectory_buffer]
        self.traj_buffer = buffer_cls(self.params.ocp.dt_factor_n_seq)
        # Guards traj_buffer: it is filled by mpc_input_callback (own callback
        # group/thread) while the MPC timer reads and trims it. Shared with the
        # MPC object (see setup_mpc), which holds it only around buffer
        # accesses, never during the solve.
        self._buffer_lock = threading.RLock()
        self.params.collision_pairs = [
            (
                self.params.get_entry(collision_pair_name).first,
                self.params.get_entry(collision_pair_name).second,
            )
            for collision_pair_name in self.params.collision_pairs_names
        ]
        # Check that the number of threads is suitable
        # Source: https://stackoverflow.com/a/55423170
        if self.params.ocp.n_threads > len(os.sched_getaffinity(0)):
            self.get_logger().warn(
                f"The requested number of threads {self.params.ocp.n_threads} is higher than the number of usable cores {len(os.sched_getaffinity(0))}"
            )
        self.ocp_params = OCPParamsBaseCroco(
            dt=self.params.ocp.dt,
            dt_factor_n_seq=self.params.ocp.dt_factor_n_seq,
            horizon_size=self.params.ocp.horizon_size,
            solver_iters=self.params.ocp.max_iter,
            callbacks=self.params.ocp.activate_callback,
            qp_iters=self.params.ocp.max_qp_iter,
            use_debug_data=self.params.publish_debug_data,
            n_threads=self.params.ocp.n_threads,
            max_solve_time=self.params.ocp.max_solve_time,
            termination_tolerance=self.params.ocp.termination_tolerance,
        )
        self.last_point = None
        self.first_run_done = False
        self._collision_viser = None
        self.rmodel = None
        # Per-joint torque bounds (see _compute_torque_limits()), set in setup_mpc().
        self._torque_limits: np.ndarray | None = None
        self.mpc = None
        self.np_sensor_msg = None
        # Highest MpcInput.id seen so far — a non-increasing id marks a fresh
        # reference trajectory (the publisher restarts its counter at 0).
        self._last_mpc_input_id = -1
        # Stores the OCP result to be able to publish it
        # at next iteration, when using a constant delay
        self._ocp_res = None

        self.initialize_ros_attributes()
        self.get_logger().info(
            f"Init done. Horizon total time is {self.ocp_params.total_time}"
        )

    def initialize_ros_attributes(self) -> None:
        """Initialize ROS related attributes such as Publishers, Subscribers and Timers"""
        self.sensor_msg = None
        self.control_msg = None
        # Latest wrench (`wrench` topic) and its reception time
        # (time.monotonic()), see _latest_force().
        self._wrench_msg: WrenchStamped | None = None
        self._wrench_rx_time: float | None = None
        # Sensor message the current MPC cycle was solved from (snapshot of
        # sensor_msg taken at the start of run_callback).
        self._cycle_sensor_msg: Sensor | None = None

        self.init_ros_robot_creation()

        # The measurements are received in their own callback group, served
        # by a second thread of the executor (see main()): they keep being
        # updated while the OCP is solved, and each cycle picks up the latest
        # robot state and force. Depth 1: older samples are dropped.
        self._measurements_cb_group = MutuallyExclusiveCallbackGroup()
        latest_only = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )
        # Robot state, directly from the LFC.
        self.sensor_subscriber = self.create_subscription(
            Sensor,
            "sensor",
            self.sensor_callback,
            qos_profile=latest_only,
            callback_group=self._measurements_cb_group,
        )
        # Contact force, filtered and gravity compensated (force_sensor_filter
        # ~/wrench), in the frame _FORCE_CONTACT_NAME.
        self.wrench_subscriber = self.create_subscription(
            WrenchStamped,
            "wrench",
            self.wrench_callback,
            qos_profile=latest_only,
            callback_group=self._measurements_cb_group,
        )
        # The references get their own callback group, served by a third
        # executor thread (see main()). In the default group they shared a
        # mutually exclusive group with the MPC timer: once a solve took longer
        # than the timer period, the timer was always ready again and starved
        # this subscription, draining the buffer although the planner kept
        # publishing.
        self._mpc_input_cb_group = MutuallyExclusiveCallbackGroup()
        self.subscriber_mpc_input = self.create_subscription(
            MpcInput,
            "mpc_input",
            self.mpc_input_callback,
            qos_profile=QoSProfile(
                depth=1000,
                reliability=ReliabilityPolicy.BEST_EFFORT,
            ),
            callback_group=self._mpc_input_cb_group,
        )

        # Create topic subscribers for MPC geometries
        self.geom_subscribers = []
        for geom_name in self.params.moving_geometries_names:
            # Skip invalid topic name
            if geom_name == "":
                continue
            self.geom_subscribers.append(
                self.create_subscription(
                    Pose,
                    geom_name,
                    partial(self.update_geom_pose_callback, geom_name=geom_name),
                    10,
                )
            )

        self.control_publisher = self.create_publisher(
            Control,
            "control",
            qos_profile=QoSProfile(
                depth=10,
                reliability=ReliabilityPolicy.BEST_EFFORT,
            ),
        )
        self.base_cmd_vel_publisher = self.create_publisher(
            Twist,
            "base_cmd_vel",
            qos_profile=QoSProfile(
                depth=10,
                reliability=ReliabilityPolicy.BEST_EFFORT,
            ),
        )
        if self.params.publish_buffer_size:
            self.ocp_buffer_size_pub = self.create_publisher(
                Int32,
                "mpc_buffer_size",
                qos_profile=QoSProfile(
                    depth=10,
                    reliability=ReliabilityPolicy.BEST_EFFORT,
                ),
            )

        if self.params.publish_debug_data:
            self.ocp_solve_time_pub = self.create_publisher(
                builtin_interfaces.msg.Duration,
                "ocp_solve_time",
                qos_profile=QoSProfile(
                    depth=10,
                    reliability=ReliabilityPolicy.BEST_EFFORT,
                ),
            )
            self.ocp_x0_pub = self.create_publisher(
                Sensor,
                "ocp_x0",
                qos_profile=QoSProfile(
                    depth=10,
                    reliability=ReliabilityPolicy.BEST_EFFORT,
                ),
            )
            self.mpc_debug_pub = self.create_publisher(
                MpcDebug,
                "mpc_debug",
                qos_profile=QoSProfile(
                    depth=10,
                    reliability=ReliabilityPolicy.BEST_EFFORT,
                ),
            )

        self._init_timer = self.create_timer(0.1, self.initialization_callback)

    def initialize_tf_listener(self):
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

    def update_transforms(self):
        latest_time = rclpy.time.Time()
        current_time = self.get_clock().now()
        transforms = self.ocp.input_transforms
        for key in transforms:
            parent_frame, child_frame = key
            try:
                # Note that `latest_time` is used and not `current_time` because
                # the latter leads to an interpolation into the future.
                # see https://docs.ros.org/en/humble/Tutorials/Intermediate/Tf2/Learning-About-Tf2-And-Time-Cpp.html#update-the-listener-node
                t = self.tf_buffer.lookup_transform(
                    parent_frame, child_frame, latest_time
                )
                t_stamp = rclpy.time.Time.from_msg(t.header.stamp)
                # if timestamp is 0, we assume it's a static transform published once at the beginning
                if (
                    t_stamp.nanoseconds != 0
                    and (current_time - t_stamp).nanoseconds > 0.5e9
                ):
                    self.get_logger().info(
                        f"Transform {parent_frame} to {child_frame} is too old. Latest time is {t.header.stamp}",
                        throttle_duration_sec=1.0,
                    )
                    M = None
                else:
                    M = transform_msg_to_se3(t.transform)
            except TransformException as ex:
                self.get_logger().info(
                    f"Could not transform {parent_frame} to {child_frame}: {ex}",
                    throttle_duration_sec=1.0,
                )
                M = None
            transforms[key] = M

    def setup_mpc(self):
        """Creates mpc, ocp, warmstart"""
        yaml_file = self.params.ocp.definition_yaml_file
        if yaml_file == "":
            yaml_file = OCPCrocoGeneric.get_default_yaml_file("ocp_goal_reaching.yaml")
        else:
            yaml_file = resource_retriever.get_filename(yaml_file, use_protocol=False)
        self.get_logger().info(f"Loading OCP definition file {yaml_file}")
        self._ocp_definition_file = yaml_file

        # Auto-detect force-feedback OCPs (running_model.differential.class ==
        # DAMSoftContactAugmentedFwdDynamics) from the yaml itself, rather than
        # a hardcoded/global switch: this node is shared across every TIAGo Pro
        # demo (02, 03, 05, 07...), and while OCPCrocoForceFeedbackGeneric is a
        # safe superset of OCPCrocoGeneric (only adds class registrations,
        # nothing removed/overridden), WarmStartShiftPreviousSolutionForceFeedback
        # is NOT backward-compatible — its setup() reads
        # model.differential.enabled_directions, which only exists on the
        # soft-contact differential class and would crash on a standard yaml.
        # See project_demo07_force_feedback_scoping memory.
        with open(yaml_file, "r") as f:
            running_diff_class = yaml.safe_load(f)["running_model"]["differential"][
                "class"
            ]
        use_force_feedback = running_diff_class == "DAMSoftContactAugmentedFwdDynamics"
        # Stashed on self: setup_mpc_initial_guess() needs it too, to augment
        # x0/x_init with the force component (WarmStartReference doesn't know
        # about the augmented state — see that method for details).
        self.use_force_feedback = use_force_feedback

        if use_force_feedback:
            # Imported here: only force-feedback OCPs need force_feedback_mpc.
            from agimus_controller.ocp.ocp_croco_generic_force_feedback import (
                OCPCrocoForceFeedbackGeneric,
                get_globals,
            )
            from agimus_controller.warm_start_shift_previous_solution_force_feedback import (
                WarmStartShiftPreviousSolutionForceFeedback,
            )

            add_modules(get_globals())
            self.ocp = OCPCrocoForceFeedbackGeneric(
                self.robot_models,
                self.ocp_params,
                yaml_file,
                expect_rolling_buffer=self.traj_buffer.is_rolling,
            )
            release = self.params.contact_release
            self.ocp.configure_contact_release(
                release.enabled, release.force_threshold, release.hold_time
            )
            if release.enabled:
                self.get_logger().info(
                    "Contact release: when the contact is expected to break, its "
                    "model is switched off once the measured force stays below "
                    f"{release.force_threshold:.2f} N for {release.hold_time:.3f} s."
                )
        else:
            self.ocp = OCPCrocoGeneric(
                self.robot_models,
                self.ocp_params,
                yaml_file,
                expect_rolling_buffer=self.traj_buffer.is_rolling,
            )

        if len(self.ocp.input_transforms) > 0:
            self.initialize_tf_listener()

        if use_force_feedback:
            self._ws_shift = WarmStartShiftPreviousSolutionForceFeedback()
            self._ws_shift.setup(self.robot_models, self.ocp_params, yaml_file)
        else:
            self._ws_shift = WarmStartShiftPreviousSolution()
            self._ws_shift.setup(self.robot_models, self.ocp_params)

        self.mpc = MPC()
        self.mpc.buffer_lock = self._buffer_lock
        gating = self.params.warm_start_gating
        self.mpc.set_warm_start_gating(gating.enabled, gating.max_kkt)
        self.mpc.setup(ocp=self.ocp, warm_start=self._ws_shift, buffer=self.traj_buffer)
        self._torque_limits = self._compute_torque_limits()
        self.mpc.set_torque_limits(self._torque_limits)

    def _compute_torque_limits(self) -> np.ndarray | None:
        """Per-joint torque bounds of the MPC controls (torque_limits.*
        parameters): the explicit values, or scale * URDF effort limits.
        None when disabled."""
        params = self.params.torque_limits
        if not params.enabled:
            self.get_logger().warn(
                "Torque clamping is DISABLED (torque_limits.enabled is false)."
            )
            return None
        nv = self.rmodel.nv
        # [0.0] is the "not set" default (see the parameter description).
        if list(params.values) != [0.0]:
            if len(params.values) != nv:
                raise ValueError(
                    f"torque_limits.values has {len(params.values)} elements, "
                    f"the MPC model has {nv} joints."
                )
            limits = np.asarray(params.values, dtype=np.float64)
            source = "torque_limits.values"
        else:
            limits = params.scale * np.asarray(
                self.rmodel.effortLimit, dtype=np.float64
            )
            source = f"{params.scale} * URDF effort limits"
        if np.any(~np.isfinite(limits)) or np.any(limits <= 0.0):
            raise ValueError(
                f"Invalid torque limits from {source}: {limits}. Every joint "
                "needs a positive, finite limit (set torque_limits.values if "
                "the URDF lacks effort limits)."
            )
        self.get_logger().info(
            f"Clamping the MPC torques (output and warm start) to {source}: "
            f"{np.array2string(limits, precision=1)} Nm"
        )
        return limits

    def setup_collision_viser(self) -> None:
        """Opens a Viser window of the collision model and pairs of the OCP.

        Shows the collision model used by the OCP (with the pairs it registered
        from the definition file) at the measured state and along the MPC
        prediction. Debug only: distances are computed in Python, in a thread
        of this process.
        """
        cfg = self.params.collision_viser
        try:
            from agimus_controller.viewer.collision_viser import CollisionViser
            from agimus_controller.viewer.ocp_collisions import (
                annotate_collision_pairs,
                find_collision_residuals,
            )

            with open(self._ocp_definition_file) as f:
                residuals = find_collision_residuals(yaml.safe_load(f) or {})
            param_pairs = {
                name: pair
                for name, pair in zip(
                    [n for n in self.params.collision_pairs_names if n],
                    self.params.collision_pairs,
                )
            }
            pairs, pair_info, problems = annotate_collision_pairs(
                self.robot_models.collision_model,
                param_pairs,
                residuals,
                other_pairs_label=(
                    "all pairs (`self_collision: true`, SRDF filtered)"
                    if self.params.self_collision
                    else "collision model pair"
                ),
            )
            problems += self._locked_joint_problems()
            model = self.robot_models.robot_model
            description = (
                f"Collision model of the OCP of `{self.get_name()}`: moving joints "
                f"{', '.join(f'`{model.names[j]}`' for j in range(1, model.njoints))}, "
                f"collision_as_capsule: {self.params.collision_as_capsule}, "
                f"self_collision: {self.params.self_collision}.\n\n"
                f"OCP definition: `{self._ocp_definition_file}`.\n\n"
                "*Source*: the measured state, or the MPC prediction (state "
                "nodes of the last solve)."
            )
            self._collision_viser = CollisionViser(
                title="agimus_controller collision model",
                model=model,
                collision_model=self.robot_models.collision_model,
                pairs=pairs,
                visual_model=self.robot_models.visual_model,
                pair_info=pair_info,
                description=description,
                warning_distance=cfg.warning_distance,
                port=cfg.port,
                rate=cfg.rate,
                follow_placements=True,
                logger=self.get_logger(),
            )
            self._collision_viser.set_problems(problems)
        except Exception as e:
            self.get_logger().error(f"Cannot open the collision Viser window: {e}")
            self._collision_viser = None
            return
        self._last_prediction_time = 0.0
        self.create_timer(1.0 / cfg.rate, self.collision_viser_callback)

    def _locked_joint_problems(self) -> list[str]:
        """Joints locked at neutral in the model while measured elsewhere."""
        names = getattr(self, "q0_names", None)
        if not names or len(names) != len(self.q0):
            return []
        full = self.robot_models.full_robot_model
        neutral = pin.neutral(full)
        measured = dict(zip(names, self.q0))
        problems = []
        for jid in range(1, full.njoints):
            name = full.names[jid]
            joint = full.joints[jid]
            if name in self.moving_joint_names or name not in measured or joint.nq != 1:
                continue
            ref = neutral[joint.idx_q]
            if abs(measured[name] - ref) > 0.02:
                problems.append(
                    f"`{name}` is locked at {ref:.3f} in the model, measured "
                    f"{measured[name]:.3f} at start up."
                )
        return problems

    def collision_viser_callback(self) -> None:
        """Feeds the collision window with the measured state and prediction."""
        sensor_msg = self.sensor_msg
        if self._collision_viser is None or sensor_msg is None:
            return
        nq = self.robot_models.robot_model.nq
        q = np.asarray(sensor_msg.joint_state.position)
        if q.shape == (nq,):
            self._collision_viser.set_configuration(q)
        rate = self.params.collision_viser.prediction_rate
        now = time.monotonic()
        if rate <= 0.0 or now - self._last_prediction_time < 1.0 / rate:
            return
        results = getattr(self.ocp, "ocp_results", None) if self.mpc else None
        states = getattr(results, "states", None)
        if states is None or len(states) == 0:
            return
        self._last_prediction_time = now
        prediction = np.array([np.asarray(x)[:nq] for x in states])
        self._collision_viser.set_trajectories(
            {"MPC prediction": prediction},
            f"MPC prediction of the last solve, {len(prediction)} nodes.",
        )

    def setup_mpc_initial_guess(self):
        # Use WarmStartReference for initialization
        ws_ref = WarmStartReference()
        ws_ref.setup(self.robot_models._robot_model)

        sensor_msg = self.sensor_msg
        self._cycle_sensor_msg = sensor_msg
        np_sensor_msg: lfc_py_types.Sensor = sensor_msg_to_numpy(sensor_msg)
        q_arm = np_sensor_msg.joint_state.position
        v_arm = np_sensor_msg.joint_state.velocity
        if self.params.planar_base:
            q_sensor, v_sensor = sensor_ff_to_planar_state(
                sensor_msg, q_arm, v_arm
            )
        else:
            q_sensor, v_sensor = q_arm, v_arm
        initial_state = TrajectoryPoint(
            time_ns=self.get_clock().now().nanoseconds,
            robot_configuration=q_sensor,
            robot_velocity=v_sensor,
            robot_acceleration=np.zeros_like(v_sensor),
            forces=self._latest_force(),
        )
        with self._buffer_lock:
            reference_trajectory = self.traj_buffer.horizon
        if len(self.ocp.input_transforms) > 0:
            # We assume that TF buffer has been given enough time between setup_mpc and setup_mpc_initial_guess
            # for the transforms to be available.
            self.update_transforms()
        self.ocp.set_reference_weighted_trajectory(reference_trajectory)

        reference_trajectory_points = [el.point for el in reference_trajectory]
        x0, x_init, u_init = ws_ref.generate(initial_state, reference_trajectory_points)

        # WarmStartReference always returns the plain [q, v] state (no concept
        # of the augmented [q, v, f] state) — augment it here for the
        # force-feedback case, same force-slicing logic as
        # WarmStartShiftPreviousSolutionForceFeedback.generate() (crocoddyl
        # otherwise rejects x0 with a size mismatch: 14 vs 17). See
        # project_demo07_force_feedback_scoping memory.
        if self.use_force_feedback:
            enabled = self.ocp.enabled_directions
            force = initial_state.forces
            if force is None:
                self.get_logger().warn(
                    f"No wrench on '{self.wrench_subscriber.topic_name}' — "
                    "using zero force for the initial guess."
                )
                force = pin.Force.Zero()
            force_component = (
                force.linear if sum(enabled) > 1 else force.linear[enabled]
            )
            x0 = np.concatenate([x0, force_component])
            x_init = [np.concatenate([x, force_component]) for x in x_init]

        u_init, clamped = self.mpc.clamp_controls(u_init)
        if clamped:
            self.get_logger().warn(
                "Initial guess torques clamped to the torque limits."
            )
        self.ocp.solve(x0, x_init, u_init, use_iteration_limits_and_timeout=False)
        self._ws_shift.update_previous_solution(self.ocp.ocp_results)

    def sensor_callback(self, sensor_msg: Sensor) -> None:
        """Keep the latest robot state (measurements callback group)."""
        self.sensor_msg = sensor_msg

    def wrench_callback(self, wrench_msg: WrenchStamped) -> None:
        """Keep the latest measured wrench (measurements callback group)."""
        # Reception time first: a reader that sees the new message also sees
        # a reception time at least as recent as its own.
        self._wrench_rx_time = time.monotonic()
        self._wrench_msg = wrench_msg

    def _latest_force(self) -> pin.Force | None:
        """Latest measured force (`wrench` topic) as a pin.Force, or None if
        no wrench was received for _FORCE_TIMEOUT_S.

        Note this is a bare pin.Force, not a dict — TrajectoryPoint.forces
        takes different shapes depending on whether the point is x0 (bare
        Force, see warm_start_shift_previous_solution_force_feedback.py) or a
        reference point (dict[frame_id, Force], see
        ocp_croco_generic_force_feedback.py).
        """
        msg, rx_time = self._wrench_msg, self._wrench_rx_time
        if msg is None or rx_time is None:
            return None
        if time.monotonic() - rx_time > _FORCE_TIMEOUT_S:
            return None
        w = msg.wrench
        f = pin.Force(
            np.array([w.force.x, w.force.y, w.force.z]),
            np.array([w.torque.x, w.torque.y, w.torque.z]),
        )
        # Hard clamp: a sensor glitch or a hard slam must not inject a wild
        # x0.f the OCP then has to (and cannot) reconcile.
        f.linear = np.clip(
            _CONTACT_FORCE_SIGN * np.asarray(f.linear),
            -_CONTACT_FORCE_CLAMP_N,
            _CONTACT_FORCE_CLAMP_N,
        )
        return f

    def _force_or_zero(self) -> pin.Force | None:
        """_latest_force(), zero (with a warning) when the OCP needs a force
        and none is available. None when the OCP has no force state."""
        force = self._latest_force()
        if force is None and self.use_force_feedback:
            self.get_logger().warn(
                f"No wrench received for {_FORCE_TIMEOUT_S} s on "
                f"'{self.wrench_subscriber.topic_name}' — using zero force "
                "for x0 (is force_sensor_filter running?).",
                throttle_duration_sec=5.0,
            )
            force = pin.Force.Zero()
        return force

    def _ocp_x0_msg(self, sensor_msg: Sensor, force: pin.Force | None) -> Sensor:
        """Sensor message the cycle was solved from, with the force used for
        x0.f as a contact entry (active: contact regime of the OCP), for
        /ocp_x0."""
        if force is None:
            return sensor_msg
        contact = Contact()
        contact.name = _FORCE_CONTACT_NAME
        contact.active = bool(getattr(self.ocp, "first_node_in_contact", False))
        contact.wrench.force.x, contact.wrench.force.y, contact.wrench.force.z = (
            float(v) for v in force.linear
        )
        contact.wrench.torque.x, contact.wrench.torque.y, contact.wrench.torque.z = (
            float(v) for v in force.angular
        )
        msg = Sensor()
        msg.header = sensor_msg.header
        msg.base_pose = sensor_msg.base_pose
        msg.base_twist = sensor_msg.base_twist
        msg.joint_state = sensor_msg.joint_state
        msg.contacts = list(sensor_msg.contacts) + [contact]
        return msg

    def mpc_input_callback(self, msg: MpcInput) -> None:
        """Fill the new point msg in the trajectory buffer.

        The point is stamped with its *trajectory* time (``id * ocp.dt``, not
        the wall-clock arrival time) so that ``MPC.run`` can advance the
        reference by elapsed wall time instead of one buffer slot per solve.
        This requires the publisher's sampling period to equal ``ocp.dt``.
        """
        dt_ns = int(round(self.ocp_params.dt * 1e9))

        w_traj_point = mpc_msg_to_weighted_traj_point(msg, msg.id * dt_ns)
        with self._buffer_lock:
            # Detect a restarted reference trajectory (id counter back to/near 0).
            if msg.id <= self._last_mpc_input_id and len(self.traj_buffer) > 0:
                self.get_logger().info(
                    f"New reference trajectory (id {msg.id} <= last "
                    f"{self._last_mpc_input_id}) — clearing the buffer."
                )
                self.traj_buffer.clear()
                if self.mpc is not None:
                    self.mpc.reset_playback()
            self._last_mpc_input_id = msg.id
            self.traj_buffer.append(w_traj_point)
        if msg.ee_inputs:
            self.params.ocp.effector_frame_name = msg.ee_inputs[0].frame_id
            self.effector_frame_name = msg.ee_inputs[0].frame_id

    def update_geom_pose_callback(self, pose: Pose, geom_name: str):
        """Updates pose of a geometry with a given name."""
        if self.mpc is None:
            self.get_logger().warn(
                f"Trying to update geom '{geom_name}', "
                "but the MPC was not initialized yet...",
                throttle_duration_sec=5.0,
            )
            return

        self.ocp.update_geometry_placement(geom_name, ros_pose_to_se3(pose))

    def buffer_has_enough_data(self, ratio: float) -> bool:
        """
        Return True if buffer size is more than `ratio` times
        the horizon size and False otherwise.
        """
        with self._buffer_lock:
            n = len(self.traj_buffer)
        return n * self.ocp_params.dt >= ratio * self.ocp_params.total_time

    def _write_ocp_state(self, sensor: lfc_py_types.Sensor, x) -> None:
        """Write the OCP state x into an LFC sensor message, in place."""
        nq, nv = self.rmodel.nq, self.rmodel.nv
        q, v = x[:nq], x[nq : nq + nv]
        if self.params.planar_base:
            # Inverse of sensor_ff_to_planar_state: [x, y, cos, sin] and
            # [vx, vy, wz] go to the LFC's free-flyer base fields.
            yaw = np.arctan2(q[3], q[2])
            sensor.base_pose[:2] = q[:2]
            sensor.base_pose[3:] = [0.0, 0.0, np.sin(yaw / 2), np.cos(yaw / 2)]
            sensor.base_twist[:] = [v[0], v[1], 0.0, 0.0, 0.0, v[2]]
            q, v = q[4:], v[3:]
        sensor.joint_state.position = np.asarray(q)
        sensor.joint_state.velocity = np.asarray(v)

    def send_control_msg(self, ocp_res: OCPResults) -> None:
        """Get OCP control output and publish it."""
        assert self.np_sensor_msg is not None
        # See params.apply_knot's description (MPC command-delay compensation).
        k = self.params.apply_knot
        next_states = []
        if k > 0:
            # Delay compensation: the LFC applies (u_ff, K) around initial_state
            # as u = u_ff + K*(x - x0). For knot k that reference must be the
            # OCP's own predicted state x_k = states[k] (= x_real propagated k
            # steps by the OCP dynamics), not the raw measurement. Mutate
            # np_sensor_msg in place — it is rebuilt next cycle and nothing
            # downstream reads it here (deepcopy chokes on an rclpy Time).
            self._write_ocp_state(self.np_sensor_msg, ocp_res.states[k])
        if k + 1 < len(ocp_res.states):
            # Next knot x_{k+1}, carried on Control.next_states for the LFC's
            # reference interpolation -- independent of apply_knot/k: even at
            # k=0 (initial_state == the raw measurement), interpolating
            # towards the OCP's own states[1] smooths the staircase reference
            # between MPC solves, decoupled from the knot-shift delay comp
            # (paper's u2 without u1). Stamped one OCP period after this
            # cycle's initial_state: the LFC derives the actual interpolation
            # period from the two stamps, it does not assume a fixed one.
            # Same message as np_sensor_msg (the one this solve started from),
            # not self.sensor_msg which the measurements thread keeps updating.
            x_next = sensor_msg_to_numpy(self._cycle_sensor_msg)
            x_next.stamp = self.np_sensor_msg.stamp + Duration(
                nanoseconds=round(self.ocp_params.dt * 1e9)
            )
            self._write_ocp_state(x_next, ocp_res.states[k + 1])
            next_states = [x_next]
        # Clamp the full control: the torque limits are per joint of the MPC
        # model (planar base included).
        u_ff = np.asarray(ocp_res.feed_forward_terms[k]).reshape(-1)
        if not np.all(np.isfinite(u_ff)):
            # Keep the LFC on its last control rather than sending garbage.
            self.get_logger().error(
                f"Non-finite feedforward {u_ff}, control not published.",
                throttle_duration_sec=1.0,
            )
            return
        u_ff_clamped, clamped = clamp_torques(u_ff, self._torque_limits)
        if clamped:
            self.get_logger().warn(
                f"Feedforward clamped to the torque limits: requested "
                f"{np.array2string(u_ff, precision=1)} Nm, sent "
                f"{np.array2string(u_ff_clamped, precision=1)} Nm.",
                throttle_duration_sec=1.0,
            )

        # With a planar base (nu = 3 + n_arm), the feedforward and Ricatti gains
        # include base DoFs that the LFC does not handle.
        # Strip the base slice so the LFC receives arm-only commands (joint_nv).
        # Fixed-base robots: base_nv = 0, nothing to strip. Free-flyer robots
        # are not handled here (base_nv = 0 keeps the 6 base DoFs), as before.
        base_nv = 3 if self.params.planar_base else 0
        feedforward = u_ff_clamped[base_nv:]
        ricatti_gain = ocp_res.ricatti_gains[k][base_nv:, :]

        if self.params.planar_base:
            # MPC gain is (n_arm, ndx_planar), LFC expects (n_arm, ndx_ff).
            # Map planar tangent cols to FF tangent cols, zero-padding vz/wx/wy.
            # Planar ndx: [q_base_diff(nv_base), q_arm(n_arm), v_base(nv_base), v_arm(n_arm)]
            # LFC FF ndx: [q_ff_diff(nv_ff),     q_arm(n_arm), v_ff(nv_ff),     v_arm(n_arm)]
            nv_base = base_nv  # 3 for planar [vx, vy, wz]
            nv_joints = feedforward.shape[0]
            nv_ff = 6  # free-flyer nv, hardcoded in LFC (free_flyer_nv_ = 6)
            nv_lfc = nv_ff + nv_joints

            K_lfc = np.zeros((nv_joints, 2 * nv_lfc))
            # q_diff: planar [vx,vy,wz] → FF [0,1,5] (vz=2,wx=3,wy=4 stay zero)
            K_lfc[:, [0, 1, 5]] = ricatti_gain[:, 0:nv_base]
            K_lfc[:, nv_ff : nv_ff + nv_joints] = ricatti_gain[
                :, nv_base : nv_base + nv_joints
            ]
            # v_diff: same layout, offset by nv_lfc
            K_lfc[:, [nv_lfc + 0, nv_lfc + 1, nv_lfc + 5]] = ricatti_gain[
                :, nv_base + nv_joints : 2 * nv_base + nv_joints
            ]
            K_lfc[:, nv_lfc + nv_ff : nv_lfc + nv_ff + nv_joints] = ricatti_gain[
                :, 2 * nv_base + nv_joints : 2 * nv_base + 2 * nv_joints
            ]
            ricatti_gain = K_lfc

        ctrl_msg = lfc_py_types.Control(
            feedback_gain=np.zeros_like(ricatti_gain),
            feedforward=feedforward.reshape(len(feedforward), 1),
            initial_state=self.np_sensor_msg,
            next_states=next_states,
        )
        self.control_publisher.publish(control_numpy_to_msg(ctrl_msg))

        if self.params.planar_base:
            base_v = self.traj_buffer[0].point.robot_velocity[:3]
            twist = Twist()
            twist.linear.x = base_v[0]
            twist.linear.y = base_v[1]
            twist.angular.z = base_v[2]
            self.base_cmd_vel_publisher.publish(twist)

    def initialization_callback(self) -> None:
        if self.sensor_msg is None:
            self.get_logger().warn(
                "Waiting for sensor messages to arrive...",
                throttle_duration_sec=5.0,
            )
            return

        if not self.ros_robot_ready():
            return

        # Fetch moving_joint_names from LFC asynchronously (non-blocking).
        if self.moving_joint_names is None:
            if self._lfc_param_future is None:
                if not self._lfc_param_client.service_is_ready():
                    self.get_logger().warn(
                        "Waiting for LFC parameter service...",
                        throttle_duration_sec=5.0,
                    )
                    return
                req = GetParameters.Request()
                req.names = ["moving_joint_names"]
                self._lfc_param_future = self._lfc_param_client.call_async(req)
            if not self._lfc_param_future.done():
                return
            result = self._lfc_param_future.result()
            self._lfc_param_future = None
            if result is None:
                self.get_logger().error(
                    "Failed to get moving_joint_names from LFC, retrying..."
                )
                return
            self.moving_joint_names = result.values[0].string_array_value
            self.get_logger().info(
                f"Got moving_joint_names from LFC: {self.moving_joint_names}"
            )

        if self.mpc is None:
            self.create_robot_models(
                free_flyer=self.params.free_flyer,
                planar_base=self.params.planar_base,
                collision_as_capsule=self.params.collision_as_capsule,
                self_collision=self.params.self_collision,
                armature=self.params.ocp.armature,
                collision_pairs=self.params.collision_pairs,
                robot_attachment_frame=self.params.robot_attachment_frame,
            )
            self.setup_mpc()
            if self.params.collision_viser.enabled:
                self.setup_collision_viser()
            # It is necessary to return, even if the reference buffer has enough data.
            # This gives some time to fill TF buffer.
            return

        if self.params.publish_buffer_size:
            self.ocp_buffer_size_pub.publish(Int32(data=len(self.traj_buffer)))

        # Wait for enough data in buffer
        if not self.buffer_has_enough_data(2):
            self.get_logger().warn(
                f"MPC is waiting for the buffer to be filled... Current size {len(self.traj_buffer)}",
                throttle_duration_sec=5.0,
            )
            return

        # Stop the initialization loop.
        self.destroy_timer(self._init_timer)
        self.setup_mpc_initial_guess()

        self.get_logger().info(
            "MPC is initialized and buffer has enough data. Starting to compute controls."
        )
        # Start the MPC loop
        self.create_timer(1.0 / self.params.rate, self.run_callback)

    def run_callback(self, *args) -> None:
        """
        Timer callback that checks we can start solve before doing it,
        then publish messages related to the OCP.
        """
        if self.params.constant_delay:
            if self._ocp_res is not None:
                # Publish the result from previous OCP.
                self.send_control_msg(self._ocp_res)
                # The torque the robot actually receives (clamped).
                control, _ = clamp_torques(
                    self._ocp_res.feed_forward_terms[0], self._torque_limits
                )
                self._ocp_res = None
            else:
                control = None

        # Check the buffer size.
        # If size is inferior to `1.5 * required size`, send a warning message. Note that the
        # ratio here must be strictly inferior to the ratio that triggers starting.
        # If size is inferior to the required size, send an error message and return.
        _mpc_holding = self.mpc is not None and (
            getattr(self.mpc, "_underrun_logged", False)
            or getattr(self.mpc, "playback_frozen", False)
        )
        if not self.buffer_has_enough_data(1.5) and not _mpc_holding:
            if self.buffer_has_enough_data(1):
                self.get_logger().warn(
                    f"MPC is running and the buffer size becomes low. Current size {len(self.traj_buffer)}",
                    throttle_duration_sec=1.0,
                )
            else:
                self.get_logger().error(
                    f"MPC is running but the buffer does not have enough data. Current size {len(self.traj_buffer)}",
                    throttle_duration_sec=1.0,
                )
                with self._buffer_lock:
                    required = self.traj_buffer.horizon_indexes[-1] + 1
                    while len(self.traj_buffer) < required:
                        self.traj_buffer.append(self.traj_buffer[-1])
        if self.params.publish_debug_data:
            # Do not use ROS time here because we want to measure the real computation time
            start_compute_time = time.perf_counter()
        # Latest robot state and force, taken together at the start of the
        # cycle (the measurements thread keeps replacing them during the solve).
        self._cycle_sensor_msg = self.sensor_msg
        force = self._force_or_zero()
        self.np_sensor_msg: lfc_py_types.Sensor = sensor_msg_to_numpy(
            self._cycle_sensor_msg
        )

        # Contact and force tracking are set per node from the force weights
        # of its reference point (DAMSoftContactAugmentedFwdDynamics.update(),
        # as upstream), not from a contact detection.

        # Update the input transforms required by the OCP, if any.
        self.update_transforms()

        q_arm = self.np_sensor_msg.joint_state.position
        v_arm = self.np_sensor_msg.joint_state.velocity
        if self.params.planar_base:
            q_sensor, v_sensor = sensor_ff_to_planar_state(
                self._cycle_sensor_msg, q_arm, v_arm
            )
        else:
            q_sensor, v_sensor = q_arm, v_arm
        x0_traj_point = TrajectoryPoint(
            time_ns=self.get_clock().now().nanoseconds,
            robot_configuration=q_sensor,
            robot_velocity=v_sensor,
            robot_acceleration=np.zeros_like(v_sensor),
            forces=force,
        )
        if self.params.constant_delay and control is not None:
            # Compensate for delay by integrating the state one dt into the future.
            if self.use_force_feedback:
                # self.ocp.integrate() works on the augmented [q, v, f] state;
                # x0_traj_point carries only [q, v]. Append the force component
                # the same way setup_mpc_initial_guess() / the force warm-start do
                # (mpc.integrate() has no concept of the augmented state).
                enabled = self.ocp.enabled_directions
                f = x0_traj_point.forces
                fc = (
                    np.zeros(sum(enabled))
                    if f is None
                    else (f.linear if sum(enabled) > 1 else f.linear[enabled])
                )
                x_next = self.ocp.integrate(
                    np.concatenate([x0_traj_point.robot_state, fc]), control
                )
                nq = len(x0_traj_point.robot_configuration)
                nv = len(x0_traj_point.robot_velocity)
                x0_traj_point.robot_configuration = np.asarray(x_next[:nq])
                x0_traj_point.robot_velocity = np.asarray(x_next[nq : nq + nv])
                # predicted force x_next[nq + nv:] is dropped; x0.f is taken from
                # the live sensor in mpc.run()'s warm-start augmentation.
                x0_traj_point.time_ns += round(self.ocp_params.dt * 1e9)
            else:
                x0_traj_point = self.mpc.integrate(x0_traj_point, control)
            # Update np_sensor_msg so that the published message contains the correct initial state
            self.np_sensor_msg.joint_state.position = x0_traj_point.robot_configuration
            self.np_sensor_msg.joint_state.velocity = x0_traj_point.robot_velocity
        if self.use_force_feedback:
            # Measured force for the contact release (None if no recent
            # measurement: never taken as a broken contact).
            measured = self._latest_force()
            self.ocp.set_measured_force(
                None if measured is None else measured.linear,
                self.get_clock().now().nanoseconds,
            )
            was_released = self.ocp.contact_released
        ocp_res = self.mpc.run(
            initial_state=x0_traj_point,
            # Use x0_traj_point time so that this corresponds to time in the future
            # when using delay compensation.
            current_time_ns=x0_traj_point.time_ns,
        )

        if self.params.publish_buffer_size:
            self.ocp_buffer_size_pub.publish(Int32(data=len(self.traj_buffer)))

        if self.use_force_feedback and self.ocp.contact_released != was_released:
            if self.ocp.contact_released:
                self.get_logger().info(
                    "Contact release: contact broken (measured force "
                    f"{np.linalg.norm(measured.linear):.2f} N), contact model "
                    "switched off for the nodes releasing the contact."
                )
            else:
                self.get_logger().info("Contact release: latch cleared.")

        if ocp_res is None:
            return
        if self.mpc.warm_start_rejected:
            kkt = getattr(self.ocp, "last_kkt", None)
            kkt = "n/a" if kkt is None else f"{kkt:.2e}"
            self.get_logger().warn(
                f"Solve rejected as warm start (KKT {kkt} > "
                f"{self.params.warm_start_gating.max_kkt:.2e} or non-finite), "
                f"{self.mpc.warm_start_rejections} in a row: the last accepted "
                "solution is shifted again.",
                throttle_duration_sec=0.5,
            )
        if self.mpc.warm_start_clamped:
            self.get_logger().warn(
                "Warm start torques clamped to the torque limits.",
                throttle_duration_sec=1.0,
            )

        if self.params.constant_delay:
            self._ocp_res = ocp_res
        else:
            self.send_control_msg(ocp_res)

        if self.params.publish_debug_data:
            compute_time = time.perf_counter() - start_compute_time
            self.ocp_solve_time_pub.publish(Duration(seconds=compute_time).to_msg())
            # The state given to the solver (it differs from the measurement
            # when constant_delay is set), with the force used for x0.f.
            x0_msg = deepcopy(self._cycle_sensor_msg)
            x0_msg.joint_state.position = x0_traj_point.robot_configuration.tolist()
            x0_msg.joint_state.velocity = x0_traj_point.robot_velocity.tolist()
            self.ocp_x0_pub.publish(self._ocp_x0_msg(x0_msg, force))
            mpc_debug_msg = mpc_debug_data_to_msg(self.mpc.mpc_debug_data)
            self.mpc_debug_pub.publish(mpc_debug_msg)


def main(args=None) -> None:
    """Creates the Agimus controller ROS node object and spins it."""
    rclpy.init(args=args)
    agimus_controller_node = AgimusController()
    # Three threads: the default (mutually exclusive) callback group runs the
    # MPC timers; the measurements group (robot state, wrench) and the
    # reference group (mpc_input) each run in parallel, so that the latest
    # samples are stored and the reference buffer keeps filling during the
    # solve, even when a solve overruns the timer period.
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(agimus_controller_node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    agimus_controller_node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()

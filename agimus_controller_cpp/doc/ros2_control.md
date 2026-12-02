# agimus_ros2_control: design

A ros2_control controller that runs `agimus_controller_cpp` inside the
robot's controller manager, in place of the Python node
`agimus_controller_ros` (`agimus_controller.py`).

## Intent

Run the agimus MPC on board the robot, in its real-time process. The Python
node runs as a separate process with Python-speed solves and no real-time
guarantees. The C++ port (`agimus_controller_cpp`) gives the same solutions
(golden sets G1–G10) with an allocation-free real-time path, except inside
the solver (rt_safety.md, Known violations). This package makes it a
controller.

## Goals

- Same behaviour as the Python node, for the same inputs: start-up, buffer
  handling, `constant_delay`, the `Control` message sent to
  linear_feedback_controller (LFC), the debug topics.
- Never stall the controller manager's loop (LFC at 1 kHz) on a 2–4 ms solve.
- No allocation on the real-time path from our code; the solver's known
  third-party allocations stay listed in rt_safety.md.
- Parameter names follow the Python node where the meaning is unchanged, so
  launch files and configurations port over with few edits.

## Non-goals

- A direct mode where the MPC writes the actuator commands itself (user,
  2026-12-01): LFC stays in the loop. With `feedback_gains: false` the
  controller sends zero gains, and LFC then applies the MPC's feedforward
  alone, which gives that pattern.
- A comparison harness against the running Python node: parity is proven by
  the chain golden sets (C++ equals Python) plus the unit test (the
  published `Control` equals `Mpc::run` on the same inputs).
- Removing the Python node.

## Anti-goals

- A controller whose `update` can block the controller manager's loop.
- A control output that differs from the Python node's for the same inputs
  (beyond the documented behaviour changes B1–B11).

## Approaches

| | Approach | Trade-off |
|---|---|---|
| **A (chosen)** | A standalone controller with `is_async: true`: the controller manager runs its `update` in its own thread at the MPC rate. It reads the joint state from state interfaces, receives `mpc_input` through a subscription and a lock-free queue, and publishes LFC's `Control` through a real-time publisher. | One DDS hop to LFC (inside one process, off the 1 kHz loop); LFC unchanged. |
| B | Chained to LFC: the MPC exports its feedforward and gain as reference interfaces. | No topic hop, but LFC must change (it reads `Control` from a topic only) and the two controllers are coupled. Kept as a later optimisation. |
| C | A standalone real-time C++ node, outside ros2_control. | Simpler to deploy, but outside the robot's real-time process, against the intent. Dropped. |

The user picked A (2026-12-01). The solver thread is the controller's own
`realtime_tools::AsyncFunctionHandler` (what Jazzy's `is_async` is built on;
also in Humble's realtime_tools), so the same code runs on Humble and Jazzy+.

## Design

### Package

`agimus_ros2_control/` in the agimus-controller repository, next to
`agimus_controller_ros`. ament_cmake. Depends on `agimus_controller_cpp`,
`controller_interface`, `hardware_interface`, `realtime_tools`,
`rclcpp_lifecycle`, `pluginlib`, `generate_parameter_library`, `agimus_msgs`,
`linear_feedback_controller_msgs`, `tf2_ros`, `geometry_msgs`, `std_msgs`.
Plugin `agimus_ros2_control/AgimusController`
(`controller_interface::ControllerInterface`, not chainable).

### Interfaces and state

- No command interfaces: LFC owns the actuators.
- State interfaces `<joint>/position`, `<joint>/velocity` and
  `<joint>/effort` of each joint of `moving_joint_names`, read-only and
  shared, read in `update` (user, 2026-12-01: the MPC reads ros2_control's
  state as LFC does, not LFC's `sensor` topic).
- Free flyer (user, 2026-12-02: as LFC): the base pose (7) and twist (6) of
  a floating-base estimator. Jazzy and newer: the estimator's exported state
  interfaces, read like the joints. Humble: the controller is chainable and
  exports reference interfaces that the estimator fills, as LFC's. The
  interface names are parameters.
- Soft contact (user, 2026-12-02: force feedback through the same TOML
  file): the measured contact force from force-torque sensor state
  interfaces, expressed in the contact frame and axes of the OCP file
  (3 components in 3D, 1 in 1D), into `RobotState::contact_force`.
  `constant_delay` is rejected with a soft-contact OCP (`Mpc::integrate`
  does not advance the contact force).
  The sensor is read from its state interfaces (user, 2026-12-02) with
  `semantic_components::ForceTorqueSensor(force_torque_sensor.name)`,
  measured in URDF frame `force_torque_sensor.frame`, and rotated into the
  contact frame with the reduced model's kinematics.
- The state processing is copied from LFC
  (`LinearFeedbackControllerRos::read_state_from_references`, loco-3d
  linear-feedback-controller): positions and efforts as read, in
  `moving_joint_names` order; velocities smoothed by
  `filters::exponentialSmoothing` with `joint_velocity_filter_coefficient`.
  With LFC's coefficient, the MPC starts from the state LFC uses. (LFC reads
  the same values from its reference interfaces, filled from these state
  interfaces by its upstream chained controller; those are command-type
  interfaces the MPC cannot claim.)
- That state fills `Control.initial_state`, so LFC's feedback
  `u = feedforward + K (x - initial_state)` compares like with like.

### Parameters (generate_parameter_library)

Those of `agimus_controller_parameters.yaml`, same names and meanings, with
these changes:

- `rate` is gone: the controller manager's per-controller `update_rate` sets
  the MPC rate, with `is_async: true` and `thread_priority`.
- `ocp.definition_yaml_file` becomes `ocp.definition_file`, a TOML OCP file
  (ocp_files.md; `package://` resolved with ament_index).
- New:
  - `moving_joint_names` (the Python node read LFC's parameter);
  - `q0`: the full configuration the locked joints are reduced at (empty:
    neutral). The user's ruling on A2 (#352, 2026-11-27): a YAML parameter;
    following another controller's updates is future work;
  - `buffer_capacity` (the trajectory buffer's fixed capacity, B9);
  - `feedback_gains` (default true): false sends zero Riccati gains to LFC.
  - `joint_velocity_filter_coefficient`: as LFC's parameter (set both alike).
- `rolling_buffer` comes from the OCP file (`[agimus]`), not a parameter.
- The OCP comes from the TOML file only (user, 2026-12-02): goal reaching,
  collisions, visual servoing and force feedback are all OCP files
  (`build_models_from_toml`); the controller has no other way to build one.
- The MPC rate is `update_rate`. To run as fast as possible, set it above
  what the solve allows: the async controller then runs back to back,
  skipping the cycles it overran.

### Lifecycle

- `on_init`: declare parameters.
- `on_configure` (not real-time, may allocate and throw):
  - read parameters;
  - robot models: the URDF from the controller manager
    (`get_robot_description()`), the SRDF and the environment URDF from the
    transient-local topics `/robot_srdf_description` and
    `/environment_description`, as the Python node does;
  - `RobotModels`, `load_ocp_file`, `build_models_from_toml`, `Ocp`,
    `WarmStartShiftPreviousSolution` (force-feedback constructor for a
    soft-contact OCP), `TrajectoryBuffer` (standard: sliding; constant:
    constant), `Mpc`;
  - preallocate everything the real-time path uses: the input queue's
    slots, the `Control` message (gain `nu x ndx`, feedforward `nu`,
    initial state), the debug messages, the transform and geometry slots.
- `on_activate`: nothing heavy (Jazzy may run it inside the controller
  manager's loop). A second activation after a deactivate fails with an
  error asking for cleanup and configure: the library has no reset (user
  ruling), and a stale rolling-buffer id must not survive a restart.
- `on_deactivate`: stop publishing.

### Real-time path

`update` runs every controller-manager cycle and only reads the state and,
at the MPC rate, hands it to the solver thread
(`AsyncFunctionHandler::trigger_async_callback`, skipped while a solve is
running). The solver thread does the steps below.

1. Read the state interfaces into a `RobotState` and the `initial_state` of
   the `Control` message (both allocated at configure), with LFC's velocity
   smoothing.
2. Drain the input queue into `Mpc::push_back` (`kBufferFull` counted, not
   logged from here).
3. Apply pending transforms (`Ocp::set_input_transform` / `clear`) and
   geometry placements (`Ocp::set_geometry_placement`).
4. Start-up: until the buffer holds 2 horizons of points, return. Then run
   the Python node's start-up once (`setup_mpc_initial_guess`: references,
   `WarmStartReference`, solve without limits, `update_previous_solution`).
   It allocates once per activation (the solver; a longer solve).
5. Buffer level as the Python node: below 1.5 horizons warn, below 1 horizon
   error and append a copy of the last point.
6. `constant_delay`: publish the previous result first, then integrate the
   state by one step with its first control (`Mpc::integrate`).
7. `Mpc::run`, then fill and publish `Control` through a
   `realtime_tools::RealtimePublisher` (skip the cycle if it is busy), and
   the debug topics when `publish_debug_data` is set.

Logging from the real-time path allocates: `update` sets counters and flags,
and a non-real-time timer on the controller's node logs them (throttled).

### Inputs from other threads

- `mpc_input` (`agimus_msgs/MpcInput`): the subscription callback converts
  the message into a preallocated `WeightedTrajectoryPoint` slot (the
  conversion of `ros_utils.mpc_msg_to_weighted_traj_point`) and pushes the
  slot index into a lock-free single-producer single-consumer queue. A full
  queue drops the point and counts it.
- Input transforms (visual servoing): a non-real-time timer looks them up
  with tf2 (`latest` time, 0.5 s staleness rule of the Python node) and
  hands each to `update` through a `realtime_tools::RealtimeBuffer`.
- Moving geometries: one `geometry_msgs/Pose` subscription per entry of
  `moving_geometries_names`, each handed over through a `RealtimeBuffer`.

### Chained mode (user, 2026-12-02)

Approach B as an option, one boolean on each side, both default false (the
topics, unchanged behaviour):

- LFC, `chained_control`: LFC exports its control as reference interfaces
  (after its state references), `<lfc>/control/...`: the feedforward (nu),
  the feedback gain (nu x ndx, row-major), the initial state (LFC's state
  layout) and `control/stamp` (seconds; NaN until the first control, which
  replaces the "joint names not empty" test of the topic). It then neither
  subscribes to `control` nor publishes `sensor`. A pull request to
  loco-3d/linear-feedback-controller.
- This controller, `lfc_chained`: it claims those interfaces as command
  interfaces and, in `update`, writes the latest complete solver result
  (handed over from the solver thread without a lock) instead of
  publishing `control`. The controller manager orders the chain, so LFC
  reads them in the same cycle.

### Outputs

As the Python node: `control` (`linear_feedback_controller_msgs/Control`,
with `initial_state` the state given to the solver), and with
`publish_debug_data`: `ocp_solve_time`, `ocp_x0`, `mpc_debug`; with
`publish_buffer_size`: `mpc_buffer_size`.

### Tests

- Unit: configure the controller on the panda (example-robot-data) with
  `goal_reaching.toml`, feed `MpcInput` points, check that the published
  `Control` equals `Mpc::run` on the same inputs.
- Real time: `update` after start-up runs under the allocation hook of
  `agimus_controller_cpp`'s tests (`CHECK_RT_SAFE`, the solve as a known
  violation).
- Unit and real-time tests run in the nix ROS build (the `ros-jazzy`
  output the CI builds), which gates progress.
- On the robot, by hand: the controller manager with LFC and this
  controller; the controller manager's overrun statistics show that LFC
  never misses a cycle because of the MPC.

## Open to the builder

- How the input queue and slots are implemented (realtime_tools'
  lock-free queue, or a small fixed ring of our own).
- How `on_configure` waits for the transient-local description topics
  without deadlocking the controller manager's executor (a timeout and a
  clear error are required).
- The nix packaging of the new ROS package (the nix build gates progress)
  and the ROS CI entry.

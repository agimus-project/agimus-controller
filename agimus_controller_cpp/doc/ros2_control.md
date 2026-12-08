# agimus_ros2_control: design

A ros2_control controller that runs `agimus_controller_cpp` inside the
robot's controller manager, in place of the Python node
`agimus_controller_ros` (`agimus_controller.py`).

## Intent

Run the agimus MPC on board the robot, in its real-time process. The Python
node runs as a separate process with Python-speed solves and no real-time
guarantees. The C++ port (`agimus_controller_cpp`) gives the same solutions
(the Python data of design.md) with an allocation-free real-time path, except
inside the solver (rt_safety.md, Known violations). This package makes it a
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
  the chain Python data (C++ equals Python) plus the unit test (the
  published `Control` equals `Mpc::run` on the same inputs).
- Removing the Python node.

## Anti-goals

- A controller whose `update` can block the controller manager's loop.
- A control output that differs from the Python node's for the same inputs
  (beyond the documented behaviour changes B1–B11).

## Approaches

| | Approach | Trade-off |
|---|---|---|
| **A (chosen)** | A standalone controller, topic mode; on Jazzy and newer it may run with `is_async: true`, so the controller manager runs its `update` in its own thread. It reads the joint state from state interfaces, receives `mpc_input` through a subscription and a lock-free queue, and publishes LFC's `Control` through a real-time publisher. | One DDS hop to LFC (inside one process, off the 1 kHz loop); LFC unchanged. |
| B | Chained to LFC: the MPC exports its feedforward and gain as reference interfaces. | No topic hop, but LFC must change (it reads `Control` from a topic only) and the two controllers are coupled. Built later as an option, `lfc_chained` (Chained mode). |
| C | A standalone real-time C++ node, outside ros2_control. | Simpler to deploy, but outside the robot's real-time process, against the intent. Dropped. |

The user picked A (2026-12-01). The solver thread is the controller's own
`realtime_tools::AsyncFunctionHandler` (what Jazzy's `is_async` is built on;
also in Humble's realtime_tools), so the same code runs on Humble and Jazzy+.

As built: the solve always runs in that thread. A synchronous update is
recommended. `is_async: true` on the controller (Jazzy and newer; Humble has
no async controllers) is allowed in topic mode only. In chained mode the
update must be synchronous (R19, see Chained mode).

## Design

### Package

`agimus_ros2_control/` in the agimus-controller repository, next to
`agimus_controller_ros`. ament_cmake. Depends (package.xml) on
`agimus_controller_cpp`, `agimus_msgs`, `ament_index_cpp` (`package://`),
`builtin_interfaces`, `control_toolbox` (LFC's velocity filter),
`controller_interface` (with `hardware_interface`), `force_feedback_mpc` (the
soft-contact model whose frame convention the force follows; Task 9),
`generate_parameter_library`, `geometry_msgs`,
`linear_feedback_controller_msgs`, `pluginlib`, `rclcpp_lifecycle`,
`realtime_tools`, `std_msgs`, `tf2` and `tf2_ros`. Tests also need
`ament_cmake_gmock`, `controller_manager`, `example-robot-data`,
`linear_feedback_controller` and `tf2_eigen`.
Plugin `agimus_ros2_control/AgimusController`. On Humble the class is a
`controller_interface::ChainableControllerInterface` and always exports its 13
base references (R1, R14; Task 8), with its own plugin file
(`agimus_ros2_control_humble.xml`, R15). On Jazzy and newer it is a plain
`controller_interface::ControllerInterface` (it is chainable only through the
LFC interfaces it claims, see Chained mode).

### Interfaces and state

- No command interfaces: LFC owns the actuators.
- State interfaces `<joint>/position`, `<joint>/velocity` and
  `<joint>/effort` of each joint of `moving_joint_names`, read-only and
  shared, read in `update` (user, 2026-12-01: the MPC reads ros2_control's
  state as LFC does, not LFC's `sensor` topic).
- Free flyer (user, 2026-12-02: as LFC): the base pose (7) and twist (6) of
  a floating-base estimator. Jazzy and newer: the estimator's exported state
  interfaces, read like the joints (`base_state_prefix`). Humble: the
  controller is chainable and exports the 13 reference interfaces that the
  estimator fills, as LFC's, whether or not there is a free flyer.
  - R14: on Humble with a free flyer, activate this controller in the same
    switch as the estimator. Humble's controller manager restarts an active
    chainable controller to enter chained mode, and R12 refuses that restart.
    Operating rule (R26): on Humble, stopping the estimator alone stops the
    MPC until cleanup and configure, while LFC holds the last control it
    received.
- Soft contact (user, 2026-12-02: force feedback through the same TOML
  file): the measured contact force from force-torque sensor state
  interfaces, into `RobotState::contact_force`. R16: the force is expressed
  in the soft contact's `ref` frame: `local` means the axes of the contact
  frame, `local_world_aligned` and `world` mean world axes; a 1D contact uses
  its `axis` component (soft_contact.cpp). It is the force the environment
  applies on the robot. An empty `force_torque_sensor.name` with a soft-contact
  OCP, or an unknown frame, fails at configure; a sensor given with an OCP
  without soft contact is not claimed (one warning).
  `constant_delay` is rejected with a soft-contact OCP (`Mpc::integrate`
  does not advance the contact force).
  The sensor is read from its state interfaces (user, 2026-12-02) with
  `semantic_components::ForceTorqueSensor(force_torque_sensor.name)`,
  measured in URDF frame `force_torque_sensor.frame`, and rotated into the
  soft contact's frame with the reduced model's kinematics.
- The state processing is copied from LFC
  (`LinearFeedbackControllerRos::read_state_from_references`, loco-3d
  linear-feedback-controller): positions and efforts as read, in
  `moving_joint_names` order; velocities smoothed by
  `filters::exponentialSmoothing` with `joint_velocity_filter_coefficient`.
  R21: `update` reads and filters the state every cycle of the controller
  manager, as LFC does, so with LFC's coefficient the MPC starts from the
  state LFC uses. (LFC reads
  the same values from its reference interfaces, filled from these state
  interfaces by its upstream chained controller; those are command-type
  interfaces the MPC cannot claim.)
- That state fills `Control.initial_state`, so LFC's feedback
  `u = feedforward + K (x - initial_state)` compares like with like.

### Parameters (generate_parameter_library)

Those of `agimus_controller_parameters.yaml`, same names and meanings, with
these changes:

- `rate` is gone. R21 (replaces R20): the MPC rate is `1 / ocp.dt`.
  `update` runs at the controller manager's rate and starts a solve on a
  schedule of `ocp.dt` (Real-time path). `Mpc::run` drops one reference point
  per solve, so the schedule keeps the reference at its own pace.
  - `update_rate` and `is_async` are the controller's own parameters, in its
    section; the controller manager reads only `type` and `params_file` there.
    Leave `update_rate` unset: 0 is the controller manager's rate. Configure
    returns ERROR for a non-zero `update_rate` below `1 / ocp.dt`, naming both,
    and for a non-positive or non-finite `ocp.dt`.
  - Humble sets the controller's rate to the manager's only after configure
    (it clamps a higher one there). So on Humble a manager slower than
    `1 / ocp.dt` cannot be detected: the reference plays slower and the late
    solves are counted. Jazzy and newer give the controller the manager's rate
    before configure, which catches it.
- New `solver_thread_priority` (R23, read-only, default 40): the `SCHED_FIFO`
  priority of the solver thread, the controller's own `AsyncFunctionHandler`,
  given to its `init`. The default is below the controller manager's 50, so
  that the manager's loop preempts a solve on a shared core. Without real-time
  permissions the thread logs "Could not enable FIFO RT scheduling policy" and
  runs at normal priority, with no priority ordering against the manager's
  loop. The controller manager's `thread_priority` only reaches its async
  update thread, not the solver.
- `ocp.definition_yaml_file` becomes `ocp.definition_file`, a TOML OCP file
  (ocp_files.md; `package://` resolved with ament_index).
- New:
  - `moving_joint_names` (the Python node read LFC's parameter);
  - `q0`: the full configuration the locked joints are reduced at (empty:
    neutral). The user's ruling on A2 (#352, 2026-11-27): a YAML parameter;
    following another controller's updates is future work;
  - `buffer_capacity` (the trajectory buffer's fixed capacity, B9). R17:
    configure rejects a capacity below `ceil(2 * total_time / dt)`, at least
    two horizons (38 for goal reaching), with an error naming both values. Not
    checked in constant buffer mode. A plain `mpc_input` stream needs that
    capacity;
  - `feedback_gains` (default true): false sends zero Riccati gains to LFC.
  - `joint_velocity_filter_coefficient`: as LFC's parameter (set both alike);
  - `lfc_chained`, `lfc_name`, `description_timeout`, `base_state_prefix`,
    `force_torque_sensor.name` and `.frame`.
- `collision_pairs_names` and `moving_geometries_names` default to `[]`, not
  the Python `[""]`, and empty entries are ignored (R4). For no pairs, leave
  the parameter out (R10: an explicit `[""]` is rejected at load by the
  parameter validation; and a YAML `[]` is not typed by rcl, so it does not
  load from a file either).
- `rolling_buffer` comes from the OCP file (`[agimus]`), not a parameter.
- The OCP comes from the TOML file only (user, 2026-12-02): goal reaching,
  collisions, visual servoing and force feedback are all OCP files
  (`build_models_from_toml`); the controller has no other way to build one.
- The MPC rate is `1 / ocp.dt` (R21, above). Solving faster is not possible:
  each solve consumes one reference point.

### Lifecycle

- `on_init`: declare parameters.
- `on_configure` (not real-time, may allocate and throw):
  - read parameters;
  - robot models: the URDF, the SRDF and the environment URDF from the
    transient-local topics `/robot_description`, `/robot_srdf_description` and
    `/environment_description`, as the Python node does (R8). A temporary node
    with its own executor waits for them, up to `description_timeout`, so the
    controller manager's executor never blocks (R9). That node ignores global
    arguments, so a remapped `/robot_description` is not read: configure fails
    on the timeout (R26);
  - `RobotModels`, `load_ocp_file`, `build_models_from_toml`, `Ocp`,
    `WarmStartShiftPreviousSolution` (force-feedback constructor for a
    soft-contact OCP), `TrajectoryBuffer` (standard: sliding; constant:
    constant), `Mpc`;
  - preallocate everything the real-time path uses: the input queue's
    slots, the `Control` message (gain `nu x ndx`, feedforward `nu`,
    initial state), the debug messages, the transform and geometry slots.
- Where (de)activation runs: Humble's controller manager always runs a switch
  inside its real-time loop (`update` → `manage_switch`). Jazzy and newer run
  it there only with `activate_asap` or when they deactivate a controller
  after an error; a default switch runs off the loop.
- `on_activate`: nothing heavy. A second activation after a deactivate
  returns FAILURE with a message asking for cleanup and configure (R12): the
  library has no reset (user ruling), and a stale rolling-buffer id must not
  survive a restart. FAILURE, not ERROR (R26): an ERROR goes through
  `on_error`, whose default returns SUCCESS, and ends in the unconfigured
  state, not where the message points. A missing state interface is also
  FAILURE.
- `on_deactivate` (R22): never waits for a running solve, since Humble runs
  it in the real-time loop. It clears an atomic `active` flag; the solver
  thread checks it before it publishes `control` or hands a result over, so a
  solve still running publishes nothing.
- `on_cleanup`: joins the solver thread (also the destructor), then releases
  the subscriptions, publishers and timers. With R12, every activation after
  a deactivate passes through cleanup, so the thread is never running at
  `on_activate`.

### Real-time path

`update` runs at the controller manager's rate (R21). Each cycle it:

1. Chained mode: copies the solver's latest complete result, if a new one
   arrived, into LFC's reference interfaces (Chained mode).
2. Reads the state interfaces into its own `RobotState`, with LFC's velocity
   smoothing (allocated at configure), so the filter runs at LFC's rate.
3. When the next solve is due (one real-time-owned time, advanced by
   `ocp.dt`) and the solver thread is idle: reads the force-torque sensor,
   copies the state into the solver's staging state, and wakes the solver
   thread (`AsyncFunctionHandler::trigger_async_callback`). While a solve
   runs, a due solve waits for the next cycle; one that starts a whole
   `ocp.dt` late is counted and the schedule restarts from it. A solve is
   due 5% of `ocp.dt` early, for the loop's jitter (R28, user 2026-12-08: a
   small margin, not half a period). A clock stepped back past the last
   solve (NTP, a simulation reset) restarts the schedule and is counted
   (R27). The staging state is only written while the solver thread is idle.

The solver thread then does the steps below.

1. With a soft contact, the force into the OCP's frame (kinematics on the
   staged state).
2. Drain the input queue into `Mpc::push_back` (`kBufferFull` counted, not
   logged from here).
3. Apply pending transforms (`Ocp::set_input_transform` / `clear`) and
   geometry placements (`Ocp::set_geometry_placement`).
4. Start-up: until the buffer holds 2 horizons of points, return. Then run
   the Python node's start-up once (`setup_mpc_initial_guess`: references,
   `WarmStartReference`, solve without limits, `update_previous_solution`).
   It allocates once per activation (the solver; a longer solve). The same
   cycle then continues with steps 5 to 7 (R13; the Python node waits for the
   next tick).
5. Buffer level as the Python node: below 1.5 horizons warn, below 1 horizon
   error and append a copy of the last point. The drain appends copies of the
   last point until the buffer holds what `Mpc::run` needs, one full horizon
   of points plus one (R11). The Python test `len * dt >= total_time` is one
   point short: `run` would return `kNotEnoughData` forever. A deliberate
   deviation, to report upstream.
6. `constant_delay`: publish the previous result first, then integrate the
   state by one step with its first control (`Mpc::integrate`).
7. `Mpc::run`, then fill `Control` and, while the controller is active,
   publish it through a `realtime_tools::RealtimePublisher` (skip the cycle if
   it is busy) or, in chained mode, hand it to `update` through a triple
   buffer; the debug topics when `publish_debug_data` is set.

An exception in the solver thread is caught there and counted (nothing
throws today): rethrown in `update`, it would end the process on Humble and
deactivate the chain on Jazzy.

Logging from the real-time path allocates: `update` and the solver thread set
counters and flags, and a non-real-time timer on the controller's node logs
them once a second.

### Inputs from other threads

- `mpc_input` (`agimus_msgs/MpcInput`): the subscription callback converts
  the message into a preallocated `WeightedTrajectoryPoint` slot (the
  conversion of `ros_utils.mpc_msg_to_weighted_traj_point`) and pushes the
  slot index into a lock-free single-producer single-consumer queue. A full
  queue drops the point and counts it.
- Input transforms (visual servoing): a non-real-time timer looks them up
  with tf2 (`latest` time, 0.5 s staleness rule of the Python node) and
  hands each to the solver thread through a
  `realtime_tools::RealtimeBuffer`.
- Moving geometries: one `geometry_msgs/Pose` subscription per entry of
  `moving_geometries_names`, each handed to the solver thread through a
  `RealtimeBuffer`.

### Chained mode (user, 2026-12-02)

Approach B as an option, one boolean on each side, both default false (the
topics, unchanged behaviour):

- LFC, `chained_control`: LFC exports its control as reference interfaces
  (after its state references), `<lfc>/control/...`: the feedforward (nu),
  the feedback gain (nu x ndx, row-major), the initial state (LFC's state
  layout) and `control/stamp` (seconds; NaN until the first control, which
  replaces the "joint names not empty" test of the topic). It then neither
  subscribes to `control` nor publishes `sensor`. For now it lives on the
  fork branch `topic/chained-control` of
  github.com/MaximilienNaveau/linear-feedback-controller; the agimus flake
  pins commit 72dc8d3. There is no upstream pull request yet.
- This controller, `lfc_chained`: it claims those interfaces as command
  interfaces and, in `update`, writes the latest complete solver result
  (handed over from the solver thread without a lock) instead of
  publishing `control`. The controller manager orders the chain, so LFC
  reads them in the same cycle. With R21 that cycle is the first one after
  the solve ends: the control reaches LFC within one controller-manager
  period of the result, as in topic mode.

As built:

- R19: the update must be synchronous (no `is_async: true`). `update` writes
  the ~127 interfaces while LFC reads them at 1 kHz: off the controller
  manager's thread that gives a torn control and, on Jazzy, try-lock
  contention. The write only copies a slot, so it is cheap; the solve stays in
  the controller's own thread. Configure rejects `lfc_chained` with
  `is_async: true` on Jazzy; Humble has no async controllers. So the
  `is_async: true` deployment of approach A is topic mode only.
- LFC's `chainable_controller.reference_prefix` must be empty.
- R25: LFC does not publish `sensor` in chained mode. The Python trajectory
  publishers of agimus_controller_ros (`simple_trajectory_publisher.py`,
  `read_from_bag_trajectory.py`) wait on `sensor` for q0 before they send any
  `mpc_input`, so with them the MPC never starts. It fails safe: LFC stays on
  its PD controller. Workaround: use topic mode with those scripts, or give
  them q0 another way.
- Until the first result, `control/stamp` is NaN and LFC stays on its PD
  controller. A result is written in full each cycle until one pass is
  complete; after a failed write the stamp stays NaN and LFC keeps its last
  control. Known limit: LFC applies no staleness limit, so it holds that
  control indefinitely.
- A soft-contact OCP (the state has `2 nv + force_dim` rows) is not supported
  in chained mode: configure returns ERROR and says so (test
  `ChainedRejectsSoftContact`).
- LFC 4.1.0 on Jazzy never reads its reference interfaces (a regression from
  0186b70). The fix is on the fork branch `topic/jazzy-reference-handles`,
  which the chained branch includes.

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
  violation), in topic and chained mode.
- Schedule (R21): at 1 kHz, 100 solves in 1000 cycles; a late solve is
  counted; at `update_rate` = `1 / ocp.dt` with ±5 µs of jitter, no solve is
  lost (R28); a clock stepped back restarts the schedule (R27); in chained mode the result reaches LFC in the first cycle after
  its solve. Deactivation during a solve returns at once and nothing is
  published after it (R22). `constant_delay`: the first control comes one
  solver cycle late, the next one from the integrated state.
- The example configuration `config/agimus_controller.yaml` is configured by a
  unit test (`ConfiguresFromExampleConfig`), so it cannot rot.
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

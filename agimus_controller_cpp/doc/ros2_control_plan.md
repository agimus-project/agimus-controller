# agimus_ros2_control Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** A ros2_control controller, `agimus_ros2_control/AgimusController`, that runs `agimus_controller_cpp`'s MPC inside the robot's controller manager and sends LFC the same `Control` messages as the Python node `agimus_controller_ros`.

**Architecture:** A `controller_interface` controller. `update` reads joint, free-flyer and force-torque state interfaces (LFC's state processing, copied) and hands the state to its own `realtime_tools::AsyncFunctionHandler`, which runs the Python node's loop (`Mpc::run`) and publishes `linear_feedback_controller_msgs/Control` through a `RealtimePublisher`. Inputs from other threads (`mpc_input`, tf2 transforms, moving geometries) reach the solver thread through preallocated slots. The OCP comes only from a TOML file (`build_models_from_toml`).

**Tech Stack:** C++17, ament_cmake, ros2_control (Humble 2.x and Jazzy 4.x+), realtime_tools, control_toolbox (LFC's velocity filter), generate_parameter_library, pluginlib, tf2_ros, gtest (ament_cmake_gmock), agimus_controller_cpp, nix (gepetto/nix flakoboros `rosPackages`).

**Spec:** [ros2_control.md](ros2_control.md). Also read [rt_safety.md](rt_safety.md) (what the real-time path may do) and [design.md](design.md) B1–B11 (behaviour changes from Python).

## Global Constraints

- Repository: agimus-project/agimus-controller, new directory `agimus_ros2_control/` next to `agimus_controller_ros`. Stack branch `cpp-port/stack/21-ros2-control` on top of `cpp-port/stack/20-optimisation`; one PR "C++ port 21". Never force-push or rebase a pushed branch; never push or open a PR without the user's go-ahead.
- Distributions: Humble and Jazzy or newer (user, 2026-12-01), from the same source. Distribution differences use LFC's switch, `CONTROLLER_INTERFACE_VERSION_AT_LEAST(4, 0, 0)` for Jazzy and newer (LFC `include/linear_feedback_controller/handle_ros_versions.hpp`), in as few places as possible.
- Portable APIs, checked in both distributions' headers: `realtime_tools::AsyncFunctionHandler::init(callback, thread_priority)` and `trigger_async_callback(time, period)`; `realtime_tools::LockFreeSPSCQueue` (identical file); `RealtimePublisher::trylock()`, `msg_`, `unlockAndPublish()` (not Jazzy's `try_publish`); `semantic_components::ForceTorqueSensor(name)`.
- The nix build gates progress: `nix build .#ros-jazzy-agimus-ros2-control -L` and `nix build .#ros-humble-agimus-ros2-control -L` must pass (build + tests) at the end of every task from Task 2 on. Never build crocoddyl locally. One build at a time.
- Each translation unit compiles under 2 GB of RAM. Generic x86-64: no `-march`.
- No versions in `find_package`. No allocation, lock, log or exception on the real-time path (`update` and the solver callback after start-up) from our code; the solver's known allocations stay as listed in rt_safety.md.
- Parameter names follow `agimus_controller_parameters.yaml` where the meaning is unchanged (ros2_control.md, Parameters).
- The OCP comes from the TOML file only: `ocp.definition_file`, `package://` resolved with ament_index.
- Commits: run pre-commit first; no Claude trailer, no "Generated with" line.

## Review Focus

- **A `Control` LFC ignores.** LFC drops a `Control` whose `initial_state.joint_state.name` is empty (it converts only `if (... name.size() != 0)`), and its `matrixMsgToEigen` checks sizes only with `assert`: the names must be `moving_joint_names` and the arrays LFC's 2-D layout, or LFC silently runs on stale control. Test in Task 3.
- **Joint order.** `moving_joint_names` order differs from the URDF's joint order or from the state interfaces' order: the `RobotState` and `Control.initial_state` must follow the reduced model's order (RobotModels), whatever order the interfaces come in. Test in Task 4.
- **An `mpc_input` of the wrong size** (another robot's `q`, missing weights): dropped and counted at the subscription, never pushed, never a crash in the solver thread. Test in Task 3.
- **Activate, deactivate, activate.** The second activation fails with the cleanup-and-configure error and publishes nothing; it does not reuse a stale buffer or rolling id. Test in Task 6.
- **No `mpc_input` for a while.** The buffer drains: warn below 1.5 horizons, append the last point below 1 horizon, as Python; the controller keeps publishing and never blocks `update`. Test in Task 6.
- **Configure without the SRDF or environment topic.** `on_configure` fails after `description_timeout` with an error naming the missing topic, and does not hang the controller manager. Test in Task 5.

---

### Task 1: crocoddyl-toml pin and the library start-up

**Files:**
- Modify: `flake.nix` (input `crocoddyl-toml` to `94b22643d7280ce99ca8e7281a94619d542e5965`, PR #2's head)
- Modify: `agimus_controller_cpp/include/agimus_controller/mpc.hpp`, `agimus_controller_cpp/src/mpc.cpp`
- Modify: `agimus_controller_cpp/test/mpc_fixtures.{hpp,cpp}` (drop `start_up`), its 9 callers in `test/` and `benchmark/bench_mpc.cpp`
- Test: `agimus_controller_cpp/test/test_mpc.cpp`

**Interfaces:**
- Produces: `bool agimus_controller::start_up(Mpc& mpc, WarmStart& warm_start, const RobotState& state, const pinocchio::Model& model);` in `mpc.hpp`. Same contract as the fixture's `start_up` (mpc_fixtures.hpp:163), with the reduced robot model given instead of the fixture's `panda()`. Throws `std::runtime_error` if the buffer has no horizon or a step fails. Setup only (allocates).

- [ ] **Step 1:** Bump the pin, `nix build .#agimus-controller-cpp -L`: 244/244 (the 1da902e commit is gone from PR #2's history after the rebase).
- [ ] **Step 2:** Move `start_up` into the library with the signature above; the callers pass `panda().robot_model()` (or their model). Test: `TEST_CASE("start_up throws without a horizon")` — an `Mpc` whose buffer is empty, `CHECK_THROWS_AS(start_up(...), std::runtime_error)`.
- [ ] **Step 3:** `nix build .#agimus-controller-cpp -L`: 245/245, golden tests unchanged (G10a uses it).
- [ ] **Step 4:** Commit `cpp: start_up in the library, for the ros2_control controller`.

### Task 2: Package skeleton, parameters, plugin, nix

**Files:**
- Create: `agimus_ros2_control/{package.xml,CMakeLists.txt,agimus_ros2_control.xml,package.nix}`
- Create: `agimus_ros2_control/src/agimus_controller_parameters.yaml` (generate_parameter_library, namespace `agimus_ros2_control`)
- Create: `agimus_ros2_control/include/agimus_ros2_control/agimus_controller.hpp`, `src/agimus_controller.cpp`
- Create: `agimus_ros2_control/test/test_load_agimus_controller.cpp`
- Modify: `flake.nix` (`flakoboros.rosPackages.agimus-ros2-control = ./agimus_ros2_control/package.nix;`, with a file set as the other ROS packages)
- Modify: `.github/workflows/*` only if the ROS CI lists packages by name

**Interfaces:**
- Produces: class `agimus_ros2_control::AgimusController : public controller_interface::ControllerInterface` (Humble: `ChainableControllerInterface`, see Task 4), plugin name `agimus_ros2_control/AgimusController`; generated `agimus_ros2_control::Params` / `ParamListener`.
- Parameters: every entry of `agimus_controller_parameters.yaml` except `rate` and `ocp.definition_yaml_file`, plus `ocp.definition_file` (string, required), `moving_joint_names` (string_array, not empty), `q0` (double_array, default empty), `buffer_capacity` (int, default 1000, > 0), `feedback_gains` (bool, default true), `joint_velocity_filter_coefficient` (double, default 0.9 and bounds [0, 1], as LFC's), `description_timeout` (double s, default 5.0, > 0), and `base_state_prefix` (Task 8) and `force_torque_sensor.{name,frame}` (Task 9).

- [ ] **Step 1:** Write `test_load_agimus_controller.cpp` (the ros2_controllers load-test pattern: a `controller_manager::ControllerManager` on `ros2_control_test_assets::minimal_robot_urdf`, `load_controller("test_agimus", "agimus_ros2_control/AgimusController")` returns non-null).
- [ ] **Step 2:** Add the skeleton (lifecycle callbacks return SUCCESS, interface configurations empty) and the nix entry. Run `nix build .#ros-jazzy-agimus-ros2-control -L`: the load test passes. Same for `ros-humble`.
- [ ] **Step 3:** Commit `ros2_control: agimus_ros2_control skeleton, parameters and plugin`.

### Task 3: Message conversions

**Files:**
- Create: `agimus_ros2_control/include/agimus_ros2_control/conversions.hpp`, `src/conversions.cpp`
- Test: `agimus_ros2_control/test/test_conversions.cpp`

**Interfaces:**
- Produces (all `noexcept`, no allocation when `out` already has the right sizes):
  - `agimus_controller::Status mpc_input_to_point(const agimus_msgs::msg::MpcInput& msg, std::chrono::nanoseconds now, agimus_controller::WeightedTrajectoryPoint& out) noexcept;` — Python's `mpc_msg_to_weighted_traj_point`: `id` (0 when absent), `time = now`, q/qdot/qddot/effort and their weights, `w_collision_avoidance`, one `EndEffectorInput` per `ee_inputs` entry (pose, twist, force, their 6-weights). Returns `kSizeMismatch` (and leaves `out` unchanged in sizes) if a vector's size differs from `out`'s, `kBufferFull` if more than `kMaxEndEffectors` entries or a frame name longer than `kMaxFrameNameLength`.
  - `void fill_control(const agimus_controller::OcpResults& results, const agimus_controller::RobotState& x0, bool free_flyer, bool feedback_gains, linear_feedback_controller_msgs::msg::Control& msg) noexcept;` — `feedback_gain` = `riccati_gains[0]` (zeros if `!feedback_gains`), `feedforward` = `feed_forward_terms[0]`, both `std_msgs/Float64MultiArray` in LFC's layout (`matrixEigenToMsg`: `dim[0]` "rows" size rows stride rows*cols, `dim[1]` "cols" size cols stride cols, row-major data; the feedforward is rows x 1); `initial_state` (`Sensor`): `joint_state.position/velocity/effort` from `x0`'s joint part, `base_pose` (x y z qx qy qz qw) and `base_twist` from its free-flyer part when `free_flyer`. Writes into the presized `data` vectors only.
  - `linear_feedback_controller_msgs::msg::Control make_control_message(std::size_t nu, std::size_t ndx, const std::vector<std::string>& joint_names);` (setup, allocates): sizes every array and sets `joint_state.name` once (LFC ignores a message without names).

- [ ] **Step 1:** Tests: `MpcInputToPoint.CopiesEveryField` (a message with distinct values in every field, two ee_inputs: each lands in `out`), `MpcInputToPoint.RejectsWrongSize` (`q` of size nq+1: `kSizeMismatch`, `out` unchanged), `MpcInputToPoint.RejectsTooManyEndEffectors`, `FillControl.ZeroGainsWhenDisabled`, `FillControl.CopiesFirstNode`, `FillControl.LfcReadsItBack` (LFC's own `controlMsgToEigen` from `linear_feedback_controller_msgs/eigen_conversions.hpp` on our message gives back the gain, feedforward, joint state and names exactly).
- [ ] **Step 2:** Implement. **Step 3:** nix build both distros, pass. **Step 4:** Commit `ros2_control: MpcInput and Control conversions`.

### Task 4: State reading (joints, free flyer, LFC's filter)

**Files:**
- Create: `agimus_ros2_control/include/agimus_ros2_control/state_reader.hpp`, `src/state_reader.cpp`
- Test: `agimus_ros2_control/test/test_state_reader.cpp`

**Interfaces:**
- Produces: class `StateReader`:
  - `StateReader(std::vector<std::string> joint_names, bool free_flyer, std::string base_state_prefix, double velocity_filter_coefficient);` (setup)
  - `std::vector<std::string> state_interface_names() const;` — `<joint>/position`, `<joint>/velocity`, `<joint>/effort` per joint in `joint_names` order, then (Jazzy+, free flyer) `<base_state_prefix>/` + LFC's 13 base names in LFC's order: `base_translation_x/y/z`, `base_orientation_qx/qy/qz/qw`, `base_linear_velocity_x/y/z`, `base_angular_velocity_x/y/z`.
  - `bool read(const std::vector<hardware_interface::LoanedStateInterface>& interfaces, agimus_controller::RobotState& state) noexcept;` — positions and efforts as read, velocities through `filters::exponentialSmoothing(new, previous, coefficient)` (`control_toolbox/filters.hpp`: `alpha * new + (1 - alpha) * previous`), joint by joint as LFC (`linear_feedback_controller_ros.cpp`, `read_state_from_references`, LFC 3.2.0 235c551); the base twist is not filtered (LFC copies it); free flyer first in q/v as the reduced model expects. Returns false if an interface value is unavailable (Jazzy `get_optional()` empty); `state` then keeps its previous values.
  - Humble free flyer: the controller is a `ChainableControllerInterface` exporting the 13 base reference interfaces with LFC's names (as LFC's own `on_export_reference_interfaces`); `read` takes the base from those reference values instead (one version switch in `state_reader.cpp`, one in the controller).
  - A private shim `std::optional<double> value_of(const hardware_interface::LoanedStateInterface&)`: `get_optional()` from controller_interface 4.27.0 (LFC's `joint_state_estimator.cpp` switch), `get_value()` before.
- LFC itself reads every value from its reference interfaces, filled verbatim from these state interfaces by its `JointStateEstimator`: reading the state interfaces directly gives the same values. Copy LFC's processing verbatim where possible, with a comment naming the LFC file and commit.

- [ ] **Step 1:** Tests with local `hardware_interface::StateInterface`s on plain doubles: `StateReader.FollowsJointNamesOrder` (interfaces given in reverse order: state in `joint_names` order), `StateReader.FiltersVelocity` (coefficient 0.5: second read gives the average), `StateReader.FreeFlyerFirst`, `StateReader.KeepsPreviousOnMissingValue` (Jazzy only).
- [ ] **Step 2:** Implement. **Step 3:** nix build both, pass. **Step 4:** Commit `ros2_control: state reading as LFC`.

### Task 5: Configure (models, OCP, MPC) and the inputs

**Files:**
- Modify: `agimus_ros2_control/src/agimus_controller.cpp`, header
- Create: `agimus_ros2_control/include/agimus_ros2_control/input_slots.hpp`, `src/input_slots.cpp`
- Test: `agimus_ros2_control/test/test_input_slots.cpp`, `agimus_ros2_control/test/test_agimus_controller.cpp` (configure cases)
- Create: `agimus_ros2_control/test/resources/` (panda URDF from example-robot-data at configure time, SRDF, `goal_reaching.toml` copied from `agimus_controller_cpp/test/resources/ocp/`)

**Interfaces:**
- Produces: class `InputSlots` (`InputSlots(std::size_t capacity, const WeightedTrajectoryPoint& prototype)`; `WeightedTrajectoryPoint* acquire() noexcept` (producer; nullptr and `dropped()++` when full); `void publish(WeightedTrajectoryPoint*) noexcept`; `template <class F> std::size_t drain(F&& f) noexcept` (consumer, calls `f(const WeightedTrajectoryPoint&)` in order, releases slots); `std::size_t dropped() const noexcept`). Single producer (the subscription), single consumer (the solver thread); built on `realtime_tools::LockFreeSPSCQueue<std::size_t>` of slot indices for the published slots and another for the free ones (the header is identical in Humble 2.15 and Jazzy 3.13).
- `on_configure`, in this order (ros2_control.md, Lifecycle): parameters; URDF from `get_robot_description()`; SRDF and environment from the transient-local `/robot_srdf_description` and `/environment_description` with `description_timeout` (environment optional: empty when `collision_pairs_names` and `moving_geometries_names` are empty); `RobotModels`; `load_ocp_file`; `OcpParams` from `ocp.*` (`finalize()`); `build_models_from_toml`; `Ocp`; `WarmStartShiftPreviousSolution` (the `OcpFile` constructor when `force_dim > 0`); `TrajectoryBuffer(dt_factor_n_seq, buffer_capacity, standard ? kSliding : kConstant, prototype)`; `Mpc`; `InputSlots`; the `Control` message; the `mpc_input` subscription; reject `constant_delay` with a soft-contact OCP. Every failure returns ERROR with one log line naming the cause.

- [ ] **Step 1:** Tests: `InputSlots.DrainsInOrder`, `InputSlots.DropsWhenFull`, `InputSlots.NoAllocationOnAcquirePublishDrain` (allocation counter, see Task 6 Step 1); `AgimusController.ConfiguresOnPanda` (goal_reaching.toml: SUCCESS), `AgimusController.ConfigureFailsWithoutSrdf` (no SRDF publisher, `description_timeout` 0.2: ERROR within 1 s, message names `/robot_srdf_description`), `AgimusController.ConfigureFailsOnBadOcpFile` (unknown key: ERROR, message has file:line:col).
- [ ] **Step 2:** Implement. **Step 3:** nix build both, pass. **Step 4:** Commit `ros2_control: configure and the input slots`.

### Task 6: The real-time loop

**Files:**
- Modify: `agimus_ros2_control/src/agimus_controller.cpp`, header
- Test: `agimus_ros2_control/test/test_agimus_controller.cpp`
- Modify: `agimus_controller_cpp/CMakeLists.txt` — install the allocation counter of `test/rt/` as a small static library `agimus_controller_cpp::rt_check` with header `agimus_controller/testing/rt_check.hpp` (`CHECK_RT_SAFE`), so this package's tests use the same hook.

**Interfaces:**
- `update(time, period)`: `StateReader::read` into the staging `RobotState` only when the handler is idle, then `trigger_async_callback`; nothing else.
- The solver callback, in this order (ros2_control.md, Real-time path): drain `InputSlots` into `Mpc::push_back` (count `kBufferFull`); apply pending transforms and geometry placements (Task 7); start-up once per activation when the buffer has 2 horizons (`agimus_controller::start_up`, then publish); buffer levels as Python (1.5 warn flag, 1 error flag + append a copy of the last point); `constant_delay` (publish the previous result, `Mpc::integrate`); `Mpc::run`; `fill_control`; `RealtimePublisher`: `trylock()`, write `msg_`, `unlockAndPublish()`; skip the cycle when `trylock()` fails.
- A non-real-time timer on the controller's node (1 Hz) logs the counters and flags, throttled.
- `on_activate`: refuse a second activation without cleanup and configure. `on_deactivate`: stop the handler, stop publishing.

- [ ] **Step 1:** Tests: `AgimusController.PublishesSameControlAsMpc` (configure, feed 3 horizons of `moving_target_point`-like `MpcInput`s, run `update` until a `Control` arrives; a second `Mpc` built the same way in the test, given the same state and points, gives the same gain, feedforward and initial state, compared exactly), `AgimusController.SecondActivationFails`, `AgimusController.DrainedBufferRepeatsLastPoint` (stop feeding: still publishes, error flag set), `AgimusController.UpdateIsRtSafe` (after start-up, `update` under `CHECK_RT_SAFE`; the solver callback under it with the solve as a known violation).
- [ ] **Step 2:** Implement. **Step 3:** nix build both, pass. **Step 4:** Commit `ros2_control: the real-time loop`.

### Task 7: Transforms, moving geometries, debug topics

**Files:**
- Modify: `agimus_ros2_control/src/agimus_controller.cpp`, `src/conversions.cpp` (debug message conversion)
- Test: `agimus_ros2_control/test/test_agimus_controller.cpp`

**Interfaces:**
- Input transforms: a non-real-time timer at the MPC rate looks up each `Ocp::input_transforms()` pair with tf2 at `latest`, applies Python's 0.5 s staleness rule (stamp 0 = static), and hands each to the solver thread through a `realtime_tools::RealtimeBuffer<std::optional<pinocchio::SE3>>` per transform; the solver thread calls `set_input_transform` / `clear_input_transform`.
- Moving geometries: one `geometry_msgs/Pose` subscription per non-empty `moving_geometries_names` entry (topic = the name, as Python), index resolved at configure with `Ocp::geometry_index`, handed over through a `RealtimeBuffer`.
- Debug (when `publish_debug_data`): `ocp_solve_time` (`builtin_interfaces/Duration`), `ocp_x0` (LFC `Sensor` with the solver's state), `mpc_debug` (`agimus_msgs/MpcDebug`, Python's `mpc_debug_data_to_msg`); `mpc_buffer_size` (`std_msgs/Int32`) when `publish_buffer_size`. All `RealtimePublisher`s, messages sized at configure.

- [ ] **Step 1:** Tests: `AgimusController.VisualServoingUsesTf` (visual_servoing.toml, a static transform broadcast: the OCP's transform is set; none: cleared), `AgimusController.MovingGeometryUpdatesPlacement` (collision_avoidance.toml), `Conversions.MpcDebugMatchesPython` (field by field against `mpc_debug_data_to_msg` on the same data, values written in the test).
- [ ] **Step 2:** Implement. **Step 3:** nix build both, pass. **Step 4:** Commit `ros2_control: transforms, moving geometries and debug topics`.

### Task 8: Free flyer on both distributions

**Files:**
- Modify: `agimus_ros2_control/src/agimus_controller.cpp`, `src/state_reader.cpp`
- Test: `agimus_ros2_control/test/test_agimus_controller.cpp`

**Interfaces:**
- Jazzy+: parameter `base_state_prefix` (the floating-base estimator's name); the 13 `<prefix>/base_*` interfaces it exports are claimed as state interfaces (user, 2026-12-02).
- Humble: `on_export_reference_interfaces` exports the 13 base references with LFC's names (`CommandInterface(get_node()->get_name(), name, &reference_interfaces_[i])`); `update_reference_from_subscribers()` does nothing; `update_and_write_commands` is `update`.

- [ ] **Step 1:** Test `AgimusController.FreeFlyerStateFromBase` (panda with `free_flyer: true` on a floating-base test URDF; base interfaces set to a known pose and twist: `Control.initial_state`'s base equals them). Runs on both distributions.
- [ ] **Step 2:** Implement. **Step 3:** nix build both, pass. **Step 4:** Commit `ros2_control: free flyer as LFC`.

### Task 9: Force feedback

**Files:**
- Modify: `agimus_ros2_control/src/agimus_controller.cpp`, `src/state_reader.cpp`
- Test: `agimus_ros2_control/test/test_agimus_controller.cpp`

**Interfaces:**
- The contact force comes from a force-torque sensor's state interfaces (user, 2026-12-02), read with `semantic_components::ForceTorqueSensor(force_torque_sensor.name)`, measured in URDF frame `force_torque_sensor.frame`. Parameters `force_torque_sensor.name` (string, empty: no sensor) and `force_torque_sensor.frame`. Required when the OCP has `force_dim > 0`, rejected at configure otherwise.
- Each tick: the force is rotated from the sensor frame into the OCP contact frame and axes (pinocchio forward kinematics on the reduced model at the measured `q`, data preallocated at configure), then `RobotState::contact_force` gets 3 components (3D) or the axis component (1D).

- [ ] **Step 1:** Tests: `AgimusController.SoftContactNeedsSensor` (force_feedback_3d.toml without `force_torque_sensor.name`: configure ERROR), `AgimusController.ContactForceInContactFrame` (sensor frame = contact frame rotated 90° about z: the state's force is rotated accordingly; 1D keeps the axis component).
- [ ] **Step 2:** Implement. **Step 3:** nix build both, pass. **Step 4:** Commit `ros2_control: force feedback from a force-torque sensor`.

### Task 10: LFC chained control (loco-3d/linear-feedback-controller)

**Files** (LFC clone `workspace_cadmium/src/linear-feedback-controller`, branch `topic/chained-control` from `main` 235c551):
- Modify: `src/linear_feedback_controller.yaml` (`chained_control`: bool, default false)
- Modify: `src/linear_feedback_controller_ros.cpp`, `include/linear_feedback_controller/linear_feedback_controller_ros.hpp`
- Test: LFC's existing gtest setup (`tests/`)
- Modify (agimus): `flake.nix`, LFC from that branch as a flake input with `rosOverrideAttrs` (as crocoddyl-toml), until LFC releases it

**Interfaces:**
- With `chained_control`, `setup_reference_interface` appends, after the state references: `control/feedforward/<joint>` (joint_nv), `control/feedback_gain/<row>/<col>` (joint_nv x the state tangent size LFC's `compute_control` uses, row-major), `control/initial_state/<name>` for each state reference name LFC already has (same order), and `control/stamp`. Read only the fields `compute_control` uses (read it first).
- `update_and_write_commands`: with `chained_control`, fill `input_control_` from those references (preallocated, no allocation) when `control/stamp` is not NaN, instead of the mutex-copied message; no sensor publisher and no control subscription are created.
- Without `chained_control`: byte-for-byte today's behaviour.

- [ ] **Step 1:** Tests: `ChainedControlExportsControlReferences` (names and count for a 2-joint robot, with and without free flyer), `ChainedControlMatchesTopicControl` (the same control written to the references and sent as a message give the same effort output), `ChainedControlWaitsForStamp` (NaN stamp: LFC keeps its PD start-up).
- [ ] **Step 2:** Implement. **Step 3:** LFC's nix build (its flake) for jazzy and humble. **Step 4:** Commit `Add chained_control: the control from reference interfaces`. No push or PR without the user.

### Task 11: This controller's chained mode

**Files:**
- Modify: `agimus_ros2_control/src/agimus_controller.cpp`, header, parameters yaml (`lfc_chained`: bool, default false; `lfc_name`: string, default `linear_feedback_controller`)
- Test: `agimus_ros2_control/test/test_chained_lfc.cpp`

**Interfaces:**
- `command_interface_configuration()`: with `lfc_chained`, the names of Task 10 prefixed by `<lfc_name>/`; otherwise none.
- The solver thread writes each result into one of three preallocated `ControlSlot`s (gain, feedforward, initial state) and publishes its index through a `std::atomic<int>` (triple buffer, no lock); `update` copies the latest slot into the command interfaces and sets `control/stamp` last. The `control` publisher is not created in this mode.

- [ ] **Step 1:** Test `ChainedLfcGetsSameControl`: a controller manager with LFC (`chained_control: true`) and this controller (`lfc_chained: true`) on the panda test URDF with a fake hardware; after start-up, LFC's control references equal what the topic mode would publish (Task 6's comparison). Plus `UpdateIsRtSafe` in this mode.
- [ ] **Step 2:** Implement. **Step 3:** nix build both distributions. **Step 4:** Commit `ros2_control: chained mode into LFC`.

### Task 12: Example configuration, README, docs

**Files:**
- Create: `agimus_ros2_control/config/agimus_controller.yaml` (panda, goal reaching, LFC's coefficient), `agimus_ros2_control/README.md` (what it is, the controller-manager YAML, parameters that changed from the Python node, how to run with LFC)
- Modify: doc branch `ros2_control.md` (decisions taken while building), `ledger.md`, `PLAN.md` (P11 pointer)

- [ ] **Step 1:** README example YAML is the config file (one source). **Step 2:** nix build both. **Step 3:** Commit `ros2_control: example configuration and README`; doc branch commit `doc: ros2_control built`.

On the robot (by hand, with the user): the controller manager with LFC and this controller; the overrun statistics show LFC never misses a cycle because of the MPC.

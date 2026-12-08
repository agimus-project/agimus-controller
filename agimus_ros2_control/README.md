# agimus_ros2_control

A ros2_control controller that runs the `agimus_controller_cpp` MPC inside the
robot's controller manager. It replaces the Python node of
`agimus_controller_ros`. The design is in `agimus_controller_cpp/doc/ros2_control.md`
of the agimus_controller_doc repository.

Plugin: `agimus_ros2_control/AgimusController`. Humble and Jazzy or newer, from
the same source.

## What it does

- Reads the joint state (`<joint>/position`, `velocity`, `effort`) from state
  interfaces every cycle of the controller manager. Velocities are smoothed
  with `joint_velocity_filter_coefficient` at that rate, as LFC does.
- Takes the references from the `mpc_input` topic (`agimus_msgs/MpcInput`).
- Starts a solve every `ocp.dt`, in its own thread, a
  `realtime_tools::AsyncFunctionHandler` thread under `SCHED_FIFO` at
  `solver_thread_priority` (default 40, below the controller manager's 50, so
  that its loop preempts a solve on a shared core). Without real-time
  permissions for the user, the thread logs a warning ("Could not enable FIFO
  RT scheduling policy") and runs at normal priority, where it no longer
  yields to the controller manager by priority. `update` never waits for a
  solve, nor does deactivation.
- Sends the result to `linear_feedback_controller` (LFC), either on the
  `control` topic (topic mode) or through reference interfaces (chained mode).
- Has no command interfaces of its own in topic mode: LFC owns the actuators.
  With `feedback_gains: false` it sends zero gains, so LFC applies the
  feedforward alone.
- Publishes the debug topics `ocp_solve_time`, `ocp_x0`, `mpc_debug` with
  `publish_debug_data`, and `mpc_buffer_size` with `publish_buffer_size`.

The OCP comes from a TOML file only (`ocp.definition_file`, `package://`
resolved with ament_index).

## Example configuration

`config/agimus_controller.yaml` is the example, installed to
`share/agimus_ros2_control/config/`. It is the panda reaching a goal, with the
OCP file `goal_reaching.toml` installed beside it. Read the comments in that
file; it is the one source. A unit test
(`ConfiguresFromExampleConfig`) configures the controller from it, so it
stays valid.

It sets, for the panda:

- the controller manager entry: the plugin type only;
- the controller's own section, with no `update_rate` (the controller runs at
  the controller manager's rate) and no `is_async` (synchronous, recommended).
  Both are the controller's own parameters when set; the controller manager
  reads only `type` and `params_file` in its section;
- `ocp.definition_file` and the OCP timing (`ocp.dt`, `ocp.dt_factor_n_seq`);
- `moving_joint_names`, `buffer_capacity`;
- `joint_velocity_filter_coefficient: 0.9`, the same value as LFC's.

The parameters and defaults are in `src/agimus_controller_parameters.yaml`.

The same file ends with the chained mode as a commented block.

## Parameters that changed from the Python node

- `rate` is gone. The MPC rate is `1 / ocp.dt`: `update` runs at the
  controller manager's rate and starts a solve every `ocp.dt` (R21). Each solve
  consumes one reference point of the buffer, so that schedule keeps the
  reference at its own pace.
  - A due solve waits while the last one still runs, and starts at the next
    cycle. One that starts a whole `ocp.dt` late is counted (logged once a
    second) and the schedule restarts from it: the reference then falls
    behind by one point.
  - A solve is due 5% of `ocp.dt` early, for the loop's jitter (R28): with
    `update_rate` = `1 / ocp.dt`, a cycle a few microseconds early still
    starts its solve.
  - A clock stepped back past the last solve (NTP, a simulation reset)
    restarts the schedule at once; it is counted and logged once a second
    (R27).
  - Leave the controller's `update_rate` unset (0: the controller manager's
    rate). A non-zero `update_rate` below `1 / ocp.dt` fails at configure,
    with an error naming both. Configure also fails if `ocp.dt` is not
    positive.
  - Humble sets the controller's rate to the manager's only after configure:
    a manager slower than `1 / ocp.dt` cannot be detected there, and the
    reference plays slower (the late solves are counted). Jazzy and newer
    check it at configure.
- `ocp.definition_yaml_file` is now `ocp.definition_file`, a TOML file.
- `collision_pairs_names` and `moving_geometries_names` default to `[]` (the
  Python node: `[""]`). Empty entries are ignored. For no pairs, leave
  the parameter out. An explicit `[""]` is rejected at load, and a YAML `[]`
  has no type for rcl (the test that loads the example fails on it).
- New: `moving_joint_names` (the Python node read LFC's), `q0`, `buffer_capacity`,
  `feedback_gains`, `joint_velocity_filter_coefficient`, `lfc_chained`,
  `lfc_name`, `description_timeout`, `base_state_prefix`,
  `force_torque_sensor.name`, `force_torque_sensor.frame` and
  `solver_thread_priority`.
- `rolling_buffer` comes from the OCP file, not a parameter.

Joint names, in the state and in the `Control` message, always follow the
reduced model's order, not the order of `moving_joint_names`.

## Behaviour to know

- Configure reads `/robot_description`, `/robot_srdf_description` and, with
  collision pairs or moving geometries, `/environment_description` (transient
  local). It waits `description_timeout` seconds. These names are absolute and
  the reader ignores remappings: a remapped `/robot_description` is not read,
  and configure fails on the timeout.
- `buffer_capacity` must hold at least two horizons,
  `ceil(2 * total_time / dt)` points. Configure fails below that. It is not
  checked with `trajectory_buffer: constant`. For the example it is 38. A plain
  `mpc_input` stream needs that capacity.
- The solver starts when the buffer holds two horizons. When it holds less than
  one horizon plus one point, the controller appends copies of the last point.
- After start-up, the controller solves and publishes in the same cycle.
- A second activation without cleanup and configure returns FAILURE. The
  controller stays inactive; cleanup and configure again. Not ERROR: an ERROR
  goes through `on_error`, which returns SUCCESS by default, and ends in the
  unconfigured state, not where the error message points.
- Deactivation returns at once, even during a solve; that solve publishes
  nothing. Cleanup waits for it.
- `constant_delay` is rejected with a soft-contact OCP.

### Free flyer

- Jazzy and newer: the base pose and twist come from the state interfaces
  `<base_state_prefix>/base_*` of a floating-base estimator.
- Humble: the controller is chainable and always exports its 13 base
  references, which the estimator fills. Activate this controller in the same
  switch as the estimator. Humble's controller manager restarts an active
  chainable controller to enter chained mode, and that restart counts as a
  second activation. Operating rule: on Humble, stopping the estimator alone
  stops the MPC until cleanup and configure (its restart is refused with
  FAILURE), while LFC holds the last control it received.

### Force feedback

For a soft-contact OCP, set `force_torque_sensor.name` and
`force_torque_sensor.frame` (a frame of the reduced model).

- The sensor must report the force the environment applies on the robot.
- The force is expressed in the soft contact's `ref` frame. `local` means the
  axes of the contact frame; `local_world_aligned` and `world` mean world axes.
  A 1D contact uses its `axis` component.
- An empty `force_torque_sensor.name` with a soft-contact OCP, or an unknown
  frame, fails at configure. A sensor given with an OCP that has no soft
  contact is ignored, with a warning.

## Run with LFC

Both modes need LFC from the linear_feedback_controller package.

### Topic mode

Standard LFC. Load this controller with the example YAML. LFC reads `control`
and publishes `sensor`. A synchronous update is recommended; on Jazzy and
newer `is_async: true` in the controller's section is allowed too.

LFC 4.1.0 on Jazzy never reads its reference interfaces (a regression from
0186b70). The fix is on the fork branch `topic/jazzy-reference-handles` of
github.com/MaximilienNaveau/linear-feedback-controller; the chained branch
below includes it.

### Chained mode

Set `lfc_chained: true` here and `chained_control: true` in LFC. This
controller then claims LFC's `<lfc_name>/control/...` interfaces and writes the
result there; there is no `control` topic.

- LFC's `chained_control` is not merged upstream. For now it is on the fork
  branch `topic/chained-control` of
  github.com/MaximilienNaveau/linear-feedback-controller. The agimus flake
  pins commit 72dc8d3. There is no upstream pull request yet.
- Make the update synchronous: no `is_async: true`. The solve still runs in the
  controller's own thread. Configure rejects the combination on Jazzy; Humble
  has no async controllers.
- A result reaches LFC's references in the first cycle after its solve ends.
- LFC does not publish `sensor` in this mode. The Python trajectory
  publishers of agimus_controller_ros (`simple_trajectory_publisher.py`,
  `read_from_bag_trajectory.py`) wait on `sensor` for q0 before sending any
  `mpc_input`, so with them the MPC never starts. It fails safe: LFC stays on
  its PD controller. Use topic mode with those scripts, or give them q0
  another way.
- LFC's `chainable_controller.reference_prefix` must be empty.
- Until the first result, `control/stamp` is NaN and LFC stays on its PD
  controller.
- If a write fails, the stamp is held at NaN and LFC keeps its last control.
  Known limit: LFC applies no staleness limit to it.
- A soft-contact OCP does not work with `lfc_chained` yet: the state layout
  differs, and the failure shows only at the switch, with a generic error.

## Build and test

```
nix build .#ros-jazzy-agimus-ros2-control -L
nix build .#ros-humble-agimus-ros2-control -L
```

The build runs the tests after install (pluginlib needs the install prefix).

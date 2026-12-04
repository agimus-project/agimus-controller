# Golden files

Fixtures for the C++ parity tests (design.md, "Golden files"). Each file
records what the Python package `agimus_controller` does for fixed inputs. A
C++ test rebuilds the same problem from the file and compares.

## Regenerate

From the repository root:

```sh
nix develop .#py-judge -c python agimus_controller_cpp/test/golden/generate_golden.py
```

The inputs are fixed numbers (no random generator), and `tomli-w` writes the
keys in a fixed order, so a rerun in the same environment gives byte-identical
files. Check with `git diff --exit-code agimus_controller_cpp/test/golden`
after a rerun. A new pinocchio, crocoddyl, mim_solvers or numpy may change
solver outputs in the last digits; `[meta]` says which versions wrote a file.

The generator never edits the Python package. Where it has to work around a
Python defect to produce a set, the file's `meta.notes` and this README say so.

## Conventions

- Every file starts with `[meta]`: `set`, `python_under_test`,
  `agimus_controller_commit` (last commit touching
  `agimus_controller/agimus_controller`, with ` (dirty)` if it had local
  changes), the versions of pinocchio, crocoddyl, mim_solvers, numpy,
  example-robot-data and Python, `generator`, and `notes`.
- Vectors are arrays of floats. Matrices are arrays of rows. A list of
  matrices (e.g. one gain per tick) is an array of matrices.
- Floats are written with Python's `repr`, which round-trips: read them back
  as `double` and they are bit-identical to Python's values.
- Times on the solver side are `double` seconds (`dt`, `timesteps`,
  `total_time`); time stamps are integer nanoseconds (`*_ns`).
- A state `x` is `[q, v]`; in G9, `[q, v, f]` (the soft-contact state).
- Robot `[robot]` (G3, G4, G5, G6, G8, G9, G10a, G10b): example-robot-data `panda`
  (`example_robot_data_urdf`/`_srdf` are relative to example-robot-data's
  `share/example-robot-data`), no free flyer, `moving_joint_names` = the 7 arm
  joints, the fingers locked at `q0` = 0, armature 0.1 on every arm joint,
  `collision_as_capsule = true`, `self_collision = false` (as the Python
  tests). End-effector frame: `panda_hand_tcp`. G7 uses the collision panda
  instead (see G7).
- `[ocp_params]` (G3, G4, G5, G6, G7, G8, G9, G10a, G10b) holds every field of `OCPParamsBaseCroco`
  as used, including the derived `n_controls`, `timesteps`, `total_time`.
  `max_solve_time` is not set (Python `None`) in any set.

## Files

### `g1_ocp_params.toml`: `OCPParamsBaseCroco`

- `inputs.dt = 0.01`.
- `[[cases]]`, three of them: `factors`/`n_steps` = `[1]/[19]`,
  `[1,2]/[20,10]`, `[1,2,4,8]/[5,5,5,4]`; `horizon_size` = sum of `n_steps`;
  outputs `n_controls`, `timesteps`, `total_time`.
- `timesteps[i] = dt * factor` (one IEEE multiplication) matches C++ exactly.
- `total_time` is Python's built-in `sum`, which since Python 3.12 is a
  compensated (Neumaier) sum for floats: it is NOT the left-to-right sum, and
  it differs from it by 1-2 ulp in all three cases (Python 3.14 here). The C++
  comparison of `total_time` is skipped pending a ruling (T4.1 report).

### `g2_warm_start_reference.toml`: `WarmStartReference.generate`

- Robot: example-robot-data `ur5`, full model (`robex.load("ur5").model`), as
  in `test_warm_start_reference.py`, not panda. `[robot]` gives the URDF
  (`robots/ur_description/urdf/ur5_robot.urdf`), `nq`, `nv`.
- Inputs: `initial_state` (`q`, `v`, `a`) and a 5-point `reference` (`q`, `v`,
  `a`, one row per point).
- Outputs: `x0`, `xs` (5 rows), `us` (4 rows). `xs[0]` is the initial state,
  `xs[i]` the reference point i; `us[0] = rnea(initial q, v, a)`,
  `us[i] = rnea(reference[i])` for 1 ≤ i ≤ 3. `reference[0]` and the
  acceleration of the last point are unused. RNEA ignores the armature.

### `g3_warm_start_shift.toml`: `WarmStartShiftPreviousSolution.generate`

- Mirrors `test_warm_start_shift_previous_reference.py`: `dt = 0.1`,
  `factors = [1, 2]`, `n_steps = [2, 1]` (timesteps 0.1, 0.1, 0.2).
- Inputs: `initial_state` (`q` = -10, `v` = 100, as the test),
  `previous_xs` (4 rows) and `previous_us` (3 rows). The previous solution is
  a crocoddyl rollout from x = 0 of fixed controls through the running models
  of `OCPCrocoGoalReaching` (the test uses random controls). Python's
  previous solution has no gains (`ricatti_gains = []`); size them as zeros in
  C++. The reference is ignored by Python (the test passes `[]`).
- Outputs: `x0`, `xs` (4 rows), `us` (3 rows) after one `generate`.
- A13 (merged upstream, PR #353): the terminal state is always extrapolated
  by one dt with the last control after the shift loop, so
  `outputs.xs[3]` is `previous_xs[3]` advanced by one Euler step with
  `previous_us[2]`. C++ matches on every element.

### `g4_ocp_croco_base.toml`: `test_ocp_croco_base.py` and its pickle

- `[expected]`: `tests/resources/simple_ocp_croco_results.pkl` converted as
  is: `states` (10 rows), `ricatti_gains` (9 matrices 7×14),
  `feed_forward_terms` (9 rows). The Python test compares with
  `assert_array_almost_equal` (decimal 6).
- `[recomputed]`: the same OCP solved in the judge environment, with
  `problem_solved`, `iterations`, `kkt` and `max_abs_diff_to_pkl` (1.6e-11
  when written).
- `[problem]` describes the OCP of the test (`TestOCPCroco`): cost names,
  residual types and weights; target `SE3(I, [1, 1, 1])` on `panda_hand_tcp`;
  state reference = neutral, zero velocity; default quadratic activations.
  Note `running_dt = 0.001`: the test builds
  `IntegratedActionModelEuler(dam)` without a step, so crocoddyl's default is
  used, not `ocp_params.dt`. `terminal_dt = 0`. All running nodes share one
  model object.
- `[inputs]`: `x0`; the warm start is `warm_start_x` repeated
  `n_controls + 1` times and `warm_start_u` repeated `n_controls` times.
  `solver_iters = 100`.

### `g5_ocp_goal_reaching.toml`: `OCPCrocoGoalReaching`

- Mirrors `test_ocp_croco_goal_reaching.py`: `dt = 0.05`, horizon 200,
  `solver_iters = 100`.
- Inputs: `x0` (neutral, zero velocity); warm start `warm_start_x` repeated
  201 times and `warm_start_u` (zeros) repeated 200 times; `reference`: one
  weighted point repeated `n_points = 201` times (`q`, `v`, `tau`, `ee_pose`
  with `translation` and `rotation`, weights `w_q`, `w_v`, `w_tau`, `w_ee`).
- Outputs: `problem_solved`, `iterations`, `qp_iterations`, `kkt`, `xs`
  (201 rows), `us` (200 rows), `K0` (7×14).
- Pending audits: A4 (B12 proposed; the terminal cost takes the frame id of
  the last running node) has no effect here since every point uses the same
  frame. A6 (B14 proposed; state weights sized nq + nv, not ndx) has no
  effect since panda has nq == nv.

### `g6_ocp_goal_reaching_generic.toml`: `OCPCrocoGeneric`, goal reaching

- Same problem and same layout as G5 (the generator shares the inputs, which
  are identical in both files); only the OCP differs: `OCPCrocoGeneric` built
  from `agimus_controller/ocp/ocp_goal_reaching.yaml`. The C++ side builds the
  OCP from `test/resources/ocp/goal_reaching.toml`.

### `g7_ocp_collision_avoidance.toml`: `OCPCrocoGeneric`, demo 08's collision OCP

- OCP: `ocp_collision_avoidance.yaml` in this directory, written for this set
  as the YAML equivalent of `test/resources/ocp/collision_avoidance.toml`
  (demo 08's YAML is not in the repository). Its `ResidualDistanceCollision2`
  constraint (`panda_hand_capsule_0`, `obstacle1_capsule_0`, lower 0.01)
  makes Python use colmpc's `StateMultibody` and colmpc's free forward
  dynamics in both nodes. The C++ side builds it from the TOML file.
- Robot `[robot]`: the collision panda of the C++ tests
  (`panda_with_obstacle()`): example-robot-data's `panda_collision.urdf`
  (`example_robot_data_urdf`) and `environment_urdf`
  (`test/resources/collision_environment.urdf`, relative to
  `agimus_controller_cpp`), otherwise as the panda of the other sets.
  `[meta]` also records the `colmpc` version.
- Parameters: `dt = 0.01`, 20 nodes, `solver_iters = 50`. Warm start: `x0`
  repeated 21 times, zero controls. `x0`: q = `[0, 0.3, 0, -1.5, 0, 1.8,
  0.8]`, zero velocity; the hand starts 2.8 cm above the obstacle.
- Reference: one point repeated `n_points = 21` times: `q` = x0's q,
  `v = tau = 0`, the weights `w_q`, `w_v`, `w_tau`, `w_ee`,
  `w_collision_avoidance` (1; no collision cost uses it), and one end
  effector `panda_hand` at `target_pose` (the start rotation, 20 cm lower),
  which pulls the hand along the obstacle: the constraint is active.
- `[outputs]`: as G5, plus `collision_residuals`: the pair's distance at the
  solution `xs`, one per node (20 running, then the terminal one), computed
  with `pinocchio.computeDistances` (colmpc's data is not exposed to Python;
  the C++ side reads the constraint data after `problem->calc(xs, us)`).
- Script-side fix, collision pair mapping: `RobotModels`' capsule conversion
  calls pinocchio's `removeGeometryObject`, which leaves
  `collisionPairMapping` stale. `existCollisionPair` then reports the
  (hand, obstacle) pair although the model has no pair, and
  `findCollisionPair` returns an index past the end, so `OCPCrocoGeneric`
  asserts. The script rebuilds the mapping right after `RobotModels`
  (`rebuild_collision_pair_mapping`: `removeAllCollisionPairs`, then the same
  pairs added back in order), as the C++ `RobotModels` does. The Python fix
  is proposed upstream (agimus-project/agimus-controller#377). `meta.notes`
  records that the stale mapping was found.

### `g8_ocp_visual_servoing.toml`: `OCPCrocoGeneric`, visual servoing

- OCP: `ocp_visual_servoing.yaml` in this directory, written for this set as
  the YAML equivalent of `test/resources/ocp/visual_servoing.toml` (demo 04's
  YAML is not in the repository); the generator reads that YAML, it builds no
  dataclass itself.
- Parameters: panda, `dt = 0.01`, 20 nodes, `solver_iters = 50`. Warm start:
  `warm_start_x` (the "ready" configuration, zero velocity) repeated 21 times,
  zero controls.
- Reference: 21 points sharing `q`, `v`, `tau` and the weights. Each point
  has one end effector keyed `panda_hand_tcp_vs` (Python's
  `robot_frame + "_vs"`); its pose is `oMf_target`, `inputs.reference.
  object_t_frame[k]` (a half-turn about x, x = 0.2 + 0.002 k, y = 0,
  z = 0.3).
- `inputs.input_transform`: the pair (`universe`, `object`) and its pose wMo
  (z rotation of 0.3 rad, translation `[0.3, -0.1, 0.1]`), set with
  `ocp.input_transforms[key] = wMo`. The cost reference at node k is
  `wMo * oMf_target[k]`.
- `[outputs]`: as G5, plus `reference_node1` (the reference stored in node 1's
  `visual_servoing` cost after the update).
- `[missing_transform]`: with non-zero pose weights and no transform Python
  raises `AssertionError` (`message` is its text); C++ returns
  `Status::kMissingTransform`. With all-zero pose weights no transform is
  needed and the reference is `oMf_target` itself
  (`reference_zero_weights_node1`).

### `g9_ocp_force_feedback.toml`: `OCPCrocoForceFeedbackGeneric`, 3D and 1D soft contact

- OCPs: `ocp_force_feedback_3d.yaml` and `ocp_force_feedback_1d.yaml` in this
  directory, written for this set (demo 07's YAML is not in the repository);
  the C++ side builds `test/resources/ocp/force_feedback_{3d,1d}.toml`.
  Costs `control_reg` and `state_reg` (terminal: `state_reg`) over soft-contact
  dynamics on `panda_hand_tcp`, kp 1000, kv 50, anchored at `oPc = [0.65, 0,
  0.38]` (1.3 cm below the tcp at x0's q). 3D: frames `LOCAL_WORLD_ALIGNED`,
  gravity-torque regularisation (`tau_grav_weight = w_tau[0]`), no force
  bounds. 1D: z axis, default frames (`LOCAL`), force bounds [-12.5, 30] (the lower one binds) in the
  running model. The generator calls `add_modules` so that Python finds the
  soft-contact classes. `[meta]` also records the `force_feedback_mpc` version.
- Parameters: as G7 (`dt = 0.01`, 20 nodes, `solver_iters = 50`). `x0` is
  `[q0, 0, f0]` with G7's q0 and a measured force `f0` (3 or 1 components).
  Warm start: `x0` repeated 21 times, zero controls.
- `[soft_contact_3d]` and `[soft_contact_1d]`, each with `ocp_yaml`,
  `inputs` and `outputs` (as G5). Reference: 21 points sharing `q`, `v`,
  `tau`, their weights, and one force on `panda_hand_tcp` (`force`, the
  linear part; angular 0); `w_force` has one row per point (linear weights;
  angular 0). In 1D the second half of the points has zero weights, so the
  contact is off there.
- The DAMs have no constraints, so Python's per-update copy of the constraint
  bounds (audit A18, #381) does not run. Python sets the armature on the
  soft-contact DAMs without `with_armature` (audit A17, #380); C++ does the
  same.

### `g10a_mpc_goal_reaching.toml`: `MPC.run` closed loop, 20 ticks

- OCP `OCPCrocoGoalReaching`, `dt = 0.01`, `factors = [1]`, `n_steps = [20]`,
  `solver_iters = 10`; warm start `WarmStartShiftPreviousSolution`;
  `TrajectoryBuffer`.
- `inputs.reference`: `n_points = 40` = `n_ticks + n_controls`, all in the
  buffer before start-up. Every point has `q` = the "ready" configuration,
  `v = a = tau = 0`, the same weights (`w_q`, `w_v`, `w_tau`, `w_ee`) and
  `ee_rotation`; `ee_translation` has one row per point (the target moves
  5 mm along y per point). Point k has `id = k` and `time_ns = k * dt_ns`.
- `inputs.initial_state`: `q`, `v` (0), `a` (0), `time_ns` (0).
- `[startup]` (setup, before tick 0), as the ROS node's
  `setup_mpc_initial_guess`: set the references of the first horizon,
  `WarmStartReference.generate` from the initial state, `OCPBaseCroco.solve`
  with `use_iteration_limits_and_timeout=False` (up to 1000 iterations),
  `WarmStartShiftPreviousSolution.update_previous_solution`. No `clear_past`,
  so tick 0 uses the same horizon. Stored: `problem_solved`, `iterations`,
  `kkt`, `xs`, `us`.
- `[ticks]`, one entry per tick in each array:
  - `time_ns`, `q`, `v`: the state given to `MPC.run`;
  - `reference_id`, `problem_solved`, `nb_iter`, `kkt`: from the debug data;
  - `u0` = `us[0]`, `K0` = `K[0]`, `x1` = `xs[1]` of the solution;
  - `q_next`, `v_next`: the state after the step, which is the next tick's
    `q`, `v`.
- How the state advances: `MPC.integrate(state, u0)`, i.e. one
  `calc` of `ocp.problem.runningModels[0]` (Euler, step `timesteps[0] = dt`)
  at `[q, v]` with control `u0` (the feedback term is zero, since the state
  is the solve's x0). This is what `Mpc::integrate` ports.
- Pending audits and behaviour changes:
  - B1: Python adds `int(dt * 1e-9) = 0` to `time_ns`, so `ticks.time_ns`
    stays 0; C++ adds 10 ms per tick. Time does not affect the outputs
    (`MPC.run` ignores `current_time_ns`, audit A3).
  - B2 is not reached: the buffer always holds at least `n_controls + 1`
    points, and with `factors = [1]` Python's size check agrees with
    `horizon`. No B1/B2 fix is applied in the script.
  - A12 does not apply: `timesteps[0] == dt` (the shift warm start asserts
    it). A13 (terminal state always extrapolated by one dt) applies to the
    shift warm start inside the loop.
  - A14 (merged upstream, PR #336): `RobotModels.armature` is placed at each
    moving joint's velocity indices; for panda (arm joints in model order,
    all 0.1) the values do not change.
- Script-side fix, aliasing: `OCPBaseCroco.integrate` returns
  `runningDatas[0].xnext`, a view into crocoddyl's data, and `MPC.integrate`
  stores slices of it as the state's `q` and `v`. The next solve overwrites
  that data, which would change the state before the following
  `MPC.integrate`. The script copies `q` and `v` right after
  `MPC.integrate`. Without the copy, the closed loop would integrate from
  the solver's last node-0 prediction instead of the state given to `run`.

### `g10b_mpc_goal_reaching_generic.toml`: the G10a loop on `OCPCrocoGeneric`

- Identical to G10a (parameters, reference, initial state, start-up, ticks,
  notes, same script path `closed_loop`) except that the OCP is
  `OCPCrocoGeneric` built from `agimus_controller/ocp/ocp_goal_reaching.yaml`.
  The C++ side builds it from `test/resources/ocp/goal_reaching.toml`.

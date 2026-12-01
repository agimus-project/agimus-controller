# YAML to TOML conversion rules for OCP files

Input spec for a future YAML to TOML translator. The six files here were
converted by hand with these rules:

| TOML file | Source |
|---|---|
| `goal_reaching.toml` | `PY/ocp/ocp_goal_reaching.yaml` |
| `panda_pick_and_place.toml` | `agimus_controller_examples/.../panda_pick_and_place/config/ocp_definition_file.yaml` |
| `collision_avoidance.toml` | demo 08 `ocp_definition_file.yaml` (agimus-demos `main`, `5586a0e`), only as quoted in `ocp_files.md`; the file is not in this repository |
| `visual_servoing.toml` | none: demo 04's YAML is not in this repository, so it is built from the visual-servoing description in `ocp_files.md` and `ResidualModelVisualServoing` |
| `force_feedback_3d.toml`, `force_feedback_1d.toml` | `test/golden/ocp_force_feedback_{3d,1d}.yaml`, written for golden set G9 (demo 07's YAML is not in this repository); section 11 |

`PY/ocp/ocp_traj_tracking_collision_avoidance.yaml` (collision cost with
`ActivationModelQuadExp`, `ResidualDistanceCollision`, constraint) was not
asked for and has no TOML file; its constructs are covered by the rules below
(sections 4, 5, 6 and 9) but they are untested by a file.

Python's interpreter is `PY/ocp/ocp_croco_generic.py` (`create_croco_dataclasses`:
`class` selects a dataclass, `class` is then removed and the other keys become
constructor arguments; unknown keys are a `TypeError`). Line references below
are to that file.

Terms: `[agimus]` is the application table (`ocp_files.md`); "node" is
`running` or `terminal`.

## 1. File skeleton

| YAML | TOML | Decision |
|---|---|---|
| (none) | `format = 1`, first line | Required by crocoddyl-toml. |
| `running_model:` / `terminal_model:` (top-level keys) | `[models.running]`, `[models.terminal]` and `[agimus] running_model = "running"`, `terminal_model = "terminal"` | The names `running` and `terminal` are a convention; `[agimus]` points to them. The translator always uses these names. `[problem]` is never written: the horizon comes from `OcpParams` (Python: `OcpParams.timesteps`). |
| `class: IntegratedActionModelEuler` | `integrator = {type = "euler"}` | Python only knows this integrator. |
| `step_time:` (IntegratedActionModelAbstract) | dropped | Python overwrites it: `running_model.dt = dt` (per node, from `timesteps`) and `terminal_model.dt = 0.0` (lines 812-825). TOML has no per-model dt. A non-default `step_time` has no effect in Python either; the translator warns. |
| `with_cost_residual:` (default true) | `with_cost_residual` key of the `euler` integrator (default true) | Written only if the YAML has it. |
| `differential: class: DifferentialActionModelFreeFwdDynamics` | `dynamics = {type = "free_fwd"}`; `{type = "colmpc_free_fwd"}` when the model needs colmpc (section 5) | Python picks colmpc's class implicitly per model (`needs_colmpc_freefwd_dynamics`, lines 689-698); TOML says it. |
| (implicit) `crocoddyl.ActuationModelFull(state)` (`PY/ocp_base_croco.py:42`) | `actuation = {type = "full"}` in every model | The YAML has no actuation key; Python always uses full actuation. The files follow crocoddyl_toml.md's example and write it in each model. If T7.2 decides to give the actuation through `BuildContext` instead, the key must be dropped from every file (both set is a `BuildError`). **Open point, see "Proposed doc changes".** |
| `armature` | not in the file | Applied by the builder from `RobotModels::armature()` on every differential model, as Python (lines 816, 824). |
| `costs:` list of items | `[models.<node>.costs.<name>]` tables | The list order is dropped. crocoddyl's `CostModelSum` stores costs in a name-ordered map in both languages, so the numerical order (and the summation order) is the same. Two items with the same `name` in one list cannot be written in TOML; Python would fail in `addCost` too (translator: error). |
| `constraints:` list | `[models.<node>.constraints.<name>]` tables | Same. If a model has no constraints the `constraints` table is simply absent (Python: empty list, no `ConstraintModelManager`). |
| YAML comments | kept as TOML comments by hand; the translator does not need to keep them | |
| YAML scalars | TOML numbers | See section 8 for `inf` and `1e-4`. |

## 2. Cost item

YAML (`CostModelSumItem`, lines 578-600):

```yaml
- name: goal_tracking
  update: true            # default false
  publish_residual: true  # default false
  weight: 1.0             # default 1.0
  active: true            # default true
  cost:
    class: CostModelResidual
    activation: {class: ActivationModelWeightedQuad, weights: 1.0}   # optional
    residual: {class: ResidualModelFramePlacement, id: 0}
```

TOML:

```toml
[models.running.costs.goal_tracking]
weight = 1.0
active = true
residual = {type = "frame_placement", frame = "universe"}
activation = {type = "weighted_quad", weights = 1.0}
```

| YAML key | TOML | Decision |
|---|---|---|
| `name` | the table key | |
| `weight` (1.0) | `weight` (1.0, minimum 0) | Same default. A negative weight in YAML would be rejected by TOML (schema `minimum: 0`); translator: error. |
| `active` (true) | `active` (true) | Same. This is also how `active: false` costs (switched on later by the weights) are written. Write the key only when the YAML has it. |
| `cost.class: CostModelResidual` | nothing | The only cost class. The `cost:` level disappears: `residual` and `activation` move up into the item. |
| `cost.residual` | `residual = {type = ...}` | Sections 3 and 5 to 7. |
| `cost.activation` | `activation = {type = ...}` | Section 4. Absent: `quad`, same as Python (`CostModelResidual(state, residual)`). |
| `update: true` | name added to `[agimus.<node>].update`, or `update_frame_from_trajectory`, or `collision_weight_from_trajectory`, or `visual_servoing` | Section 9. `update: false` (default): not listed anywhere. |
| `publish_residual: true` | name added to `[agimus.running].publish_residuals` | `running` only. Python only reads it from `running_model` (`init_debug_data_attributes`, lines 828-841), so a `publish_residual: true` in the `terminal_model` is ignored by Python and must be dropped (with a warning) by the translator: `[agimus.terminal]` has no such key. |
| Python rule: `update: true` requires an activation with an `update` method unless the residual is a collision residual (`CostModelSumItem.__post_init__`, lines 588-597) | A cost listed under `update` must be `weighted_quad` | Both sides reject the same files (agimus: setup error, `ocp_files.md`). A collision cost is the exception in both: its weight, not its activation, follows the trajectory (section 9). |

## 3. Residuals (built-in)

All `id`/`frame_id` become `frame` (a frame name). The `type` names are
the snake_case of the class name without `ResidualModel`.

| YAML class (`id`/`frame_id`, other keys) | TOML residual | Notes |
|---|---|---|
| `ResidualModelState`, `xref` (default neutral/zero velocity) | `{type = "state"}`, `xref` | `xref` copied as a vector (size nx, checked at build). |
| `ResidualModelControl`, `uref` (zero) | `{type = "control"}`, `uref` | Same. |
| `ResidualModelControlGrav` | `{type = "control_grav"}` | |
| `ResidualModelFramePlacement`, `id`, `pref` | `{type = "frame_placement", frame, pose}` | `id` int: see "Frame ids" below. `pref` is an XYZQUAT 7-vector `[x, y, z, qx, qy, qz, qw]` (`pinocchio.XYZQUATToSE3`): `pose = {translation = pref[0:3], quaternion = pref[3:7]}` (both use x, y, z, w). Absent: no `pose` (identity). |
| `ResidualModelFramePlacementStatic`, `frame_id`, `pref` | same TOML residual | Differs only in how it is updated, see section 9. |
| `ResidualModelFrameTranslation`, `id`, `pref` | `{type = "frame_translation", frame, translation}` | Python reads `pref[:3]` of the same 7-vector convention (the first three numbers are the translation); `translation = pref[0:3]`. |
| `ResidualModelFrameRotation`, `id`, `pref` | `{type = "frame_rotation", frame, quaternion}` | Python reads `Quaternion(pref[3:])`: `quaternion = pref[3:7]` (x, y, z, w). A `pref` shorter than 7 values makes Python fail; so does the translator. |
| `ResidualModelFrameVelocity`, `id`, `pref`, `reference_frame` | `{type = "frame_velocity", frame, twist, reference_frame}` | `pref` is a 6-vector `[vx, vy, vz, wx, wy, wz]` (`pinocchio.Motion(pref)`): `twist = pref`. `reference_frame` `"WORLD"` (default) / `"LOCAL"` / `"LOCAL_WORLD_ALIGNED"` becomes lowercase `"world"` / `"local"` / `"local_world_aligned"`. |
| `...Static` variants of translation, rotation, velocity | same TOML residuals as the non-Static | Same remark as for placement. |

**Frame ids.** Python accepts an integer `id` (a frame index) or a name
(`get_frame_id`, line 70). TOML only has names. The only integer used in
the repository is `id: 0`, which is frame `"universe"` in every pinocchio
model; the translator maps `0` to `"universe"`. Any other integer needs the
pinocchio model (`model.frames[id].name`), which the translator does not
have: it fails and asks for a name. A Python name goes through unchanged.

**What `id: 0` means.** In a non-Static residual with `update: true`, `id`
is only a placeholder until the first update: `update` overwrites the
residual's frame with the trajectory point's end effector (section 9). The
TOML keeps a valid frame (`universe`) because `frame` is required, and
`update_frame_from_trajectory` replaces it, exactly as the Python update does.

## 4. Activations

| YAML | TOML | Notes |
|---|---|---|
| `ActivationModelWeightedQuad`, `weights` scalar | `{type = "weighted_quad", weights = <scalar>}` | Scalar broadcast to nr on both sides. |
| same, `weights` list | `weights = [..]` | Size nr, checked at build (Python: `assert weights.size == residual.nr`). |
| same, `weights` absent (Python: `None`, ones of size nr) | `weights = 1.0` | **TOML requires `weights`** (schema `required`), so the translator writes `weights = 1.0`. An `ActivationModelWeightedQuad` without `weights` is equivalent. |
| no activation | omit `activation` (default `quad`) | Python: plain `CostModelResidual(state, residual)`. Not allowed with `update: true`. |
| `ActivationModelExp`, `alpha` (1.0), `exponent` (1 or 2, else assert) | `exponent = 1`: `{type = "colmpc_exp", alpha}`; `exponent = 2`: `{type = "colmpc_quad_exp", alpha}` | Types registered by agimus (`ocp_files.md`), needs `AGIMUS_CONTROLLER_WITH_COLMPC`. `alpha` is the only key; default 1.0. |
| `ActivationModelQuadExp`, `alpha` | `{type = "colmpc_quad_exp", alpha}` | The backward-compatible alias; same type as `exponent: 2`. Its `exponent` must be 2 (assert). |

## 5. Collision residuals (colmpc)

| YAML | TOML |
|---|---|
| `ResidualDistanceCollision`, `collision_pair: [a, b]` | `{type = "colmpc_distance_collision", geometry_1 = "a", geometry_2 = "b"}` with `dynamics = {type = "free_fwd"}` |
| `ResidualDistanceCollision2`, `collision_pair: [a, b]` | `{type = "colmpc_distance_collision2", geometry_1 = "a", geometry_2 = "b"}` and, in that model, `dynamics = {type = "colmpc_free_fwd"}` |

Decisions:

- `collision_pair` (two geometry names) becomes `geometry_1`, `geometry_2`.
  There is no pair id in TOML: the residual's build adds the pair to the
  geometry model if it is missing and uses its index, as
  `_collision_pair_id` (lines 505-522) does. Order is kept (pinocchio's
  `CollisionPair` normalises it anyway).
- Python decides the dynamics class implicitly (`needs_colmpc_freefwd_dynamics`
  is true when a cost or constraint of the model has a `ResidualDistanceCollision2`).
  TOML makes it explicit, per model: every model (running or terminal) that
  contains a `colmpc_distance_collision2` residual, in a cost or a constraint,
  gets `colmpc_free_fwd`; the others keep `free_fwd`. The state is colmpc's if
  either template uses `colmpc_free_fwd` (as Python's `needs_colmpc_state`).
  Building `colmpc_distance_collision2` under other dynamics is a
  `BuildError`, so the translator must get this right.
- Geometry names are whatever the robot's collision model contains. They are
  robot-specific: demo 08 uses `fer_hand_sc_capsule_0` and `obstacle_capsule_0`;
  `collision_avoidance.toml` (panda test robot) uses `panda_hand_capsule_0` and
  `obstacle1_capsule_0`. See "Open points".

## 6. Constraints

YAML:

```yaml
constraints:
- name: collision
  active: true            # ConstraintListItem, default true
  constraint:
    class: ConstraintModelResidual
    lower: 0.01           # default -inf; scalar or vector
    upper: inf            # default inf
    active_on_terminal_node: true   # default true
    residual: {...}
```

TOML:

```toml
[models.running.constraints.collision]
type = "residual"
residual = {type = "colmpc_distance_collision2", geometry_1 = "...", geometry_2 = "..."}
lower = 0.01
upper = inf
```

| YAML | TOML | Notes |
|---|---|---|
| `name` | table key | |
| `active` (item, true) | `active` (true) | |
| `constraint.class: ConstraintModelResidual` | `type = "residual"` (the default; the files write it explicitly) | The `constraint:` level disappears. |
| `lower` / `upper` (default -inf / inf; scalar or vector) | `lower` / `upper` (default -inf / inf; scalar or vector, size nr) | Same broadcast. A YAML `inf` string becomes the TOML `inf` (section 8). |
| `active_on_terminal_node` (true) | `terminal` (true) | Renamed. Same crocoddyl constructor argument; the value is copied unchanged. |
| `ConstraintModelControlLimit` | `type = "control_limit"` | No other key. **Difference**: Python builds it with `active_on_terminal_node` true (inherited default); crocoddyl-toml does not apply `control_limit` on the terminal node (ruling of 2026-11-28, crocoddyl_toml.md, API). No file here uses it. A control limit written in a `terminal_model` is dropped by the builder, not by the translator. |
| Constraint residual `update` | n/a | Python never updates constraints ("we do not need to add support", lines 737-738), so TOML has nothing for them. |

Constraints in the terminal model are written as in Python: the terminal
template has its own `constraints` table (demo 08 has the collision constraint
in both).

## 7. Visual servoing

YAML (`ResidualModelVisualServoing`, lines 437-503):

```yaml
- name: visual_servoing
  update: true
  weight: 1.0
  cost:
    class: CostModelResidual
    activation: {class: ActivationModelWeightedQuad, weights: 1.0}
    residual:
      class: ResidualModelVisualServoing
      world_frame: universe
      object_frame: object
      robot_frame: panda_hand_tcp
```

TOML:

```toml
[agimus.running]
visual_servoing = [
  {cost = "visual_servoing", world_frame = "universe", object_frame = "object"},
]

[models.running.costs.visual_servoing]
weight = 1.0
residual = {type = "frame_placement", frame = "panda_hand_tcp"}
activation = {type = "weighted_quad", weights = 1.0}
```

Decisions:

- The Python residual builds `crocoddyl.ResidualModelFramePlacement(state,
  robot_frame, identity)`; the TOML residual is therefore a `frame_placement`
  with `frame = robot_frame` and no `pose` (identity). `robot_frame`
  disappears from the residual and lives in `frame`.
- `world_frame` and `object_frame` have no place in a crocoddyl residual: they
  go to `[agimus.<node>].visual_servoing`, one `{cost, world_frame,
  object_frame}` entry per visual-servoing cost, in both nodes where the YAML
  has the cost. `object_frame` is only a key of the transform input, not a
  frame of the robot model. The world frame must still have parent joint 0 and
  an identity placement (Python asserts it at build, lines 479-487; agimus
  checks it at setup).
- The update key is `<robot_frame>_vs` in the trajectory's end effectors
  (Python `self.input_key`, line 490); agimus derives it, nothing to write.
- `update: true` of the YAML is implied by the `visual_servoing` entry. A
  visual-servoing cost must be `weighted_quad` (it follows the weights).
- A visual-servoing cost with `update: false` is a degenerate case: Python
  still declares the transform input (`data.transforms.setdefault`) and
  asserts the world frame, but never updates the cost. TOML cannot say
  "declare but do not update". The translator writes it as a plain
  `frame_placement` cost (not listed anywhere) and warns that the transform
  input is no longer declared.

## 8. Value syntax

- PyYAML's `safe_load` (YAML 1.1) reads `1e-4` as a **string** (a float needs a
  dot and a signed exponent), which is why Python calls `float(self.alpha)`
  (line 131). TOML reads `1e-4` as a float. The translator must convert with
  `float()` any scalar that is a string and parses as a number.
- Infinity: YAML `inf` is a string and `.inf` a float; both become TOML `inf`
  (`-inf`, `-.inf` likewise). `nan` is rejected by crocoddyl-toml.
- A YAML number without a dot (`1`) is an int; TOML accepts integers where a
  number is expected (not the other way round: `count`-like keys).
- Vectors: YAML lists become TOML arrays. Poses: section 3.

## 9. `update` and the `[agimus]` table

Python's `update: true` on a cost item makes `DifferentialActionModelFreeFwdDynamics.update` call the
residual's `update`, whose effect depends on the **residual class** (lines
85-435). TOML expresses the same by listing the cost under one of the
`[agimus.<node>]` arrays. The translator decides the array from the residual
class of each cost with `update: true`:

| Python residual class | `update: true` becomes | What the update does |
|---|---|---|
| `ResidualModelState`, `ResidualModelControl` | `update = [..]` | reference := state / effort of the point; weights := `w_robot_state` / `w_robot_effort` |
| `ResidualModelControlGrav` | `update = [..]` | weights only (no reference) |
| `ResidualModelFramePlacementStatic`, `...TranslationStatic`, `...RotationStatic`, `...VelocityStatic` | `update = [..]` | fixed frame `frame_id`: the reference is looked up by that name in the point's `end_effector_poses` (velocities: `end_effector_velocities`) |
| `ResidualModelFramePlacement`, `...Translation`, `...Rotation`, `...Velocity` (non-Static, `id`) | `update_frame_from_trajectory = [..]` | the frame is the point's single end effector (exactly one required, else assert); the residual's `id` is overwritten |
| `ResidualModelVisualServoing` | `visual_servoing = [{cost, world_frame, object_frame}]` | section 7 |
| `ResidualDistanceCollision`, `ResidualDistanceCollision2` | `collision_weight_from_trajectory = [..]` | the scalar cost weight := `w_collision_avoidance` |

Decisions:

- **Static vs non-Static is the whole difference** between `update` and
  `update_frame_from_trajectory`. The TOML residual type is the same
  (`frame_placement`...). The `frame` of a Static cost is its fixed frame
  (`frame_id`); the `frame` of a non-Static cost is only a placeholder when it
  is listed under `update_frame_from_trajectory` (the translator keeps `id`,
  `0` becoming `universe`). For a non-Static cost with `update: false` the
  frame is real and fixed, and the cost is not listed.
- `update_frame_from_trajectory` and `visual_servoing` imply `update` in
  agimus; the translator lists a cost only in the single array of its row,
  never in `update` as well.
- The collision weight rule is independent of the activation: a collision
  cost with `update: true` takes `w_collision_avoidance` whatever its
  activation (Python bypasses the activation update, lines 728-733). Without
  `update: true` the weight stays the YAML `weight` (as in
  `ocp_traj_tracking_collision_avoidance.yaml`, where `distance` has
  `update: false`). **Python's rule keys on the residual class, TOML on the
  list**, so the three collision cases map one to one.
- A residual class with `update: true` and no row above does not exist in
  Python (other classes have no `update`; Python would raise).
- `[agimus.<node>]` is written only if it has at least one key; an empty
  table is omitted. `[agimus]` always has `running_model` and
  `terminal_model`.
- `rolling_buffer` = Python's constructor argument `expect_rolling_buffer`
  (not in the YAML): the translator does not write it; the default is false.
  The files here do not set it.
- Debug references. Python builds the published references list from the
  running costs with `update: true`, excluding collision costs and
  `ResidualModelControlGrav`, **in YAML list order** (`init_debug_data_attributes`,
  lines 828-840); `publish_residual` costs go to the residuals list in YAML
  list order. TOML costs have no order, so the order of the debug references
  is not given by the file; see "Proposed doc changes". `publish_residuals`
  keeps the YAML list order (it is an array).

## 10. Per-file summary

All files: `format = 1`; each model has `dynamics`, `integrator = euler` (force_feedback_*: `soft_contact_euler`),
`actuation = full`; every activation is `weighted_quad` with scalar weights 1.0.

| File | Running (dt from `OcpParams`) | Terminal (dt 0) | `[agimus]` |
|---|---|---|---|
| `goal_reaching.toml` | `control_reg` (control), `state_reg` (state), `goal_tracking` (frame_placement `universe`), all weight 1.0 | `state_reg`, `goal_tracking`, weight 1.0 | running `update = [control_reg, state_reg]`, `update_frame_from_trajectory = [goal_tracking]`; terminal `update = [state_reg]`, `update_frame_from_trajectory = [goal_tracking]` |
| `panda_pick_and_place.toml` | `control_reg` (control, `active = true`), `state_reg` | `state_reg` with weight **0.0** | running `update = [control_reg, state_reg]`; terminal `update = [state_reg]` |
| `collision_avoidance.toml` | `control_reg` (control_grav), `state_reg`, `target_pose_tracking` (frame_translation `panda_hand`), `target_rotation_tracking` (frame_rotation `panda_hand`); constraint `collision` (colmpc_distance_collision2, lower 0.01, upper inf); dynamics `colmpc_free_fwd` | same without `control_reg`; `state_reg` weight 0.0; same constraint; `colmpc_free_fwd` | all four costs in `update` (Static frames are fixed) |
| `visual_servoing.toml` | `control_reg`, `state_reg`, `visual_servoing` (frame_placement `panda_hand_tcp`) | `state_reg`, `visual_servoing` | `update = [control_reg, state_reg]`, `visual_servoing = [{visual_servoing, universe, object}]` in both nodes |
| `force_feedback_3d.toml`, `force_feedback_1d.toml` | `control_reg`, `state_reg`; dynamics `soft_contact_3d` / `soft_contact_1d` (z), integrator `soft_contact_euler` (1D: force bounds) | `state_reg`; same dynamics, `soft_contact_euler` without bounds | running `update = [control_reg, state_reg]`; terminal `update = [state_reg]` |

## 11. Soft contact (force feedback)

Python's interpreter is `PY/ocp/ocp_croco_generic_force_feedback.py`, used by
`OCPCrocoForceFeedbackGeneric`; its classes are found only after
`add_modules(get_globals())`.

| YAML | TOML | Decision |
|---|---|---|
| `class: IAMSoftContactAugmented` | `integrator = {type = "soft_contact_euler"}` | `force_lb`, `force_ub` and `with_cost_residual` keep their names. |
| `class: DAMSoftContactAugmentedFwdDynamics`, `enabled_directions` all true | `dynamics = {type = "soft_contact_3d", ...}` | `frame_id` becomes `frame`; `Kp`, `Kv` become `kp`, `kv` (3 numbers); `oPc` and `with_gravity_torque_reg` are kept. |
| same, one enabled direction | `dynamics = {type = "soft_contact_1d", ..., axis = "x"/"y"/"z"}` | `kp`, `kv` are numbers (the YAML has one-element lists). |
| `ref`, `cost_ref`: `WORLD`, `LOCAL`, `LOCAL_WORLD_ALIGNED` | `ref`, `cost_ref`: `"world"`, `"local"`, `"local_world_aligned"` | Default `LOCAL` in both. |
| (implicit) `crocoddyl.StateMultibody` and full actuation | `actuation = {type = "full"}` | As section 1. |

## Open points

1. **Actuation key.** The files write `actuation = {type = "full"}` in every
   model (crocoddyl_toml.md example). If `build_models_from_toml` provides
   the actuation through `BuildContext`, delete the key from the four files
   and the translator's rule (`BuildError` if both are set).
2. **Geometry names** in `collision_avoidance.toml` (checked):
   `panda_hand_capsule_0` follows from `collision_as_capsule` naming
   (`<base>_capsule_<i>`, base of `panda_hand_0`) on example-robot-data's
   `panda_collision.urdf`, and `obstacle1_capsule_0` from
   `CPP/test/resources/collision_environment.urdf`, written for these names
   (after `agimus_controller/tests/resources/environment.xacro`).
   `test_ocp_collision_avoidance.cpp` builds and solves the file on that
   robot and environment, and golden set G7 compares it with Python. Demo
   08's real names are `fer_hand_sc_capsule_0`, `obstacle_capsule_0`, frame
   `fer_hand`.
3. **demo 08 and demo 04 YAML** are not in this repository: demo 08 is
   rebuilt from the quote in `ocp_files.md`, demo 04 only from the
   description. Weights of `visual_servoing.toml` (all 1.0) are therefore
   placeholders.
4. `universe` as the world frame of visual servoing is valid for any model
   (parent joint 0, identity placement); real demos use a dedicated frame.

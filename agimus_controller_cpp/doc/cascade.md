# Cascaded MPC: a short-horizon MPC in place of LFC

Status: design, for the user's ruling C5 below. Nothing is built
yet. Settled (user, 2026-12-07): C1 and C4 (one controller), C2 (try the
outer's cost-to-go as the terminal), C3 (failure policy).

## Layers

1. **Global planner**: sends `MpcInput` points, unchanged.
2. **One controller, two MPCs**, both built from the same TOML OCP file:
   - **Outer MPC** on the controller's solver thread, as today, with a
     horizon of 1 to 2 s.
   - **Inner MPC** in `update`, every cycle, on the controller manager's
     thread. It has the outer's dynamics, costs and constraints, but only 2
     or 3 nodes with `dt` equal to the controller manager's period. It
     starts from the measured state, uses the outer's latest solution, and
     writes its first control to the effort command interfaces. Its role is
     to re-solve the constraints in real time, so the state is projected
     back onto the feasible set between two outer solves.
3. **Robot**: torques, with no LFC in between.

User decisions (2026-12-07):

- One controller: the outer MPC on the solver thread, the inner MPC in
  `update`, sharing memory (replaces the two-controller proposal).

- The inner has the outer's cost, dynamics and constraints.
- The solver is crocoddyl + CSQP.
- Scope: torque limits, joint position and velocity limits, free flyer and
  contacts, soft contact. In practice, whatever the shared OCP supports.
  Rigid contacts are not in the OCP builders yet; adding them is a task for
  both layers.
- The outer hands down as much data as possible.

## Hand-off from the outer to the inner

The controller already hands the solver thread's result to `update` through a
lock-free `TripleBuffer`. In this mode the slot carries an `OuterSolution`
instead of the `Control`:

- the time stamp of the outer's x0 and each node's time;
- the predicted states `xs` and controls `us`;
- the Riccati gains `K`;
- the value function `Vx`, `Vxx`, from CSQP's backward pass (`SolverCSQP`
  derives from `SolverDDP`);
- the weighted reference points the outer used at each node.

There is no serialization, no ROS type and no registry. The slot is
preallocated at configure: about 260 KB for 1 s at 10 ms on the panda, three
slots. The outer writes one copy per solve; `update` takes the latest.

The two MPCs are built separately from the same file and parameters (only
`dt` and the horizon differ). Crocoddyl's models hold the cost references, and
the two solve at the same time on different threads, so they cannot share
models or datas.

## The inner OCP at time t

- **Nodes** at `t + k dt_inner`, for k = 0..N with N = 2 or 3.
- **Running costs and constraints**: the OCP file's, with the outer's
  reference points at those times.
- **Terminal (C2, user: try it):** the outer's cost-to-go at `t + N dt_inner`:
  `0.5 dx' Vxx dx + Vx' dx`, where `dx = x ⊖ x̄` and `x̄` is the outer's
  predicted state at that time. The constraints apply there too.
  - This is the Bellman truncation of the outer problem. With equal periods
    and an unconstrained linear-quadratic OCP, the inner's solution equals the
    outer's first N nodes, which gives the main consistency test.
  - It needs one new crocoddyl cost: a full-matrix quadratic on the state
    difference. It goes in `agimus_controller_cpp` and is registered as a
    crocoddyl-toml type.
  - The alternative is the file's terminal costs with `x̄` as their
    reference. It is cheaper, but it is not the outer's cost-to-go.
- **Warm start**: the outer's `xs`, `us` at the inner's node times on the
  first cycle, then the inner's shifted previous solution.
- **x0**: the measured state, read with the code the outer already uses
  (`StateReader` for joints, free flyer and the filter; `ForceSensor`).
- **Solve**: one SQP iteration (real-time iteration), a cap on the QP
  iterations, and `max_solve_time` well below the period.
- **Output**: the first control goes to the effort interfaces of the
  actuated joints.

## Failure policy (C3, user ruling 2026-12-07)

- **No outer solution yet:** gravity compensation plus a PD hold on the
  measured configuration, as LFC's start-up.
- **Inner solve fails or runs over budget:** the outer's Riccati law from the
  hand-off, `u = ū(t) + K(t) (x̄(t) ⊖ x)`, which is LFC's control without a
  topic. The failure is counted.
- **Outer stale beyond its horizon:** gravity compensation plus a PD hold
  that brings the velocity down to zero.

## Real time

The crocoddyl solve allocates (ruling of 2026-11-27). In the RT thread that is
a known violation: it is counted and listed in rt_safety.md. The rest of
`update` stays allocation-free under `CHECK_RT_SAFE`.

First timings (bench_mpc `--nodes 3 --dt 0.001`):

- Conditions: laptop i7-11850H, pinned with `taskset`, no performance
  governor and no real-time priority, so rough. Debug data on, 25 QP
  iterations.
- Columns: µs for the whole `Mpc::run`. "SQP iterations" is the maximum
  allowed; in the visual-servoing 3-iteration run the solver averaged 1.16.

| OCP | SQP iterations | median | p99 | max |
|---|---|---|---|---|
| goal_reaching (TOML) | 1 | 121 | 261 | 546 |
| goal_reaching (TOML) | 3 | 339 | 666 | 1001 |
| visual_servoing | 1 | 122 | 250 | 527 |
| visual_servoing | 3 | 228 | 524 | 716 |
| force_feedback 3D | 1 | 198 | 441 | 681 |
| force_feedback 3D | 3 | 364 | 719 | 914 |
| collision (demo 08) | 1 | CSQP `step_error` from the x0 of `ocp_collision_avoidance.toml` | | |

For scale, the outer (20 nodes at 10 ms, up to 10 SQP iterations) has a
median of 2062 µs.

- **At 1 kHz:** one iteration fits with margin at the median, but the tail
  (p99 to max) eats half the period or more. Real-time priority, the
  governor and pinning should cut it (T10 session).
- **Collision:** the collision OCP fails at 3 × 1 ms from the start of
  `ocp_collision_avoidance.toml`. This must be understood first: an infeasible
  re-projection in 3 ms is exactly the case this layer exists for (C5).

## The collision failure, diagnosed (2026-12-07)

The `step_error` is not an infeasible constraint. It is a 3-node, 1 ms MPC
that drives itself unstable:

- In bench_mpc the MPC runs closed loop on its own model, integrating its
  first control each tick.
- With the TOML's terminal costs (the terminal `state_reg` weight is 0 in
  `collision_avoidance.toml`), the joint velocity norm grows from 5 to
  100-400 rad/s over the first 1.3 s. Then it diverges (10^6, 10^9, 10^15,
  10^27 rad/s) and CSQP's trial step gives a NaN cost.
- The QP often hits its 200-iteration cap on the way.
- Without the collision constraint it stays bounded but is aggressive:

| OCP | 3 nodes at 1 ms | 3 nodes at 10 ms | 20 nodes at 10 ms |
|---|---|---|---|
| goal_reaching (TOML) | 6.4 | 1.24 | 1.22 |
| visual_servoing | 1.08 | 0.26 | — |

  The values are the velocity norm in rad/s after 1.5 s.
- 2 ms, 5 ms and 10 ms steps, and 10 or 20 nodes at 1 ms, all run.

So the inner OCP built from the TOML alone is not a valid controller: a few
milliseconds of horizon do not see the cost of the velocity they build up.
This is what C2 decides. The outer's cost-to-go (`Vxx`, `Vx`) as the
terminal cost puts the rest of the horizon into those 3 nodes. The file's
terminal costs do not.

## Packaging (settled)

- One controller: the existing `AgimusController` with a new output mode,
  `output: torque` (beside today's topic and `lfc_chained` modes). It claims
  the effort command interfaces of the actuated joints.
- In this mode it publishes no `Control`. LFC stays usable with the other two
  modes.
- The inner solve runs on the controller manager's thread and delays the
  other controllers of the same manager by its duration. On Jazzy,
  `is_async: true` moves `update` to its own thread at the manager's rate;
  Humble has no async controllers.

## Tasks (one stack branch each, after part 21)

Done: task 1 (part 22, with `bench_mpc --nodes --dt --iters`) and task 2
(part 23). Part 24 is `RtResidualModelState` (rt_safety.md).

- **Task 1 finding:** `Vx` equals the optimal cost's gradient in x0. `Vxx`
  is crocoddyl's Gauss-Newton Hessian. It is close on velocities, but on
  positions it is far stiffer when the tracking residuals are large (3.9
  against a finite-difference 0.23 on the panda). As a terminal it holds the
  inner MPC closer to the outer's predicted positions than the true
  cost-to-go would.
- **Task 2:** the cost cannot carry a soft-contact OCP's `Vxx`. That state is
  augmented with the force, so a follow-up is needed.

1. **Value function.** `OcpResults` gains `Vx`, `Vxx` per node, copied from
   the solver when `output: torque`. Test: they match a finite-difference
   cost-to-go on a linear-quadratic OCP.
2. **Terminal cost type.** The full-matrix quadratic on the state difference,
   registered in crocoddyl-toml. Test: derivatives against finite
   differences, including the free flyer.
3. **`InnerMpc`** in `agimus_controller_cpp`. It is built from the OCP file
   and parameters, with dt and horizon overridden. `set_horizon(solution, t)`
   interpolates the outer's data; then `solve`, then `u0`.
   - Test: the linear-quadratic consistency above.
   - Real-time accounting.
   - `bench_mpc --inner`.
4. **The outer's hand-off**: `OuterSolution` in the triple buffer when
   `output: torque`.
5. **`output: torque` in `AgimusController`.** The inner in `update`: state,
   force sensor, effort output and the failure policy. Tests on a controller manager with mock hardware, like
   `chain_rig`: the torques equal an `InnerMpc` solve on the same data; RT
   check; fallback cases.
6. **Example configuration, README, docs.**

Before task 1: the collision `step_error` (C5).

## Rulings needed

- **C5:** what to do when the inner OCP is infeasible from the measured state
  (collision case): CSQP's constraint relaxation, slack penalties, or the
  outer's law.

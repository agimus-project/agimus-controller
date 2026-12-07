# Cascaded MPC: a short-horizon MPC in place of LFC

Status: design, for the user's rulings (C1-C5 below). Nothing is built yet.

## Layers

1. **Global planner**: sends `MpcInput` points, unchanged.
2. **Outer MPC**: the existing `AgimusController`, with a horizon of 1 to 2 s.
   It runs on its own solver thread, as today.
3. **Inner MPC**: a new controller in `agimus_ros2_control` that claims the
   effort command interfaces, as LFC does.
   - It uses the outer's OCP: same dynamics, costs and constraints.
   - Its horizon is 2 or 3 nodes at the controller manager's period.
   - It is solved in `update` every cycle, from the measured state, and
     writes the first control as torques.
   - Its role is to re-solve the constraints in real time, so the state is
     projected back onto the feasible set between two outer solves.

User decisions (2026-12-07):

- The inner has the outer's cost, dynamics and constraints.
- The solver is crocoddyl + CSQP.
- Scope: torque limits, joint position and velocity limits, free flyer and
  contacts, soft contact. In practice, whatever the shared OCP supports.
  Rigid contacts are not in the OCP builders yet; adding them is a task for
  both layers.
- The outer hands down as much data as possible.

## Hand-off from the outer to the inner

**Can it be a serialized message through ros2_control?** Feasible, but costly:

- An interface holds one `double`, so the bytes would be packed eight per
  interface.
- One second at 10 ms for the panda is about 33,000 doubles: 100 nodes of
  state, control, gain, value gradient and Hessian.
- Each interface has a name, a handle and a lookup, and on Jazzy a mutex.
  That is the boilerplate to avoid.

**Proposal (C1):** an in-process, lock-free hand-off.

- Both controllers come from the same plugin library and run in the same
  controller manager.
- The outer registers a `TripleBuffer<OuterSolution>` under its controller
  name in a process-wide registry of that library.
- The inner looks it up by name at configure.
- The outer writes one preallocated copy per solve, about 260 KB for the
  example above. There is no serialization and no ROS type.
- Latest-wins semantics are enough: the inner aligns by time stamps, so it
  needs no ordering from the controller manager.
- A debug topic can still publish it for inspection.

`OuterSolution` holds, for every outer node:

- the time stamp of the outer's x0 and each node's time;
- the predicted states `xs` and controls `us`;
- the Riccati gains `K`;
- the value function `Vx`, `Vxx`, from CSQP's backward pass (`SolverCSQP`
  derives from `SolverDDP`);
- the weighted reference points the outer used at each node.

It also points to the outer's configuration: robot descriptions, OCP file and
OCP parameters. The inner builds the same OCP from it, so "same cost and
dynamics" holds by construction. The inner fails to configure until the
outer is configured.

## The inner OCP at time t

- **Nodes** at `t + k dt_inner`, for k = 0..N with N = 2 or 3.
- **Running costs and constraints**: the OCP file's, with the outer's
  reference points at those times.
- **Terminal (C2):** the outer's cost-to-go at `t + N dt_inner`:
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

## Failure policy (C3)

- **No outer solution yet:** gravity compensation plus a PD hold on the
  measured configuration, as LFC's start-up.
- **Inner solve fails or runs over budget:** the outer's law from the
  hand-off, `u = ū(t) + K(t) (x̄(t) ⊖ x)`, which is LFC's control without a
  topic. The failure is counted.
- **Outer stale beyond its horizon:** the PD hold.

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
| collision (demo 08) | 1 | CSQP `step_error` from G7's x0 | | |

For scale, the outer (20 nodes at 10 ms, up to 10 SQP iterations) has a
median of 2062 µs.

- **At 1 kHz:** one iteration fits with margin at the median, but the tail
  (p99 to max) eats half the period or more. Real-time priority, the
  governor and pinning should cut it (T10 session).
- **Collision:** the collision OCP fails at 3 × 1 ms from G7's start. This
  must be understood first: an infeasible re-projection in 3 ms is exactly
  the case this layer exists for (C5).

## Packaging (C4)

- A separate controller, `agimus_ros2_control/AgimusInnerMpc`, chained after
  the outer through the hand-off. Each can be replaced on its own, and LFC
  stays usable with the outer in topic mode.
- With an inner present, the outer publishes no `Control` (parameter
  `cascade: true`).

## Tasks (one stack branch each, after part 21)

1. **Value function.** `OcpResults` gains `Vx`, `Vxx` per node, copied from
   the solver when `cascade` is on. Test: they match a finite-difference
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
4. **Registry and the outer's hand-off** (`cascade: true`).
5. **`AgimusInnerMpc` controller.** State, force sensor, effort output and
   the failure policy. Tests on a controller manager with mock hardware, like
   `chain_rig`: the torques equal an `InnerMpc` solve on the same data; RT
   check; fallback cases.
6. **Example configuration, README, docs.**

Before task 1: the collision `step_error` (C5).

## Rulings needed

- **C1:** the in-process hand-off instead of a serialized message.
- **C2:** the terminal as the outer's cost-to-go, or the file's terminal costs.
- **C3:** the failure policy.
- **C4:** separate controllers, and `cascade: true` on the outer.
- **C5:** what to do when the inner OCP is infeasible from the measured state
  (collision case): CSQP's constraint relaxation, slack penalties, or the
  outer's law.

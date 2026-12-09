# Ledger

One entry per finished task (format in supervision.md). Rulings recorded
here bind later tasks; rulings that change the design are also edited into
design.md.

## T0.1 C++ environment: done
- Recorded in environment.md.
- Open: doctest, colmpc and force_feedback_mpc are missing in the container
  (user decision needed; colmpc blocks P6, force_feedback_mpc blocks P8).

## T1.1 Skeleton, T1.2 RT harness, T2.1–T2.5 data types: done (pending review)
- Verified in a scratch build in the container (`/tmp/agimus_cpp_verify`)
  against a throw-away doctest 2.4.11 shim, because doctest-dev is missing.
  The shim's `doctest_discover_tests` registers one ctest per executable.
  Result: 7/7 ctests, 66/66 test cases pass, no compiler warnings.
- `AGIMUS_RT_ABORT_ON_ALLOC=1 test_rt_harness -tc="RtHarness: vector growth
  is detected"` exits with SIGABRT (134), as required by T1.2.
- Rulings:
  - `EIGEN_NO_AUTOMATIC_RESIZING` dropped: Eigen 3.4 ignores it on plain
    assignment (only `PlainObjectBase::_resize_to_match` checks it); found
    by the harness's own negative test. A resize under the guard is still
    caught through the reallocation. rt_safety.md updated.
  - An Eigen allocation under the guard aborts the test executable instead
    of being counted (Eigen's check fires before the hook sees it).
  - GCC elides `new`/`delete` pairs whose pointer does not escape: negative
    tests write pointers and results to `volatile` globals.
  - `WeightedTrajectoryPoint::w_q` has size nv, not nq (Python test_buffer
    and the tangent-space state residual). design.md fixed.
  - `interpolate_weights` returns a `Status` (`kSizeMismatch`,
    `kBufferFull`), appends missing union frames to `out` with identity
    pose, and zeroes the weights of `out` frames in neither input.
  - `TrajectoryBuffer::push_back` also returns `kSizeMismatch` for a point
    not sized like the prototype, because copying it would reallocate.
  - Added `same_sizes`, `copy_results` and `to_string(Status)` as `@rt` free
    functions.
- Deviations: the Python tests "horizon raises on empty buffer" and "pop"
  become `has_horizon() == false` and `back()`.

## Review of the plan (PR #334), 2026-11-25
- Applied (docs): `EIGEN_INITIALIZE_MATRICES_BY_NAN` in RT-check builds;
  test configurations A (debug), B (`-O3`), C (`-O3 -march=native`, whole
  stack only, at phase ends); time as `std::chrono::nanoseconds` from
  `steady_clock`, converted to `double` only at boundaries; zero weight
  disables the cost (B10, with the `changeCostStatus` allocation found in
  crocoddyl 3.2); bug-report rule and T0.4 bug audit; B4 and B7 explained,
  B7 redesigned (one-argument `circularAppend` allocates every tick);
  jrl-cmakemodules update in T5.1; crocoddyl_yaml type registry (T5.5),
  colmpc and force-feedback types moved to `CPP/`; per-node allocation
  for OpenMP, measured first (T10.4); benchmarks on a desktop CPU.
- Applied (code): `time`, `dt`, `timesteps`, `total_time`,
  `max_solve_time` and the debug timers are `std::chrono::nanoseconds`;
  the RT-check definitions are `$<BUILD_INTERFACE:...>`, so the installed
  target does not inherit them. Configurations A and B green (67 ctests),
  in the container (doctest shim) and in a nix shell (real doctest).
- Open, for the user: B4 (a `control_grav` residual with a reference is
  not planned); B7 (keep the rolling buffer or update every node).

## Ruling R2 revised: crocoddyl-toml, 2026-11-25
- After the gepetto maintainers' TOML comment on PR #334, the user decided:
  a new crocoddyl-toml library in its own repository; a TOML-native format
  (not crocoddyl_yaml's schema); validation by typed C++ structs;
  crocoddyl_yaml dropped (not upgraded, no parity tests against it).
- Supersedes the review's crocoddyl_yaml items (jrl-cmakemodules update,
  type registry inside crocoddyl_yaml): the registry moves to crocoddyl-toml.
- crocoddyl_yaml (PepMS, December 2024) is acknowledged in
  crocoddyl_toml.md as the design crocoddyl-toml starts from; its defects
  became requirements.
- Choices made while writing crocoddyl_toml.md (the user may veto):
  the agimus keys move into an `[agimus]` table of the same file (they were
  a separate file only because the crocoddyl_yaml schema was frozen);
  colmpc dynamics are chosen explicitly (`colmpc_free_fwd`), not inferred
  from the residuals as Python does; golden fixtures are TOML instead of
  YAML (no yaml-cpp dependency left).
- Repository: github.com/loco-3d/crocoddyl-toml (created empty by the
  user). It follows the Gepetto packaging (jrl-cmakemodules as an installed
  package, `package.xml`, gepetto/nix `mkFlakoboros` flake, example-adder's
  CI), so R6's plain CMake applies to `CPP/` only. Its flake needs a
  `pkgs/crocoddyl-toml.nix` in gepetto/nix (pull request, user approval).
- Open: the license (none yet; crocoddyl is BSD-3-Clause); doctest or
  Boost.Test (loco-3d maintainers); Python bindings later.

## Rulings B4 and B7, 2026-11-25
- B7: keep the rolling buffer (real-time rolling, design.md B7 note).
  A reset was designed, then dropped: "forget about the reset" (user). No
  `Mpc::reset`, `Ocp::reset`, `WarmStart::reset` or `TrajectoryBuffer::clear`.
- B4: the user is not sure; the plan keeps parity (no residual with a
  reference). Revisit if a demo needs torque tracking around gravity.

## Review of PR #334 by Kotochleb, 2026-11-25/26 (with the user's replies)
- Time: solver-side values (`OcpParams` dt, timesteps, total_time,
  max_solve_time; crocoddyl; crocoddyl-toml's `build_model`) are `double`
  seconds; agimus' external time stamps and measured durations stay
  `std::chrono`. Code follow-up: T2.6.
- crocoddyl-toml: one schema file (JSON Schema subset) per type; typed C++
  parsing and registration generated at build time, ROS-message style; a
  generated editor schema for TOML language servers. Downstream types use
  the same CMake function (endorsed by the user). T5.2 is now H.
- crocoddyl_toml.md split: generic library only; the agimus side moved to
  the new ocp_files.md, which `CT/` briefs do not include.
- Debug data and phase timers are opt-in (`use_debug_data`), as in Python.
- Benchmarking: `steady_clock`; `nice -n -20` (or `chrt -f`); an OpenMP
  affinity/binding step; optional GCC/Clang/oneAPI comparison later
  (T10.8); rolling against full update (T10.2).
- Rolling buffer: the reviewer asks that it be allowed only when every node
  has the same dt; the plan already requires every dt factor to be 1.
- Environment: build and test with nix; colcon still works. New ruling R9
  (user): NixOS and Ubuntu 22.04/24.04/26.04; dependencies follow those
  platforms (task T0.5); bump to Eigen 5 and newer libraries after the
  port.
- rt_safety: configuration B is `RelWithDebInfo` (accepted suggestion) with
  `-O3 -g` set explicitly (CMake's default is `-O2`); it uses more compile
  RAM, so the 2 GB rule is checked there. Configuration C (Release,
  `-march=native`, whole stack) is the last stage and needs its own
  environment. Code follow-up on `cpp-port/basics`: `package.nix` builds
  configuration B.
## T0.2 Python judge: done
- `nix develop .#py-judge` (flake devShell): 58 passed, 8 skipped (franka
  description tests). Versions identical to the C++ nix shell (gepetto/nix
  `a2acb49`); see environment.md.
- force-feedback-mpc (Python) is not in the shell yet: add it in P8 (it is
  built locally, not cached).

## T0.4 Bug audit of the Python sources: done, rulings pending
16 findings at `630372d` (A1–A16); the supervisor re-read A1, A4, A6 and A13
in the code and confirms them. B1–B10 were re-checked and are accurate.
Proposed handling (the user decides; accepted fixes become B-rows in
design.md with a test):

| Id | Where | Bug | Proposed |
|---|---|---|---|
| A1 | ROS:417-425, mpc.py:38 | `buffer_has_enough_data(1)` true at N points, `run` needs N+1: the controller stalls for good when the publisher stops | C++ uses integer counts (`has_horizon`); report upstream (ROS node not ported) |
| A2 | ROS:131-163 | `q0` from `/joint_states` never passed: locked joints at neutral | report upstream; C++ `RobotModels` keeps `q0` (T3.1) |
| A3 | mpc.py:32 | `current_time_ns` ignored | keep `now`, unused (T4.5); PR #328 gives it a use upstream |
| A4 | ocp_croco_goal_reaching.py:206 | terminal cost uses the last running node's `ee_id` | fix in T4.3 (B12) |
| A5 | force_feedback.py:185-214 | `force_lb/ub` ignored without constraints | fix in P8 (B13) |
| A6 | ocp_croco_goal_reaching.py:18-20,82-84 | state weights sized `nq+nv`, not `ndx`: for `nq != nv` Python cannot build the OCP (crocoddyl's size check on the cost) | fix in T4.3 (B14); panda has nq == nv, so G5 is unaffected |
| A7 | ws_shift_force_feedback.py:192-195 | dict used as a `Force` | fix in P8 (B15) |
| A8 | force_feedback.py:40,149-150 | default tuple used as a numpy mask | fix in P8 (B16) |
| A9 | ocp_croco_generic.py:700, force_feedback.py:104 | `constraints is None` never true: empty manager always attached | C++ attaches a manager only with constraints; check parity in T7.4 |
| A10 | ocp_croco_generic.py:571-574 | `update` with no / exp activation: weights dropped or crash | setup error in T7.1 (B17) |
| A11 | ocp_croco_generic.py:227,281,335,400 | `*Static` classes reuse the non-static `class_` (`as_dict`) | not ported; report upstream |
| A12 | mpc.py:76-77, ocp_base_croco.py:187-189 | delay compensation integrates node 0's step but advances time by `dt` | `Mpc::integrate` advances time by `timesteps[0]`, the step it integrates (extends B1) |
| A13 | warm_start_shift_previous_solution.py:93-104 | terminal state never shifted when its step > dt | fix in T4.4 (B18); G3 then differs at `xs[N]` only |
| A14 | robot_model.py:50-62,346-351 | armature validated and ordered by joint name, used by DoF | fix in T3.1 follow-up (B19): map names to `idx_v` |
| A15 | ocp_param_base.py:11-23 | docstring example backwards | docs only; report upstream |
| A16 | ROS:554 | debug topic publishes the uncompensated x0 | not ported; report upstream |
| A17 | robot_model.py:282-284 | `coal.Capsule(radius, halfLength)`: coal's second argument is the full length, so each capsule is half as long as the cylinder it replaces (collision avoidance on too-short links). Found in T3.1 | pass `2 * halfLength` (B20); ported as in Python until ruled |
| A18 | ocp_base_croco.py:187-189, mpc.py:76-80 | `integrate` returns `runningDatas[0].xnext`, a view into crocoddyl's data; the state keeps slices of it, so the next solve overwrites the state with node 0's prediction. In ROS (`agimus_controller.py:529-532`, `constant_delay`) the `initial_state` sent with the next control and the feedback's x0 are wrong. Found in T4.1 | `return data.xnext.copy()` upstream; C++ `Mpc::integrate` writes into the `RobotState` (not affected). G10a's generator copies q, v after `integrate` |
| A19 | ocp_croco_generic.py:232,286,340,415 (`*Static` `update`), :455 (visual servoing) | assert `len(end_effector_poses) == 1`, which contradicts their "multi end effector support" docstring. Found in T4.2 | C++ looks the frame up by name (design.md); B-row pending with the other rulings |

Also: ROS `setup_mpc_initial_guess` sets `_first_call = False` without
`clear_past`; covered by the C++ rolling check (B7).

## T2.6 Solver-side time back to `double`: done
- `OcpParams::dt`, `timesteps`, `total_time` and `max_solve_time` are
  `double` seconds. (The note that Python's `sum` adds in order was wrong;
  corrected in T4.1.) Green in configurations A and B (67/67).
- Deviation: `finalize()` also rejects a NaN `dt` and a `max_solve_time`
  that is not > 0 (setup errors; Python does not check).

## T3.1 `RobotModels`: done
- All 24 tests of `test_robot_models.py` ported (8 franka ones skipped
  without `agimus_franka_description` and xacro, as in Python), plus 7 on a
  tiny URDF: capsule conversion, explicit pairs, SRDF XML filtering, free
  flyer, environment attachment, broken URDF. Green in A and B (90/90).
- Rulings:
  - `appendModel` adds to its output model: the collision call gets a fresh
    one (Python gets a new model per call).
  - A capsule replaces the cylinder `<base>_<i>` and the spheres
    `<base>_<i+1>`, `<base>_<i+2>`; the capsule is appended after the
    remaining objects.
- Deviations (setup errors Python lacks): an unknown
  `robot_attachment_frame` throws (Python attaches to `getFrameId`'s
  not-found value); a `q0` not of size `nq` throws. A missing file throws
  `std::runtime_error` (Python: `ValueError`).
- Open: A14 (armature by name) and A17 (capsule length) wait for the user;
  both are ported as in Python.

## T1.3 Project skill `rt-safe-cpp`: done
- `doc/skills/rt-safe-cpp.md` (moved from `.claude/` on 2026-11-30, user
  ruling: no `.claude/` in the repository), five steps and the
  red-test triage, pointing to rt_safety.md for every rule. Briefs name it
  in "Rulings in force" for any task with `@rt` code; the first such
  brief (T4.2) checks the done-when (the implementer finds the rules and
  the macros from the skill alone).

## T0.5 Platform matrix: table done, CI proposal pending
- Table, minimums and CI proposal in environment.md, "Platform matrix
  (T0.5)". Supervisor re-checked the ROS versions in rosdistro (pinocchio
  4.1.0, crocoddyl 3.2.1 / 3.2.0 on Lyrical, coal 3.0.3 everywhere).
- Rulings: `find_package(coal)` everywhere (all platforms ship coal 3.0.x);
  minimums are the oldest platform version (crocoddyl 3.2.0, pinocchio
  4.1.0, coal 3.0.3); mim_solvers, colmpc and force_feedback_mpc come from
  source on Ubuntu (not released for any ROS distro); toml++ is missing on
  Humble.
- Open: user approval of the CI proposal; whether ROS's
  `example_robot_descriptions` 7.0.0 installs the same CMake config and
  `share/example-robot-data` layout as nix's 5.0.0 (the T3.1 test locates
  the models through it): the first ROS CI run will tell.

## T4.1 Golden files: done (9372dc0, 1042d71, b9f7287)
- `CPP/test/golden/`: generator, README and fixtures G1–G5, G10a. The
  supervisor reran the generator: byte-identical. 92/92 in A and B; pytest
  58 passed, 8 skipped.
- Rulings:
  - `total_time` reproduces CPython >= 3.12's compensated float `sum`
    (Neumaier), so G1 compares exactly (design.md, Parameters).
  - Fixtures record Python as it is, pending A-rulings: A13 shows in G3
    (`xs[3] == previous_xs[3]`); A4, A6, A12 have no effect on G5/G10a.
  - G10a mirrors the ROS start-up (`setup_mpc_initial_guess`), advances the
    state with `MPC.integrate` (Euler step of node 0, `timesteps[0]`), and
    copies q, v after it (A18). B1/B2 were not needed (`time_ns` stays 0).
  - toml++ is a test-only dependency (`test_ocp_params` links it).
    `package.xml` uses `libtomlplusplus-dev`: rosdep has no key for toml++.
  - `toml-sort-fix` (pre-commit) excludes `test/golden/`: it would reorder
    the generated files.
- Deviations: G2 uses ur5 (its Python test does); G3 uses fixed controls
  instead of random ones; G4 also stores a recomputed solution (max
  difference to the pickle 1.6e-11).
- Open: A18 for the user.

## T4.2 `Ocp` and cost updaters: done (3ffda17, 05474e2), R3 open
- 123/123 in A and B (supervisor reran both). G4: states 9.2e-14, K 1.6e-11,
  us 8.2e-12 against the pickle (tolerance 1e-6), exact against the
  recomputed solution, 33 iterations as Python.
- B10 checked: nothing reads `nr_` or the name sets; toggling through
  `CostItem::active` gives the same solution to the bit; RT-safe.
- **R3, escalated to the user:** both `RtOcp.solve` tick tests allocate on
  every solve inside crocoddyl, mim_solvers and libgomp (rt_safety.md,
  Known violations). Marked `may_fail`; every other `Rt*` test is green.
- Rulings (design.md updated): `apply(NodeUpdater&)`; `CostUpdater` gains
  `model`, `toggles_active` and two setup-sized buffers;
  `make_cost_updater` (setup factory); `Ocp` keeps a `SolverCSQP*` and a
  pointer to `K`; `solve` returns false on wrong sizes; no VISUAL geometry;
  B10 never switches on a cost disabled at setup, and never switches off a
  cost in `residual_costs` (T7 implements the latter in the builder).
- Deviations: `test/panda_ocp.{hpp,cpp}` (shared fixtures, own library) to
  stay under 2 GB per file. Supervisor follow-ups (b03ebf8, 21bdd15):
  `test_robot_models.cpp` was at 2,097,600 kB (over the limit since T3.1),
  now split (1.85 GB and 1.70 GB); `check_rt_coverage` accepts a test name
  wrapped onto the next line.
- Upstream reports to file (crocoddyl): `ActivationModelWeightedQuad::Arr_`
  exists only without `NDEBUG` (class layout differs between a Release
  crocoddyl and a Debug consumer, and the debug assert reads a stale `Arr_`
  after `set_weights`); `new_weights_` lives in the model while `Arr` lives
  in each data (only the first data sees new weights); the CMake config
  links OpenMP without `find_dependency(OpenMP)`.
- Open: the R3 patches (user); A19.

## T4.3 Goal-reaching builder: done (4c9e924)
- `build_goal_reaching_models` (ocp_builders.hpp): G5 parity exact (xs, us,
  K0, kkt all 0 error; 40 iterations, 25 QP iterations). 129/129 in A and B
  (supervisor reran both).
- A4 and A6 implemented as the C++ semantics (terminal node follows its own
  point's frame; state weights of size `ndx`), each with a test showing the
  difference from Python (A6 on a tiny free-flyer robot, nq 9, nv 8).
  Upstream PRs propose the same fixes; the user may still rule otherwise.
- 20 ticks of reference + solve on the built Ocp: references RT-safe, the
  solve not RT-checked (rt_safety.md, Known violations).
- Deviation: an armature not of size `nv` throws (setup error).
- Compile RAM: `test_ocp_builders.cpp` 1.82 GB, close to the limit.

## T4.4 Warm starts: done (a1326b3)
- `WarmStartReference`, `WarmStartShiftPreviousSolution`: G2 and G3 exact
  (0 error), G3 compared everywhere except `xs[N]` (A13). 147/147 in A and
  B (supervisor reran both).
- A13 implemented with a test (C++ `xs[N]` = the one-dt step; differs from
  Python's by 2.86 on G3) and one for the equal-last-step case.
- All `Rt*` tests green, including the shift with factors {1,2,4}: the
  crocoddyl integrator `calc` used by the shift does not allocate.
- Rulings (design.md updated): tags on the overrides; `kSizeMismatch` from
  `generate`; a wrong-size `update_previous_solution` is ignored; the
  shift constructor checks the params.
- Compile RAM: test_warm_start.cpp 1.72 GB, warm_start.cpp 1.65 GB.

## Upstream Python fix PRs (2026-11-26)
One draft PR per audit finding, against agimus-controller `main` (user
ruling), each with a regression test where one fits. The user decides each
A-ruling through these PRs.

| Finding | PR | Finding | PR | Finding | PR |
|---|---|---|---|---|---|
| A2 | #352 | A10 | #345 | A18 | #348 |
| A4 | #347 | A11 | #354 | B3 | #349 |
| A5 | #341 | A13 | #353 | B4 | #338 |
| A6 | #346 | A14 | #336 | B5 | #335 |
| A7 | #342 | A15 | #339 | B6 | #355 |
| A8 | #340 | A16 | #351 | B7 | #350 |
| A9 | #344 | A17 | #337 | B8 | #343 |

A1, A12 and B2 were raised on PR #328 (comment and two suggestions); B1 and
A3 are fixed or used there. Upstream real-time fixes for the R3 sites
(crocoddyl, mim_solvers) are being prepared (user ruling: upstream PRs).

## Ruling: crocoddyl not real-time for now (user, 2026-11-27)
- The solve path (crocoddyl, mim_solvers, libgomp) is flagged as not
  real-time (rt_safety.md, Known violations) and the port moves on. The
  crocoddyl upstream work is paused: branches `fix/state-residual-cost-diff-alloc`,
  `fix/openmp-serial-single-thread`, `fix/weighted-quad-hessian` in
  `upstream_patches/crocoddyl`, unreviewed and unpushed. Never build
  crocoddyl locally.
- mim_solvers fixes (small library) are still being prepared.

## T4.5 `Mpc`: done (d5d4ed5, bf8abe3)
- 162/162 in A and B (supervisor reran A; B is the cached nix build of
  this commit). G10a: 0 error on every quantity over 20 ticks, same
  iterations; `time` advances 10 ms per tick (Python stays at 0, B1).
- B2 (factors {1,2}): C++ returns `kNotEnoughData` where Python's
  `n_controls + 1` check passes. B11 (A12): time advance = `timesteps[0]`
  rounded, tested on steps where truncation loses 1 ns.
- Debug off: no clock read and no debug work in the tick (counted through a
  replaced `clock_gettime`); debug on: 4 clock reads per tick.
- `RtMpc.run` red only inside the solve (known violations); every other
  `Rt*` test green.
- Rulings: `Ocp::params()` accessor (design.md); `now` unused (A3);
  non-const `ocp()`/`buffer()`.
- Deviation: the unicycle port uses CSQP with the filter line search: with
  the merit line search (agimus default, B8) CSQP stops after 1 iteration
  on the unicycle's infeasible warm start (also in Python mim_solvers
  0.3.0); Python's test uses SolverDDP. G10a's goal-reaching start-up
  converges with the default.
- Upstream (trivial): `PYT/test_mpc_unicycle.py` `plot_trajectory` (skipped)
  calls `mpc.setup` without a buffer and passes `weight=`.

## T4.6 Threads, T4.7 Benchmark: done (5b7b71b, 3bb3bfe)
- 164/164 in A and B (supervisor reran A; B is the cached nix build of this
  commit).
- T4.6: `n_threads = 4` gives the 1-thread solution (max difference
  1.9e-12 over 100 ticks, test added). `RtMpc.run: n_threads 4` red only in
  the solve (known violations), `may_fail`.
- **First baseline (laptop, first estimate; target = the robot's onboard
  computer).** i7-11850H, AC, governor powersave (EPP performance), turbo
  on, no nice/chrt (no privileges), load about 1.9, Release `-O3` generic
  x86-64, GCC 15.3. Goal-reaching panda OCP of G10a, 20 nodes, dt 0.01,
  10 SQP iterations max, 1000 ticks after 50 warm-up, 3 repetitions;
  median tick in µs (median of the 3 medians):

  | run | 1 thread | 4 threads |
  |---|---|---|
  | agimus `Mpc::run`, unpinned | 2069 | 1979 |
  | bare crocoddyl + CSQP, unpinned | 2087 | 1936 |
  | agimus, pinned (cpu 4 / cpus 4-7) | 2054 | 1989 |
  | bare crocoddyl, pinned | 2088 | 1953 |
  | Python `MPC.run` | 2389 | - |

  The solve is about 2.0 ms (2.23 SQP iterations, 25 QP iterations per
  tick). Agimus overhead beyond the solve: 10-13 µs (about 0.5 %; T10.2's
  2 % target already met here). C++ is about 14 % faster than Python, all
  of it outside the solve (references 3 µs vs 275 µs, warm start 0.6 µs vs
  47 µs). 4 threads gain about 5 %. Tails (p99, max) noisy on this machine.
- Deviations: the target bounces after point 40; the bare baseline reuses
  the OCP's node models with untimed reference updates; the OpenMP
  placement study is left to T10.4.
- Open: Python averages 2.05 SQP iterations per tick and C++ 2.23 over
  1000 ticks (G10a matches over 20 ticks): to look at if iteration counts
  matter in P10. Re-measure on the robot's onboard computer.

## T5.1, T5.2 crocoddyl-toml skeleton and parsing: done (repo CT/, local main cb5024c)
- T5.1: Gepetto-style package (jrl-cmakemodules, flake building from a
  local recipe until gepetto/nix has one, example-adder CI, README with the
  crocoddyl_yaml acknowledgement), BSD-3-Clause. Draft gepetto/nix recipe in
  `workspace_cadmium/upstream_patches/gepetto-nix/` (no PR; needs a tag).
- T5.2: schema subset + generator + CMake function, built-in schemas,
  `Document`, `load_*`, `ParseError`, editor schema checked with taplo.
  7/7 ctests in A and B (supervisor reran A; B cached for this commit);
  generator deterministic; largest TU 750 MB.
- Rulings (crocoddyl_toml.md updated): `$ref`, named tables and `x-family`
  added to the subset; `x-size` accepts `nx`; quaternion normalisation;
  twist order; integers accepted as numbers; mandatory dynamics and
  integrator. User rulings (2026-11-28): actuation in both file and context
  is a BuildError; lower bounds in the schema (`minimum`,
  `exclusiveMinimum`); `nan` rejected; families fixed.
- Open (user, before pushing CT/): copyright holder, maintainer in
  package.xml, toml++ on Ubuntu 22.04.

## T5.3 crocoddyl-toml builders: done (CT/ PR #2, topic/builders 50063eb)
- Bounds, nan, fixed families (user rulings) + `build_model`,
  `build_problem` for every built-in type; 27 comparisons with crocoddyl
  built by hand at 0 difference; no shared objects; BuildError positions.
  11/11 in A and B (supervisor reran both after the terminal change).
- User rulings: no control_limit on the terminal node; keep the NDEBUG
  workaround and report crocoddyl's bugs upstream.
- Pushed: loco-3d/crocoddyl-toml#1 (skeleton + parsing, CI green after the
  rolling/humble fixes) and #2 (stacked, builders).
- crocoddyl bugs to report (issues, user to confirm before posting):
  floating-base NDEBUG members; `update_bounds` checks old bounds;
  `get_g_ub()` returns `g_lb` without constraints;
  `ConstraintModelManager::get_lb/ub` uninitialised before `calc`; plus
  from T4.2: weighted-quadratic `Arr_` only without NDEBUG, `new_weights_`
  in the model while `Arr` is per data, missing `find_dependency(OpenMP)`.
- Open: ModelSpec has no position (model-level errors lack line:col);
  T6.2 will add `std::string_view dynamics` to ResidualArgs.

## Rulings through the upstream PRs (state 2026-11-30)
Merged into agimus-controller `main` (the user's ruling: accepted fix):
A4 #347, A5 #341, A6 #346, A7 #342, A8 #340, A9 #344, A10 #345, A11 #354,
A13 #353, A14 #336, A15 #339, A16 #351, A18 #348, B3 #349, B4 #338,
B5 #335, B6 #355, B8 #343. Still open: A17 #337. Closed without merge
(user, 2026-11-27): B7 #350 ("not an issue for the user; can be optimized
in the C++ implementation": C++ keeps its B7 design) and A2 #352 ("to be
worked on": locked joints should follow another controller's updates;
Kotochleb prefers a YAML parameter to the measured position. C++
`RobotModels` takes `q0` as a parameter, so nothing changes there).

Consequences for the port:
- Python now behaves like C++ for A4, A6, A9, A13, A18, B3, B5: these are
  no longer behaviour changes from Python.
- **A14 accepted: C++ `RobotModels` must follow** (armature mapped to each
  moving joint's `idx_v`, size nv). T3.1 ported the old behaviour:
  follow-up task T3.2.
- **Golden files:** regenerate from the new `main` (T4.1 generator). G3 then
  includes A13's terminal shift, and T4.4's test drops its `xs[N]`
  exception. G5 and G10a should not change (check).
- A17 (capsule length) stays as ported until #337 is decided.

## T3.2 armature by DoF, A13 as merged, golden regeneration: done (88567d0, 2b8c238, 21e6381, 133bc14)
- A14: `RobotModels::armature()` has size nv, values at each moving joint's
  `idx_v` (Python's `TestRobotModelsArmatureOrder` ported).
- A13: the shift warm start always extrapolates `xs[N]` by `dt` with
  `us[N-1]`, as the merged Python (user: the horizon end always moves by
  one tick).
- Golden files regenerated from agimus-controller main 15197934: G1, G2,
  G4, G5 data unchanged; G3 `xs[N]` and every G10a tick changed (A13).
  C++ matches all at 0 (G4 1.6e-11 against the pickle). 165/165 in A and B
  (supervisor reran A in full); pytest 72 passed, 9 skipped.

## T7.3 Test OCP files in TOML: done (stack part 11)
- `goal_reaching.toml`, `panda_pick_and_place.toml`,
  `collision_avoidance.toml` (demo 08, from ocp_files.md's quote),
  `visual_servoing.toml` (from the description; demo 04's YAML is not in
  this repo) and `CONVERSION.md` under `CPP/test/resources/ocp/`.
- All parse (tomllib); three validate against crocoddyl-toml's editor
  schema; the collision file only partly (colmpc types unknown to it).
- Rulings (ocp_files.md): actuation from the file; reference order = the
  `[agimus]` arrays; exp exponent 1/2 = `colmpc_exp`/`colmpc_quad_exp`;
  collision weight on the scalar weight.
- Open: demo 08's geometry names assume the test environment URDF
  (`panda_hand_capsule_0`, `obstacle1_capsule_0`); visual-servoing weights
  are placeholders until demo 04's file is available.

## Ruling: no `.claude/` in the repository (user, 2026-11-30)
- Plans, rules and skills live in `agimus_controller_cpp/doc/`; the
  `rt-safe-cpp` skill is `doc/skills/rt-safe-cpp.md` and task briefs point
  to it. `.claude/` is in `.gitignore`.

## T7.1 `[agimus]` table: done (stack part 13, #372)
- `load_ocp_file` and the `OcpDefinition` structs (design.md); strict
  `[agimus]` parsing per ocp_files.md (rules recorded there). 183/183 in A
  and B (supervisor reran both on the final commit).
- crocoddyl-toml dependency pinned at loco-3d/crocoddyl-toml `a10bbfe`
  (PR #2): non-flake nix input built with our package set (same crocoddyl
  and pinocchio), `find_package(crocoddyl-toml)`, `<depend>`, and
  `github:loco-3d/crocoddyl-toml#<sha>` in the ROS CI upstream workspace.
  Move the pin to a release or `main` once #1 and #2 are merged.
- `collision_avoidance.toml` is expected to fail until P6 registers the
  colmpc types (`register_agimus_controller_types()` is the hook): flip the
  test then.
- crocoddyl-toml wish (for its owner, not changed here): a `ParseError`
  constructor or helper taking source, position, key path and message.

## T7.2 OCP from a TOML file: done (stack part 14, #373)
- `build_models_from_toml` (design.md, Builders). goal_reaching.toml gives
  the hand-built goal-reaching solution exactly on G5 (xs, us, K0, kkt 0;
  same iterations) and over warm-started ticks with a frame switch.
  194/194 in A and B (supervisor reran both after the control_grav change).
- Rulings: `make_cost_updater(..., never_switch_off)` for published
  residuals; `control_grav` has no debug reference (merged Python #338);
  the weighted-quad `NDEBUG` workaround follows the user's floating-base
  ruling (keep, report upstream).
- Open: the collision path (kCollisionWeight, geometry) is exercised in P6;
  crocoddyl-toml has no generic accessor for a frame residual's frame.

## T7.4 (without G7), T7.5 TOML parity: done (stack part 15, #374)
- Golden sets G6 (OCPCrocoGeneric on ocp_goal_reaching.yaml), G8 (visual
  servoing, from `test/golden/ocp_visual_servoing.yaml`, a reconstruction
  of demo 04 like visual_servoing.toml) and G10b (G10a's loop on the
  generic OCP). C++ matches all at 0 (iterations and flags too).
  206/206 in A and B (supervisor reran both); pytest 72 passed, 9 skipped.
- Ported from test_ocp_croco_generic.py: ocp_solution, state/control/
  control_grav residuals, no constraint manager (A9), the non-collision
  half of the weighted-activation check. Left for P6: collision tests and
  the collision exemption. Not ported: the `as_dict` round trip (A11).
- Open: G7 (demo 08 collisions) in P6; G8 checks the reconstruction, not
  demo 04's real file. test_toml_parity.cpp compiles at 1.86 GB: split it
  before adding to it.

## Ruling: no versions in find_package / find_dependency (user, review of #360, 2026-11-30)
- CMake dependency calls name no version (`find_package(Eigen3 REQUIRED
  NO_MODULE)`, `find_dependency(Eigen3 NO_MODULE)`), so newer minor and
  major releases stay compatible. The platform matrix (environment.md)
  still documents the oldest supported versions.
- Applied to the stack: commit on part 1, merged up through part 15
  (merge commits in parts 4, 7 and 13 drop the versions they had added);
  nix gate 206/206; pushed as fast-forwards. P6 (part 16) follows the rule.

## P6 colmpc types, part 1: done (stack part 16, #376); rest in part 17
- `colmpc_exp`, `colmpc_quad_exp` (key `alpha` > 0) and
  `colmpc_distance_collision` (`geometry_1`, `geometry_2`) through
  crocoddyl-toml's `crocoddyl_toml_add_types` (downstream path works
  unchanged); compared with colmpc built by hand (1e-12); collision OCP
  from TOML with a shared geometry; collision-weight updaters RT-safe.
  218/218 in A and B (supervisor reran both after merging the version-free
  part 15). Test environment: `test/resources/collision_environment.urdf`
  + example-robot-data's `panda_collision.urdf`.
- Blocked, done in part 17: `colmpc_distance_collision2`, `colmpc_free_fwd`,
  colmpc's `StateMultibody`, demo 08's OCP and G7. colmpc 0.4.0 does not
  install their headers, and `data/geometry-data.hpp` has no include guard.
  User ruling: upstream PR + temporary nix fix. PR: agimus-project/colmpc#209
  (install list + include guard, tested with a CMake consumer).
- pinocchio bug: `removeGeometryObject` leaves `collisionPairMapping`
  stale. User ruling: keep the C++ fix (RobotModels rebuilds the mapping
  after the capsule conversion) and report upstream: Python fix
  agimus-project/agimus-controller#377 (draft), pinocchio issue
  stack-of-tasks/pinocchio#2987.
- colmpc RT sites (known violations): `coal::distance` builds an exception
  message string; `ResidualDistanceCollision::calcDiff` temporaries;
  `ActivationModelExp` N = 2 has no `break` (allocates). Also: its
  converting constructor drops `alpha_`.

## P6 done (stack parts 16 and 17, #376 and #378)
- Part 17: `colmpc_free_fwd`, `colmpc_distance_collision2`; colmpc's
  `StateMultibody` on the shared `OcpModels::geometry` when a file uses
  them; `colmpc_distance_collision2` under other dynamics is a setup error
  (checked in `build_models_from_toml`; crocoddyl-toml unchanged). Demo 08's
  collision OCP loads, builds and solves (constraint active, residual =
  coal distance). G7 (T7.4) matches Python at 0. 228/228 in A and B
  (supervisor reran both); pytest 72 passed, 9 skipped.
- Temporary nix derivation for the missing colmpc headers (environment.md);
  remove when colmpc#209 is released.
- colmpc bugs to report: a free-fwd model without constraints segfaults
  (agimus passes an empty manager); instantiations only in the Python
  module. G7's generator applies #377's mapping fix (Python asserts
  without it).
- Compile RAM: test_colmpc_residuals.cpp 1.98 GB and
  test_colmpc_collision2.cpp 1.95 GB at -O3 -g: split before adding.
- P7 is complete (T7.1–T7.5 including G7). Next: P8 force feedback.
- colmpc bugs reported with a fix: agimus-project/colmpc#210 (stacked on
  #209): instantiations compiled into libcolmpc, null check on the
  constraints. Once released, drop agimus' instantiations and the empty
  manager of `colmpc_free_fwd`.

## T8.1 done (stack part 18)
- force_feedback_mpc 1.0.1 built locally from gepetto/nix (user ruling),
  C++ and Python.
- `soft_contact_1d`, `soft_contact_3d`, `soft_contact_euler`
  (ocp_files.md), behind `AGIMUS_CONTROLLER_WITH_FORCE_FEEDBACK` (ON).
  3D has no `enabled_directions` key (Python allows only all three).
  test_soft_contact: keys, calc/calcDiff equal to the model built by hand,
  build errors. 231/231 in B. Compile RAM: soft_contact.cpp 1.52 GB,
  test_soft_contact.cpp 1.70 GB.
- force_feedback_mpc bug: the DAM constructor checks the size of `Kv`
  twice and never `Kp` (`src/softcontact/dam-augmented.cpp:62`); the
  `soft_contact_3d` schema fixes `kp` to three items, so agimus is not
  affected. Fix: machines-in-motion/force_feedback_mpc#12.

## T8.2 done (stack part 18)
- `SoftContactUpdater` in `NodeUpdater` (design.md), applied after the
  costs; `build_models_from_toml` sets `force_dim = nc`; the Ocp's state is
  [q; v; f]. test_soft_contact: OCP file with soft contact builds and
  solves; RtFree.apply_soft_contact. 234/234 in B. Compile RAM:
  soft_contact_updater.cpp 1.48 GB, ocp_builders.cpp 1.65 GB.
- New `Status::kNegativeWeight`: force_feedback_mpc's setters throw on
  negative weights; `apply` is noexcept, so it checks them first.
- Findings (Python and force_feedback_mpc), for user ruling:
  - A17: Python sets `differential.armature` on soft-contact dynamics but
    never `with_armature`, so force_feedback_mpc ignores the armature (and
    with the contact on, its dynamics ignore the armature anyway). C++
    mirrors Python, for G9. To be ruled in
    agimus-project/agimus-controller#380.
  - A18: `IAMSoftContactAugmented` resets the constraint bounds to ∓inf;
    Python copies the manager's bounds on every update, but crocoddyl's
    manager only fills them in its calc, so Python's first update (before
    any calc) copies uninitialized memory into the bounds of the first
    solve. Checked in Python (crocoddyl 3.2.0): a free-fwd model's `g_lb`
    is uninitialized before its first calc, right after. Not checked: that
    agimus' first update runs before any calc. C++ takes the bounds from
    the constraints at build. Python fix: agimus-project/agimus-controller#381
    (draft).

## T8.3 done (stack part 18)
- Rolling buffer (design.md B7) in `Ocp`, and the force-feedback warm
  start as a second `WarmStartShiftPreviousSolution` constructor. 238/238
  in B. Compile RAM: at most 1.69 GB (test_soft_contact.cpp).
- R3 red: after a rotation, the solver's `resizeData()` allocates (121
  calls, 5.6 kB for N = 20), in crocoddyl's `SolverAbstract::resizeData`
  or mim_solvers' DDP one; known third-party violation (`may_fail`). So
  with the rolling buffer every solve allocates. The T10.2 benchmark should
  weigh that; options: an upstream fix (resize only on a size change), or
  dropping rolling.
- Not done, for T8.4 if G9 needs it: `Mpc::integrate` assumes nx = nq + nv
  (no contact force in the state).
- Next: T8.4 (golden set G9).

## T8.4 done (stack part 18)
- Golden set G9 (`g9_ocp_force_feedback.toml`): Python
  `OCPCrocoForceFeedbackGeneric` on two OCPs written for it (demo 07's YAML
  is not in the repository), `test/golden/ocp_force_feedback_{3d,1d}.yaml`
  and their TOML `test/resources/ocp/force_feedback_{3d,1d}.toml`
  (CONVERSION.md section 11). 3D: local-world-aligned frames, gravity-torque
  regularisation; 1D: z axis, force bounds (the lower one binds), contact off for the second half
  of the points. Both solve in Python (5 and 2 iterations).
- test_force_feedback_parity: C++ equals Python exactly on both cases (xs,
  us, K0, kkt: difference 0; iterations and QP iterations equal).
  `RtOcp.set_reference_weighted_trajectory: force-feedback OCP` (contact
  switching on and off) is green; `RtOcp.solve: force-feedback OCP` is a
  known third-party violation: force_feedback_mpc's DAM `calcDiff`
  allocates 64 times per call and node (rt_safety.md). Regenerating the
  golden files gives byte-identical G1–G8, G10a/b.
- `nix develop .#py-judge` now has force_feedback_mpc's Python package
  (`ps.force-feedback-mpc` in flake.nix).
- Not done (Python does not either): `Mpc::integrate` with a soft-contact
  OCP returns `kSizeMismatch` (state [q, v, f]); Python's `MPC.integrate`
  passes [q, v] to the soft-contact model.
- Upstream: machines-in-motion/force_feedback_mpc#12 (Kp size check) merged
  2026-12-01, released in 1.0.2 the same day. gepetto/nix (and so our
  flake) still packages 1.0.1; agimus is not affected (see T8.1), so no
  bump is needed.
- Compile RAM: at most 1.65 GB (mpc_fixtures.cpp,
  test_force_feedback_parity.cpp).

## T9.1 RT coverage audit (stack part 19)
- `check_rt_coverage` passes: 32 `@rt` entries, each with its `Rt*` test.
  Spot-check of the realistic branch: every entry runs on a panda OCP of
  the realistic size (N = 20) after a warm-up, except the pure helpers
  (fixed-capacity types, `to_string`, `same_sizes`, `find_ee_input`), which
  need no OCP. One gap: the rolling buffer was only tested without soft
  contact, though Python's force-feedback OCP takes `expect_rolling_buffer`.
  New: `RtOcp.set_reference_weighted_trajectory: rolling force-feedback OCP`
  (contact switching every 7 points, a skipped tick and a jump; every node
  equals the OCP without rolling). Green.
- force_feedback_mpc bug found by it (Python and C++, rolling or not): with
  the contact off, the soft-contact DAM's `calc` does not write `fout` (the
  force derivative) and `calcDiff` does not write `dfdt_dx`, `dfdt_du`,
  `dfdt_df`. The IAM integrates the force with them, so a node whose
  contact went off uses the values of its last contact-on computation:
  wrong force prediction and derivatives while the reference switches the
  contact (`src/softcontact/dam{3d,1d}-augmented.cpp`, inactive branches).
  New data starts at zero, so G9 is not affected. Fix: zero them in the
  inactive branches. The test compares `xnext` only on contact-on nodes
  until then. Fix: machines-in-motion/force_feedback_mpc#13 (red without
  the fix, green with it); the user waits for it before asking for a release.

## T9.2 RealtimeSanitizer build (stack part 19)
- clang 20.1.8 is in our package set, so the optional job is done:
  `nix build .#agimus-controller-cpp-rtsan`, also a step of `nix.yml`
  (rt_safety.md). 54/54 `Rt*` tests pass under RTSan.
- One finding, a false positive, suppressed with its reason:
  `Mpc::run`'s debug timings call `std::chrono::steady_clock::now()`,
  that is `clock_gettime(CLOCK_MONOTONIC)`, served from the vDSO without
  entering the kernel; RTSan reports it as a system call
  (`RtMpc.run: early returns`). No lock or blocking call elsewhere in the
  RT paths (references, warm starts, buffer, updaters, integrate).
- The check is live: that report came from inside a `CHECK_RT_SAFE`.

## T9.3 Benchmark coverage (stack part 19)
- `bench_mpc --ocp goal_reaching|goal_reaching_toml|collision|
  visual_servoing|force_feedback` (agimus mode): the OCP files of
  test/resources/ocp with the reference and initial state of their golden
  set (G10b, G7, G8, G9's 3D case). force_feedback runs open loop
  (`Mpc::integrate` does not support the contact force) and starts from x0
  repeated (`WarmStartReference` only builds [q, v]). The bare-crocoddyl
  mode stays on the hand-built goal-reaching OCP; for the others, the
  agimus overhead is the tick minus the solve. Compile RAM: 1.23 GB.
- Coverage run, not for decisions (laptop i7-11850H, powersave governor,
  nice 0, load 1.76 at start; Release, GCC 15.3, n_threads 1, 50 warm-up and
  1000 measured ticks; the bare-crocoddyl row being slower than agimus shows
  the noise). Times in us:

| OCP | median | p90 | p99 | max | references | warm start | solve | iter | QP iter |
|---|---|---|---|---|---|---|---|---|---|
| goal_reaching (hand-built) | 2020.1 | 2491.9 | 3146.7 | 3649.4 | 3.3 | 4.3 | 2006.2 | 2.05 | 25.00 |
| goal_reaching.toml | 2097.7 | 2880.1 | 5108.0 | 10520.7 | 3.3 | 4.5 | 2083.9 | 2.05 | 25.00 |
| collision_avoidance.toml | 2117.7 | 2564.3 | 3310.2 | 5437.8 | 4.0 | 4.5 | 2098.1 | 1.00 | 25.07 |
| visual_servoing.toml | 2587.5 | 3735.4 | 6568.5 | 8838.0 | 3.7 | 4.8 | 2572.1 | 2.37 | 25.00 |
| force_feedback_3d.toml | 3735.7 | 4905.1 | 9464.4 | 16433.6 | 4.5 | 10.4 | 3718.7 | 2.00 | 25.00 |
| bare crocoddyl (goal reaching) | 2283.1 | 3344.0 | 4687.4 | 6422.7 | - | 0.3 | 2276.7 | 2.23 | 25.00 |

- Agimus' own work (references + warm start) is 7–9 us per tick, 15 us with
  force feedback (its warm start runs the soft-contact integrator), against
  a solve of 2–3.7 ms. Every solve uses all 25 QP iterations (`qp_iters`),
  on every OCP: for T10.1.

## T9.4 README (stack part 19)
- `agimus_controller_cpp/README.md`: API overview (Python map, example),
  build and CMake options, RT rules (links rt_safety.md), OCP files (B4
  and B7 notes), behaviour changes B1–B11, benchmark table (T9.3's
  coverage run). Links the docs under `doc/` rather than repeating them.
- Next: T9.5, the whole-branch review (scope and level for the user).

## T9.5 Final review (stack part 19)
- `code-review` at high effort (user choice) on main...cpp-port/stack/19
  (agimus_controller_cpp). Nine findings; each is fixed or accepted below.
- Fixed:
  1. (important) Rolling buffer with ids that do not identify points (for
     example every id left at 0): the start-up and the first tick set the
     same horizon, the second call rotated, and every node then stayed one
     point off. Rotation now needs strictly increasing ids along the
     horizon (and a horizon is remembered only then; design.md B7). Test
     `Ocp: rolling buffer with repeated ids updates every node`: red without
     the fix (74 checks), green with it.
  5. `Mpc` constructor: the buffer's horizon indexes must equal those of the
     OCP's `dt_factor_n_seq` (same node count, other factors was accepted).
     Test in `Mpc: setup errors`.
  7. `check_rt_coverage.py`: a tag is covered only by a test named exactly
     its prefix or the prefix then ':' (`RtFree.apply` was covered by
     `RtFree.apply_soft_contact`). Still 32/32.
  8. bench_mpc: force feedback takes x0 from its case and checks its size.
  9. robot_models.hpp: the documented exceptions now match the code (a
     URDF pinocchio cannot load, or a missing mesh, is invalid_argument).
- Accepted:
  2. (important) `Mpc::integrate` and `WarmStartReference` do not support
     the force-feedback state [q, v, f] (`kSizeMismatch`); Python's
     `MPC.integrate` and `WarmStartReference` do not either. Documented in
     the README; the bench runs force feedback open loop.
  3. (important) The shift warm start always uses full actuation, as
     Python's (`ActuationModelFull`); with a floating-base actuation in the
     OCP file the sizes differ and `Mpc::run` returns `kNoPreviousSolution`
     on every tick (visible, no wrong result). All our OCP files use full
     actuation.
  4. `colmpc_free_fwd` without colmpc dereferences a null state: not
     reachable, the type is not registered without colmpc, so loading the
     file fails first.
  6. `interpolate_weights` counts a frame twice when one input repeats a
     frame name, and may return `kBufferFull`: malformed input, an error
     status, no corruption.
- Not reviewed: the Python package, the golden generator, most test files.

## P10 preparation (stack part 20)
- Part 19 pushed, PR #383.
- User ruling (2026-12-01): pin the versions P10 measures, ahead of
  gepetto/nix: mim_solvers devel 459b22e (the user's CSQP real-time and
  symmetric Riccati work) and force_feedback_mpc v1.0.2 (563b179), as flake
  inputs with flakoboros `overrideAttrs`; the Python packages follow. Back
  to gepetto/nix once it has them. Golden files regenerated: outputs move by
  at most 1.6e-9 (a Riccati gain, the symmetric products), no iteration
  count changes. 244/244.
- Benchmark session planned with the user (laptop, idle, early morning):
  `agimus_controller_cpp/benchmark/run_session.sh` (sudo: performance
  governor, `chrt -f 99`, pinned to CPU 3, perf profiles per OCP for T10.1,
  rolling against plain for T10.2).
- Solve allocations on the pinned stack (RT-check build, 5 solves, N = 20;
  before -> after): hand-built goal reaching 17,380 -> 12,590 (-28 %);
  demo 08 collision 36,850 -> 15,370 (-58 %); force feedback 53,120 ->
  40,910 (-23 %); TOML visual servoing 8,780 (no earlier count);
  `resizeData()` after a rotation 121 (unchanged). The crocoddyl part
  (`ResidualModelState::calcCostDiff`, single-thread OpenMP regions) is
  loco-3d/crocoddyl#1553, opened without a local build (user request).

## T5.4 crocoddyl-toml downstream types, and the package's finish (CT/ PR #2)
- PR #1 merged (2026-12-02) and v0.0.1 tagged on main (a97b7bd), but that
  tag fails its own version test (expects 0.0.0) and has no builders:
  nothing packages it.
- The rebase of `topic/builders` onto main dropped parts of the merge
  1da902e (the FAMILY guard, the v2 test macros, the source list);
  restored in 9a7346d (user's commit).
- T5.4 (ce2b541): `tests/downstream/` adds the residual `com_position`
  through `crocoddyl_toml_add_types`; the test loads and builds a file
  using it, registering it twice throws, and the generated editor schema
  knows the new and the built-in types (taplo checks the file).
  `CROCODDYL_TOML_SCHEMA_DIR` moved above the tests for that.
- A runnable example (`examples/goal_reaching.{toml,cpp}`, panda reaching
  a point with FDDP, also a test) and a quickstart README (nix and ROS 2,
  file format, every built-in type, editor schema, adding a type).
  14/14 in `nix build`.
- Maintainers (user, 2026-12-02): package.xml Guilhem Saurel and Maximilien
  Naveau; package.nix nim65s only (e3677ea, 94b2264).
- gepetto/nix: branch `topic/mnaveau/add-crocoddyl-toml` (a7fb10c, local
  clone `upstream_patches/gepetto-nix/repo`), recipe as force-feedback-mpc,
  14/14 against PR #2's head. User ruling: wait for PR #2's merge and a
  v0.0.2 tag, then set the hash and open the PR.
- CI on PR #2 did not run for ce2b541 and 94b2264: GitHub Actions outage
  (2026-12-02); 9a7346d passed both workflows.

## P11 ros2_control built (stack part 21), 2026-12-06
- `agimus_ros2_control` done (Tasks 1-12, rulings R1-R19 in the plan's
  decision ledger, kept in the code repository). The design changes are edited
  into ros2_control.md, each with its ruling number: chainable on Humble (R1,
  R14, R15), R10-R13, R16, R17, and the chained mode (R19, LFC fork branches).
- Gates: `ros-jazzy-agimus-ros2-control` and `ros-humble-agimus-ros2-control`
  build and pass their tests in nix. The example configuration is configured
  by a unit test.
- Known limits: LFC's `chained_control` is on a fork branch with no upstream
  pull request; LFC applies no staleness limit to a held chained control; a
  soft-contact OCP is unsupported in chained mode; the solver thread has no
  priority parameter; the drain deviation (R11) fixes a Python off-by-one, to
  report upstream.
- R20 (fix round 1): configure returns ERROR unless `update_rate` equals
  `round(1 / ocp.dt)`, in both modes: `Mpc::run` drops one reference point
  per solve, and `update` triggers a solve whenever the solver is idle. The
  solver thread runs at realtime_tools' default, 50 under `SCHED_FIFO` (a
  warning and normal priority without rt permissions).
- On the robot, by hand, with the user: LFC and this controller in one
  controller manager; the overrun statistics must show that LFC never misses a
  cycle because of the MPC. Not done.

## P11 final review fix wave (stack part 21), 2026-12-06
- Final whole-branch review: 0 Critical, 5 Important (I1-I5). Rulings
  R21-R26 (plan's decision ledger) and the fixes, in ros2_control.md:
  - R21 replaces R20: `update` runs at the controller manager's rate, reads
    and filters the state every cycle (LFC's filter rate), and starts a solve
    on an `ocp.dt` schedule (late solves counted, the schedule resynced). In
    chained mode the result reaches LFC in the first cycle after its solve.
    Configure rejects only a non-zero `update_rate` below `1 / ocp.dt`;
    Humble cannot see a manager slower than that (it sets the rate after
    configure).
  - R22: `on_deactivate` no longer joins the solver thread (Humble switches in
    the real-time loop); an atomic `active` stops publishing; `on_cleanup`
    and the destructor join.
  - R23: `solver_thread_priority`, read-only, default 40 (below the manager's
    50).
  - R24: kilted and rolling unverified. Their dry runs listed no heavy
    build, but gepetto.cachix misses NARs it advertises, so the kilted build
    fell back to rebuilding the ROS core locally; stopped. CI matrix
    unchanged.
  - R25: chained mode does not start with the Python trajectory publishers
    (no `sensor` from LFC); documented, not fixed.
  - R26: R12's rationale corrected (ERROR goes through `on_error` to
    unconfigured); R14 stated as an operating rule; a remapped
    `/robot_description` is ignored (R8).
- Also: a `constant_delay` test, a `catch (...)` in the solver cycle
  (counted), `on_cleanup` resets the LFC names and the state reader.
- 2 GB per translation unit: agimus_controller.cpp peaks at about 3.6 GiB
  (Jazzy, g++ 15.3, -O3), above the rule. Fixed below.

## ros2_control compile memory and soft contact in chained mode (stack part 21), 2026-12-07
- The library is split by dependency, so no translation unit includes both
  the solver headers and the ROS headers: `mpc_core.cpp` (the solver side,
  behind `MpcCore`), `inputs.cpp` (subscriptions, tf2),
  `agimus_controller_configure.cpp` (`on_configure`) and
  `agimus_controller.cpp` (the real-time path). Peaks (Jazzy, -O3): at most
  1.83 GiB (`mpc_core.cpp`), was 3.64 GiB.
- The tests are split the same way: one file per test group, the rigs in
  `controller_rig.cpp` and `chain_rig.cpp`, the solver headers only in
  `reference_mpc.cpp` (the reference MPC behind a pimpl) and
  `controller_access.cpp`. Peaks: at most 1.98 GiB (`test_debug_topics.cpp`,
  four typed subscriptions), was 2.85 GiB. That file,
  `controller_access.cpp` (1.93 GiB) and `reference_mpc.cpp` (1.88 GiB) sit
  slightly above 2 GB (decimal); the user accepted reaching the limit.
- A soft-contact OCP with `lfc_chained` now fails at configure with a clear
  message instead of at the switch (`ChainedRejectsSoftContact`).

## ros2_control schedule: clock steps and jitter (stack part 21), 2026-12-08
- R27 (user: "fix it"): a clock stepped back past the last solve (NTP, a
  simulation reset) restarts the solve schedule at once and is counted
  (logged once a second). Before, no solve ran until the clock caught up.
- R28 (user: a small margin, not half a period): a solve is due 5% of
  `ocp.dt` early. With `update_rate` = `1 / ocp.dt`, a cycle a few
  microseconds early started no solve, and the next was counted late.
- Tests `ClockSteppedBackRestartsSchedule` and `JitterAtOneOverDtLosesNoSolve`.
- Commit efec62e on part 21 (after the linear rebase of the stack, 2026-12-08; it was fa5f8de, merged up, before).
- Compile memory: already done on 2026-12-07 (entry above).

## Python data renamed, 2026-12-08
- User: no "golden", no G-numbers. `test/golden/` is now `test/python_data/`
  (`generate_golden.py` -> `generate.py`, `AGIMUS_GOLDEN_DIR` ->
  `AGIMUS_PYTHON_DATA_DIR`), rewritten through the whole stack from part 03.
  Files: G1 `ocp_params.toml`, G2 `warm_start_reference.toml`, G3
  `warm_start_shift.toml`, G4 `ocp_croco_base.toml`, G5
  `ocp_goal_reaching.toml`, G6 `ocp_goal_reaching_generic.toml`, G7
  `ocp_collision_avoidance.toml`, G8 `ocp_visual_servoing.toml`, G9
  `ocp_force_feedback.toml`, G10a `mpc_goal_reaching.toml`, G10b
  `mpc_goal_reaching_generic.toml`; `[meta] set` is the file stem.
- C++ fixtures: `GoldenSolution` -> `PythonSolution`, `G5Inputs` ->
  `GoalReachingData`, `G7` -> `CollisionAvoidanceData`, `G8` ->
  `VisualServoingData`, `G9`/`G9Case` -> `ForceFeedbackData`/
  `ForceFeedbackCase`, `G10a`/`G10aTick` -> `MpcGoalReachingData`/
  `MpcGoalReachingTick`, `g5_inputs()`, `g6()` .. `g10b()` ->
  `goal_reaching_data()`, `goal_reaching_generic_data()`,
  `collision_avoidance_data()`, `visual_servoing_data()`,
  `force_feedback_data()`, `mpc_goal_reaching_data()`,
  `mpc_goal_reaching_generic_data()`. design.md's "Golden files" section is
  now "Python data". Older entries above keep the old names.
- Same day, stack parts 01-24 rewritten again (tip db3b3fe): the
  `py-judge` devShell is now `py-dev-agimus-controller`, and "judge" in
  comments is now "Python". Older entries keep `py-judge`.
- Review of the stack (2026-12-08): `total_time` is now `std::accumulate`
  (commit ff69da8 on part 03), compared with Python's value at a 1e-12
  relative tolerance; the bit-exact copy of CPython's compensated sum is gone.

## Review of #361 (part 02, RobotModels), 2026-12-08
- `RobotModelParameters` has three fields, `robot_urdf`, `env_urdf`, `srdf`,
  each a file path or the XML text; the six `*_xml`/`*_path` fields and
  `check_xml_or_path` are gone. Ruling (maintainer, refining the review's
  "check if it is a path, else XML"): classify by content, not by probing the
  filesystem. First non-whitespace character `<`: XML text, parsed as is;
  invalid XML is the parser's error at construction ("Failed to load robot
  URDF models from XML string: ...", "Failed to load SRDF from XML string:
  ..."). Anything else: a path, checked in `finalize()` with the old message
  ("<what> must be a valid file path. File: '<path>' doesn't exist!",
  std::runtime_error). So a mistyped path is reported as a missing file, not
  as a parse error.
- The `contains` helper is gone: `std::find` at its call sites.
- The armature size check applies with a free flyer too (a free flyer is the
  `free_flyer` flag: each moving joint has one armature value); the TODO is
  gone. The A6 test (part 05) gave 8 values (nv) for 3 moving joints and
  relied on the exemption: it now gives 3; the armature it builds is the same.
- ros2_control (part 21, "free flyer as LFC", carried through the split into
  `mpc_core.cpp`): the `root_joint` the controller appends to
  `moving_joint_names` gets an armature value of 0, so the user's `armature`
  still lists their own joints (`FreeFlyerStateFromBase` failed without it).
  Same armature as before (the zip left the free flyer at 0).
- One commit on part 02, then parts 03-24 rebased with the fields renamed in
  every later commit. Older entries keep the old names.
- Same review: `BufferCapacityOfTwoHorizonsConfigures` failed at part 24
  after `total_time` became `std::accumulate` (19 x 0.01 s sums to
  0.19000000000000003, so 39 points were asked for instead of 38). Commit
  819be0d on part 21: the buffer capacity and level count steps of dt,
  sum(factors[i] * n_steps[i]), instead of comparing seconds. Parts 02-24
  rebased onto main (e43cd04) after #360's merge, as GitHub had done for
  02-10.

## 2026-12-09: review of #363 (Ocp and cost updaters)

- `CostUpdater` holds `item`, `residual`, `activation` and `model` as
  `shared_ptr` (and `SoftContactUpdater::dynamics`, part 18):
  `make_cost_updater` takes `std::shared_ptr<const pinocchio::Model>`;
  `apply()` only dereferences, so no reference count changes in the RT loop.
- `Ocp::integrate` documents its time step: node 0's (`timesteps[0]`).
- `PACKAGE_CONFIG_EXTRA_CONTENT` on one line with `\n`.
- No unnamed namespaces anywhere (user ruling, after being told they give
  internal linkage): 45 removed in 36 files, part 04 commit plus a
  `filter-branch` tree filter on 05-24 (strip + clang-format 22.1.3), then
  re-signed. Parts 04-24 first rebased on main `aa58f87` (GitHub had done
  04-10).

## 2026-12-09: the goal-reaching builder is an example (review of #364)

- User: the official way to build an OCP is an OCP file (crocoddyl-toml,
  `build_models_from_toml`); `build_goal_reaching_models` is example code.
  Moved in part 05 to `agimus_controller_cpp/examples/goal_reaching_ocp.hpp/.cpp`
  (static library `agimus_controller_examples`, built with the tests, neither
  installed nor exported). The tests keep it as the independent
  implementation the OCP files are compared with (`test_ocp_from_toml`).
- Part 14 recreates `ocp_builders.hpp/.cpp` for the TOML builder only; the
  example keeps its own checks (same messages) instead of sharing
  `check_finalized`/`check_armature`. The NDEBUG rule (weighted-quad
  creators) covers both files.
- Also: the armature-per-joint commit (A14) moved from part 10 to the start
  of part 05, which fixes the A6 test on parts 05-09 after #361's armature
  check.

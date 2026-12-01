# agimus_controller_cpp

Real-time C++ port of [agimus_controller](../agimus_controller): a whole-body
MPC on crocoddyl and mim_solvers' CSQP. The real-time path (`Mpc::run` and what
it calls, apart from the solver itself) is allocation-free and tested so (see
[Real-time rules](#real-time-rules)). Its results equal Python's on the data of
[doc/design.md](doc/design.md#python-data), recorded from the Python
implementation.

## API overview

| Python | C++ | Header |
|---|---|---|
| `TrajectoryPoint`, `TrajectoryPointWeights`, `WeightedTrajectoryPoint` | `WeightedTrajectoryPoint`, `EndEffectorInput`, `RobotState` | `trajectory_point.hpp` |
| `TrajectoryBuffer`, `ConstantTrajectoryBuffer` | `TrajectoryBuffer` (`BufferMode::kSliding` / `kConstant`, fixed capacity) | `trajectory_buffer.hpp` |
| `OCPParamsBaseCroco`, `DTFactorsNSeq` | `OcpParams`, `DtFactorsNSeq` | `ocp_params.hpp` |
| `RobotModelParameters`, `RobotModels` | same names | `robot_models.hpp` |
| `OCPCrocoGeneric`, `OCPCrocoForceFeedbackGeneric`, `OCPCrocoGoalReaching` | `Ocp`, built from an OCP file (`load_ocp_file`, `build_models_from_toml`); `examples/goal_reaching_ocp.hpp` builds the goal-reaching OCP by hand (an example, not API) | `ocp.hpp`, `ocp_definition.hpp`, `ocp_builders.hpp` |
| `WarmStartReference`, `WarmStartShiftPreviousSolution(ForceFeedback)` | `WarmStartReference`, `WarmStartShiftPreviousSolution` (one constructor per case) | `warm_start.hpp` |
| `MPC` | `Mpc` | `mpc.hpp` |
| `OCPResults`, `OCPDebugData`, `MPCDebugData` | `OcpResults`, `OcpDebugData`, `MpcDebugData` | `mpc_data.hpp` |

Everything that can fail on the real-time path returns a `Status`
(`status.hpp`, `to_string`); setup throws.

```cpp
#include <agimus_controller/mpc.hpp>
#include <agimus_controller/ocp_builders.hpp>
#include <agimus_controller/ocp_definition.hpp>

using namespace agimus_controller;

// Setup (allocates, may throw).
RobotModels robot(params);                       // RobotModelParameters
OcpParams ocp_params;                            // dt, dt_factor_n_seq, ...
ocp_params.finalize();
const OcpFile file = load_ocp_file("ocp.toml");  // doc/ocp_files.md
auto ocp = std::make_shared<Ocp>(
    build_models_from_toml(file, robot, ocp_params), ocp_params);
auto warm_start =
    std::make_shared<WarmStartShiftPreviousSolution>(robot, ocp_params);
auto buffer = std::make_shared<TrajectoryBuffer>(
    ocp_params.dt_factor_n_seq, capacity, BufferMode::kSliding,
    make_trajectory_point(nq, nv));
Mpc mpc(ocp, warm_start, buffer);

// Real-time loop (no allocation, no exception).
mpc.push_back(point);                    // Status::kBufferFull when full
if (mpc.run(state, now) == Status::kOk) {
  const OcpResults& r = mpc.ocp().results();  // xs, us, Riccati gains
}
```

With force feedback, the warm start takes the OCP file
(`WarmStartShiftPreviousSolution(robot, ocp_params, file)`) and
`state.contact_force` goes into the state. `Mpc::integrate` does not
support the contact force yet (`Status::kSizeMismatch`); Python does not
either.

## Build

CMake with jrl-cmakemodules (v2); dependencies: pinocchio, crocoddyl, mim_solvers, coal,
crocoddyl-toml, Eigen, and optionally colmpc and force_feedback_mpc (both
ON by default). Tests need doctest, example-robot-data and toml++.

```sh
nix build .#agimus-controller-cpp -L        # build and all tests
nix build .#agimus-controller-cpp-rtsan -L  # Rt* tests under RealtimeSanitizer
nix develop .#agimus-controller-cpp          # shell for a CMake build
nix develop .#py-dev-agimus-controller      # Python package, Python data
```

| CMake option | Default | |
|---|---|---|
| `AGIMUS_CONTROLLER_WITH_COLMPC` | ON | colmpc's collision residuals and activations in OCP files |
| `AGIMUS_CONTROLLER_WITH_FORCE_FEEDBACK` | ON | force_feedback_mpc's soft-contact dynamics in OCP files |
| `AGIMUS_CONTROLLER_RT_CHECKS` | `BUILD_TESTING` | `EIGEN_RUNTIME_NO_MALLOC`, NaN-initialised matrices, assertions on. Not for production or benchmarks |
| `AGIMUS_CONTROLLER_RTSAN` | OFF | tests with clang's RealtimeSanitizer (clang 20 or newer) |
| `AGIMUS_CONTROLLER_BUILD_BENCHMARKS` | OFF | `benchmark/bench_mpc` (Release, RT checks OFF) |

The build is generic x86-64 (no `-march`), and every translation unit
compiles in less than 2 GB of RAM.

## Real-time rules

The rules, the allocation hook, the `Rt*` test naming, the known
third-party violations and the RealtimeSanitizer build are in
[doc/rt_safety.md](doc/rt_safety.md). In short:

- Every function marked `/// @rt` in the headers is allocation-free and
  tested by an `Rt*` test (`test/check_rt_coverage.py` checks the
  pairing).
- The solve allocates inside crocoddyl, mim_solvers and the OpenMP runtime
  (user ruling: the solve is assumed not real-time for now); those tests are
  `may_fail` and print the counts.
- With the rolling buffer, every solve also runs the solver's
  `resizeData()`, which allocates.

## OCP files

OCPs are TOML files read by [crocoddyl-toml](doc/crocoddyl_toml.md), plus
an `[agimus]` table that says which costs follow the trajectory:
[doc/ocp_files.md](doc/ocp_files.md). Examples, and the rules used to
convert the Python YAML files, are in
[test/resources/ocp](test/resources/ocp) (`CONVERSION.md`). Notes:

- `update` on a `control_grav` cost updates only its weights (B4).
- `[agimus] rolling_buffer = true` needs every time step equal to `dt`
  (B7).

## Behaviour changes from Python

Each one has a test; details in
[doc/design.md](doc/design.md#behaviour-changes-from-python).

| Id | Python | C++ |
|---|---|---|
| B1 | `MPC.integrate` adds `int(dt * 1e-9)` (always 0) to the time | adds `dt` |
| B2 | not enough points: assertion with dt factors > 1 | `Status::kNotEnoughData` |
| B3 | a frame in only one of two interpolated points: `KeyError` | the missing side has zero weights |
| B4 | `control_grav` `update` sets an attribute crocoddyl never reads | only the weights are updated (same result) |
| B5 | `MPC.append_trajectory_points` calls a missing method | not ported; `push_back` in a loop |
| B6 | a YAML key the dataclass rejects (`collision_pair_id`) | geometry names |
| B7 | rolling buffer: dt moves with the node, rotation assumed, `createData` per tick | checked rotation (by point id; ids must strictly increase along the horizon), equal steps required, no allocation in the rotation |
| B8 | `use_filter_line_search` cannot be set | a normal field |
| B9 | the buffer grows without bound | fixed capacity, `Status::kBufferFull` |
| B10 | zero-weight costs are evaluated | disabled by the updater (same solution) |
| B11 | time advances by `dt` while node 0's step is integrated | advances by `timesteps[0]` |

## Benchmark

`benchmark/bench_mpc` times `Mpc::run` with its phase timers, on the
hand-built goal-reaching OCP (with a bare-crocoddyl baseline) and on each
OCP file (`--ocp`). How to run it and what to record:
[doc/design.md](doc/design.md#benchmark). A coverage run (laptop
i7-11850H, not idle, 20 nodes, 10 SQP iterations, one thread; median tick
in µs):

| OCP | tick | references + warm start | solve |
|---|---|---|---|
| goal reaching (hand-built) | 2020 | 7.6 | 2006 |
| `goal_reaching.toml` | 2098 | 7.8 | 2084 |
| `collision_avoidance.toml` | 2118 | 8.5 | 2098 |
| `visual_servoing.toml` | 2588 | 8.5 | 2572 |
| `force_feedback_3d.toml` (open loop) | 3736 | 14.9 | 3719 |

The controlled measurements are part of the optimisation phase (P10 of
[doc/PLAN.md](doc/PLAN.md)).

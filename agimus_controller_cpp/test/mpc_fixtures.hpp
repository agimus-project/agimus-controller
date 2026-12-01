#pragma once

// Fixtures of the tests that read the Python data (test/python_data) or the
// OCP files (test/resources/ocp), the goal-reaching MPC with its start-up, and
// the hand-built unicycle OCP of agimus_controller/tests/test_mpc_unicycle.py.
// Defined in mpc_fixtures.cpp, the only file that parses the Python data
// (compile RAM, R6).

#include <Eigen/Core>
#include <chrono>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "agimus_controller/mpc.hpp"
#include "agimus_controller/ocp.hpp"
#include "agimus_controller/ocp_params.hpp"
#include "agimus_controller/trajectory_buffer.hpp"
#include "agimus_controller/trajectory_point.hpp"
#include "agimus_controller/warm_start.hpp"

namespace agimus_controller {
struct OcpFile;  // ocp_definition.hpp
}

namespace agimus_controller::test {

/// The models of test/resources/ocp/`name` on the panda.
OcpModels toml_models(const char* name, const OcpParams& params);

/// Writes `text` to a temporary file (named by pid: ctest runs cases in
/// parallel) and loads it with load_ocp_file; the file is removed on return.
OcpFile load_ocp_text(const std::string& text);

// ---- mpc_goal_reaching.toml (test/python_data/README.md) --------------------

struct MpcGoalReachingTick {
  std::chrono::nanoseconds time{0};  // Python's, always 0 (B1)
  Eigen::VectorXd q, v;              // the state given to MPC.run
  int reference_id = -1;
  bool problem_solved = false;
  int nb_iter = 0;
  double kkt = 0.0;
  Eigen::VectorXd u0;
  Eigen::MatrixXd K0;
  Eigen::VectorXd x1;
  Eigen::VectorXd q_next, v_next;  // after MPC.integrate(state, u0)
};

struct MpcGoalReachingData {
  OcpParams params;  // finalized
  std::chrono::nanoseconds dt_ns{0};
  RobotState initial_state;
  std::vector<WeightedTrajectoryPoint> reference;
  // Start-up: the solve without limits warm-started by WarmStartReference.
  bool startup_solved = false;
  int startup_iterations = 0;
  double startup_kkt = 0.0;
  std::vector<Eigen::VectorXd> startup_xs, startup_us;
  std::vector<MpcGoalReachingTick> ticks;
};

/// test/python_data/mpc_goal_reaching.toml, loaded once. Throws
/// std::runtime_error on a missing key.
const MpcGoalReachingData& mpc_goal_reaching_data();

/// test/python_data/mpc_goal_reaching_generic.toml: the same layout as
/// mpc_goal_reaching.toml, with the OCP of ocp_goal_reaching.yaml.
const MpcGoalReachingData& mpc_goal_reaching_generic_data();

// ---- ocp_goal_reaching.toml, inputs only (test/python_data/README.md) -------

/// A solution as ocp_goal_reaching.toml, ocp_goal_reaching_generic.toml and
/// ocp_visual_servoing.toml record it (`[outputs]`).
struct PythonSolution {
  bool problem_solved = false;
  int iterations = 0, qp_iterations = 0;
  double kkt = 0.0;
  std::vector<Eigen::VectorXd> xs, us;
  Eigen::MatrixXd K0;
};

struct GoalReachingData {
  OcpParams params;  // finalized
  /// n_points equal points (visual servoing: one per object_T_frame).
  std::vector<WeightedTrajectoryPoint> reference;
  Eigen::VectorXd x0, warm_start_x, warm_start_u;
  PythonSolution solution;  // Python's
};

/// The inputs (and outputs) of test/python_data/ocp_goal_reaching.toml, loaded
/// once. Throws std::runtime_error on a missing key.
const GoalReachingData& goal_reaching_data();

/// test/python_data/ocp_goal_reaching_generic.toml: the same layout and the
/// same inputs as ocp_goal_reaching.toml, with
/// OCPCrocoGeneric(ocp_goal_reaching.yaml) as the OCP.
const GoalReachingData& goal_reaching_generic_data();

// ---- ocp_collision_avoidance.toml (test/python_data/README.md) --------------

struct CollisionAvoidanceData {
  OcpParams params;  // finalized
  Eigen::VectorXd x0, warm_start_x, warm_start_u;
  /// n_points equal points, one end effector "panda_hand" (target_pose) and
  /// w_collision_avoidance.
  std::vector<WeightedTrajectoryPoint> reference;
  PythonSolution solution;
  /// The collision pair's distance at the solution, per node (n_controls
  /// running, then the terminal one).
  std::vector<double> collision_residuals;
};

/// test/python_data/ocp_collision_avoidance.toml, loaded once. Throws
/// std::runtime_error on a missing key.
const CollisionAvoidanceData& collision_avoidance_data();

// ---- ocp_visual_servoing.toml (test/python_data/README.md) ------------------

struct VisualServoingData : GoalReachingData {
  std::string world_frame, object_frame;  // the input transform's pair
  pinocchio::SE3 world_T_object;          // its value
  // reference: one end effector "panda_hand_tcp_vs" whose pose is
  // object_T_frame.
  pinocchio::SE3 reference_node1;  // node 1's cost reference after the solve
  std::string missing_transform_exception;      // Python's, "AssertionError"
  pinocchio::SE3 reference_zero_weights_node1;  // all-zero w_pose, no transform
};

/// test/python_data/ocp_visual_servoing.toml, loaded once. Throws
/// std::runtime_error on a missing key.
const VisualServoingData& visual_servoing_data();

// ---- ocp_force_feedback.toml (test/python_data/README.md) -------------------

/// One soft-contact case of ocp_force_feedback.toml: x0 ends with the measured
/// contact force.
struct ForceFeedbackCase {
  Eigen::VectorXd x0, warm_start_x, warm_start_u;
  /// n_points points, one end effector "panda_hand_tcp" with a force and
  /// per-point force weights.
  std::vector<WeightedTrajectoryPoint> reference;
  PythonSolution solution;
};

struct ForceFeedbackData {
  OcpParams params;  // finalized
  ForceFeedbackCase soft_contact_3d, soft_contact_1d;
};

/// test/python_data/ocp_force_feedback.toml, loaded once. Throws
/// std::runtime_error on a missing key.
const ForceFeedbackData& force_feedback_data();

// ---- Goal-reaching MPC on the panda (panda_ocp.hpp) -------------------------

/// The setup of mpc_goal_reaching.toml: `models` (default
/// build_goal_reaching_models) on the panda, the shift warm start and a sliding
/// buffer of `capacity` points.
struct GoalReachingMpc {
  std::shared_ptr<Ocp> ocp;
  std::shared_ptr<WarmStartShiftPreviousSolution> warm_start;
  std::shared_ptr<TrajectoryBuffer> buffer;
  std::unique_ptr<Mpc> mpc;
};
GoalReachingMpc make_goal_reaching_mpc(
    const OcpParams& params, std::size_t capacity,
    std::optional<OcpModels> models = std::nullopt);

/// Point k of a reference like that of mpc_goal_reaching.toml: the panda at the
/// "ready" configuration, the hand target moving 5 mm along y per point, id k,
/// time k * dt.
WeightedTrajectoryPoint moving_target_point(int k, std::chrono::nanoseconds dt);

/// The start-up of the ROS node (setup_mpc_initial_guess) and of generate.py's
/// write_mpc_goal_reaching: references of the buffer's first horizon,
/// WarmStartReference from `state`, Ocp::solve_without_limits, then
/// `warm_start.update_previous_solution`. No clear_past. Returns the
/// convergence flag. Throws std::runtime_error if the buffer has no horizon or
/// a step fails.
bool start_up(Mpc& mpc, WarmStart& warm_start, const RobotState& state);

// ---- Unicycle (test_mpc_unicycle.py) ----------------------------------------

/// OCPUnicycle(horizon, dt): horizon - 1 running crocoddyl
/// ActionModelUnicycle nodes (cost weights 1, 1) and a terminal one (100,
/// 100), all with step `dt`; no updaters.
OcpModels unicycle_models(int horizon, double dt);

/// Finalized parameters of OCPUnicycle: `n_controls` nodes of `dt`.
OcpParams unicycle_params(int n_controls, double dt);

/// Python WarmStartUnicycle. x0 = state.q. Without a previous solution: xs =
/// the q of each horizon point, us = 0. Otherwise: xs = the previous states
/// shifted by one with the last horizon q appended, us = the previous
/// controls (not shifted, as Python). Records horizon[0]->q[0] for the port
/// of the reference-trajectory callback.
class WarmStartUnicycle : public WarmStart {
 public:
  WarmStartUnicycle(int n_controls, Eigen::Index nx, Eigen::Index nu);
  Status generate(const RobotState& x0_state,
                  const std::vector<const WeightedTrajectoryPoint*>& horizon,
                  Eigen::VectorXd& x0, std::vector<Eigen::VectorXd>& xs,
                  std::vector<Eigen::VectorXd>& us) override;
  void update_previous_solution(const OcpResults& previous) override;

  double first_reference_q0() const { return first_reference_q0_; }

 private:
  OcpResults previous_;
  bool has_previous_ = false;
  double first_reference_q0_ = -1.0;
};

/// Python unicycle_integrate(q, dq, dt).
Eigen::Vector3d unicycle_integrate(const Eigen::Vector3d& q,
                                   const Eigen::Vector2d& u, double dt);

}  // namespace agimus_controller::test

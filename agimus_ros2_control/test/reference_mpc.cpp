#include "reference_mpc.hpp"

#include <agimus_controller/mpc.hpp>
#include <agimus_controller/ocp_builders.hpp>
#include <agimus_controller/ocp_definition.hpp>
#include <agimus_controller/robot_models.hpp>
#include <agimus_controller/warm_start.hpp>
#include <stdexcept>

#include "agimus_ros2_control/conversions.hpp"
#include "panda_fixtures.hpp"

namespace agimus_ros2_control {

using namespace agimus_controller;

struct ReferenceMpc::Solver {
  std::unique_ptr<RobotModels> models;
  std::shared_ptr<WarmStartShiftPreviousSolution> warm_start;
  std::unique_ptr<Mpc> mpc;
};

ReferenceMpc::ReferenceMpc() : solver_(std::make_unique<Solver>()) {
  RobotModelParameters robot;
  robot.robot_urdf = read_file(kPanda / "urdf" / "panda.urdf");
  robot.srdf = read_file(kPanda / "srdf" / "panda.srdf");
  robot.moving_joint_names = panda_joints();
  robot.collision_as_capsule = true;
  robot.self_collision = false;
  robot.armature = Eigen::VectorXd::Constant(kJoints, 0.1);
  robot.robot_attachment_frame = "robot_attachment_link";
  solver_->models = std::make_unique<RobotModels>(std::move(robot));

  // The parameters' defaults, but max_solve_time.
  OcpParams p;
  p.dt = 0.01;
  p.dt_factor_n_seq.factors = {1};
  p.dt_factor_n_seq.n_steps = {19};
  p.horizon_size = 19;
  p.solver_iters = 10;
  p.callbacks = false;
  p.qp_iters = 100;
  p.use_debug_data = true;
  p.n_threads = 1;
  p.max_solve_time = kMaxSolveTime;
  p.termination_tolerance = 1e-3;
  p.finalize();

  auto ocp = std::make_shared<Ocp>(
      build_models_from_toml(load_ocp_file(kGoalReaching), *solver_->models, p),
      p);
  solver_->warm_start =
      std::make_shared<WarmStartShiftPreviousSolution>(*solver_->models, p);
  const pinocchio::Model& model = solver_->models->robot_model();
  auto point = make_trajectory_point(model.nq, model.nv);
  auto buffer = std::make_shared<TrajectoryBuffer>(p.dt_factor_n_seq, 1000,
                                                   BufferMode::kSliding, point);
  solver_->mpc = std::make_unique<Mpc>(ocp, solver_->warm_start, buffer);

  for (int k = 0; k < 3 * kHorizonPoints; ++k) {
    if (mpc_input_to_point(moving_target_input(k), std::chrono::nanoseconds(0),
                           point) != Status::kOk ||
        solver_->mpc->push_back(point) != Status::kOk) {
      throw std::runtime_error("ReferenceMpc: cannot push input " +
                               std::to_string(k));
    }
  }
  state = make_robot_state(model.nq, model.nv);
  state.q = Eigen::Map<const Eigen::VectorXd>(kQ.data(), kJoints);
  state.v = Eigen::Map<const Eigen::VectorXd>(kV.data(), kJoints);
  start_up(*solver_->mpc, *solver_->warm_start, state, model);
}

ReferenceMpc::~ReferenceMpc() = default;

Status ReferenceMpc::run(std::chrono::nanoseconds now) {
  return solver_->mpc->run(state, now);
}

Status ReferenceMpc::integrate() {
  const Eigen::VectorXd u = feedforward();
  return solver_->mpc->integrate(state, u);
}

const Eigen::MatrixXd& ReferenceMpc::gain() const {
  return solver_->mpc->ocp().results().riccati_gains[0];
}

const Eigen::VectorXd& ReferenceMpc::feedforward() const {
  return solver_->mpc->ocp().results().feed_forward_terms[0];
}

}  // namespace agimus_ros2_control

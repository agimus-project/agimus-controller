#include "agimus_controller/mpc.hpp"

#include <crocoddyl/core/action-base.hpp>
#include <crocoddyl/core/optctrl/shooting.hpp>
#include <crocoddyl/core/state-base.hpp>
#include <stdexcept>
#include <string>

namespace agimus_controller {

using Clock = std::chrono::steady_clock;

Mpc::Mpc(std::shared_ptr<Ocp> ocp, std::shared_ptr<WarmStart> warm_start,
         std::shared_ptr<TrajectoryBuffer> buffer)
    : ocp_(std::move(ocp)),
      warm_start_(std::move(warm_start)),
      buffer_(std::move(buffer)) {
  if (!ocp_ || !warm_start_ || !buffer_) {
    throw std::invalid_argument(
        "Mpc: the ocp, warm_start and buffer pointers must not be null.");
  }
  const std::size_t n = static_cast<std::size_t>(ocp_->n_controls());
  if (buffer_->horizon_indexes().size() != n + 1) {
    throw std::invalid_argument(
        "Mpc: the buffer's horizon has " +
        std::to_string(buffer_->horizon_indexes().size()) +
        " nodes, the OCP needs n_controls + 1 = " + std::to_string(n + 1) +
        ".");
  }
  if (buffer_->horizon_indexes() !=
      compute_horizon_indexes(ocp_->params().dt_factor_n_seq)) {
    throw std::invalid_argument(
        "Mpc: the buffer's horizon indexes differ from those of the OCP's "
        "dt_factor_n_seq.");
  }
  const OcpParams& params = ocp_->params();
  use_debug_data_ = params.use_debug_data;
  step_ = std::chrono::round<std::chrono::nanoseconds>(
      std::chrono::duration<double>(params.timesteps[0]));

  const auto& models = ocp_->problem()->get_runningModels();
  nq_ = static_cast<Eigen::Index>(models[0]->get_state()->get_nq());
  const Eigen::Index nx = ocp_->nx();
  x0_ = Eigen::VectorXd::Zero(nx);
  xs_.assign(n + 1, Eigen::VectorXd::Zero(nx));
  us_.clear();
  for (const auto& model : models) {
    us_.push_back(
        Eigen::VectorXd::Zero(static_cast<Eigen::Index>(model->get_nu())));
  }
  x_ = Eigen::VectorXd::Zero(nx);
  x_next_ = Eigen::VectorXd::Zero(nx);
  debug_data_.ocp = ocp_->debug_data();  // names and sizes
}

Status Mpc::run(const RobotState& state,
                std::chrono::nanoseconds /*now*/) noexcept {
  if (!buffer_->has_horizon()) {
    return Status::kNotEnoughData;  // B2
  }
  Clock::time_point t1;
  if (use_debug_data_) {
    t1 = Clock::now();
  }
  const std::vector<const WeightedTrajectoryPoint*>& horizon =
      buffer_->horizon();
  Status status = ocp_->set_reference_weighted_trajectory(horizon);
  if (status != Status::kOk) {
    return status;
  }
  Clock::time_point t2;
  if (use_debug_data_) {
    t2 = Clock::now();
  }
  status = warm_start_->generate(state, horizon, x0_, xs_, us_);
  if (status != Status::kOk) {
    return status;
  }
  Clock::time_point t3;
  if (use_debug_data_) {
    t3 = Clock::now();
  }
  ocp_->solve(x0_, xs_, us_);  // convergence: debug_data().ocp.problem_solved
  warm_start_->update_previous_solution(ocp_->results());
  const int reference_id = horizon[0]->id;  // before clear_past
  buffer_->clear_past();
  if (use_debug_data_) {
    const Clock::time_point t4 = Clock::now();
    // Same names and sizes as at setup: the copy allocates nothing.
    debug_data_.ocp = ocp_->debug_data();
    debug_data_.reference_id = reference_id;
    debug_data_.duration_iteration = t4 - t1;
    debug_data_.duration_horizon_update = t2 - t1;
    debug_data_.duration_generate_warm_start = t3 - t2;
    debug_data_.duration_ocp_solve = t4 - t3;
  }
  return Status::kOk;
}

Status Mpc::integrate(RobotState& state, const Eigen::VectorXd& u) noexcept {
  const Eigen::Index nx = x_.size();
  if (state.q.size() != nq_ || state.q.size() + state.v.size() != nx ||
      u.size() != us_[0].size()) {
    return Status::kSizeMismatch;
  }
  const Eigen::Index nv = state.v.size();
  x_.head(nq_) = state.q;
  x_.tail(nv) = state.v;
  ocp_->integrate(x_, u, x_next_);
  state.q = x_next_.head(nq_);
  state.v = x_next_.tail(nv);
  state.time += step_;  // B1, A12: the step just integrated
  return Status::kOk;
}

Status Mpc::push_back(const WeightedTrajectoryPoint& point) noexcept {
  return buffer_->push_back(point);
}

bool start_up(Mpc& mpc, WarmStart& warm_start, const RobotState& state,
              const pinocchio::Model& model) {
  if (!mpc.buffer().has_horizon()) {
    throw std::runtime_error("start_up: the buffer has no horizon.");
  }
  const auto& horizon = mpc.buffer().horizon();
  Ocp& ocp = mpc.ocp();
  if (ocp.set_reference_weighted_trajectory(horizon) != Status::kOk) {
    throw std::runtime_error("start_up: set_reference_weighted_trajectory.");
  }
  WarmStartReference reference(model);
  const auto n = static_cast<std::size_t>(ocp.n_controls());
  Eigen::VectorXd x0 = Eigen::VectorXd::Zero(ocp.nx());
  std::vector<Eigen::VectorXd> xs(n + 1, x0);
  std::vector<Eigen::VectorXd> us(n, Eigen::VectorXd::Zero(ocp.nu()));
  if (reference.generate(state, horizon, x0, xs, us) != Status::kOk) {
    throw std::runtime_error("start_up: WarmStartReference::generate.");
  }
  const bool solved = ocp.solve_without_limits(x0, xs, us);
  warm_start.update_previous_solution(ocp.results());
  return solved;
}

}  // namespace agimus_controller

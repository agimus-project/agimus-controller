#pragma once

// The MPC of on_configure, for the tests that compare the controller with it.
// The solver headers stay in reference_mpc.cpp (compile memory).

#include <Eigen/Core>
#include <agimus_controller/status.hpp>
#include <agimus_controller/trajectory_point.hpp>
#include <chrono>
#include <memory>

namespace agimus_ros2_control {

/// The MPC of on_configure, built from the same files and parameters, fed
/// moving_target_input(k) for k < 3 horizons and started up at kQ, kV.
class ReferenceMpc {
 public:
  ReferenceMpc();
  ~ReferenceMpc();

  agimus_controller::Status run(std::chrono::nanoseconds now);
  /// Integrates `state` with the last result's first control.
  agimus_controller::Status integrate();
  /// The last result's first Riccati gain and feed forward.
  const Eigen::MatrixXd& gain() const;
  const Eigen::VectorXd& feedforward() const;

  agimus_controller::RobotState state;

 private:
  struct Solver;
  std::unique_ptr<Solver> solver_;
};

}  // namespace agimus_ros2_control

#pragma once

#include <Eigen/Core>
#include <cstddef>
#include <string>
#include <vector>

#include "agimus_ros2_control/agimus_controller.hpp"

namespace agimus_ros2_control {

using agimus_controller::Status;

/// The solver callback's parts, run on the test thread while the solver
/// thread is idle.
struct AgimusControllerTestAccess {
  static void wait_idle(AgimusController& c) {
    c.solver_.wait_for_trigger_cycle_to_finish();
  }
  static bool before_solve(AgimusController& c) { return c.before_solve(); }
  static Status solve(AgimusController& c) { return c.core_->run(c.state_); }
  static void after_solve(AgimusController& c, Status solved) {
    c.after_solve(solved);
  }
  static void apply_poses(AgimusController& c) { c.apply_poses(); }
  static void publish_debug(AgimusController& c) { c.publish_debug(); }
  static void publish_buffer_size(AgimusController& c) {
    c.publish_buffer_size();
  }
  static std::size_t debug_failed(const AgimusController& c) {
    return c.debug_failed_.load();
  }
  static std::size_t state_unread(const AgimusController& c) {
    return c.state_unread_.load();
  }
  static std::size_t solve_missed(const AgimusController& c) {
    return c.solve_missed_.load();
  }
  static std::size_t clock_stepped_back(const AgimusController& c) {
    return c.clock_stepped_back_.load();
  }
  static bool started(const AgimusController& c) { return c.started_.load(); }
  static bool solving(const AgimusController& c) {
    return c.solver_.is_trigger_cycle_in_progress();
  }
  static void set_contact_force(AgimusController& c) {
    c.core_->set_contact_force(c.state_, c.measured_force_);
  }
  static Eigen::Vector3d contact_force(const AgimusController& c) {
    return c.state_.contact_force;
  }
  // controller_access.cpp: they need the solver's headers.
  /// The rotation of `frame` in the world at the configuration `q`.
  static Eigen::Matrix3d frame_rotation(const AgimusController& c,
                                        const std::string& frame,
                                        const Eigen::VectorXd& q);
  /// Sets the OCP's reference to `horizon` (n_controls + 1 points).
  static Status set_reference(
      AgimusController& c,
      const std::vector<agimus_controller::WeightedTrajectoryPoint>& horizon);
  /// The placement of a collision geometry as configured (not as moved).
  static pinocchio::SE3 configured_placement(AgimusController& c,
                                             const std::string& name);
  /// The first collision constraint's residual at node 0, for the state `x`
  /// held at every node: it follows the geometry's placement.
  static double collision_value(AgimusController& c, const Eigen::VectorXd& x);
};

}  // namespace agimus_ros2_control

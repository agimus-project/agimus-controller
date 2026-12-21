#pragma once

#include <Eigen/Core>
#include <agimus_controller/trajectory_point.hpp>
#include <array>
#include <hardware_interface/loaned_state_interface.hpp>
#include <semantic_components/force_torque_sensor.hpp>
#include <string>
#include <vector>

namespace agimus_ros2_control {

/// LFC's names of the floating base's pose (x y z qx qy qz qw) then twist
/// (linear, angular): state interfaces `<base_state_prefix>/<name>` on Jazzy+,
/// the controller's reference interfaces on Humble.
inline constexpr std::array<const char*, 13> kBaseInterfaceNames = {
    "base_translation_x",      "base_translation_y",
    "base_translation_z",      "base_orientation_qx",
    "base_orientation_qy",     "base_orientation_qz",
    "base_orientation_qw",     "base_linear_velocity_x",
    "base_linear_velocity_y",  "base_linear_velocity_z",
    "base_angular_velocity_x", "base_angular_velocity_y",
    "base_angular_velocity_z"};

/// semantic_components::ForceTorqueSensor's interface names and assignment,
/// its force read as StateReader reads the joints: a missing value is no
/// value (Jazzy's get_forces would return the previous one).
class ForceSensor : public semantic_components::ForceTorqueSensor {
 public:
  using semantic_components::ForceTorqueSensor::ForceTorqueSensor;
  /// The force (force.x, .y, .z), once assigned. False, leaving `force`
  /// untouched, if a value is unavailable or NaN. Never allocates.
  /// @rt read_force
  bool read_force(Eigen::Vector3d& force) const noexcept;
};

/// Reads the robot state from the claimed state interfaces, as LFC does from
/// its reference interfaces (which its JointStateEstimator fills verbatim from
/// these state interfaces).
class StateReader {
 public:
  /// Setup.
  StateReader(std::vector<std::string> joint_names, bool free_flyer,
              std::string base_state_prefix,
              double velocity_filter_coefficient);

  /// `<joint>/position`, `/velocity`, `/effort` per joint, then (Jazzy+, free
  /// flyer) `<base_state_prefix>/base_*`: pose x y z qx qy qz qw, then linear
  /// and angular velocity (LFC's order).
  std::vector<std::string> state_interface_names() const;

  /// Setup: maps each name of state_interface_names() to its index in
  /// `interfaces`, in any order. False if one is missing.
  bool assign(
      const std::vector<hardware_interface::LoanedStateInterface>& interfaces);

  /// Fills `state` (q = [base pose, joints], v = [base twist, joints], sized
  /// by make_robot_state) and `joint_effort` (one per joint). Velocities are
  /// smoothed with LFC's filter, whose state is kept here (zero before the
  /// first read), independent of `state`. `base_references` points to the 13
  /// base values (LFC's order) when the base comes from reference interfaces
  /// (Humble), nullptr otherwise. False, leaving the outputs untouched, if a
  /// value is unavailable or a size is wrong. Never allocates.
  /// @rt read_state
  bool read(
      const std::vector<hardware_interface::LoanedStateInterface>& interfaces,
      const double* base_references, agimus_controller::RobotState& state,
      Eigen::VectorXd& joint_effort) noexcept;

 private:
  std::vector<std::string> joint_names_;
  bool free_flyer_;
  std::string base_state_prefix_;
  double alpha_;
  std::vector<std::string> names_;
  std::vector<std::size_t> index_;  // names_[k] is interfaces[index_[k]]
  std::vector<double> values_;      // scratch, same size as names_
  Eigen::VectorXd velocity_;        // filtered joint velocities
};

}  // namespace agimus_ros2_control

#pragma once

// The controller under test, shared by the test_agimus_controller sources.
// The definitions that instantiate ROS or solver templates are in
// controller_rig.cpp and controller_access.cpp, compiled once.

#include <gmock/gmock.h>

#include <agimus_msgs/msg/mpc_input.hpp>
#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <functional>
#include <lifecycle_msgs/msg/state.hpp>
#include <linear_feedback_controller_msgs/msg/control.hpp>
#include <memory>
#include <string>
#include <vector>

#include "agimus_ros2_control/agimus_controller.hpp"
#include "controller_access.hpp"
#include "panda_fixtures.hpp"

namespace agimus_ros2_control {

using agimus_controller::Status;
using lifecycle_msgs::msg::State;
using linear_feedback_controller_msgs::msg::Control;
using namespace std::chrono_literals;

/// The panda's parameters, as the goal-reaching tests of agimus_controller_cpp
/// (7 arm joints, capsules, no self collision, armature 0.1), plus `extra`.
std::vector<rclcpp::Parameter> panda_parameters(
    const std::string& ocp_file, std::vector<rclcpp::Parameter> extra = {});

/// The controller, initialized outside a controller manager (init differs
/// between Humble and Jazzy). nullptr if init fails. `update_rate` is the
/// controller's own parameter (0: the manager's rate), `manager_rate` the
/// controller manager's.
std::unique_ptr<AgimusController> make_controller(
    std::vector<rclcpp::Parameter> parameters, int update_rate = 0,
    unsigned int manager_rate = 1000);

inline const std::string kVisualServoing =
    (fs::path(TEST_RESOURCES_DIR) / "visual_servoing.toml").string();
inline const std::string kCollisionAvoidance =
    (fs::path(TEST_RESOURCES_DIR) / "collision_avoidance.toml").string();
inline const std::string kForceFeedback1d =
    (fs::path(TEST_RESOURCES_DIR) / "force_feedback_1d.toml").string();
inline const std::string kForceFeedback3d =
    (fs::path(TEST_RESOURCES_DIR) / "force_feedback_3d.toml").string();

// The floating base: pose (x y z qx qy qz qw, 45 degrees about z) then twist
// (linear, angular), under LFC's interface names.
inline const std::array<double, 13> kBase = {0.1,
                                             -0.2,
                                             0.9,
                                             0.0,
                                             0.0,
                                             0.3826834323650898,
                                             0.9238795325112867,
                                             0.05,
                                             -0.02,
                                             0.01,
                                             0.003,
                                             -0.004,
                                             0.02};
inline const std::array<const char*, 13> kBaseNames = {
    "base_translation_x",      "base_translation_y",
    "base_translation_z",      "base_orientation_qx",
    "base_orientation_qy",     "base_orientation_qz",
    "base_orientation_qw",     "base_linear_velocity_x",
    "base_linear_velocity_y",  "base_linear_velocity_z",
    "base_angular_velocity_x", "base_angular_velocity_y",
    "base_angular_velocity_z"};
inline const std::string kBasePrefix = "base";  // base_state_prefix (Jazzy+)
// The force-torque sensor: force then torque, distinct non-zero components.
inline const std::string kSensor = "ft_sensor";
inline const std::array<const char*, 6> kWrenchNames = {
    "force.x", "force.y", "force.z", "torque.x", "torque.y", "torque.z"};
inline const std::array<double, 6> kWrench = {3.0, -5.0, 11.0, 0.7, -0.2, 0.4};

/// kWrench's value for `name`, one of kWrenchNames.
double wrench_value(const std::string& name);

/// kBase's value for `name`, one of kBaseNames.
double base_value(const std::string& name);

/// moving_target_input(k) for the panda on a free flyer: the base first, at
/// kBase's pose.
agimus_msgs::msg::MpcInput free_flyer_input(int k);

/// The controller configured on the panda and active, its state interfaces
/// reading kQ, kV and kEffort (and kBase, with a free flyer; kWrench for the
/// force-torque sensor), its node spun
/// with a test node that publishes mpc_input and records control.
class Rig {
 public:
  explicit Rig(std::vector<rclcpp::Parameter> extra = {},
               const std::string& ocp_file = kGoalReaching,
               bool environment = false);

  /// Publishes input(k) for k in [first, first + count).
  void feed(int first, int count,
            const std::function<agimus_msgs::msg::MpcInput(int)>& input =
                moving_target_input);

  /// One controller-manager cycle of `period`: update only.
  controller_interface::return_type update();

  /// Sets the time of the next update (a clock step, jitter).
  void set_clock(const rclcpp::Time& t) { now_ = t; }

  /// Runs cycles until `done` or `timeout`.
  bool cycle_until(const std::function<bool()>& done,
                   std::chrono::seconds timeout);

  /// The nodes' callbacks only, for `duration`.
  void spin_for(std::chrono::nanoseconds duration);

  const rclcpp::Node::SharedPtr& node() const { return node_; }

  /// Sets the value behind state interface `name`.
  void set_value(const std::string& name, double value);

  std::unique_ptr<AgimusController> controller;
  bool ready = false;
  std::vector<Control> controls;
  // The controller manager's period: ocp.dt by default, a solve each cycle.
  rclcpp::Duration period = rclcpp::Duration::from_nanoseconds(10'000'000);

 private:
  bool spin_until(const std::function<bool()>& done,
                  std::chrono::seconds timeout);
  void assign_state_interfaces();

  rclcpp::Time now_{0, 0};
  Descriptions descriptions_;
  std::vector<std::string> names_;  // of the state interfaces
  std::vector<double> values_;      // behind them
  std::vector<std::shared_ptr<hardware_interface::StateInterface>> storage_;
  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<agimus_msgs::msg::MpcInput>::SharedPtr input_;
  rclcpp::Subscription<Control>::SharedPtr control_;
  // Last: it holds the nodes, released before them.
  rclcpp::executors::SingleThreadedExecutor executor_;
};

inline bool log_has(const std::string& text) {
  return log_text().find(text) != std::string::npos;
}

}  // namespace agimus_ros2_control

#pragma once

// A controller manager with LFC (chained_control), its JointStateEstimator
// and this controller, for test_chained_lfc. The controller manager's
// headers stay in chain_rig.cpp (compile memory).

#include <gmock/gmock.h>

#include <agimus_msgs/msg/mpc_input.hpp>
#include <chrono>
#include <limits>
#include <linear_feedback_controller_msgs/msg/sensor.hpp>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "agimus_ros2_control/agimus_controller.hpp"
#include "agimus_ros2_control/ros_versions.hpp"
#include "panda_fixtures.hpp"

namespace agimus_ros2_control {

using agimus_controller::Status;
using namespace std::chrono_literals;

struct AgimusControllerTestAccess {
  static void wait_idle(AgimusController& c) {
    c.solver_.wait_for_trigger_cycle_to_finish();
  }
  static bool has_control_publisher(const AgimusController& c) {
    return c.control_publisher_ != nullptr;
  }
  /// The claimed command interfaces (LFC's control references) by name.
  static std::map<std::string, double> commands(const AgimusController& c) {
    std::map<std::string, double> values;
    for (const auto& command : c.command_interfaces_) {
#if CONTROLLER_INTERFACE_VERSION_AT_LEAST(4, 0, 0)
      values[command.get_name()] = command.get_optional().value_or(
          std::numeric_limits<double>::quiet_NaN());
#else
      values[command.get_name()] = command.get_value();
#endif
    }
    return values;
  }
  static bool before_solve(AgimusController& c) { return c.before_solve(); }
  static Status solve(AgimusController& c) { return c.core_->run(c.state_); }
  static void after_solve(AgimusController& c, Status solved) {
    c.after_solve(solved);
  }
};

inline const std::string kLfc = "linear_feedback_controller";
inline const std::string kEstimator = "joint_state_estimator";
inline const std::string kAgimus = "agimus";
inline const std::string kStamp = kLfc + "/control/stamp";

struct TestControllerManager;  // chain_rig.cpp

/// A controller manager at 1 kHz on the mock panda with LFC
/// (chained_control), LFC's JointStateEstimator and this controller
/// (lfc_chained), all three active. The loop runs on the test thread, cycle
/// by cycle. Jazzy's manager gives the controllers its own clock's time, so
/// the cycles run on the node's clock in both.
class ChainRig {
 public:
  ChainRig();
  ~ChainRig();

  /// One controller-manager cycle (read, update, write) at the node's time,
  /// which it returns.
  rclcpp::Time cycle();

  /// The nodes' callbacks only, for `duration`.
  void spin_for(std::chrono::nanoseconds duration);

  /// Publishes moving_target_input(k) for k in [0, count).
  void feed(int count);

  std::map<std::string, double> commands() const {
    return AgimusControllerTestAccess::commands(*controller);
  }

  /// Cycles until control/stamp is set; the cycle's time, or nullopt.
  std::optional<rclcpp::Time> cycle_until_control(std::chrono::seconds timeout);

  AgimusController* controller = nullptr;  // owned by the controller manager
  std::vector<double> x0_stamps;           // of ocp_x0, in seconds
  bool ready = false;

 private:
  const rclcpp::Duration kPeriod =
      rclcpp::Duration::from_nanoseconds(1'000'000);
  Descriptions descriptions_;
  rclcpp::Node::SharedPtr rsp_;
  rclcpp::executors::SingleThreadedExecutor rsp_executor_;
  std::thread rsp_thread_;
  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<agimus_msgs::msg::MpcInput>::SharedPtr input_;
  rclcpp::Subscription<linear_feedback_controller_msgs::msg::Sensor>::SharedPtr
      x0_;
  std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  std::unique_ptr<TestControllerManager> cm_;
};

}  // namespace agimus_ros2_control

#pragma once

#include <Eigen/Core>
#include <agimus_controller/mpc.hpp>
#include <agimus_controller/robot_models.hpp>
#include <agimus_controller/warm_start.hpp>
#include <agimus_msgs/msg/mpc_input.hpp>
#include <atomic>
#include <cstddef>
#include <linear_feedback_controller_msgs/msg/control.hpp>
#include <memory>
#include <realtime_tools/async_function_handler.hpp>
#include <realtime_tools/realtime_publisher.hpp>

#include "agimus_ros2_control/agimus_ros2_control_parameters.hpp"
#include "agimus_ros2_control/input_slots.hpp"
#include "agimus_ros2_control/state_reader.hpp"
#include "controller_interface/controller_interface.hpp"

namespace agimus_ros2_control {

class AgimusController : public controller_interface::ControllerInterface {
 public:
  controller_interface::CallbackReturn on_init() override;
  controller_interface::InterfaceConfiguration command_interface_configuration()
      const override;
  controller_interface::InterfaceConfiguration state_interface_configuration()
      const override;
  controller_interface::CallbackReturn on_configure(
      const rclcpp_lifecycle::State& previous_state) override;
  controller_interface::CallbackReturn on_cleanup(
      const rclcpp_lifecycle::State& previous_state) override;
  controller_interface::CallbackReturn on_activate(
      const rclcpp_lifecycle::State& previous_state) override;
  controller_interface::CallbackReturn on_deactivate(
      const rclcpp_lifecycle::State& previous_state) override;
  /// Reads the state and wakes the solver thread, when it is idle.
  controller_interface::return_type update(
      const rclcpp::Time& time, const rclcpp::Duration& period) override;

 private:
  friend struct AgimusControllerTestAccess;  // test_agimus_controller.cpp

  /// The solver thread's cycle: before_solve, Mpc::run, after_solve.
  void solver_cycle();
  /// Drains the inputs into the buffer, starts the MPC once, keeps the buffer
  /// level as the Python node and, with constant_delay, publishes the
  /// previous result and integrates the state. False: no solve this cycle.
  bool before_solve();
  /// Fills the control from the solve and publishes it (constant_delay:
  /// keeps it for the next cycle).
  void after_solve(agimus_controller::Status solved) noexcept;
  void publish_control() noexcept;
  /// Python buffer_has_enough_data: buffer length * dt >= ratio * total_time.
  bool has_horizons(double ratio) const noexcept;
  /// The 1 Hz timer: logs what the real-time path counted.
  void log_diagnostics(const InputSlots& slots, std::size_t& dropped);

  std::shared_ptr<ParamListener> param_listener_;

  // Built by on_configure, committed together at its end.
  Params params_;
  std::unique_ptr<agimus_controller::RobotModels> robot_models_;
  std::shared_ptr<agimus_controller::WarmStartShiftPreviousSolution>
      warm_start_;
  std::unique_ptr<agimus_controller::Mpc> mpc_;
  // Shared with the mpc_input callback, which may outlive a cleanup.
  std::shared_ptr<InputSlots> input_slots_;
  std::unique_ptr<StateReader> state_reader_;
  rclcpp::Subscription<agimus_msgs::msg::MpcInput>::SharedPtr
      mpc_input_subscription_;
  std::unique_ptr<realtime_tools::RealtimePublisher<
      linear_feedback_controller_msgs::msg::Control>>
      control_publisher_;
  rclcpp::TimerBase::SharedPtr diagnostics_timer_;

  // Real-time data, sized by on_configure. The state is written by update
  // while the solver thread is idle, then read by the solver thread.
  agimus_controller::RobotState state_;
  rclcpp::Time state_stamp_;
  Eigen::VectorXd joint_effort_;
  linear_feedback_controller_msgs::msg::Control control_msg_;
  Eigen::VectorXd previous_feedforward_;  // constant_delay
  bool pending_control_ = false;          // constant_delay: control_msg_ unsent
  bool activated_ = false;  // since configure: no second activation

  // Set by the real-time path, logged by diagnostics_timer_.
  std::atomic<bool> active_{false};
  std::atomic<bool> started_{false};
  std::atomic<bool> buffer_low_{false};
  std::atomic<bool> buffer_empty_{false};
  std::atomic<std::size_t> buffer_size_{0};
  std::atomic<std::size_t> buffer_full_{0};
  std::atomic<std::size_t> publish_skipped_{0};
  std::atomic<std::size_t> state_unread_{0};
  std::atomic<std::size_t> solve_failed_{0};

  // Last: destroyed first, so that its thread stops before what it uses.
  realtime_tools::AsyncFunctionHandler<controller_interface::return_type>
      solver_;
};

}  // namespace agimus_ros2_control

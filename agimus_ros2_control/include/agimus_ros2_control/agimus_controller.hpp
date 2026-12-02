#pragma once

#include <agimus_controller/mpc.hpp>
#include <agimus_controller/robot_models.hpp>
#include <agimus_controller/warm_start.hpp>
#include <agimus_msgs/msg/mpc_input.hpp>
#include <linear_feedback_controller_msgs/msg/control.hpp>
#include <memory>

#include "agimus_ros2_control/agimus_ros2_control_parameters.hpp"
#include "agimus_ros2_control/input_slots.hpp"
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
  controller_interface::return_type update(
      const rclcpp::Time& time, const rclcpp::Duration& period) override;

 private:
  std::shared_ptr<ParamListener> param_listener_;
  Params params_;

  // Built by on_configure, in this order.
  std::unique_ptr<agimus_controller::RobotModels> robot_models_;
  std::shared_ptr<agimus_controller::Ocp> ocp_;
  std::shared_ptr<agimus_controller::WarmStartShiftPreviousSolution>
      warm_start_;
  std::shared_ptr<agimus_controller::TrajectoryBuffer> buffer_;
  std::unique_ptr<agimus_controller::Mpc> mpc_;
  std::unique_ptr<InputSlots> input_slots_;
  linear_feedback_controller_msgs::msg::Control control_msg_;
  rclcpp::Subscription<agimus_msgs::msg::MpcInput>::SharedPtr
      mpc_input_subscription_;
};

}  // namespace agimus_ros2_control

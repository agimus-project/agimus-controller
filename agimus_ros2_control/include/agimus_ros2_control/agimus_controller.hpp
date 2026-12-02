#pragma once

#include <memory>

#include "agimus_ros2_control/agimus_ros2_control_parameters.hpp"
#include "controller_interface/controller_interface.hpp"

namespace agimus_ros2_control {

class AgimusController : public controller_interface::ControllerInterface {
 public:
  controller_interface::CallbackReturn on_init() override;
  controller_interface::InterfaceConfiguration command_interface_configuration()
      const override;
  controller_interface::InterfaceConfiguration state_interface_configuration()
      const override;
  controller_interface::return_type update(
      const rclcpp::Time& time, const rclcpp::Duration& period) override;

 private:
  std::shared_ptr<ParamListener> param_listener_;
};

}  // namespace agimus_ros2_control

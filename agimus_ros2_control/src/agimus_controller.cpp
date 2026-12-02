#include "agimus_ros2_control/agimus_controller.hpp"

#include "pluginlib/class_list_macros.hpp"

namespace agimus_ros2_control {

controller_interface::CallbackReturn AgimusController::on_init() {
  try {
    param_listener_ = std::make_shared<ParamListener>(get_node());
  } catch (const std::exception& e) {
    RCLCPP_ERROR(get_node()->get_logger(), "Parameters: %s", e.what());
    return controller_interface::CallbackReturn::ERROR;
  }
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration
AgimusController::command_interface_configuration() const {
  return {controller_interface::interface_configuration_type::NONE, {}};
}

controller_interface::InterfaceConfiguration
AgimusController::state_interface_configuration() const {
  return {controller_interface::interface_configuration_type::NONE, {}};
}

controller_interface::return_type AgimusController::update(
    const rclcpp::Time& /*time*/, const rclcpp::Duration& /*period*/) {
  return controller_interface::return_type::OK;
}

}  // namespace agimus_ros2_control

PLUGINLIB_EXPORT_CLASS(agimus_ros2_control::AgimusController,
                       controller_interface::ControllerInterface)

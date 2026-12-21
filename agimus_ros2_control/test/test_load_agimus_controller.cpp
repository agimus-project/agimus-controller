#include <gmock/gmock.h>

#include <memory>

#include "controller_manager/controller_manager.hpp"
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "rclcpp/utilities.hpp"

// ros2_controllers' test_load_* pattern (joint_state_broadcaster), without
// minimal_robot_urdf: its test hardware plugins are not in the nix ROS sets
// (Humble's ResourceManager then throws). Loading needs no hardware, and this
// constructor is the same on Humble and Jazzy.
TEST(TestLoadAgimusController, load_controller) {
  rclcpp::init(0, nullptr);

  controller_manager::ControllerManager cm(
      std::make_shared<rclcpp::executors::SingleThreadedExecutor>(),
      "test_controller_manager");
  // on_init needs the parameters without default.
  cm.set_parameter(rclcpp::Parameter("test_agimus.params_file", PARAMS_FILE));

  ASSERT_NE(
      cm.load_controller("test_agimus", "agimus_ros2_control/AgimusController"),
      nullptr);

  rclcpp::shutdown();
}

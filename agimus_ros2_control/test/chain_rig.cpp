#include "chain_rig.hpp"

#include <atomic>
#include <fstream>
#include <iomanip>
#include <sstream>

#include "controller_manager/controller_manager.hpp"
#include "controller_manager_msgs/srv/switch_controller.hpp"

namespace agimus_ros2_control {

std::string number(double value) {
  std::ostringstream s;
  s << std::setprecision(17) << value;
  return s.str();
}

/// The panda with a mock_components system on its 7 arm joints: effort
/// commands, states at kQ, kV and kEffort. disable_commands: LFC's efforts
/// leave the states unchanged.
std::string hardware_urdf() {
  std::string urdf =
      with_sensor_frame(read_file(kPanda / "urdf" / "panda.urdf"));
  std::string block =
      "<ros2_control name=\"panda_mock\" type=\"system\">\n"
      "  <hardware>\n"
      "    <plugin>mock_components/GenericSystem</plugin>\n"
      "    <param name=\"disable_commands\">true</param>\n"
      "  </hardware>\n";
  for (int j = 0; j < kJoints; ++j) {
    const auto state = [&](const char* name, double value) {
      return std::string("    <state_interface name=\"") + name +
             "\"><param name=\"initial_value\">" + number(value) +
             "</param></state_interface>\n";
    };
    block += "  <joint name=\"panda_joint" + std::to_string(j + 1) +
             "\">\n"
             "    <command_interface name=\"effort\"/>\n" +
             state("position", kQ[j]) + state("velocity", kV[j]) +
             state("effort", kEffort[j]) + "  </joint>\n";
  }
  block += "</ros2_control>\n";
  urdf.insert(urdf.rfind("</robot>"), block);
  return urdf;
}

/// The three controllers' parameters: LFC chained, LFC's JointStateEstimator
/// forwarding the hardware state into LFC's state references, and this
/// controller as Task 6's rig (no velocity filter, deterministic solves).
std::string parameters_yaml() {
  const auto list = [](const std::string& prefix, const char* suffix) {
    std::string s = "[";
    for (const auto& j : panda_joints()) {
      s += (s.size() > 1 ? ", " : "") + prefix + j + suffix;
    }
    return s + "]";
  };
  std::string estimator_states;
  std::string estimator_commands;
  for (const char* type : {"/position", "/velocity", "/effort"}) {
    for (const auto& j : panda_joints()) {
      estimator_states += (estimator_states.empty() ? "" : ", ") + j + type;
      estimator_commands +=
          (estimator_commands.empty() ? "" : ", ") + kLfc + "/" + j + type;
    }
  }
  std::string gains;
  for (const auto& j : panda_joints()) {
    gains += "    " + j + ": {p: 100.0, d: 10.0}\n";
  }
  return kLfc +
         ":\n  ros__parameters:\n    moving_joint_names: " + list("", "") +
         "\n" + gains +
         "    robot_has_free_flyer: false\n"
         "    pd_to_lf_transition_duration: 0.05\n"
         "    remove_gravity_compensation_effort: false\n"
         "    chained_control: true\n"
         "    chainable_controller:\n"
         "      command_interfaces: " +
         list("", "/effort") + "\n" + kEstimator +
         ":\n  ros__parameters:\n    state_interfaces: [" + estimator_states +
         "]\n    command_interfaces: [" + estimator_commands + "]\n" + kAgimus +
         ":\n  ros__parameters:\n    ocp:\n"
         "      definition_file: " +
         kGoalReaching +
         "\n      max_solve_time: " + std::to_string(kMaxSolveTime) +
         "\n    moving_joint_names: " + list("", "") +
         "\n    self_collision: false\n    collision_as_capsule: true\n"
         "    joint_velocity_filter_coefficient: 1.0\n"
         "    lfc_chained: true\n"
         "    lfc_name: " +
         kLfc + "\n";
}

/// add_controller ignores `<name>.params_file`: the spec is given here.
struct TestControllerManager : controller_manager::ControllerManager {
  using controller_manager::ControllerManager::add_controller_impl;
  using controller_manager::ControllerManager::ControllerManager;
};

ChainRig::ChainRig()
    : descriptions_(true, true),
      rsp_(std::make_shared<rclcpp::Node>(
          "robot_state_publisher",
          rclcpp::NodeOptions()
              .automatically_declare_parameters_from_overrides(true)
              .parameter_overrides({{"robot_description", hardware_urdf()}}))),
      node_(std::make_shared<rclcpp::Node>("test_chain_rig")),
      executor_(std::make_shared<rclcpp::executors::SingleThreadedExecutor>()) {
  // LFC's on_init asks robot_state_publisher for robot_description.
  rsp_executor_.add_node(rsp_);
  rsp_thread_ = std::thread([this] { rsp_executor_.spin(); });

  auto options = controller_manager::get_cm_node_options();
  options.parameter_overrides().emplace_back("update_rate", 1000);
#if CONTROLLER_INTERFACE_VERSION_AT_LEAST(4, 0, 0)
  cm_ = std::make_unique<TestControllerManager>(
      executor_, hardware_urdf(), true, "controller_manager", "", options);
#else
  cm_ = std::make_unique<TestControllerManager>(
      std::make_unique<hardware_interface::ResourceManager>(hardware_urdf(),
                                                            true, true),
      executor_, "controller_manager", "", options);
#endif
  const fs::path params = fs::temp_directory_path() / "agimus_chain.yaml";
  std::ofstream(params) << parameters_yaml();
  for (const auto& name : {kLfc, kEstimator}) {
    cm_->set_parameter(
        rclcpp::Parameter(name + ".params_file", params.string()));
  }

  // Not through pluginlib: the test reads the instance it links. The
  // controller manager owns it, as the others.
  controller_manager::ControllerSpec spec;
  auto agimus = std::make_shared<AgimusController>();
  controller = agimus.get();
  spec.c = agimus;
  spec.info.name = kAgimus;
  spec.info.type = "agimus_ros2_control/AgimusController";
  spec.info.parameters_files = {params.string()};
  if (!cm_->add_controller_impl(spec) ||
      !cm_->load_controller(kLfc,
                            "linear_feedback_controller/"
                            "LinearFeedbackController") ||
      !cm_->load_controller(kEstimator,
                            "linear_feedback_controller/"
                            "JointStateEstimator")) {
    ADD_FAILURE() << "load\n" << log_text();
    return;
  }
  for (const auto& name : {kLfc, kEstimator, kAgimus}) {
    if (cm_->configure_controller(name) !=
        controller_interface::return_type::OK) {
      ADD_FAILURE() << "configure " << name << "\n" << log_text();
      return;
    }
  }

  // switch_controller waits for the loop to do the switch.
  std::atomic<bool> switching{true};
  std::thread loop([&] {
    while (switching) {
      cycle();
      std::this_thread::sleep_for(1ms);
    }
  });
  const auto switched = cm_->switch_controller(
      {kLfc, kEstimator, kAgimus}, {},
      controller_manager_msgs::srv::SwitchController::Request::STRICT, true,
      rclcpp::Duration(5s));
  switching = false;
  loop.join();
  if (switched != controller_interface::return_type::OK) {
    ADD_FAILURE() << "switch\n" << log_text();
    return;
  }

  executor_->add_node(node_);
  input_ = node_->create_publisher<agimus_msgs::msg::MpcInput>(
      "mpc_input", rclcpp::QoS(1000).best_effort());
  // The stamp the topic mode would carry (ocp_x0 is the control's
  // initial_state).
  x0_ =
      node_->create_subscription<linear_feedback_controller_msgs::msg::Sensor>(
          "ocp_x0", rclcpp::QoS(10).best_effort(),
          [this](const linear_feedback_controller_msgs::msg::Sensor& msg) {
            x0_stamps.push_back(rclcpp::Time(msg.header.stamp).seconds());
          });
  const auto deadline = std::chrono::steady_clock::now() + 5s;
  while (input_->get_subscription_count() == 0 ||
         x0_->get_publisher_count() == 0) {
    if (std::chrono::steady_clock::now() > deadline) return;
    spin_for(10ms);
  }
  ready = true;
}

ChainRig::~ChainRig() {
  cm_.reset();
  rsp_executor_.cancel();
  rsp_thread_.join();
}

rclcpp::Time ChainRig::cycle() {
  const rclcpp::Time now = cm_->now();
  cm_->read(now, kPeriod);
  cm_->update(now, kPeriod);
  cm_->write(now, kPeriod);
  return now;
}

void ChainRig::spin_for(std::chrono::nanoseconds duration) {
  const auto end = std::chrono::steady_clock::now() + duration;
  do {
    executor_->spin_some();
    std::this_thread::sleep_for(1ms);
  } while (std::chrono::steady_clock::now() < end);
}

void ChainRig::feed(int count) {
  for (int k = 0; k < count; ++k) {
    input_->publish(moving_target_input(k));
    spin_for(2ms);
  }
  spin_for(200ms);
}

std::optional<rclcpp::Time> ChainRig::cycle_until_control(
    std::chrono::seconds timeout) {
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (std::chrono::steady_clock::now() < deadline) {
    const rclcpp::Time now = cycle();
    if (!std::isnan(commands().at(kStamp))) return now;
    std::this_thread::sleep_for(1ms);
  }
  return std::nullopt;
}

}  // namespace agimus_ros2_control

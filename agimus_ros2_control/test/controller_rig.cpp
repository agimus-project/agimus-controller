#include "controller_rig.hpp"

#include <thread>

#include "agimus_ros2_control/ros_versions.hpp"
#include "hardware_interface/loaned_state_interface.hpp"
#include "state_interface.hpp"

namespace agimus_ros2_control {

std::vector<rclcpp::Parameter> panda_parameters(
    const std::string& ocp_file, std::vector<rclcpp::Parameter> extra) {
  std::vector<std::string> joints;
  for (int i = 1; i <= 7; ++i)
    joints.push_back("panda_joint" + std::to_string(i));
  std::vector<rclcpp::Parameter> p = {
      rclcpp::Parameter("ocp.definition_file", ocp_file),
      rclcpp::Parameter("moving_joint_names", joints),
      rclcpp::Parameter("self_collision", false),
      rclcpp::Parameter("collision_as_capsule", true),
  };
  p.insert(p.end(), extra.begin(), extra.end());
  return p;
}

std::unique_ptr<AgimusController> make_controller(
    std::vector<rclcpp::Parameter> parameters, int update_rate,
    unsigned int manager_rate) {
  auto controller = std::make_unique<AgimusController>();
  parameters.emplace_back("update_rate", update_rate);
  // As the controller manager.
  const auto options =
      rclcpp::NodeOptions()
          .allow_undeclared_parameters(true)
          .automatically_declare_parameters_from_overrides(true)
          .parameter_overrides(parameters);
#if CONTROLLER_INTERFACE_VERSION_AT_LEAST(4, 0, 0)
  controller_interface::ControllerInterfaceParams params;
  params.controller_name = "test_agimus";
  // As the controller manager: its own rate in both; configure then reads
  // the controller's `update_rate` (0: the manager's).
  params.update_rate = manager_rate;
  params.controller_manager_update_rate = manager_rate;
  params.node_options = options;
  const auto ret = controller->init(params);
#else
  const auto ret = controller->init("test_agimus", "", options);
#endif
  if (ret != controller_interface::return_type::OK) return nullptr;
  return controller;
}

double wrench_value(const std::string& name) {
  const auto it = std::find(kWrenchNames.begin(), kWrenchNames.end(), name);
  EXPECT_NE(it, kWrenchNames.end()) << name;
  return it == kWrenchNames.end()
             ? 0.0
             : kWrench[static_cast<std::size_t>(it - kWrenchNames.begin())];
}

double base_value(const std::string& name) {
  const auto it = std::find(kBaseNames.begin(), kBaseNames.end(), name);
  EXPECT_NE(it, kBaseNames.end()) << name;
  return it == kBaseNames.end()
             ? 0.0
             : kBase[static_cast<std::size_t>(it - kBaseNames.begin())];
}

agimus_msgs::msg::MpcInput free_flyer_input(int k) {
  auto m = moving_target_input(k);
  m.q.insert(m.q.begin(), kBase.begin(), kBase.begin() + 7);
  for (auto* v : {&m.qdot, &m.qddot, &m.w_qddot, &m.robot_effort}) {
    v->insert(v->begin(), 6, 0.0);
  }
  m.w_q.insert(m.w_q.begin(), 6, 0.01);
  m.w_qdot.insert(m.w_qdot.begin(), 6, 0.01);
  m.w_robot_effort.insert(m.w_robot_effort.begin(), 6, 1e-4);
  return m;
}

Rig::Rig(std::vector<rclcpp::Parameter> extra, const std::string& ocp_file,
         bool environment)
    : descriptions_(true, true, environment),
      node_(std::make_shared<rclcpp::Node>("test_rig")) {
  extra.emplace_back("ocp.max_solve_time", kMaxSolveTime);
  extra.emplace_back("joint_velocity_filter_coefficient", 1.0);  // no filter
  controller = make_controller(panda_parameters(ocp_file, extra));
  if (!controller ||
      controller->configure().id() != State::PRIMARY_STATE_INACTIVE) {
    return;
  }
  assign_state_interfaces();
#if !CONTROLLER_INTERFACE_VERSION_AT_LEAST(4, 0, 0)
  // Humble: the base references are exported, free flyer or not (the
  // controller manager refuses a chainable controller that exports none);
  // with a free flyer, the estimator fills them, chained.
  auto references = controller->export_reference_interfaces();
  EXPECT_EQ(references.size(), kBaseNames.size());
  if (references.size() != kBaseNames.size()) return;
  for (auto& reference : references) {
    reference.set_value(base_value(reference.get_interface_name()));
  }
  if (controller->get_node()->get_parameter("free_flyer").as_bool()) {
    controller->set_chained_mode(true);
  }
#endif
  if (controller->get_node()->activate().id() != State::PRIMARY_STATE_ACTIVE) {
    return;
  }
  executor_.add_node(controller->get_node()->get_node_base_interface());
  executor_.add_node(node_);
  input_ = node_->create_publisher<agimus_msgs::msg::MpcInput>(
      "mpc_input", rclcpp::QoS(1000).best_effort());
  control_ = node_->create_subscription<Control>(
      "control", rclcpp::QoS(1000).best_effort(),
      [this](const Control& msg) { controls.push_back(msg); });
  ready = spin_until(
      [this] {
        return input_->get_subscription_count() > 0 &&
               control_->get_publisher_count() > 0;
      },
      5s);
}

void Rig::feed(int first, int count,
               const std::function<agimus_msgs::msg::MpcInput(int)>& input) {
  for (int k = first; k < first + count; ++k) {
    input_->publish(input(k));
    spin_for(2ms);
  }
  spin_for(200ms);
}

controller_interface::return_type Rig::update() {
  const auto ret = controller->update(now_, period);
  now_ += period;
  return ret;
}

bool Rig::cycle_until(const std::function<bool()>& done,
                      std::chrono::seconds timeout) {
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (!done()) {
    if (std::chrono::steady_clock::now() > deadline) return false;
    update();
    spin_for(1ms);
  }
  return true;
}

void Rig::spin_for(std::chrono::nanoseconds duration) {
  const auto end = std::chrono::steady_clock::now() + duration;
  do {
    executor_.spin_some();
    std::this_thread::sleep_for(1ms);
  } while (std::chrono::steady_clock::now() < end);
}

void Rig::set_value(const std::string& name, double value) {
  const auto it = std::find(names_.begin(), names_.end(), name);
  ASSERT_NE(it, names_.end()) << name;
  const auto i = static_cast<std::size_t>(it - names_.begin());
  values_[i] = value;
  write(*storage_[i], value);
}

bool Rig::spin_until(const std::function<bool()>& done,
                     std::chrono::seconds timeout) {
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (!done()) {
    if (std::chrono::steady_clock::now() > deadline) return false;
    spin_for(10ms);
  }
  return true;
}

void Rig::assign_state_interfaces() {
  names_ = controller->state_interface_configuration().names;
  const auto& names = names_;
  values_.assign(names.size(), 0.0);
  std::vector<hardware_interface::LoanedStateInterface> loans;
  for (std::size_t i = 0; i < names.size(); ++i) {
    const auto slash = names[i].rfind('/');
    const std::string joint = names[i].substr(0, slash);
    const std::string type = names[i].substr(slash + 1);
    const auto j = static_cast<std::size_t>(joint.back() - '1');
    values_[i] = joint == kSensor       ? wrench_value(type)
                 : joint == kBasePrefix ? base_value(type)
                 : type == "position"   ? kQ[j]
                 : type == "velocity"   ? kV[j]
                                        : kEffort[j];
    storage_.push_back(make_state_interface(joint, type, &values_[i]));
#if CONTROLLER_INTERFACE_VERSION_AT_LEAST(4, 27, 0)
    loans.emplace_back(storage_.back());
#else
    loans.emplace_back(*storage_.back());
#endif
  }
  controller->assign_interfaces({}, std::move(loans));
}

}  // namespace agimus_ros2_control

#include "agimus_ros2_control/agimus_controller.hpp"

#include <agimus_controller/ocp_builders.hpp>
#include <agimus_controller/ocp_definition.hpp>
#include <algorithm>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <chrono>
#include <crocoddyl/core/optctrl/shooting.hpp>
#include <iterator>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "agimus_ros2_control/conversions.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "std_msgs/msg/string.hpp"

namespace agimus_ros2_control {

using controller_interface::CallbackReturn;

/// `package://<pkg>/<path>` through ament_index (throws if <pkg> is not
/// found), anything else as a plain path.
std::string resolve_package_uri(const std::string& uri) {
  const std::string prefix = "package://";
  if (uri.rfind(prefix, 0) != 0) return uri;
  const std::string rest = uri.substr(prefix.size());
  const std::size_t slash = rest.find('/');
  const std::string path = slash == std::string::npos ? "" : rest.substr(slash);
  return ament_index_cpp::get_package_share_directory(rest.substr(0, slash)) +
         path;
}

/// Reads one message of each transient-local std_msgs/String topic into its
/// string, on a node and executor of its own (never the controller manager's),
/// for at most `timeout`. Returns the topics that sent nothing.
std::vector<std::string> read_descriptions(
    const rclcpp::Node::SharedPtr& node,
    const std::vector<std::pair<std::string, std::string*>>& topics,
    std::chrono::duration<double> timeout) {
  const auto qos = rclcpp::QoS(1).transient_local().reliable();
  std::vector<char> received(topics.size(), 0);
  std::vector<rclcpp::Subscription<std_msgs::msg::String>::SharedPtr> subs;
  for (std::size_t i = 0; i < topics.size(); ++i) {
    subs.push_back(node->create_subscription<std_msgs::msg::String>(
        topics[i].first, qos,
        [&topics, &received, i](const std_msgs::msg::String& msg) {
          *topics[i].second = msg.data;
          received[i] = 1;
        }));
  }
  rclcpp::ExecutorOptions options;
  options.context = node->get_node_base_interface()->get_context();
  rclcpp::executors::SingleThreadedExecutor executor(options);
  executor.add_node(node);
  const auto deadline =
      std::chrono::steady_clock::now() +
      std::chrono::duration_cast<std::chrono::nanoseconds>(timeout);
  while (std::count(received.begin(), received.end(), 0) > 0 &&
         std::chrono::steady_clock::now() < deadline &&
         rclcpp::ok(options.context)) {
    // spin_once waits for work (up to 10 ms): no busy loop.
    executor.spin_once(std::chrono::milliseconds(10));
  }
  std::vector<std::string> missing;
  for (std::size_t i = 0; i < topics.size(); ++i) {
    if (!received[i]) missing.push_back(topics[i].first);
  }
  return missing;
}

/// The entries of `names` but the empty ones (R4: the Python node's [""]).
std::vector<std::string> non_empty(const std::vector<std::string>& names) {
  std::vector<std::string> out;
  std::copy_if(names.begin(), names.end(), std::back_inserter(out),
               [](const std::string& n) { return !n.empty(); });
  return out;
}

CallbackReturn AgimusController::on_init() {
  try {
    param_listener_ = std::make_shared<ParamListener>(get_node());
  } catch (const std::exception& e) {
    RCLCPP_ERROR(get_node()->get_logger(), "Parameters: %s", e.what());
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration
AgimusController::command_interface_configuration() const {
  return {controller_interface::interface_configuration_type::NONE, {}};
}

controller_interface::InterfaceConfiguration
AgimusController::state_interface_configuration() const {
  return {controller_interface::interface_configuration_type::NONE, {}};
}

CallbackReturn AgimusController::on_configure(
    const rclcpp_lifecycle::State& /*previous_state*/) {
  using namespace agimus_controller;
  const auto logger = get_node()->get_logger();
  mpc_input_subscription_.reset();
  const char* step = "parameters";
  try {
    params_ = param_listener_->get_params();
    const std::vector<std::string> pair_names =
        non_empty(params_.collision_pairs_names);
    const bool needs_environment =
        !pair_names.empty() ||
        !non_empty(params_.moving_geometries_names).empty();

    step = "descriptions";
    RobotModelParameters robot;
    std::vector<std::pair<std::string, std::string*>> topics = {
        {"/robot_description", &robot.robot_urdf},
        {"/robot_srdf_description", &robot.srdf}};
    if (needs_environment) {
      topics.emplace_back("/environment_description", &robot.env_urdf);
    }
    const auto node = std::make_shared<rclcpp::Node>(
        std::string(get_node()->get_name()) + "_descriptions",
        get_node()->get_namespace(),
        rclcpp::NodeOptions()
            .context(get_node()->get_node_base_interface()->get_context())
            .use_global_arguments(false)
            .start_parameter_services(false)
            .start_parameter_event_publisher(false));
    const std::vector<std::string> missing = read_descriptions(
        node, topics,
        std::chrono::duration<double>(params_.description_timeout));
    if (!missing.empty()) {
      std::string names;
      for (const auto& m : missing) names += (names.empty() ? "" : ", ") + m;
      RCLCPP_ERROR(logger, "on_configure: no message after %.3f s on %s",
                   params_.description_timeout, names.c_str());
      return CallbackReturn::ERROR;
    }

    step = "robot models";
    robot.moving_joint_names = params_.moving_joint_names;
    robot.q0 = Eigen::Map<const Eigen::VectorXd>(
        params_.q0.data(), static_cast<Eigen::Index>(params_.q0.size()));
    robot.free_flyer = params_.free_flyer;
    robot.collision_as_capsule = params_.collision_as_capsule;
    robot.self_collision = params_.self_collision;
    robot.armature = Eigen::Map<const Eigen::VectorXd>(
        params_.ocp.armature.data(),
        static_cast<Eigen::Index>(params_.ocp.armature.size()));
    for (const auto& name : pair_names) {
      const auto& pair = params_.collision_pairs_names_map.at(name);
      robot.collision_pairs.emplace_back(pair.first, pair.second);
    }
    robot.robot_attachment_frame = params_.robot_attachment_frame;
    robot_models_ = std::make_unique<RobotModels>(std::move(robot));

    step = "OCP file";
    const OcpFile file =
        load_ocp_file(resolve_package_uri(params_.ocp.definition_file));

    step = "OCP parameters";
    OcpParams ocp_params;
    ocp_params.dt = params_.ocp.dt;
    ocp_params.dt_factor_n_seq.factors.assign(
        params_.ocp.dt_factor_n_seq.factors.begin(),
        params_.ocp.dt_factor_n_seq.factors.end());
    ocp_params.dt_factor_n_seq.n_steps.assign(
        params_.ocp.dt_factor_n_seq.n_steps.begin(),
        params_.ocp.dt_factor_n_seq.n_steps.end());
    ocp_params.horizon_size = static_cast<int>(params_.ocp.horizon_size);
    ocp_params.solver_iters = static_cast<int>(params_.ocp.max_iter);
    ocp_params.callbacks = params_.ocp.activate_callback;
    ocp_params.qp_iters = static_cast<int>(params_.ocp.max_qp_iter);
    ocp_params.use_debug_data = params_.publish_debug_data;
    ocp_params.n_threads = static_cast<int>(params_.ocp.n_threads);
    ocp_params.max_solve_time = params_.ocp.max_solve_time;
    ocp_params.termination_tolerance = params_.ocp.termination_tolerance;
    ocp_params.finalize();

    step = "OCP models";
    OcpModels models = build_models_from_toml(file, *robot_models_, ocp_params);
    const bool soft_contact = models.force_dim > 0;
    if (soft_contact && params_.constant_delay) {
      // Mpc::integrate does not advance the contact force.
      RCLCPP_ERROR(logger,
                   "on_configure: constant_delay is not supported with a "
                   "soft-contact OCP (%s)",
                   params_.ocp.definition_file.c_str());
      return CallbackReturn::ERROR;
    }

    step = "OCP";
    ocp_ = std::make_shared<Ocp>(std::move(models), ocp_params);

    step = "warm start";
    warm_start_ = soft_contact
                      ? std::make_shared<WarmStartShiftPreviousSolution>(
                            *robot_models_, ocp_params, file)
                      : std::make_shared<WarmStartShiftPreviousSolution>(
                            *robot_models_, ocp_params);

    step = "trajectory buffer";
    const pinocchio::Model& model = robot_models_->robot_model();
    const auto capacity = static_cast<std::size_t>(params_.buffer_capacity);
    const WeightedTrajectoryPoint prototype =
        make_trajectory_point(model.nq, model.nv);
    buffer_ = std::make_shared<TrajectoryBuffer>(
        ocp_params.dt_factor_n_seq, capacity,
        params_.trajectory_buffer == "standard" ? BufferMode::kSliding
                                                : BufferMode::kConstant,
        prototype);

    step = "MPC";
    mpc_ = std::make_unique<Mpc>(ocp_, warm_start_, buffer_);

    step = "inputs";
    input_slots_ = std::make_unique<InputSlots>(capacity, prototype);
    control_msg_ = make_control_message(static_cast<std::size_t>(ocp_->nu()),
                                        ocp_->problem()->get_ndx(),
                                        params_.moving_joint_names);
    // As the Python node: best effort, depth 1000.
    InputSlots* slots = input_slots_.get();
    mpc_input_subscription_ =
        get_node()->create_subscription<agimus_msgs::msg::MpcInput>(
            "mpc_input", rclcpp::QoS(1000).best_effort(),
            [this, slots](const agimus_msgs::msg::MpcInput& msg) {
              WeightedTrajectoryPoint* slot = slots->acquire();
              if (slot == nullptr) return;
              const std::chrono::nanoseconds now(
                  get_node()->now().nanoseconds());
              if (mpc_input_to_point(msg, now, *slot) == Status::kOk) {
                slots->publish(slot);
              } else {
                slots->drop(slot);  // wrong sizes: counted
              }
            });
  } catch (const std::exception& e) {
    RCLCPP_ERROR(logger, "on_configure: %s: %s", step, e.what());
    return CallbackReturn::ERROR;
  }
  RCLCPP_INFO(logger, "Configured. Horizon total time is %f s.",
              ocp_->params().total_time);
  return CallbackReturn::SUCCESS;
}

controller_interface::return_type AgimusController::update(
    const rclcpp::Time& /*time*/, const rclcpp::Duration& /*period*/) {
  return controller_interface::return_type::OK;
}

}  // namespace agimus_ros2_control

PLUGINLIB_EXPORT_CLASS(agimus_ros2_control::AgimusController,
                       controller_interface::ControllerInterface)

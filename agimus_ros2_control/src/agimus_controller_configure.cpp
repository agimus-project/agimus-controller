#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "agimus_ros2_control/agimus_controller.hpp"
#include "agimus_ros2_control/conversions.hpp"

// on_configure, apart from agimus_controller.cpp: the publishers' templates
// it instantiates would put one translation unit above 2 GB of compile
// memory. Its subscriptions are in inputs.cpp for the same reason.

namespace agimus_ros2_control {

using controller_interface::CallbackReturn;

CallbackReturn AgimusController::on_configure(
    const rclcpp_lifecycle::State& /*previous_state*/) {
  using namespace agimus_controller;
  using linear_feedback_controller_msgs::msg::Control;
  const auto logger = get_node()->get_logger();
  const char* step = "parameters";
  try {
    const Params params = param_listener_->get_params();
    bool is_async = false;
#if CONTROLLER_INTERFACE_VERSION_AT_LEAST(4, 0, 0)
    is_async = AgimusControllerBase::is_async();  // Humble: always synchronous
#endif
    if (params.lfc_chained && is_async) {
      // R19: update would write while LFC reads, a control torn between two
      // results.
      RCLCPP_ERROR(logger,
                   "on_configure: lfc_chained needs a synchronous update: set "
                   "is_async to false");
      return CallbackReturn::ERROR;
    }
    // R21: update starts one solve per ocp.dt (Mpc::run drops one reference
    // point per solve), so it must run at least at 1 / ocp.dt. 0 is the
    // controller manager's rate, which Humble sets only after configure.
    if (!(params.ocp.dt > 0.0) || !std::isfinite(params.ocp.dt)) {
      RCLCPP_ERROR(logger, "on_configure: ocp.dt is %g: it must be positive",
                   params.ocp.dt);
      return CallbackReturn::ERROR;
    }
    if (get_update_rate() != 0 &&
        static_cast<double>(get_update_rate()) * params.ocp.dt < 1.0 - 1e-9) {
      RCLCPP_ERROR(logger,
                   "on_configure: update_rate is %u, but ocp.dt is %g: the "
                   "controller must run at least at 1 / ocp.dt (0 is the "
                   "controller manager's rate)",
                   get_update_rate(), params.ocp.dt);
      return CallbackReturn::ERROR;
    }
    const bool needs_environment =
        !non_empty(params.collision_pairs_names).empty() ||
        !non_empty(params.moving_geometries_names).empty();

    step = "descriptions";
    std::string robot_urdf, srdf, env_urdf;
    std::vector<std::pair<std::string, std::string*>> topics = {
        {"/robot_description", &robot_urdf},
        {"/robot_srdf_description", &srdf}};
    if (needs_environment) {
      topics.emplace_back("/environment_description", &env_urdf);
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
        std::chrono::duration<double>(params.description_timeout));
    if (!missing.empty()) {
      std::string names;
      for (const auto& m : missing) names += (names.empty() ? "" : ", ") + m;
      RCLCPP_ERROR(logger, "on_configure: no message after %.3f s on %s",
                   params.description_timeout, names.c_str());
      return CallbackReturn::ERROR;
    }

    auto core =
        std::make_unique<MpcCore>(params, std::move(robot_urdf),
                                  std::move(srdf), std::move(env_urdf), step);
    const std::vector<std::string>& joint_names = core->joint_names();
    std::unique_ptr<ForceSensor> force_sensor;
    const auto& sensor = params.force_torque_sensor;
    if (core->soft_contact()) {
      force_sensor = std::make_unique<ForceSensor>(sensor.name);
    } else if (!sensor.name.empty()) {
      RCLCPP_WARN(logger,
                  "on_configure: force_torque_sensor.name '%s' ignored: the "
                  "OCP has no soft contact",
                  sensor.name.c_str());
    }

    step = "inputs";
    auto input_slots = std::make_shared<InputSlots>(
        static_cast<std::size_t>(params.buffer_capacity),
        make_trajectory_point(core->nq(), core->nv()));
    auto state_reader = std::make_unique<StateReader>(
        joint_names, params.free_flyer, params.base_state_prefix,
        params.joint_velocity_filter_coefficient);
    Control control_msg =
        make_control_message(core->nu(), core->ndx(), joint_names);
    auto subscription = subscribe_mpc_input(*get_node(), input_slots);

    step = "outputs";
    decltype(control_publisher_) publisher;
    std::vector<std::string> lfc_names;
    std::unique_ptr<TripleBuffer<ControlSlot>> lfc_control;
    if (params.lfc_chained) {
      // LFC's names (linear_feedback_controller_ros.cpp,
      // setup_reference_interface), its joints in the model's order as ours.
      if (core->soft_contact()) {
        throw std::invalid_argument(
            "lfc_chained: an OCP with a soft contact is not supported (LFC's "
            "state has no force rows): use topic mode");
      }
      if (core->nu() != joint_names.size()) {
        throw std::invalid_argument(
            "lfc_chained: LFC needs one control per joint, the OCP has " +
            std::to_string(core->nu()) + " for " +
            std::to_string(joint_names.size()) + " joints");
      }
      const std::string control = params.lfc_name + "/control/";
      for (const auto& j : joint_names) {
        lfc_names.push_back(control + "feedforward/" + j);
      }
      const auto& dims = control_msg.feedback_gain.layout.dim;
      for (std::uint32_t r = 0; r < dims[0].size; ++r) {
        for (std::uint32_t c = 0; c < dims[1].size; ++c) {
          lfc_names.push_back(control + "feedback_gain/" + std::to_string(r) +
                              "/" + std::to_string(c));
        }
      }
      const auto state = [&](const std::string& name) {
        lfc_names.push_back(control + "initial_state/" + name);
      };
      if (params.free_flyer) {
        for (std::size_t i = 0; i < 7; ++i) state(kBaseInterfaceNames[i]);
      }
      for (const auto& j : joint_names) state(j + "/position");
      if (params.free_flyer) {
        for (std::size_t i = 7; i < 13; ++i) state(kBaseInterfaceNames[i]);
      }
      for (const auto& j : joint_names) state(j + "/velocity");
      for (const auto& j : joint_names) state(j + "/effort");
      lfc_names.push_back(control + "stamp");
      lfc_control = std::make_unique<TripleBuffer<ControlSlot>>(
          ControlSlot(lfc_names.size()));
    } else {
      // As the Python node: best effort, depth 10.
      publisher = std::make_unique<realtime_tools::RealtimePublisher<Control>>(
          get_node()->create_publisher<Control>("control",
                                                rclcpp::QoS(10).best_effort()));
      publisher->lock();
      publisher->msg_ = control_msg;  // sized: copies never allocate
      publisher->unlock();
    }
    auto timer = get_node()->create_wall_timer(
        std::chrono::seconds(1),
        [this, input_slots, dropped = std::make_shared<std::size_t>(0)] {
          log_diagnostics(*input_slots, *dropped);
        });

    step = "transforms and geometries";
    std::vector<pinocchio::GeomIndex> geometry_indexes;
    const std::vector<std::string> moving =
        non_empty(params.moving_geometries_names);
    for (const auto& name : moving) {
      geometry_indexes.push_back(core->collision_geometry_index(name));
    }
    auto input_transforms = core->input_transforms();
    auto pose_slots = std::make_shared<PoseSlots>(input_transforms.size(),
                                                  std::move(geometry_indexes));
    auto geometry_subscriptions =
        subscribe_geometries(*get_node(), moving, pose_slots);
    // At the MPC rate, as Python's per-cycle lookup.
    std::unique_ptr<TransformInputs> transform_inputs;
    if (!input_transforms.empty()) {
      transform_inputs = subscribe_transforms(
          get_node(), std::move(input_transforms),
          std::chrono::duration_cast<std::chrono::nanoseconds>(
              std::chrono::duration<double>(params.ocp.dt)),
          pose_slots);
    }

    step = "debug outputs";
    // As the Python node: best effort, depth 10.
    const auto qos = rclcpp::QoS(10).best_effort();
    const auto make_publisher = [&](auto type, const char* topic,
                                    const auto& message) {
      using Msg = decltype(type);
      auto p = std::make_unique<realtime_tools::RealtimePublisher<Msg>>(
          get_node()->create_publisher<Msg>(topic, qos));
      p->lock();
      p->msg_ = message;  // sized: copies never allocate
      p->unlock();
      return p;
    };
    decltype(buffer_size_publisher_) buffer_size_publisher;
    if (params.publish_buffer_size) {
      buffer_size_publisher = make_publisher(
          std_msgs::msg::Int32(), "mpc_buffer_size", std_msgs::msg::Int32());
    }
    decltype(solve_time_publisher_) solve_time_publisher;
    decltype(x0_publisher_) x0_publisher;
    decltype(debug_publisher_) debug_publisher;
    if (params.publish_debug_data) {
      solve_time_publisher =
          make_publisher(builtin_interfaces::msg::Duration(), "ocp_solve_time",
                         builtin_interfaces::msg::Duration());
      x0_publisher = make_publisher(control_msg.initial_state, "ocp_x0",
                                    control_msg.initial_state);
      debug_publisher =
          make_publisher(agimus_msgs::msg::MpcDebug(), "mpc_debug",
                         make_mpc_debug_message(core->debug_data()));
    }

    // Commit: nothing above changed a member.
    params_ = params;
    input_slots_ = std::move(input_slots);
    state_reader_ = std::move(state_reader);
    force_sensor_ = std::move(force_sensor);
    mpc_input_subscription_ = std::move(subscription);
    control_publisher_ = std::move(publisher);
    lfc_command_names_ = std::move(lfc_names);
    lfc_control_ = std::move(lfc_control);
    lfc_pending_ = false;
    diagnostics_timer_ = std::move(timer);
    pose_slots_ = std::move(pose_slots);
    geometry_subscriptions_ = std::move(geometry_subscriptions);
    transform_inputs_ = std::move(transform_inputs);
    buffer_size_publisher_ = std::move(buffer_size_publisher);
    solve_time_publisher_ = std::move(solve_time_publisher);
    x0_publisher_ = std::move(x0_publisher);
    debug_publisher_ = std::move(debug_publisher);
    state_ = make_robot_state(core->nq(), core->nv());
    measured_ = state_;
    joint_effort_ =
        Eigen::VectorXd::Zero(static_cast<Eigen::Index>(joint_names.size()));
    measured_effort_ = joint_effort_;
    solve_period_ns_ = std::llround(params.ocp.dt * 1e9);
    control_msg_ = std::move(control_msg);
    previous_feedforward_ =
        Eigen::VectorXd::Zero(static_cast<Eigen::Index>(core->nu()));
    pending_control_ = false;
    activated_ = false;
    started_ = false;
    buffer_low_ = false;
    buffer_empty_ = false;
    buffer_size_ = 0;
    buffer_full_ = 0;
    publish_skipped_ = 0;
    state_unread_ = 0;
    solve_failed_ = 0;
    debug_failed_ = 0;
    lfc_write_failed_ = 0;
    solve_missed_ = 0;
    clock_stepped_back_ = 0;
    solver_exceptions_ = 0;
    RCLCPP_INFO(logger, "Configured. Horizon total time is %f s.",
                core->total_time());
    core_ = std::move(core);
  } catch (const std::exception& e) {
    RCLCPP_ERROR(logger, "on_configure: %s: %s", step, e.what());
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

}  // namespace agimus_ros2_control

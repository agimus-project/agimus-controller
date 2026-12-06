#include "agimus_ros2_control/agimus_controller.hpp"

#include <agimus_controller/ocp_builders.hpp>
#include <agimus_controller/ocp_definition.hpp>
#include <algorithm>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <chrono>
#include <cmath>
#include <crocoddyl/core/optctrl/shooting.hpp>
#include <cstdint>
#include <force_feedback_mpc/softcontact/dam-augmented.hpp>
#include <iterator>
#include <limits>
#include <optional>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "agimus_ros2_control/conversions.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2/exceptions.h"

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

/// Python ros_pose_to_se3 and transform_msg_to_se3: the quaternion is
/// normalized.
pinocchio::SE3 to_se3(double x, double y, double z, double qx, double qy,
                      double qz, double qw) {
  Eigen::Quaterniond q(qw, qx, qy, qz);
  q.normalize();
  return {q.toRotationMatrix(), Eigen::Vector3d(x, y, z)};
}

/// Python update_transforms for one pair: the latest transform, none if it
/// is older than 0.5 s (stamp 0: a static transform, never old) or missing.
/// Not real time: allocates and logs.
std::optional<pinocchio::SE3> look_up_transform(const tf2_ros::Buffer& buffer,
                                                const std::string& parent,
                                                const std::string& child,
                                                const rclcpp::Logger& logger,
                                                rclcpp::Clock& clock) {
  const rclcpp::Time now = clock.now();
  try {
    // The latest time, not now: now would interpolate into the future.
    const auto t = buffer.lookupTransform(parent, child, tf2::TimePointZero);
    const rclcpp::Time stamp(t.header.stamp, now.get_clock_type());
    if (stamp.nanoseconds() != 0 && (now - stamp).nanoseconds() > 500000000) {
      RCLCPP_INFO_THROTTLE(
          logger, clock, 1000,
          "Transform %s to %s is too old. Latest time is %d.%09u",
          parent.c_str(), child.c_str(), t.header.stamp.sec,
          t.header.stamp.nanosec);
      return std::nullopt;
    }
    const auto& tr = t.transform.translation;
    const auto& r = t.transform.rotation;
    return to_se3(tr.x, tr.y, tr.z, r.x, r.y, r.z, r.w);
  } catch (const tf2::TransformException& e) {
    RCLCPP_INFO_THROTTLE(logger, clock, 1000,
                         "Could not transform %s to %s: %s", parent.c_str(),
                         child.c_str(), e.what());
    return std::nullopt;
  }
}

/// Jazzy+: false if the handle stayed busy; Humble: never fails.
bool set_command(hardware_interface::LoanedCommandInterface& command,
                 double value) {
#if CONTROLLER_INTERFACE_VERSION_AT_LEAST(4, 0, 0)
  return command.set_value(value);
#else
  command.set_value(value);
  return true;
#endif
}

CallbackReturn AgimusController::on_init() {
  try {
    param_listener_ = std::make_shared<ParamListener>(get_node());
  } catch (const std::exception& e) {
    RCLCPP_ERROR(get_node()->get_logger(), "Parameters: %s", e.what());
    return CallbackReturn::ERROR;
  }
  // Read-only: the priority is fixed for the controller's life.
  solver_.init(
      [this](const rclcpp::Time&, const rclcpp::Duration&) {
        solver_cycle();
        return controller_interface::return_type::OK;
      },
      static_cast<int>(param_listener_->get_params().solver_thread_priority));
  return CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration
AgimusController::command_interface_configuration() const {
  if (lfc_command_names_.empty()) {
    return {controller_interface::interface_configuration_type::NONE, {}};
  }
  return {controller_interface::interface_configuration_type::INDIVIDUAL,
          lfc_command_names_};
}

controller_interface::InterfaceConfiguration
AgimusController::state_interface_configuration() const {
  if (!state_reader_) {
    return {controller_interface::interface_configuration_type::NONE, {}};
  }
  std::vector<std::string> names = state_reader_->state_interface_names();
  if (force_feedback_) {
    for (auto& n : force_feedback_->sensor.get_state_interface_names()) {
      names.push_back(std::move(n));
    }
  }
  return {controller_interface::interface_configuration_type::INDIVIDUAL,
          names};
}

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
    const std::vector<std::string> pair_names =
        non_empty(params.collision_pairs_names);
    const bool needs_environment =
        !pair_names.empty() ||
        !non_empty(params.moving_geometries_names).empty();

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
        std::chrono::duration<double>(params.description_timeout));
    if (!missing.empty()) {
      std::string names;
      for (const auto& m : missing) names += (names.empty() ? "" : ", ") + m;
      RCLCPP_ERROR(logger, "on_configure: no message after %.3f s on %s",
                   params.description_timeout, names.c_str());
      return CallbackReturn::ERROR;
    }

    step = "robot models";
    robot.moving_joint_names = params.moving_joint_names;
    // As LFC: the free flyer moves, listed or not.
    if (params.free_flyer &&
        std::count(robot.moving_joint_names.begin(),
                   robot.moving_joint_names.end(), "root_joint") == 0) {
      robot.moving_joint_names.push_back("root_joint");
    }
    robot.q0 = Eigen::Map<const Eigen::VectorXd>(
        params.q0.data(), static_cast<Eigen::Index>(params.q0.size()));
    robot.free_flyer = params.free_flyer;
    robot.collision_as_capsule = params.collision_as_capsule;
    robot.self_collision = params.self_collision;
    robot.armature = Eigen::Map<const Eigen::VectorXd>(
        params.ocp.armature.data(),
        static_cast<Eigen::Index>(params.ocp.armature.size()));
    if (robot.moving_joint_names.size() ==
            params.moving_joint_names.size() + 1 &&
        robot.armature.size() > 0) {
      // The free flyer appended above: one armature value per moving
      // joint, 0 for it (the user lists the armature of their joints).
      robot.armature.conservativeResize(robot.armature.size() + 1);
      robot.armature.tail<1>().setZero();
    }
    for (const auto& name : pair_names) {
      const auto& pair = params.collision_pairs_names_map.at(name);
      robot.collision_pairs.emplace_back(pair.first, pair.second);
    }
    robot.robot_attachment_frame = params.robot_attachment_frame;
    auto robot_models = std::make_unique<RobotModels>(std::move(robot));

    step = "OCP file";
    const OcpFile file =
        load_ocp_file(resolve_package_uri(params.ocp.definition_file));

    step = "OCP parameters";
    OcpParams ocp_params;
    ocp_params.dt = params.ocp.dt;
    ocp_params.dt_factor_n_seq.factors.assign(
        params.ocp.dt_factor_n_seq.factors.begin(),
        params.ocp.dt_factor_n_seq.factors.end());
    ocp_params.dt_factor_n_seq.n_steps.assign(
        params.ocp.dt_factor_n_seq.n_steps.begin(),
        params.ocp.dt_factor_n_seq.n_steps.end());
    ocp_params.horizon_size = static_cast<int>(params.ocp.horizon_size);
    ocp_params.solver_iters = static_cast<int>(params.ocp.max_iter);
    ocp_params.callbacks = params.ocp.activate_callback;
    ocp_params.qp_iters = static_cast<int>(params.ocp.max_qp_iter);
    ocp_params.use_debug_data = params.publish_debug_data;
    ocp_params.n_threads = static_cast<int>(params.ocp.n_threads);
    ocp_params.max_solve_time = params.ocp.max_solve_time;
    ocp_params.termination_tolerance = params.ocp.termination_tolerance;
    ocp_params.finalize();

    step = "OCP models";
    OcpModels models = build_models_from_toml(file, *robot_models, ocp_params);
    const bool soft_contact = models.force_dim > 0;
    if (soft_contact && params.constant_delay) {
      // Mpc::integrate does not advance the contact force.
      RCLCPP_ERROR(logger,
                   "on_configure: constant_delay is not supported with a "
                   "soft-contact OCP (%s)",
                   params.ocp.definition_file.c_str());
      return CallbackReturn::ERROR;
    }

    step = "force-torque sensor";
    std::unique_ptr<ForceFeedback> force_feedback;
    const auto& sensor = params.force_torque_sensor;
    if (soft_contact) {
      const pinocchio::Model& model = robot_models->robot_model();
      if (sensor.name.empty()) {
        RCLCPP_ERROR(logger,
                     "on_configure: the soft-contact OCP %s needs "
                     "force_torque_sensor.name",
                     params.ocp.definition_file.c_str());
        return CallbackReturn::ERROR;
      }
      if (!model.existFrame(sensor.frame)) {
        RCLCPP_ERROR(logger,
                     "on_configure: force_torque_sensor.frame '%s' is not a "
                     "frame of the reduced model",
                     sensor.frame.c_str());
        return CallbackReturn::ERROR;
      }
      // Running node 0 gives x0, whose force the warm start takes from the
      // state.
      const auto& contact = models.running_updaters.at(0).soft_contact;
      if (!contact) {
        throw std::invalid_argument("the running model has no soft contact");
      }
      force_feedback = std::make_unique<ForceFeedback>(sensor.name, model);
      force_feedback->sensor_frame = model.getFrameId(sensor.frame);
      force_feedback->contact_frame = contact->dynamics->get_id();
      force_feedback->local = contact->dynamics->get_ref() == pinocchio::LOCAL;
      if (contact->axes.size() == 1) force_feedback->axis = contact->axes[0];
    } else if (!sensor.name.empty()) {
      RCLCPP_WARN(logger,
                  "on_configure: force_torque_sensor.name '%s' ignored: the "
                  "OCP has no soft contact",
                  sensor.name.c_str());
    }

    step = "OCP";
    auto ocp = std::make_shared<Ocp>(std::move(models), ocp_params);

    step = "warm start";
    auto warm_start = soft_contact
                          ? std::make_shared<WarmStartShiftPreviousSolution>(
                                *robot_models, ocp_params, file)
                          : std::make_shared<WarmStartShiftPreviousSolution>(
                                *robot_models, ocp_params);

    step = "trajectory buffer";
    const pinocchio::Model& model = robot_models->robot_model();
    // The joints in the reduced model's order (RobotState's), without the
    // free flyer: LFC's order.
    std::vector<std::string> joint_names;
    std::copy_if(model.names.begin() + 1, model.names.end(),
                 std::back_inserter(joint_names),
                 [](const std::string& n) { return n != "root_joint"; });
    const auto capacity = static_cast<std::size_t>(params.buffer_capacity);
    if (params.trajectory_buffer == "standard") {
      // The smallest n with n * dt >= 2 * total_time: has_horizons(2.0) must
      // hold once the buffer is full.
      auto min_capacity = static_cast<std::size_t>(
          std::ceil(2.0 * ocp_params.total_time / ocp_params.dt));
      while (static_cast<double>(min_capacity) * ocp_params.dt <
             2.0 * ocp_params.total_time) {
        ++min_capacity;
      }
      while (min_capacity > 1 &&
             static_cast<double>(min_capacity - 1) * ocp_params.dt >=
                 2.0 * ocp_params.total_time) {
        --min_capacity;
      }
      if (capacity < min_capacity) {
        throw std::invalid_argument(
            "buffer_capacity " + std::to_string(capacity) +
            " is below two horizons: at least " + std::to_string(min_capacity) +
            " points needed");
      }
    }
    const WeightedTrajectoryPoint prototype =
        make_trajectory_point(model.nq, model.nv);
    auto buffer = std::make_shared<TrajectoryBuffer>(
        ocp_params.dt_factor_n_seq, capacity,
        params.trajectory_buffer == "standard" ? BufferMode::kSliding
                                               : BufferMode::kConstant,
        prototype);

    step = "MPC";
    auto mpc = std::make_unique<Mpc>(ocp, warm_start, buffer);

    step = "inputs";
    auto input_slots = std::make_shared<InputSlots>(capacity, prototype);
    auto state_reader = std::make_unique<StateReader>(
        joint_names, params.free_flyer, params.base_state_prefix,
        params.joint_velocity_filter_coefficient);
    Control control_msg =
        make_control_message(static_cast<std::size_t>(ocp->nu()),
                             ocp->problem()->get_ndx(), joint_names);
    // As the Python node: best effort, depth 1000. The callback owns its
    // slots: one still running after a cleanup writes into slots no one
    // reads any more.
    auto subscription =
        get_node()->create_subscription<agimus_msgs::msg::MpcInput>(
            "mpc_input", rclcpp::QoS(1000).best_effort(),
            [this, input_slots](const agimus_msgs::msg::MpcInput& msg) {
              WeightedTrajectoryPoint* slot = input_slots->acquire();
              if (slot == nullptr) return;
              const std::chrono::nanoseconds now(
                  get_node()->now().nanoseconds());
              if (mpc_input_to_point(msg, now, *slot) == Status::kOk) {
                input_slots->publish(slot);
              } else {
                input_slots->drop(slot);  // wrong sizes: counted
              }
            });

    step = "outputs";
    decltype(control_publisher_) publisher;
    std::vector<std::string> lfc_names;
    std::unique_ptr<TripleBuffer<ControlSlot>> lfc_control;
    if (params.lfc_chained) {
      // LFC's names (linear_feedback_controller_ros.cpp,
      // setup_reference_interface), its joints in the model's order as ours.
      if (static_cast<std::size_t>(ocp->nu()) != joint_names.size()) {
        throw std::invalid_argument(
            "lfc_chained: LFC needs one control per joint, the OCP has " +
            std::to_string(ocp->nu()) + " for " +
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
    // The callbacks own the slots: one still running after a cleanup writes
    // into slots no one reads any more.
    std::vector<pinocchio::GeomIndex> geometry_indexes;
    const std::vector<std::string> moving =
        non_empty(params.moving_geometries_names);
    for (const auto& name : moving) {
      geometry_indexes.push_back(
          ocp->geometry_index(name, pinocchio::COLLISION));
    }
    const auto& input_transforms = ocp->input_transforms();
    auto pose_slots = std::make_shared<PoseSlots>(input_transforms.size(),
                                                  std::move(geometry_indexes));
    std::vector<rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr>
        geometry_subscriptions;
    for (std::size_t i = 0; i < moving.size(); ++i) {
      geometry_subscriptions.push_back(
          get_node()->create_subscription<geometry_msgs::msg::Pose>(
              moving[i], rclcpp::QoS(10),
              [pose_slots, i](const geometry_msgs::msg::Pose& msg) {
                const auto& p = msg.position;
                const auto& q = msg.orientation;
                pose_slots->geometries[i].writeFromNonRT(
                    to_se3(p.x, p.y, p.z, q.x, q.y, q.z, q.w));
              }));
    }
    std::shared_ptr<tf2_ros::Buffer> tf_buffer;
    std::unique_ptr<tf2_ros::TransformListener> tf_listener;
    rclcpp::TimerBase::SharedPtr tf_timer;
    if (!input_transforms.empty()) {
      tf_buffer = std::make_shared<tf2_ros::Buffer>(get_node()->get_clock());
      tf_listener = std::make_unique<tf2_ros::TransformListener>(
          *tf_buffer, get_node(), false);
      std::vector<std::pair<std::string, std::string>> pairs;
      for (const auto& t : input_transforms) {
        pairs.emplace_back(std::string(t.parent.view()),
                           std::string(t.child.view()));
      }
      // At the MPC rate, as Python's per-cycle lookup.
      tf_timer = get_node()->create_wall_timer(
          std::chrono::duration_cast<std::chrono::nanoseconds>(
              std::chrono::duration<double>(params.ocp.dt)),
          [pose_slots, tf_buffer, pairs = std::move(pairs), logger,
           clock = get_node()->get_clock()] {
            for (std::size_t i = 0; i < pairs.size(); ++i) {
              pose_slots->transforms[i].writeFromNonRT(look_up_transform(
                  *tf_buffer, pairs[i].first, pairs[i].second, logger, *clock));
            }
          });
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
                         make_mpc_debug_message(mpc->debug_data()));
    }

    // Commit: nothing above changed a member.
    params_ = params;
    robot_models_ = std::move(robot_models);
    warm_start_ = std::move(warm_start);
    mpc_ = std::move(mpc);
    input_slots_ = std::move(input_slots);
    state_reader_ = std::move(state_reader);
    force_feedback_ = std::move(force_feedback);
    mpc_input_subscription_ = std::move(subscription);
    control_publisher_ = std::move(publisher);
    lfc_command_names_ = std::move(lfc_names);
    lfc_control_ = std::move(lfc_control);
    lfc_pending_ = false;
    diagnostics_timer_ = std::move(timer);
    pose_slots_ = std::move(pose_slots);
    geometry_subscriptions_ = std::move(geometry_subscriptions);
    tf_buffer_ = std::move(tf_buffer);
    tf_listener_ = std::move(tf_listener);
    tf_timer_ = std::move(tf_timer);
    buffer_size_publisher_ = std::move(buffer_size_publisher);
    solve_time_publisher_ = std::move(solve_time_publisher);
    x0_publisher_ = std::move(x0_publisher);
    debug_publisher_ = std::move(debug_publisher);
    state_ = make_robot_state(model.nq, model.nv);
    measured_ = state_;
    joint_effort_ =
        Eigen::VectorXd::Zero(static_cast<Eigen::Index>(joint_names.size()));
    measured_effort_ = joint_effort_;
    solve_period_ns_ = std::llround(params.ocp.dt * 1e9);
    control_msg_ = std::move(control_msg);
    previous_feedforward_ = Eigen::VectorXd::Zero(ocp->nu());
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
    solver_exceptions_ = 0;
    RCLCPP_INFO(logger, "Configured. Horizon total time is %f s.",
                ocp->params().total_time);
  } catch (const std::exception& e) {
    RCLCPP_ERROR(logger, "on_configure: %s: %s", step, e.what());
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

CallbackReturn AgimusController::on_cleanup(
    const rclcpp_lifecycle::State& /*previous_state*/) {
  // R22: the join on_deactivate skips. Off the real-time loop: a service call.
  solver_.stop_thread();
  // A running mpc_input callback keeps its own slots alive.
  mpc_input_subscription_.reset();
  diagnostics_timer_.reset();
  tf_timer_.reset();
  tf_listener_.reset();
  geometry_subscriptions_.clear();
  control_publisher_.reset();
  buffer_size_publisher_.reset();
  solve_time_publisher_.reset();
  x0_publisher_.reset();
  debug_publisher_.reset();
  lfc_command_names_.clear();
  state_reader_.reset();
  return CallbackReturn::SUCCESS;
}

CallbackReturn AgimusController::on_activate(
    const rclcpp_lifecycle::State& /*previous_state*/) {
  const auto logger = get_node()->get_logger();
  if (activated_) {
    // The library has no reset: a stale buffer and rolling id would survive.
    // FAILURE, not ERROR: ERROR goes through on_error, whose default returns
    // SUCCESS, and ends unconfigured; FAILURE stays inactive, as asked.
    RCLCPP_ERROR(logger,
                 "on_activate: already activated once; cleanup and configure "
                 "the controller before activating it again.");
    return CallbackReturn::FAILURE;
  }
  // FAILURE, not ERROR, as above.
  if (!state_reader_->assign(state_interfaces_) ||
      (force_feedback_ &&
       !force_feedback_->sensor.assign_loaned_state_interfaces(
           state_interfaces_))) {
    RCLCPP_ERROR(logger, "on_activate: a state interface is missing.");
    return CallbackReturn::FAILURE;
  }
  // In lfc_command_names_' order: write_lfc_control relies on it.
  bool lfc_ok = command_interfaces_.size() == lfc_command_names_.size();
  for (std::size_t i = 0; lfc_ok && i < command_interfaces_.size(); ++i) {
    lfc_ok = command_interfaces_[i].get_name() == lfc_command_names_[i];
  }
  if (!lfc_ok) {
    RCLCPP_ERROR(logger,
                 "on_activate: the control interfaces of %s are missing or "
                 "out of order.",
                 params_.lfc_name.c_str());
    return CallbackReturn::FAILURE;
  }
  base_references_ = nullptr;
#if !CONTROLLER_INTERFACE_VERSION_AT_LEAST(4, 0, 0)
  if (params_.free_flyer) {
    if (reference_interfaces_.size() != kBaseInterfaceNames.size() ||
        !is_in_chained_mode()) {
      RCLCPP_ERROR(logger,
                   "on_activate: free flyer: activate the controller together "
                   "with the floating-base estimator that fills its base "
                   "reference interfaces.");
      return CallbackReturn::FAILURE;
    }
    base_references_ = reference_interfaces_.data();
  }
#endif
  activated_ = true;
  next_solve_ns_ = -1;
  // Joined by on_cleanup: never running here (R12).
  solver_.start_thread();
  active_ = true;
  return CallbackReturn::SUCCESS;
}

CallbackReturn AgimusController::on_deactivate(
    const rclcpp_lifecycle::State& /*previous_state*/) {
  // R22: never waits for a running solve (Humble deactivates in the
  // controller manager's real-time loop). That solve hands nothing over
  // (publish_control); on_cleanup joins the thread.
  active_ = false;
  if (force_feedback_) force_feedback_->sensor.release_interfaces();
  return CallbackReturn::SUCCESS;
}

#if !CONTROLLER_INTERFACE_VERSION_AT_LEAST(4, 0, 0)
std::vector<hardware_interface::CommandInterface>
AgimusController::on_export_reference_interfaces() {
  // Called by the controller manager after on_configure; NaN until filled.
  // Exported without a free flyer too, then unused: the controller manager
  // refuses a chainable controller that exports none.
  reference_interfaces_.assign(kBaseInterfaceNames.size(),
                               std::numeric_limits<double>::quiet_NaN());
  std::vector<hardware_interface::CommandInterface> interfaces;
  for (std::size_t i = 0; i < reference_interfaces_.size(); ++i) {
    interfaces.emplace_back(get_node()->get_name(), kBaseInterfaceNames[i],
                            &reference_interfaces_[i]);
  }
  return interfaces;
}
#endif

#if CONTROLLER_INTERFACE_VERSION_AT_LEAST(4, 0, 0)
controller_interface::return_type AgimusController::update(
#else
controller_interface::return_type AgimusController::update_and_write_commands(
#endif
    const rclcpp::Time& time, const rclcpp::Duration& period) {
  // Before the first result, nothing: LFC stays on its PD controller.
  if (lfc_control_) {
    if (lfc_control_->take()) lfc_pending_ = true;
    // Again each cycle until one complete pass.
    if (lfc_pending_) lfc_pending_ = !write_lfc_control();
  }
  // Every cycle, as LFC: its velocity filter runs at this rate.
  if (!state_reader_->read(state_interfaces_, base_references_, measured_,
                           measured_effort_)) {
    state_unread_.fetch_add(1, std::memory_order_relaxed);
    return controller_interface::return_type::OK;
  }
  // R21: one solve per ocp.dt, as each consumes one reference point.
  const std::int64_t now = time.nanoseconds();
  if (next_solve_ns_ < 0) next_solve_ns_ = now;
  // The staging state belongs to the solver thread while a solve runs: retry
  // next cycle.
  if (now < next_solve_ns_ || solver_.is_trigger_cycle_in_progress()) {
    return controller_interface::return_type::OK;
  }
  if (!read_force()) {
    state_unread_.fetch_add(1, std::memory_order_relaxed);
    return controller_interface::return_type::OK;
  }
  state_.q = measured_.q;
  state_.v = measured_.v;
  joint_effort_ = measured_effort_;
  state_.time = std::chrono::nanoseconds(now);
  state_stamp_ = time;
  if (!solver_.trigger_async_callback(time, period).first) {
    return controller_interface::return_type::OK;  // lock busy: next cycle
  }
  if (now - next_solve_ns_ >= solve_period_ns_) {
    // A whole ocp.dt late: the reference falls behind; restart from now.
    solve_missed_.fetch_add(1, std::memory_order_relaxed);
    next_solve_ns_ = now;
  }
  next_solve_ns_ += solve_period_ns_;
  return controller_interface::return_type::OK;
}

bool AgimusController::read_force() noexcept {
  if (!force_feedback_) return true;
  return force_feedback_->sensor.read_force(force_feedback_->measured);
}

void AgimusController::set_contact_force() noexcept {
  // On the solver thread: the kinematics stay off the controller manager's
  // loop.
  ForceFeedback& ff = *force_feedback_;
  const pinocchio::Model& model = robot_models_->robot_model();
  pinocchio::forwardKinematics(model, ff.data, state_.q);
  // The world's axes, then the contact frame's for ref = local (as
  // force_feedback_mpc's soft-contact dynamics).
  Eigen::Vector3d force =
      pinocchio::updateFramePlacement(model, ff.data, ff.sensor_frame)
          .rotation() *
      ff.measured;
  if (ff.local) {
    force = pinocchio::updateFramePlacement(model, ff.data, ff.contact_frame)
                .rotation()
                .transpose() *
            force;
  }
  if (ff.axis >= 0) {
    const double along = force[ff.axis];
    force.setZero();
    force[ff.axis] = along;
  }
  state_.contact_force = force;
}

void AgimusController::solver_cycle() noexcept {
  // Nothing throws today; an exception rethrown in update would deactivate
  // the chain (Jazzy) or end the process (Humble).
  try {
    if (force_feedback_) set_contact_force();
    // As the Python node, mpc_buffer_size is published every cycle, before
    // the start-up too.
    if (!before_solve()) {
      publish_buffer_size();
      return;
    }
    // The solve: its allocations are the known third-party ones
    // (agimus_controller_cpp doc/rt_safety.md).
    const auto start = std::chrono::steady_clock::now();
    const agimus_controller::Status solved = mpc_->run(state_, state_.time);
    solve_duration_ = std::chrono::steady_clock::now() - start;
    publish_buffer_size();
    after_solve(solved);
  } catch (...) {
    solver_exceptions_.fetch_add(1, std::memory_order_relaxed);
  }
}

void AgimusController::publish_buffer_size() noexcept {
  if (buffer_size_publisher_ && buffer_size_publisher_->trylock()) {
    buffer_size_publisher_->msg_.data =
        static_cast<std::int32_t>(mpc_->buffer().size());
    buffer_size_publisher_->unlockAndPublish();
  }
}

bool AgimusController::before_solve() {
  using agimus_controller::Status;
  input_slots_->drain(
      [this](const agimus_controller::WeightedTrajectoryPoint& point) {
        if (mpc_->push_back(point) == Status::kBufferFull) {
          buffer_full_.fetch_add(1, std::memory_order_relaxed);
        }
      });
  apply_poses();

  agimus_controller::TrajectoryBuffer& buffer = mpc_->buffer();
  buffer_size_.store(buffer.size(), std::memory_order_relaxed);
  if (!started_.load(std::memory_order_relaxed)) {
    if (!has_horizons(2.0)) return false;
    // Once per activation, before the real-time loop: allocates and logs.
    const auto logger = get_node()->get_logger();
    try {
      const bool converged = agimus_controller::start_up(
          *mpc_, *warm_start_, state_, robot_models_->robot_model());
      RCLCPP_INFO(logger,
                  "MPC is initialized and buffer has enough data (%zu "
                  "points). Starting to compute controls.%s",
                  buffer.size(),
                  converged ? "" : " The start-up solve did not converge.");
    } catch (const std::exception& e) {
      RCLCPP_ERROR_THROTTLE(logger, *get_node()->get_clock(), 5000,
                            "MPC start-up failed: %s", e.what());
      return false;
    }
    started_.store(true, std::memory_order_relaxed);
  }

  // The buffer level, as the Python node. Python's horizon is total_time / dt
  // points but Mpc::run needs one more (has_horizon): without it, the buffer
  // would stall one point short and stop the controls.
  if (!has_horizons(1.5)) {
    if (has_horizons(1.0) && buffer.has_horizon()) {
      buffer_low_.store(true, std::memory_order_relaxed);
    } else {
      buffer_empty_.store(true, std::memory_order_relaxed);
      // Not empty: a solve leaves at least a horizon minus one point.
      (void)mpc_->push_back(buffer.back());
    }
  }

  if (params_.constant_delay && pending_control_) {
    // The previous result first, then the state it will act on.
    publish_control();
    pending_control_ = false;
    (void)mpc_->integrate(state_, previous_feedforward_);
  }
  return true;
}

void AgimusController::after_solve(agimus_controller::Status solved) noexcept {
  const agimus_controller::OcpResults& results = mpc_->ocp().results();
  if (solved != agimus_controller::Status::kOk ||
      fill_control(results, state_, joint_effort_, params_.free_flyer,
                   params_.feedback_gains,
                   control_msg_) != agimus_controller::Status::kOk) {
    solve_failed_.fetch_add(1, std::memory_order_relaxed);
    return;
  }
  control_msg_.header.stamp = state_stamp_;
  control_msg_.initial_state.header.stamp = state_stamp_;
  if (params_.constant_delay) {
    previous_feedforward_ = results.feed_forward_terms[0];
    pending_control_ = true;
  } else {
    publish_control();
  }
  if (debug_publisher_ && active_) publish_debug();
}

void AgimusController::apply_poses() noexcept {
  agimus_controller::Ocp& ocp = mpc_->ocp();
  for (std::size_t i = 0; i < pose_slots_->transforms.size(); ++i) {
    const auto* transform = pose_slots_->transforms[i].readFromRT();
    if (transform->has_value()) {
      ocp.set_input_transform(i, **transform);
    } else {
      ocp.clear_input_transform(i);
    }
  }
  for (std::size_t i = 0; i < pose_slots_->geometries.size(); ++i) {
    const auto* placement = pose_slots_->geometries[i].readFromRT();
    if (placement->has_value()) {
      ocp.set_geometry_placement(pose_slots_->geometry_indexes[i], **placement,
                                 pinocchio::COLLISION);
    }
  }
}

void AgimusController::publish_debug() noexcept {
  // Python: after the control; ocp_x0 is the state the solver got, which with
  // constant_delay is not the measured one.
  if (solve_time_publisher_->trylock()) {
    auto& d = solve_time_publisher_->msg_;
    d.sec = static_cast<std::int32_t>(solve_duration_.count() / 1000000000);
    d.nanosec =
        static_cast<std::uint32_t>(solve_duration_.count() % 1000000000);
    solve_time_publisher_->unlockAndPublish();
  } else {
    publish_skipped_.fetch_add(1, std::memory_order_relaxed);
  }
  if (x0_publisher_->trylock()) {
    x0_publisher_->msg_ = control_msg_.initial_state;
    x0_publisher_->unlockAndPublish();
  } else {
    publish_skipped_.fetch_add(1, std::memory_order_relaxed);
  }
  if (debug_publisher_->trylock()) {
    if (fill_mpc_debug(mpc_->debug_data(), debug_publisher_->msg_) ==
        agimus_controller::Status::kOk) {
      debug_publisher_->unlockAndPublish();
    } else {
      debug_publisher_->unlock();
      debug_failed_.fetch_add(1, std::memory_order_relaxed);
    }
  } else {
    publish_skipped_.fetch_add(1, std::memory_order_relaxed);
  }
}

void AgimusController::publish_control() noexcept {
  if (!active_) return;  // R22: deactivated during the solve
  if (lfc_control_) {
    // In lfc_command_names_' order; the sizes are control_msg_'s, fixed by
    // on_configure.
    const auto& m = control_msg_;
    const auto& s = m.initial_state;
    double* out = lfc_control_->back().data();
    out = std::copy(m.feedforward.data.begin(), m.feedforward.data.end(), out);
    out = std::copy(m.feedback_gain.data.begin(), m.feedback_gain.data.end(),
                    out);
    if (params_.free_flyer) {
      const auto& p = s.base_pose;
      for (const double v :
           {p.position.x, p.position.y, p.position.z, p.orientation.x,
            p.orientation.y, p.orientation.z, p.orientation.w}) {
        *out++ = v;
      }
    }
    const auto& js = s.joint_state;
    out = std::copy(js.position.begin(), js.position.end(), out);
    if (params_.free_flyer) {
      const auto& t = s.base_twist;
      for (const double v : {t.linear.x, t.linear.y, t.linear.z, t.angular.x,
                             t.angular.y, t.angular.z}) {
        *out++ = v;
      }
    }
    out = std::copy(js.velocity.begin(), js.velocity.end(), out);
    out = std::copy(js.effort.begin(), js.effort.end(), out);
    // The header's stamp, the state's time, in seconds.
    *out = std::chrono::duration<double>(
               std::chrono::seconds(m.header.stamp.sec) +
               std::chrono::nanoseconds(m.header.stamp.nanosec))
               .count();
    lfc_control_->publish();
    return;
  }
  if (!control_publisher_->trylock()) {
    publish_skipped_.fetch_add(1, std::memory_order_relaxed);
    return;
  }
  control_publisher_->msg_ = control_msg_;
  control_publisher_->unlockAndPublish();
}

bool AgimusController::write_lfc_control() noexcept {
  // control/stamp, the last name: while it is NaN, LFC keeps the control it
  // read last, so it never reads this one half written.
  const ControlSlot& slot = lfc_control_->front();
  const std::size_t stamp = slot.size() - 1;
  bool ok = set_command(command_interfaces_[stamp],
                        std::numeric_limits<double>::quiet_NaN());
  for (std::size_t i = 0; ok && i < stamp; ++i) {
    ok = set_command(command_interfaces_[i], slot[i]);
  }
  ok = ok && set_command(command_interfaces_[stamp], slot[stamp]);
  if (!ok) lfc_write_failed_.fetch_add(1, std::memory_order_relaxed);
  return ok;
}

bool AgimusController::has_horizons(double ratio) const noexcept {
  const agimus_controller::OcpParams& p = mpc_->ocp().params();
  return static_cast<double>(mpc_->buffer().size()) * p.dt >=
         ratio * p.total_time;
}

void AgimusController::log_diagnostics(const InputSlots& slots,
                                       std::size_t& dropped) {
  const auto logger = get_node()->get_logger();
  const auto load = [](std::atomic<std::size_t>& count) {
    return count.exchange(0, std::memory_order_relaxed);
  };
  const std::size_t size = buffer_size_.load(std::memory_order_relaxed);
  if (active_ && !started_) {
    RCLCPP_WARN(logger,
                "MPC is waiting for the buffer to be filled... Current size "
                "%zu",
                size);
  }
  if (buffer_low_.exchange(false)) {
    RCLCPP_WARN(logger,
                "MPC is running and the buffer size becomes low. Current "
                "size %zu",
                size);
  }
  if (buffer_empty_.exchange(false)) {
    RCLCPP_ERROR(logger,
                 "MPC is running but the buffer does not have enough data. "
                 "Current size %zu",
                 size);
  }
  if (const std::size_t n = load(buffer_full_)) {
    RCLCPP_WARN(logger, "%zu mpc_input points lost: trajectory buffer full", n);
  }
  if (const std::size_t n = slots.dropped() - dropped) {
    dropped += n;
    RCLCPP_WARN(logger,
                "%zu mpc_input points lost: input queue full or wrong sizes",
                n);
  }
  if (const std::size_t n = load(state_unread_)) {
    RCLCPP_ERROR(logger, "%zu cycles without a state: state interface unread",
                 n);
  }
  if (const std::size_t n = load(solve_failed_)) {
    RCLCPP_ERROR(logger, "%zu MPC cycles without a control", n);
  }
  if (const std::size_t n = load(debug_failed_)) {
    RCLCPP_ERROR(logger, "%zu mpc_debug messages not published: wrong sizes",
                 n);
  }
  if (const std::size_t n = load(lfc_write_failed_)) {
    RCLCPP_ERROR(logger, "%zu cycles without the control written to LFC: busy",
                 n);
  }
  if (const std::size_t n = load(solve_missed_)) {
    RCLCPP_WARN(logger,
                "%zu MPC solves started a whole ocp.dt late: the reference "
                "fell behind",
                n);
  }
  if (const std::size_t n = load(solver_exceptions_)) {
    RCLCPP_ERROR(logger, "%zu solver cycles ended by an exception", n);
  }
  if (const std::size_t n = load(publish_skipped_)) {
    RCLCPP_WARN(logger, "%zu messages not published: publisher busy", n);
  }
}

}  // namespace agimus_ros2_control

// Humble: agimus_ros2_control_humble.xml.
PLUGINLIB_EXPORT_CLASS(agimus_ros2_control::AgimusController,
                       agimus_ros2_control::AgimusControllerBase)

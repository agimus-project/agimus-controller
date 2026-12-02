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
  solver_.init([this](const rclcpp::Time&, const rclcpp::Duration&) {
    solver_cycle();
    return controller_interface::return_type::OK;
  });
  return CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration
AgimusController::command_interface_configuration() const {
  return {controller_interface::interface_configuration_type::NONE, {}};
}

controller_interface::InterfaceConfiguration
AgimusController::state_interface_configuration() const {
  if (!state_reader_) {
    return {controller_interface::interface_configuration_type::NONE, {}};
  }
  return {controller_interface::interface_configuration_type::INDIVIDUAL,
          state_reader_->state_interface_names()};
}

CallbackReturn AgimusController::on_configure(
    const rclcpp_lifecycle::State& /*previous_state*/) {
  using namespace agimus_controller;
  using linear_feedback_controller_msgs::msg::Control;
  const auto logger = get_node()->get_logger();
  const char* step = "parameters";
  try {
    const Params params = param_listener_->get_params();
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
    robot.q0 = Eigen::Map<const Eigen::VectorXd>(
        params.q0.data(), static_cast<Eigen::Index>(params.q0.size()));
    robot.free_flyer = params.free_flyer;
    robot.collision_as_capsule = params.collision_as_capsule;
    robot.self_collision = params.self_collision;
    robot.armature = Eigen::Map<const Eigen::VectorXd>(
        params.ocp.armature.data(),
        static_cast<Eigen::Index>(params.ocp.armature.size()));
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
    const auto capacity = static_cast<std::size_t>(params.buffer_capacity);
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
        params.moving_joint_names, params.free_flyer, params.base_state_prefix,
        params.joint_velocity_filter_coefficient);
    Control control_msg = make_control_message(
        static_cast<std::size_t>(ocp->nu()), ocp->problem()->get_ndx(),
        params.moving_joint_names);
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
    // As the Python node: best effort, depth 10.
    auto publisher =
        std::make_unique<realtime_tools::RealtimePublisher<Control>>(
            get_node()->create_publisher<Control>(
                "control", rclcpp::QoS(10).best_effort()));
    publisher->lock();
    publisher->msg_ = control_msg;  // sized: copies never allocate
    publisher->unlock();
    auto timer = get_node()->create_wall_timer(
        std::chrono::seconds(1),
        [this, input_slots, dropped = std::make_shared<std::size_t>(0)] {
          log_diagnostics(*input_slots, *dropped);
        });

    // Commit: nothing above changed a member.
    params_ = params;
    robot_models_ = std::move(robot_models);
    warm_start_ = std::move(warm_start);
    mpc_ = std::move(mpc);
    input_slots_ = std::move(input_slots);
    state_reader_ = std::move(state_reader);
    mpc_input_subscription_ = std::move(subscription);
    control_publisher_ = std::move(publisher);
    diagnostics_timer_ = std::move(timer);
    state_ = make_robot_state(model.nq, model.nv);
    joint_effort_ = Eigen::VectorXd::Zero(
        static_cast<Eigen::Index>(params_.moving_joint_names.size()));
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
  // A running mpc_input callback keeps its own slots alive.
  mpc_input_subscription_.reset();
  diagnostics_timer_.reset();
  control_publisher_.reset();
  return CallbackReturn::SUCCESS;
}

CallbackReturn AgimusController::on_activate(
    const rclcpp_lifecycle::State& /*previous_state*/) {
  const auto logger = get_node()->get_logger();
  if (activated_) {
    // The library has no reset: a stale buffer and rolling id would survive.
    // FAILURE, not ERROR: ERROR ends in the finalized state, where cleanup
    // is impossible.
    RCLCPP_ERROR(logger,
                 "on_activate: already activated once; cleanup and configure "
                 "the controller before activating it again.");
    return CallbackReturn::FAILURE;
  }
  if (!state_reader_->assign(state_interfaces_)) {
    RCLCPP_ERROR(logger, "on_activate: a state interface is missing.");
    return CallbackReturn::ERROR;
  }
  activated_ = true;
  solver_.start_thread();
  active_ = true;
  return CallbackReturn::SUCCESS;
}

CallbackReturn AgimusController::on_deactivate(
    const rclcpp_lifecycle::State& /*previous_state*/) {
  // Waits for a running cycle; nothing publishes afterwards.
  solver_.stop_thread();
  active_ = false;
  return CallbackReturn::SUCCESS;
}

controller_interface::return_type AgimusController::update(
    const rclcpp::Time& time, const rclcpp::Duration& period) {
  // The staging state belongs to the solver thread while a cycle runs.
  if (solver_.is_trigger_cycle_in_progress()) {
    return controller_interface::return_type::OK;
  }
  if (!state_reader_->read(state_interfaces_, nullptr, state_, joint_effort_)) {
    state_unread_.fetch_add(1, std::memory_order_relaxed);
    return controller_interface::return_type::OK;
  }
  state_.time = std::chrono::nanoseconds(time.nanoseconds());
  state_stamp_ = time;
  solver_.trigger_async_callback(time, period);
  return controller_interface::return_type::OK;
}

void AgimusController::solver_cycle() {
  if (!before_solve()) return;
  // The solve: its allocations are the known third-party ones
  // (agimus_controller_cpp doc/rt_safety.md).
  after_solve(mpc_->run(state_, state_.time));
}

bool AgimusController::before_solve() {
  using agimus_controller::Status;
  input_slots_->drain(
      [this](const agimus_controller::WeightedTrajectoryPoint& point) {
        if (mpc_->push_back(point) == Status::kBufferFull) {
          buffer_full_.fetch_add(1, std::memory_order_relaxed);
        }
      });
  // Task 7: apply the pending transforms and geometry placements here.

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
}

void AgimusController::publish_control() noexcept {
  if (!control_publisher_->trylock()) {
    publish_skipped_.fetch_add(1, std::memory_order_relaxed);
    return;
  }
  control_publisher_->msg_ = control_msg_;
  control_publisher_->unlockAndPublish();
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
  if (const std::size_t n = load(publish_skipped_)) {
    RCLCPP_WARN(logger, "%zu controls not published: publisher busy", n);
  }
}

}  // namespace agimus_ros2_control

PLUGINLIB_EXPORT_CLASS(agimus_ros2_control::AgimusController,
                       controller_interface::ControllerInterface)

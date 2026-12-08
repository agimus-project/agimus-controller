#include "agimus_ros2_control/agimus_controller.hpp"

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "agimus_ros2_control/conversions.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace agimus_ros2_control {

using controller_interface::CallbackReturn;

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
  if (force_sensor_) {
    for (auto& n : force_sensor_->get_state_interface_names()) {
      names.push_back(std::move(n));
    }
  }
  return {controller_interface::interface_configuration_type::INDIVIDUAL,
          names};
}

CallbackReturn AgimusController::on_cleanup(
    const rclcpp_lifecycle::State& /*previous_state*/) {
  // R22: the join on_deactivate skips. Off the real-time loop: a service call.
  solver_.stop_thread();
  // A running mpc_input callback keeps its own slots alive.
  mpc_input_subscription_.reset();
  diagnostics_timer_.reset();
  transform_inputs_.reset();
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
      (force_sensor_ &&
       !force_sensor_->assign_loaned_state_interfaces(state_interfaces_))) {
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
  if (force_sensor_) force_sensor_->release_interfaces();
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
  // R27: the clock stepped back past the last solve (NTP, a simulation
  // reset): restart the schedule, or no solve would run until it catches up.
  if (now < next_solve_ns_ - solve_period_ns_) {
    clock_stepped_back_.fetch_add(1, std::memory_order_relaxed);
    next_solve_ns_ = now;
  }
  // R28: due 5% of ocp.dt early, for the loop's jitter: with update_rate =
  // 1/ocp.dt, a cycle a few microseconds early would otherwise skip a solve.
  // The staging state belongs to the solver thread while a solve runs: retry
  // next cycle.
  if (now + solve_period_ns_ / 20 < next_solve_ns_ ||
      solver_.is_trigger_cycle_in_progress()) {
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
  return !force_sensor_ || force_sensor_->read_force(measured_force_);
}

void AgimusController::solver_cycle() noexcept {
  // Nothing throws today; an exception rethrown in update would deactivate
  // the chain (Jazzy) or end the process (Humble).
  try {
    // On the solver thread: the kinematics stay off the controller manager's
    // loop.
    if (force_sensor_) core_->set_contact_force(state_, measured_force_);
    // As the Python node, mpc_buffer_size is published every cycle, before
    // the start-up too.
    if (!before_solve()) {
      publish_buffer_size();
      return;
    }
    // The solve: its allocations are the known third-party ones
    // (agimus_controller_cpp doc/rt_safety.md).
    const auto start = std::chrono::steady_clock::now();
    const agimus_controller::Status solved = core_->run(state_);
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
        static_cast<std::int32_t>(core_->buffer_size());
    buffer_size_publisher_->unlockAndPublish();
  }
}

bool AgimusController::before_solve() {
  using agimus_controller::Status;
  input_slots_->drain(
      [this](const agimus_controller::WeightedTrajectoryPoint& point) {
        if (core_->push_back(point) == Status::kBufferFull) {
          buffer_full_.fetch_add(1, std::memory_order_relaxed);
        }
      });
  apply_poses();

  buffer_size_.store(core_->buffer_size(), std::memory_order_relaxed);
  if (!started_.load(std::memory_order_relaxed)) {
    if (!core_->has_horizons(2.0)) return false;
    // Once per activation, before the real-time loop: allocates and logs.
    const auto logger = get_node()->get_logger();
    try {
      const bool converged = core_->start_up(state_);
      RCLCPP_INFO(logger,
                  "MPC is initialized and buffer has enough data (%zu "
                  "points). Starting to compute controls.%s",
                  core_->buffer_size(),
                  converged ? "" : " The start-up solve did not converge.");
    } catch (const std::exception& e) {
      RCLCPP_ERROR_THROTTLE(logger, *get_node()->get_clock(), 5000,
                            "MPC start-up failed: %s", e.what());
      return false;
    }
    started_.store(true, std::memory_order_relaxed);
  }

  switch (core_->keep_level()) {
    case MpcCore::Level::kOk:
      break;
    case MpcCore::Level::kLow:
      buffer_low_.store(true, std::memory_order_relaxed);
      break;
    case MpcCore::Level::kEmpty:
      buffer_empty_.store(true, std::memory_order_relaxed);
      break;
  }

  if (params_.constant_delay && pending_control_) {
    // The previous result first, then the state it will act on.
    publish_control();
    pending_control_ = false;
    (void)core_->integrate(state_, previous_feedforward_);
  }
  return true;
}

void AgimusController::after_solve(agimus_controller::Status solved) noexcept {
  const agimus_controller::OcpResults& results = core_->results();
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
  for (std::size_t i = 0; i < pose_slots_->transforms.size(); ++i) {
    core_->set_input_transform(i, *pose_slots_->transforms[i].readFromRT());
  }
  for (std::size_t i = 0; i < pose_slots_->geometries.size(); ++i) {
    const auto* placement = pose_slots_->geometries[i].readFromRT();
    if (placement->has_value()) {
      core_->set_geometry_placement(pose_slots_->geometry_indexes[i],
                                    **placement);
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
    if (fill_mpc_debug(core_->debug_data(), debug_publisher_->msg_) ==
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
  if (const std::size_t n = load(clock_stepped_back_)) {
    RCLCPP_WARN(logger,
                "%zu times the clock stepped back: the MPC schedule restarted",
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

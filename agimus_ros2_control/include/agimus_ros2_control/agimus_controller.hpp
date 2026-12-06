#pragma once

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <Eigen/Core>
#include <agimus_controller/mpc.hpp>
#include <agimus_controller/robot_models.hpp>
#include <agimus_controller/warm_start.hpp>
#include <agimus_msgs/msg/mpc_debug.hpp>
#include <agimus_msgs/msg/mpc_input.hpp>
#include <atomic>
#include <builtin_interfaces/msg/duration.hpp>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <geometry_msgs/msg/pose.hpp>
#include <linear_feedback_controller_msgs/msg/control.hpp>
#include <linear_feedback_controller_msgs/msg/sensor.hpp>
#include <memory>
#include <optional>
#include <pinocchio/multibody/data.hpp>
#include <pinocchio/multibody/fwd.hpp>
#include <pinocchio/spatial/se3.hpp>
#include <realtime_tools/async_function_handler.hpp>
#include <realtime_tools/realtime_buffer.hpp>
#include <realtime_tools/realtime_publisher.hpp>
#include <std_msgs/msg/int32.hpp>
#include <vector>

#include "agimus_ros2_control/agimus_ros2_control_parameters.hpp"
#include "agimus_ros2_control/input_slots.hpp"
#include "agimus_ros2_control/ros_versions.hpp"
#include "agimus_ros2_control/state_reader.hpp"
#include "agimus_ros2_control/triple_buffer.hpp"
#include "controller_interface/chainable_controller_interface.hpp"
#include "controller_interface/controller_interface.hpp"

namespace agimus_ros2_control {

/// Poses from non-real-time callbacks to the solver thread: one slot per
/// Ocp::input_transforms() entry (empty: none) and one per moving geometry
/// (empty: nothing received yet).
struct PoseSlots {
  using Slot = realtime_tools::RealtimeBuffer<std::optional<pinocchio::SE3>>;
  PoseSlots(std::size_t n_transforms, std::vector<pinocchio::GeomIndex> indexes)
      : transforms(n_transforms),
        geometries(indexes.size()),
        geometry_indexes(std::move(indexes)) {}
  std::vector<Slot> transforms;
  std::vector<Slot> geometries;
  std::vector<pinocchio::GeomIndex> geometry_indexes;  // of geometries
};

/// A soft-contact OCP's force feedback: the force-torque sensor, and how its
/// force becomes RobotState::contact_force.
struct ForceFeedback {
  ForceFeedback(const std::string& sensor_name, const pinocchio::Model& model)
      : sensor(sensor_name), data(model) {}
  ForceSensor sensor;
  pinocchio::FrameIndex sensor_frame = 0;   // force_torque_sensor.frame
  pinocchio::FrameIndex contact_frame = 0;  // the soft contact's frame
  /// The OCP's force is in the contact frame's axes (ref = local), else in
  /// the world's (local_world_aligned, world).
  bool local = true;
  Eigen::Index axis = -1;  // 1D: the contact's axis; 3D: -1
  pinocchio::Data data;    // the reduced model's, for the solver thread
  /// The force in the sensor frame: staging, as the state.
  Eigen::Vector3d measured = Eigen::Vector3d::Zero();
};

/// lfc_chained: LFC's control references in their order (LFC's
/// chained_control parameter): feedforward, feedback gain (row-major),
/// initial state (LFC's state references), control/stamp.
using ControlSlot = std::vector<double>;

/// Jazzy+: a plain controller, which reads the free flyer from state
/// interfaces. Humble: chainable, for the floating-base estimator to fill its
/// base reference interfaces, as LFC's.
#if CONTROLLER_INTERFACE_VERSION_AT_LEAST(4, 0, 0)
using AgimusControllerBase = controller_interface::ControllerInterface;
#else
using AgimusControllerBase = controller_interface::ChainableControllerInterface;
#endif

class AgimusController : public AgimusControllerBase {
 public:
  controller_interface::CallbackReturn on_init() override;
  controller_interface::InterfaceConfiguration command_interface_configuration()
      const override;
  controller_interface::InterfaceConfiguration state_interface_configuration()
      const override;
  controller_interface::CallbackReturn on_configure(
      const rclcpp_lifecycle::State& previous_state) override;
  controller_interface::CallbackReturn on_cleanup(
      const rclcpp_lifecycle::State& previous_state) override;
  controller_interface::CallbackReturn on_activate(
      const rclcpp_lifecycle::State& previous_state) override;
  controller_interface::CallbackReturn on_deactivate(
      const rclcpp_lifecycle::State& previous_state) override;
#if CONTROLLER_INTERFACE_VERSION_AT_LEAST(4, 0, 0)
  /// Reads the state every cycle and starts a solve every ocp.dt, when the
  /// solver thread is idle (R21).
  controller_interface::return_type update(
      const rclcpp::Time& time, const rclcpp::Duration& period) override;
#else
  /// The base, `<controller>/<kBaseInterfaceNames>`; read with a free flyer.
  std::vector<hardware_interface::CommandInterface>
  on_export_reference_interfaces() override;
  controller_interface::return_type update_reference_from_subscribers()
      override {
    return controller_interface::return_type::OK;
  }
  /// update on Jazzy+.
  controller_interface::return_type update_and_write_commands(
      const rclcpp::Time& time, const rclcpp::Duration& period) override;
#endif

 private:
  friend struct AgimusControllerTestAccess;  // test_agimus_controller.cpp

  /// The solver thread's cycle: before_solve, Mpc::run, after_solve. An
  /// exception is counted, never thrown to the controller manager.
  void solver_cycle() noexcept;
  /// Drains the inputs into the buffer, starts the MPC once, keeps the buffer
  /// level as the Python node and, with constant_delay, publishes the
  /// previous result and integrates the state. False: no solve this cycle.
  bool before_solve();
  /// Fills the control from the solve and publishes it (constant_delay:
  /// keeps it for the next cycle).
  void after_solve(agimus_controller::Status solved) noexcept;
  /// The control to LFC: published, or with lfc_chained handed to update.
  void publish_control() noexcept;
  /// lfc_chained: front() into LFC's references, control/stamp NaN first and
  /// set last. False, the stamp left NaN, if a write failed.
  bool write_lfc_control() noexcept;
  /// Stages the sensor's force; true without force feedback. False if a
  /// component is unavailable or NaN.
  bool read_force() noexcept;
  /// The staged force into state_.contact_force, in the OCP's frame and
  /// axes (forward kinematics at state_.q).
  void set_contact_force() noexcept;
  /// Hands the transforms and geometry placements received since the last
  /// cycle to the OCP.
  void apply_poses() noexcept;
  /// mpc_buffer_size (publish_buffer_size).
  void publish_buffer_size() noexcept;
  /// ocp_solve_time, ocp_x0 and mpc_debug (publish_debug_data).
  void publish_debug() noexcept;
  /// Python buffer_has_enough_data: buffer length * dt >= ratio * total_time.
  bool has_horizons(double ratio) const noexcept;
  /// The 1 Hz timer: logs what the real-time path counted.
  void log_diagnostics(const InputSlots& slots, std::size_t& dropped);

  std::shared_ptr<ParamListener> param_listener_;

  // Built by on_configure, committed together at its end.
  Params params_;
  std::unique_ptr<agimus_controller::RobotModels> robot_models_;
  std::shared_ptr<agimus_controller::WarmStartShiftPreviousSolution>
      warm_start_;
  std::unique_ptr<agimus_controller::Mpc> mpc_;
  // Shared with the mpc_input callback, which may outlive a cleanup.
  std::shared_ptr<InputSlots> input_slots_;
  std::unique_ptr<StateReader> state_reader_;
  std::unique_ptr<ForceFeedback> force_feedback_;  // null: no soft contact
  rclcpp::Subscription<agimus_msgs::msg::MpcInput>::SharedPtr
      mpc_input_subscription_;
  // Null with lfc_chained.
  std::unique_ptr<realtime_tools::RealtimePublisher<
      linear_feedback_controller_msgs::msg::Control>>
      control_publisher_;
  // lfc_chained: `<lfc_name>/control/...`, and the control from the solver
  // thread to update. Empty and null otherwise.
  std::vector<std::string> lfc_command_names_;
  std::unique_ptr<TripleBuffer<ControlSlot>> lfc_control_;
  bool lfc_pending_ = false;  // front() not completely written yet
  rclcpp::TimerBase::SharedPtr diagnostics_timer_;
  // Shared with the callbacks that write into it, as input_slots_.
  std::shared_ptr<PoseSlots> pose_slots_;
  std::vector<rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr>
      geometry_subscriptions_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::TimerBase::SharedPtr tf_timer_;
  // Debug topics, null when not published.
  std::unique_ptr<
      realtime_tools::RealtimePublisher<builtin_interfaces::msg::Duration>>
      solve_time_publisher_;
  std::unique_ptr<realtime_tools::RealtimePublisher<
      linear_feedback_controller_msgs::msg::Sensor>>
      x0_publisher_;
  std::unique_ptr<realtime_tools::RealtimePublisher<agimus_msgs::msg::MpcDebug>>
      debug_publisher_;
  std::unique_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Int32>>
      buffer_size_publisher_;
  std::chrono::nanoseconds solve_duration_{0};

  // Real-time data, sized by on_configure. update's own: the state read
  // (and velocity-filtered) every cycle, and the time the next solve is due
  // (-1: the first cycle after activation).
  agimus_controller::RobotState measured_;
  Eigen::VectorXd measured_effort_;
  std::int64_t next_solve_ns_ = -1;
  std::int64_t solve_period_ns_ = 0;  // ocp.dt
  // The staging state: written by update when a solve starts, while the
  // solver thread is idle, then read by the solver thread.
  agimus_controller::RobotState state_;
  rclcpp::Time state_stamp_;
  // Humble with a free flyer: reference_interfaces_, set by on_activate.
  const double* base_references_ = nullptr;
  Eigen::VectorXd joint_effort_;
  linear_feedback_controller_msgs::msg::Control control_msg_;
  Eigen::VectorXd previous_feedforward_;  // constant_delay
  bool pending_control_ = false;          // constant_delay: control_msg_ unsent
  bool activated_ = false;  // since configure: no second activation

  // Set by the real-time path, logged by diagnostics_timer_.
  std::atomic<bool> active_{false};
  std::atomic<bool> started_{false};
  std::atomic<bool> buffer_low_{false};
  std::atomic<bool> buffer_empty_{false};
  std::atomic<std::size_t> buffer_size_{0};
  std::atomic<std::size_t> buffer_full_{0};
  std::atomic<std::size_t> publish_skipped_{0};
  std::atomic<std::size_t> state_unread_{0};
  std::atomic<std::size_t> solve_failed_{0};
  std::atomic<std::size_t> debug_failed_{0};
  std::atomic<std::size_t> lfc_write_failed_{0};
  std::atomic<std::size_t> solve_missed_{0};
  std::atomic<std::size_t> solver_exceptions_{0};

  // Last: destroyed first, so that its thread stops before what it uses.
  realtime_tools::AsyncFunctionHandler<controller_interface::return_type>
      solver_;
};

}  // namespace agimus_ros2_control

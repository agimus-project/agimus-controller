#pragma once

#include <Eigen/Core>
#include <agimus_controller/mpc_data.hpp>
#include <agimus_controller/status.hpp>
#include <agimus_controller/trajectory_point.hpp>
#include <agimus_msgs/msg/mpc_debug.hpp>
#include <agimus_msgs/msg/mpc_input.hpp>
#include <chrono>
#include <cstddef>
#include <linear_feedback_controller_msgs/msg/control.hpp>
#include <string>
#include <vector>

namespace agimus_ros2_control {

/// Python mpc_msg_to_weighted_traj_point. Writes into `out`, whose vectors must
/// already be sized (make_trajectory_point); never allocates.
/// Returns kSizeMismatch if a vector of `msg` differs in size from `out`'s,
/// kBufferFull if there are more than kMaxEndEffectors end effectors or a frame
/// name is too long. `out` is left untouched on error.
/// @rt mpc_input_to_point
agimus_controller::Status mpc_input_to_point(
    const agimus_msgs::msg::MpcInput& msg, std::chrono::nanoseconds now,
    agimus_controller::WeightedTrajectoryPoint& out) noexcept;

/// Fills `msg` (made by make_control_message) from the first node of
/// `results`: feedback_gain, feedforward, and initial_state from `x0` and the
/// measured `joint_effort`. With `free_flyer`, x0.q = [base pose (x y z qx qy
/// qz qw), joints] and x0.v = [base twist (linear, angular), joints]. Header
/// stamps are left to the caller. Never allocates.
/// Returns kSizeMismatch, writing nothing, if the gain, feedforward, x0 or
/// joint_effort sizes disagree with `msg`; kOk otherwise.
/// @rt fill_control
agimus_controller::Status fill_control(
    const agimus_controller::OcpResults& results,
    const agimus_controller::RobotState& x0,
    const Eigen::Ref<const Eigen::VectorXd>& joint_effort, bool free_flyer,
    bool feedback_gains,
    linear_feedback_controller_msgs::msg::Control& msg) noexcept;

/// Setup (allocates): a message with every array sized and the joint names
/// set; LFC ignores a message without names.
linear_feedback_controller_msgs::msg::Control make_control_message(
    std::size_t nu, std::size_t ndx,
    const std::vector<std::string>& joint_names);

/// Python mpc_debug_data_to_msg. Writes `data` into `msg` (made by
/// make_mpc_debug_message from data of the same sizes): states and controls
/// predictions, residuals and references (each a rows x cols matrix, row-major,
/// as Python's matrix_numpy_to_msg), trajectory_point_id, kkt_norm, nb_iter and
/// nb_qp_iter. Never allocates.
/// Returns kSizeMismatch, writing nothing, if a matrix or a list of `msg`
/// differs in size from `data`'s; kOk otherwise.
/// @rt fill_mpc_debug
agimus_controller::Status fill_mpc_debug(
    const agimus_controller::MpcDebugData& data,
    agimus_msgs::msg::MpcDebug& msg) noexcept;

/// Setup (allocates): a message sized for `data`, with the residual and
/// reference names set.
agimus_msgs::msg::MpcDebug make_mpc_debug_message(
    const agimus_controller::MpcDebugData& data);

}  // namespace agimus_ros2_control

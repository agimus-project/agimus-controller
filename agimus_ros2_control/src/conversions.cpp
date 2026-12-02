#include "agimus_ros2_control/conversions.hpp"

#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cassert>

namespace agimus_ros2_control {

using agimus_controller::EndEffectorInput;
using agimus_controller::Status;
using agimus_controller::Vector6d;
using agimus_controller::WeightedTrajectoryPoint;

template <typename Vec>
Eigen::Map<const Eigen::VectorXd> map(const Vec& v) {
  return {v.data(), static_cast<Eigen::Index>(v.size())};
}

bool same_size(const std::vector<double>& v, const Eigen::VectorXd& e) {
  return static_cast<Eigen::Index>(v.size()) == e.size();
}

Vector6d map6(const std::array<double, 6>& a) {
  return Eigen::Map<const Vector6d>(a.data());
}

using RowMajorMatrix =
    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>;

/// LFC's (and Python matrix_numpy_to_msg's) layout: rows x cols, row-major.
void size_matrix(std_msgs::msg::Float64MultiArray& a, std::size_t rows,
                 std::size_t cols) {
  a.layout.data_offset = 0;
  a.layout.dim.resize(2);
  a.layout.dim[0].label = "rows";
  a.layout.dim[0].size = rows;
  a.layout.dim[0].stride = rows * cols;
  a.layout.dim[1].label = "cols";
  a.layout.dim[1].size = cols;
  a.layout.dim[1].stride = cols;
  a.data.assign(rows * cols, 0.0);
}

bool has_shape(const std_msgs::msg::Float64MultiArray& a, std::size_t rows,
               std::size_t cols) {
  return a.layout.dim.size() == 2 && a.layout.dim[0].size == rows &&
         a.layout.dim[1].size == cols && a.data.size() == rows * cols;
}

/// One row per vector (all of size `cols`).
bool has_shape(const std_msgs::msg::Float64MultiArray& a,
               const std::vector<Eigen::VectorXd>& rows) {
  const auto cols = static_cast<std::size_t>(rows.empty() ? 0 : rows[0].size());
  if (!has_shape(a, rows.size(), cols)) return false;
  return std::all_of(rows.begin(), rows.end(), [cols](const auto& r) {
    return static_cast<std::size_t>(r.size()) == cols;
  });
}

void write_rows(const std::vector<Eigen::VectorXd>& rows,
                std_msgs::msg::Float64MultiArray& a) noexcept {
  for (std::size_t i = 0; i < rows.size(); ++i) {
    Eigen::Map<Eigen::VectorXd>(a.data.data() + i * rows[i].size(),
                                rows[i].size()) = rows[i];
  }
}

std_msgs::msg::Float64MultiArray make_matrix(const Eigen::MatrixXd& m) {
  std_msgs::msg::Float64MultiArray a;
  size_matrix(a, static_cast<std::size_t>(m.rows()),
              static_cast<std::size_t>(m.cols()));
  return a;
}

std_msgs::msg::Float64MultiArray make_matrix(
    const std::vector<Eigen::VectorXd>& rows) {
  std_msgs::msg::Float64MultiArray a;
  size_matrix(a, rows.size(),
              static_cast<std::size_t>(rows.empty() ? 0 : rows[0].size()));
  return a;
}

Status mpc_input_to_point(const agimus_msgs::msg::MpcInput& msg,
                          std::chrono::nanoseconds now,
                          WeightedTrajectoryPoint& out) noexcept {
  if (msg.ee_inputs.size() > agimus_controller::kMaxEndEffectors) {
    return Status::kBufferFull;
  }
  for (const auto& ee : msg.ee_inputs) {
    if (ee.frame_id.size() > agimus_controller::kMaxFrameNameLength) {
      return Status::kBufferFull;
    }
  }
  if (!same_size(msg.q, out.q) || !same_size(msg.w_q, out.w_q) ||
      !same_size(msg.qdot, out.qdot) || !same_size(msg.w_qdot, out.w_qdot) ||
      !same_size(msg.qddot, out.qddot) ||
      !same_size(msg.w_qddot, out.w_qddot) ||
      !same_size(msg.robot_effort, out.robot_effort) ||
      !same_size(msg.w_robot_effort, out.w_robot_effort)) {
    return Status::kSizeMismatch;
  }

  out.id = msg.id;
  out.time = now;
  out.q = map(msg.q);
  out.w_q = map(msg.w_q);
  out.qdot = map(msg.qdot);
  out.w_qdot = map(msg.w_qdot);
  out.qddot = map(msg.qddot);
  out.w_qddot = map(msg.w_qddot);
  out.robot_effort = map(msg.robot_effort);
  out.w_robot_effort = map(msg.w_robot_effort);
  out.w_collision_avoidance = msg.w_collision_avoidance;

  out.ee_inputs.clear();
  for (const auto& m : msg.ee_inputs) {
    EndEffectorInput ee;
    ee.frame_name.assign(m.frame_id);
    // Like pin.XYZQUATToSE3: the quaternion is normalized.
    Eigen::Quaterniond q(m.pose.orientation.w, m.pose.orientation.x,
                         m.pose.orientation.y, m.pose.orientation.z);
    q.normalize();
    ee.pose =
        pinocchio::SE3(q.toRotationMatrix(),
                       Eigen::Vector3d(m.pose.position.x, m.pose.position.y,
                                       m.pose.position.z));
    ee.w_pose = map6(m.w_pose);
    ee.twist = pinocchio::Motion(
        Eigen::Vector3d(m.twist.linear.x, m.twist.linear.y, m.twist.linear.z),
        Eigen::Vector3d(m.twist.angular.x, m.twist.angular.y,
                        m.twist.angular.z));
    ee.w_twist = map6(m.w_twist);
    ee.force = pinocchio::Force(
        Eigen::Vector3d(m.force.force.x, m.force.force.y, m.force.force.z),
        Eigen::Vector3d(m.force.torque.x, m.force.torque.y, m.force.torque.z));
    ee.w_force = map6(m.w_force);
    out.ee_inputs.push_back(ee);
  }
  return Status::kOk;
}

Status fill_control(
    const agimus_controller::OcpResults& results,
    const agimus_controller::RobotState& x0,
    const Eigen::Ref<const Eigen::VectorXd>& joint_effort, bool free_flyer,
    bool feedback_gains,
    linear_feedback_controller_msgs::msg::Control& msg) noexcept {
  auto& gain = msg.feedback_gain.data;
  auto& s = msg.initial_state;
  const Eigen::MatrixXd& K = results.riccati_gains[0];
  const Eigen::VectorXd& ff = results.feed_forward_terms[0];
  const auto nj = static_cast<Eigen::Index>(s.joint_state.position.size());
  const auto& dims = msg.feedback_gain.layout.dim;
  if (dims.size() != 2 || static_cast<Eigen::Index>(dims[0].size) != K.rows() ||
      static_cast<Eigen::Index>(dims[1].size) != K.cols() ||
      static_cast<Eigen::Index>(gain.size()) != K.size() ||
      static_cast<Eigen::Index>(msg.feedforward.data.size()) != ff.size() ||
      static_cast<Eigen::Index>(s.joint_state.velocity.size()) != nj ||
      static_cast<Eigen::Index>(s.joint_state.effort.size()) != nj ||
      joint_effort.size() != nj || x0.q.size() != nj + (free_flyer ? 7 : 0) ||
      x0.v.size() != nj + (free_flyer ? 6 : 0)) {
    return Status::kSizeMismatch;
  }

  if (feedback_gains) {
    Eigen::Map<RowMajorMatrix>(gain.data(), K.rows(), K.cols()) = K;
  } else {
    std::fill(gain.begin(), gain.end(), 0.0);
  }
  Eigen::Map<Eigen::VectorXd>(msg.feedforward.data.data(), ff.size()) = ff;

  Eigen::Map<Eigen::VectorXd>(s.joint_state.position.data(), nj) =
      x0.q.tail(nj);
  Eigen::Map<Eigen::VectorXd>(s.joint_state.velocity.data(), nj) =
      x0.v.tail(nj);
  Eigen::Map<Eigen::VectorXd>(s.joint_state.effort.data(), nj) = joint_effort;
  if (free_flyer) {
    s.base_pose.position.x = x0.q[0];
    s.base_pose.position.y = x0.q[1];
    s.base_pose.position.z = x0.q[2];
    s.base_pose.orientation.x = x0.q[3];
    s.base_pose.orientation.y = x0.q[4];
    s.base_pose.orientation.z = x0.q[5];
    s.base_pose.orientation.w = x0.q[6];
    s.base_twist.linear.x = x0.v[0];
    s.base_twist.linear.y = x0.v[1];
    s.base_twist.linear.z = x0.v[2];
    s.base_twist.angular.x = x0.v[3];
    s.base_twist.angular.y = x0.v[4];
    s.base_twist.angular.z = x0.v[5];
  }
  return Status::kOk;
}

linear_feedback_controller_msgs::msg::Control make_control_message(
    std::size_t nu, std::size_t ndx,
    const std::vector<std::string>& joint_names) {
  linear_feedback_controller_msgs::msg::Control msg;
  size_matrix(msg.feedback_gain, nu, ndx);
  size_matrix(msg.feedforward, nu, 1);
  auto& js = msg.initial_state.joint_state;
  js.name = joint_names;
  js.position.assign(joint_names.size(), 0.0);
  js.velocity.assign(joint_names.size(), 0.0);
  js.effort.assign(joint_names.size(), 0.0);
  return msg;
}

Status fill_mpc_debug(const agimus_controller::MpcDebugData& data,
                      agimus_msgs::msg::MpcDebug& msg) noexcept {
  const auto& ocp = data.ocp;
  if (!has_shape(msg.states_predictions, ocp.result.states) ||
      !has_shape(msg.control_predictions, ocp.result.feed_forward_terms) ||
      msg.residuals.size() != ocp.residuals.size() ||
      msg.references.size() != ocp.references.size()) {
    return Status::kSizeMismatch;
  }
  const auto fits = [](const auto& items, const auto& named) {
    for (std::size_t i = 0; i < items.size(); ++i) {
      if (!has_shape(named[i].data,
                     static_cast<std::size_t>(items[i].data.rows()),
                     static_cast<std::size_t>(items[i].data.cols()))) {
        return false;
      }
    }
    return true;
  };
  if (!fits(ocp.residuals, msg.residuals) ||
      !fits(ocp.references, msg.references)) {
    return Status::kSizeMismatch;
  }

  write_rows(ocp.result.states, msg.states_predictions);
  write_rows(ocp.result.feed_forward_terms, msg.control_predictions);
  const auto write = [](const auto& items, auto& named) {
    for (std::size_t i = 0; i < items.size(); ++i) {
      const Eigen::MatrixXd& m = items[i].data;
      Eigen::Map<RowMajorMatrix>(named[i].data.data.data(), m.rows(),
                                 m.cols()) = m;
    }
  };
  write(ocp.residuals, msg.residuals);
  write(ocp.references, msg.references);
  msg.trajectory_point_id = data.reference_id;
  msg.kkt_norm = ocp.kkt_norm;
  msg.nb_iter = ocp.nb_iter;
  msg.nb_qp_iter = ocp.nb_qp_iter;
  return Status::kOk;
}

agimus_msgs::msg::MpcDebug make_mpc_debug_message(
    const agimus_controller::MpcDebugData& data) {
  agimus_msgs::msg::MpcDebug msg;
  msg.states_predictions = make_matrix(data.ocp.result.states);
  msg.control_predictions = make_matrix(data.ocp.result.feed_forward_terms);
  const auto make = [](const auto& items, auto& out) {
    for (const auto& item : items) {
      agimus_msgs::msg::Residual r;
      r.name = item.name;
      r.data = make_matrix(item.data);
      out.push_back(std::move(r));
    }
  };
  make(data.ocp.residuals, msg.residuals);
  make(data.ocp.references, msg.references);
  return msg;
}

}  // namespace agimus_ros2_control

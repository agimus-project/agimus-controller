#include <gtest/gtest.h>

#include <cmath>
#include <linear_feedback_controller_msgs/eigen_conversions.hpp>

#include "agimus_ros2_control/conversions.hpp"

using agimus_controller::Status;

namespace agimus_ros2_control {

constexpr int kNq = 3;

agimus_msgs::msg::MpcInput make_msg() {
  agimus_msgs::msg::MpcInput m;
  m.id = 7;
  double v = 1.0;
  for (auto* vec : {&m.q, &m.w_q, &m.qdot, &m.w_qdot, &m.qddot, &m.w_qddot,
                    &m.robot_effort, &m.w_robot_effort}) {
    vec->resize(kNq);
    for (auto& x : *vec) x = v++;
  }
  m.w_collision_avoidance = 0.5;
  m.ee_inputs.resize(2);
  for (std::size_t i = 0; i < 2; ++i) {
    auto& e = m.ee_inputs[i];
    const double o = 100.0 * (i + 1);
    e.frame_id = i == 0 ? "tool" : "elbow";
    e.pose.position.x = o + 1;
    e.pose.position.y = o + 2;
    e.pose.position.z = o + 3;
    // Normalized (0.1, 0.2, 0.3, 0.9) as x y z w.
    const double n = std::sqrt(0.95);
    e.pose.orientation.x = 0.1 / n;
    e.pose.orientation.y = 0.2 / n;
    e.pose.orientation.z = 0.3 / n;
    e.pose.orientation.w = 0.9 / n;
    e.twist.linear.x = o + 4;
    e.twist.linear.y = o + 5;
    e.twist.linear.z = o + 6;
    e.twist.angular.x = o + 7;
    e.twist.angular.y = o + 8;
    e.twist.angular.z = o + 9;
    e.force.force.x = o + 10;
    e.force.force.y = o + 11;
    e.force.force.z = o + 12;
    e.force.torque.x = o + 13;
    e.force.torque.y = o + 14;
    e.force.torque.z = o + 15;
    for (int k = 0; k < 6; ++k) {
      e.w_pose[k] = o + 20 + k;
      e.w_twist[k] = o + 30 + k;
      e.w_force[k] = o + 40 + k;
    }
  }
  return m;
}

agimus_controller::OcpResults make_results(int nu, int ndx) {
  agimus_controller::OcpResults r;
  r.resize(2, ndx + 1, ndx, nu);
  for (auto& K : r.riccati_gains) {
    for (int i = 0; i < nu; ++i)
      for (int j = 0; j < ndx; ++j) K(i, j) = 10.0 * i + j + 1;
    break;
  }
  r.feed_forward_terms[0] = Eigen::VectorXd::LinSpaced(nu, 1.0, 2.0);
  return r;
}

TEST(MpcInputToPoint, CopiesEveryField) {
  const auto m = make_msg();
  auto out = agimus_controller::make_trajectory_point(kNq, kNq);
  ASSERT_EQ(mpc_input_to_point(m, std::chrono::nanoseconds(42), out),
            Status::kOk);
  EXPECT_EQ(out.id, 7);
  EXPECT_EQ(out.time.count(), 42);
  EXPECT_EQ(out.q, Eigen::Vector3d(1, 2, 3));
  EXPECT_EQ(out.w_q, Eigen::Vector3d(4, 5, 6));
  EXPECT_EQ(out.qdot, Eigen::Vector3d(7, 8, 9));
  EXPECT_EQ(out.w_qdot, Eigen::Vector3d(10, 11, 12));
  EXPECT_EQ(out.qddot, Eigen::Vector3d(13, 14, 15));
  EXPECT_EQ(out.w_qddot, Eigen::Vector3d(16, 17, 18));
  EXPECT_EQ(out.robot_effort, Eigen::Vector3d(19, 20, 21));
  EXPECT_EQ(out.w_robot_effort, Eigen::Vector3d(22, 23, 24));
  EXPECT_EQ(out.w_collision_avoidance, 0.5);
  ASSERT_EQ(out.ee_inputs.size(), 2u);
  for (std::size_t i = 0; i < 2; ++i) {
    const auto& e = out.ee_inputs[i];
    const double o = 100.0 * (i + 1);
    EXPECT_EQ(e.frame_name, i == 0 ? "tool" : "elbow");
    EXPECT_EQ(e.pose.translation(), Eigen::Vector3d(o + 1, o + 2, o + 3));
    const double n = std::sqrt(0.95);
    const Eigen::Quaterniond q(0.9 / n, 0.1 / n, 0.2 / n, 0.3 / n);  // w x y z
    EXPECT_TRUE(e.pose.rotation().isApprox(q.toRotationMatrix()));
    EXPECT_EQ(e.twist.linear(), Eigen::Vector3d(o + 4, o + 5, o + 6));
    EXPECT_EQ(e.twist.angular(), Eigen::Vector3d(o + 7, o + 8, o + 9));
    EXPECT_EQ(e.force.linear(), Eigen::Vector3d(o + 10, o + 11, o + 12));
    EXPECT_EQ(e.force.angular(), Eigen::Vector3d(o + 13, o + 14, o + 15));
    for (int k = 0; k < 6; ++k) {
      EXPECT_EQ(e.w_pose[k], o + 20 + k);
      EXPECT_EQ(e.w_twist[k], o + 30 + k);
      EXPECT_EQ(e.w_force[k], o + 40 + k);
    }
  }
}

TEST(MpcInputToPoint, RejectsWrongSize) {
  auto m = make_msg();
  m.q.push_back(0.0);
  auto out = agimus_controller::make_trajectory_point(kNq, kNq);
  EXPECT_EQ(mpc_input_to_point(m, std::chrono::nanoseconds(1), out),
            Status::kSizeMismatch);
  EXPECT_EQ(out.q.size(), kNq);
  EXPECT_EQ(out.id, -1);
}

TEST(MpcInputToPoint, RejectsTooManyEndEffectors) {
  auto m = make_msg();
  m.ee_inputs.resize(agimus_controller::kMaxEndEffectors + 1);
  auto out = agimus_controller::make_trajectory_point(kNq, kNq);
  EXPECT_EQ(mpc_input_to_point(m, std::chrono::nanoseconds(1), out),
            Status::kBufferFull);
  m = make_msg();
  m.ee_inputs[0].frame_id.assign(agimus_controller::kMaxFrameNameLength + 1,
                                 'x');
  EXPECT_EQ(mpc_input_to_point(m, std::chrono::nanoseconds(1), out),
            Status::kBufferFull);
}

TEST(FillControl, ZeroGainsWhenDisabled) {
  const auto r = make_results(2, 4);
  auto msg = make_control_message(2, 4, {"a", "b"});
  auto x0 = agimus_controller::make_robot_state(2, 2);
  fill_control(r, x0, Eigen::Vector2d::Zero(), false, true, msg);
  fill_control(r, x0, Eigen::Vector2d::Zero(), false, false, msg);
  ASSERT_EQ(msg.feedback_gain.data.size(), 8u);
  for (double d : msg.feedback_gain.data) EXPECT_EQ(d, 0.0);
  EXPECT_EQ(msg.feedforward.data[1], 2.0);
}

TEST(FillControl, CopiesFirstNode) {
  const auto r = make_results(2, 4);
  auto msg = make_control_message(2, 4, {"a", "b"});
  auto x0 = agimus_controller::make_robot_state(9, 8);
  x0.q << 1, 2, 3, 4, 5, 6, 7, 8, 9;
  x0.v << 11, 12, 13, 14, 15, 16, 17, 18;
  fill_control(r, x0, Eigen::Vector2d(21, 22), true, true, msg);
  EXPECT_EQ(msg.feedback_gain.data[0], 1.0);
  EXPECT_EQ(msg.feedback_gain.data[3], 4.0);
  EXPECT_EQ(msg.feedback_gain.data[4], 11.0);  // row-major
  EXPECT_EQ(msg.feedforward.data, (std::vector<double>{1.0, 2.0}));
  const auto& s = msg.initial_state;
  EXPECT_EQ(s.base_pose.position.z, 3.0);
  EXPECT_EQ(s.base_pose.orientation.x, 4.0);
  EXPECT_EQ(s.base_pose.orientation.y, 5.0);
  EXPECT_EQ(s.base_pose.orientation.z, 6.0);
  EXPECT_EQ(s.base_pose.orientation.w, 7.0);
  EXPECT_EQ(s.base_twist.linear.x, 11.0);
  EXPECT_EQ(s.base_twist.angular.z, 16.0);
  EXPECT_EQ(s.joint_state.position, (std::vector<double>{8, 9}));
  EXPECT_EQ(s.joint_state.velocity, (std::vector<double>{17, 18}));
  EXPECT_EQ(s.joint_state.effort, (std::vector<double>{21, 22}));
}

TEST(FillControl, RejectsSizeMismatch) {
  const auto r = make_results(2, 4);
  auto msg = make_control_message(2, 4, {"a", "b"});
  const auto before = msg;
  auto x0 = agimus_controller::make_robot_state(2, 2);
  EXPECT_EQ(fill_control(r, x0, Eigen::Vector3d::Ones(), false, true, msg),
            Status::kSizeMismatch);
  EXPECT_EQ(msg, before);
  // free_flyer expects the base part in x0.
  EXPECT_EQ(fill_control(r, x0, Eigen::Vector2d::Ones(), true, true, msg),
            Status::kSizeMismatch);
  EXPECT_EQ(msg, before);
}

TEST(FillControl, LfcReadsItBack) {
  const auto r = make_results(2, 4);
  auto msg = make_control_message(2, 4, {"a", "b"});
  auto x0 = agimus_controller::make_robot_state(2, 2);
  x0.q << 0.1, 0.2;
  x0.v << 0.3, 0.4;
  ASSERT_EQ(fill_control(r, x0, Eigen::Vector2d(0.5, 0.6), false, true, msg),
            Status::kOk);

  linear_feedback_controller_msgs::Eigen::Control e;
  e.feedback_gain.resize(2, 4);
  e.feedforward.resize(2);
  e.initial_state.joint_state.position.resize(2);
  e.initial_state.joint_state.velocity.resize(2);
  e.initial_state.joint_state.effort.resize(2);
  linear_feedback_controller_msgs::controlMsgToEigen(msg, e);
  EXPECT_EQ(e.feedback_gain, r.riccati_gains[0]);
  EXPECT_EQ(e.feedforward, r.feed_forward_terms[0]);
  EXPECT_EQ(e.initial_state.joint_state.name,
            (std::vector<std::string>{"a", "b"}));
  EXPECT_EQ(e.initial_state.joint_state.position, x0.q);
  EXPECT_EQ(e.initial_state.joint_state.velocity, x0.v);
  EXPECT_EQ(e.initial_state.joint_state.effort, Eigen::Vector2d(0.5, 0.6));
}

// Python mpc_debug_data_to_msg on the same data: every matrix goes through
// matrix_numpy_to_msg, i.e. labels "rows" and "cols", rows x cols, strides
// (size, cols), row-major data.
TEST(Conversions, MpcDebugMatchesPython) {
  agimus_controller::MpcDebugData d;
  d.ocp.result.states = {Eigen::Vector2d(1, 2), Eigen::Vector2d(3, 4),
                         Eigen::Vector2d(5, 6)};
  d.ocp.result.feed_forward_terms = {Eigen::VectorXd::Constant(1, 7.0),
                                     Eigen::VectorXd::Constant(1, 8.0)};
  Eigen::MatrixXd residual(2, 3);
  residual << 1, 2, 3, 4, 5, 6;
  d.ocp.residuals = {{"collision", residual}};
  d.ocp.references = {{"pose", Eigen::Matrix<double, 7, 1>::LinSpaced(7, 1, 7)},
                      {"rotation", Eigen::Matrix3d::Identity()}};
  d.reference_id = 42;
  d.ocp.kkt_norm = 0.25;
  d.ocp.nb_iter = 3;
  d.ocp.nb_qp_iter = 17;

  // Sized from other values: only the shapes matter.
  auto shape = d;
  shape.ocp.result.states.assign(3, Eigen::Vector2d::Zero());
  auto msg = make_mpc_debug_message(shape);
  ASSERT_EQ(fill_mpc_debug(d, msg), Status::kOk);

  const auto expect_matrix = [](const std_msgs::msg::Float64MultiArray& m,
                                std::size_t rows, std::size_t cols,
                                const std::vector<double>& data) {
    ASSERT_EQ(m.layout.dim.size(), 2u);
    EXPECT_EQ(m.layout.data_offset, 0u);
    EXPECT_EQ(m.layout.dim[0].label, "rows");
    EXPECT_EQ(m.layout.dim[0].size, rows);
    EXPECT_EQ(m.layout.dim[0].stride, rows * cols);
    EXPECT_EQ(m.layout.dim[1].label, "cols");
    EXPECT_EQ(m.layout.dim[1].size, cols);
    EXPECT_EQ(m.layout.dim[1].stride, cols);
    EXPECT_EQ(m.data, data);
  };
  expect_matrix(msg.states_predictions, 3, 2, {1, 2, 3, 4, 5, 6});
  expect_matrix(msg.control_predictions, 2, 1, {7, 8});
  ASSERT_EQ(msg.residuals.size(), 1u);
  EXPECT_EQ(msg.residuals[0].name, "collision");
  expect_matrix(msg.residuals[0].data, 2, 3, {1, 2, 3, 4, 5, 6});
  ASSERT_EQ(msg.references.size(), 2u);
  EXPECT_EQ(msg.references[0].name, "pose");
  expect_matrix(msg.references[0].data, 7, 1, {1, 2, 3, 4, 5, 6, 7});
  EXPECT_EQ(msg.references[1].name, "rotation");
  expect_matrix(msg.references[1].data, 3, 3, {1, 0, 0, 0, 1, 0, 0, 0, 1});
  EXPECT_EQ(msg.trajectory_point_id, 42);
  EXPECT_EQ(msg.kkt_norm, 0.25);
  EXPECT_EQ(msg.nb_iter, 3);
  EXPECT_EQ(msg.nb_qp_iter, 17);

  // A message of another size is refused and left as it was.
  d.ocp.result.states.pop_back();
  const auto before = msg;
  EXPECT_EQ(fill_mpc_debug(d, msg), Status::kSizeMismatch);
  EXPECT_EQ(msg, before);
}

}  // namespace agimus_ros2_control

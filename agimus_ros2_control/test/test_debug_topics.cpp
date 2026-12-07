// The debug topics.
#include <gmock/gmock.h>

#include <agimus_controller/testing/rt_check.hpp>
#include <builtin_interfaces/msg/duration.hpp>
#include <linear_feedback_controller_msgs/msg/sensor.hpp>
#include <std_msgs/msg/int32.hpp>

#include "controller_rig.hpp"

namespace agimus_ros2_control {

TEST_F(AgimusControllerTest, PublishesDebugTopics) {
  Rig rig({rclcpp::Parameter("publish_debug_data", true),
           rclcpp::Parameter("publish_buffer_size", true)});
  ASSERT_TRUE(rig.ready) << log_text();
  AgimusController& c = *rig.controller;
  std::vector<std::int32_t> sizes;
  std::size_t sizes_at_first_control = 0;
  std::vector<builtin_interfaces::msg::Duration> solve_times;
  std::vector<linear_feedback_controller_msgs::msg::Sensor> x0s;
  std::vector<agimus_msgs::msg::MpcDebug> debugs;
  const auto qos = rclcpp::QoS(1000).best_effort();
  auto& node = rig.node();
  const auto s1 = node->create_subscription<std_msgs::msg::Int32>(
      "mpc_buffer_size", qos,
      [&](const std_msgs::msg::Int32& m) { sizes.push_back(m.data); });
  const auto s2 = node->create_subscription<builtin_interfaces::msg::Duration>(
      "ocp_solve_time", qos, [&](const builtin_interfaces::msg::Duration& m) {
        solve_times.push_back(m);
      });
  const auto s3 =
      node->create_subscription<linear_feedback_controller_msgs::msg::Sensor>(
          "ocp_x0", qos,
          [&](const linear_feedback_controller_msgs::msg::Sensor& m) {
            x0s.push_back(m);
          });
  const auto s4 = node->create_subscription<agimus_msgs::msg::MpcDebug>(
      "mpc_debug", qos,
      [&](const agimus_msgs::msg::MpcDebug& m) { debugs.push_back(m); });
  ASSERT_TRUE(rig.cycle_until(
      [&] {
        return s1->get_publisher_count() > 0 && s2->get_publisher_count() > 0 &&
               s3->get_publisher_count() > 0 && s4->get_publisher_count() > 0;
      },
      5s));

  // Waiting for the start-up: the size is published, nothing else.
  ASSERT_TRUE(rig.cycle_until([&] { return !sizes.empty(); }, 5s));
  EXPECT_EQ(sizes.front(), 0);
  EXPECT_TRUE(solve_times.empty());

  rig.feed(0, 3 * kHorizonPoints);
  ASSERT_TRUE(rig.cycle_until([&] { return !rig.controls.empty(); }, 30s))
      << log_text();
  ASSERT_TRUE(rig.cycle_until(
      [&] { return !solve_times.empty() && !x0s.empty() && !debugs.empty(); },
      10s));
  rig.spin_for(200ms);

  EXPECT_EQ(AgimusControllerTestAccess::debug_failed(c), 0u) << log_text();
  EXPECT_GT(sizes.back(), 0);
  EXPECT_GT(
      solve_times.front().sec * 1000000000LL + solve_times.front().nanosec, 0);
  EXPECT_EQ(x0s.front().joint_state.position, as_vector(kQ));
  EXPECT_EQ(x0s.front().joint_state.name, panda_joints());
  const auto& d = debugs.front();
  ASSERT_EQ(d.states_predictions.layout.dim.size(), 2u);
  EXPECT_EQ(d.states_predictions.layout.dim[0].size, kHorizonPoints);
  EXPECT_EQ(d.states_predictions.layout.dim[1].size, 2u * kJoints);
  EXPECT_EQ(d.control_predictions.layout.dim[0].size, kHorizonPoints - 1);
  EXPECT_GT(d.nb_iter, 0);
  EXPECT_GE(d.trajectory_point_id, 0);

  // The publishers' copies never allocate, once the solver thread is idle.
  AgimusControllerTestAccess::wait_idle(c);
  CHECK_RT_SAFE(AgimusControllerTestAccess::publish_debug(c));
  CHECK_RT_SAFE(AgimusControllerTestAccess::publish_buffer_size(c));
  CHECK_RT_SAFE(AgimusControllerTestAccess::apply_poses(c));
}

}  // namespace agimus_ros2_control

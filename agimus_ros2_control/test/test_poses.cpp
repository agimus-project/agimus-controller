// Transforms and moving geometries.
#include <gmock/gmock.h>

#include <agimus_controller/testing/rt_check.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <tf2_ros/static_transform_broadcaster.hpp>
#include <tf2_ros/transform_broadcaster.hpp>

#include "agimus_ros2_control/conversions.hpp"
#include "controller_rig.hpp"

namespace agimus_ros2_control {

/// n_controls + 1 mpc_input points whose end effector is the visual-servoing
/// frame (panda_hand_tcp_vs), weights non-zero.
std::vector<agimus_controller::WeightedTrajectoryPoint> visual_servoing_horizon(
    int n) {
  std::vector<agimus_controller::WeightedTrajectoryPoint> horizon;
  for (int k = 0; k < n; ++k) {
    auto input = moving_target_input(k);
    input.ee_inputs[0].frame_id += "_vs";
    auto point = agimus_controller::make_trajectory_point(kJoints, kJoints);
    EXPECT_EQ(agimus_ros2_control::mpc_input_to_point(input, 0ns, point),
              Status::kOk);
    horizon.push_back(point);
  }
  return horizon;
}

/// The solver callback's first part with the solver thread idle, then the
/// reference of the horizon: kMissingTransform while the OCP's transform is
/// cleared (non-zero weights), kOk once it is set.
Status reference_status(AgimusController& c) {
  AgimusControllerTestAccess::wait_idle(c);
  AgimusControllerTestAccess::before_solve(c);
  return AgimusControllerTestAccess::set_reference(
      c, visual_servoing_horizon(kHorizonPoints));
}

geometry_msgs::msg::TransformStamped universe_to_object(
    const rclcpp::Time& stamp) {
  geometry_msgs::msg::TransformStamped t;
  t.header.stamp = stamp;
  t.header.frame_id = "universe";
  t.child_frame_id = "object";
  t.transform.translation.x = 0.1;
  t.transform.rotation.w = 1.0;
  return t;
}

TEST_F(AgimusControllerTest, VisualServoingUsesTf) {
  Rig rig({}, kVisualServoing);
  ASSERT_TRUE(rig.ready) << log_text();
  AgimusController& c = *rig.controller;

  rig.spin_for(300ms);  // the timer runs: no transform
  EXPECT_EQ(reference_status(c), Status::kMissingTransform);

  // A static transform has stamp 0: never stale.
  tf2_ros::StaticTransformBroadcaster broadcaster(*rig.node());
  broadcaster.sendTransform(universe_to_object(rclcpp::Time(0, 0)));
  rig.spin_for(500ms);
  EXPECT_EQ(reference_status(c), Status::kOk) << log_text();
  AgimusControllerTestAccess::wait_idle(c);
  CHECK_RT_SAFE(AgimusControllerTestAccess::apply_poses(c));  // one set
}

TEST_F(AgimusControllerTest, VisualServoingIgnoresStaleTf) {
  Rig rig({}, kVisualServoing);
  ASSERT_TRUE(rig.ready) << log_text();
  AgimusController& c = *rig.controller;
  tf2_ros::TransformBroadcaster broadcaster(*rig.node());

  // Python: older than 0.5 s means none.
  broadcaster.sendTransform(
      universe_to_object(rig.node()->now() - rclcpp::Duration(2s)));
  rig.spin_for(500ms);
  EXPECT_EQ(reference_status(c), Status::kMissingTransform);

  broadcaster.sendTransform(universe_to_object(rig.node()->now()));
  rig.spin_for(100ms);
  EXPECT_EQ(reference_status(c), Status::kOk) << log_text();

  // The fresh one gets old: cleared again.
  rig.spin_for(1s);
  EXPECT_EQ(reference_status(c), Status::kMissingTransform);
}

TEST_F(AgimusControllerTest, MovingGeometryUpdatesPlacement) {
  const std::string geometry = "obstacle1_capsule_0";
  // The robot is attached to the environment's root (empty frame).
  Rig rig({rclcpp::Parameter("robot_attachment_frame", ""),
           rclcpp::Parameter("collision_pairs_names",
                             std::vector<std::string>{"hand_obstacle"}),
           rclcpp::Parameter("hand_obstacle.first", "panda_hand_capsule_0"),
           rclcpp::Parameter("hand_obstacle.second", geometry),
           rclcpp::Parameter("moving_geometries_names",
                             std::vector<std::string>{geometry, ""})},
          kCollisionAvoidance, true);
  ASSERT_TRUE(rig.ready) << log_text();
  AgimusController& c = *rig.controller;
  const auto publisher =
      rig.node()->create_publisher<geometry_msgs::msg::Pose>(geometry, 10);
  ASSERT_TRUE(rig.cycle_until(
      [&] { return publisher->get_subscription_count() > 0; }, 5s));

  Eigen::VectorXd x = Eigen::VectorXd::Zero(2 * kJoints);
  x.head(kJoints) = Eigen::Map<const Eigen::VectorXd>(kQ.data(), kJoints);
  const auto value_after = [&](const pinocchio::SE3& placement) {
    geometry_msgs::msg::Pose pose;
    pose.position.x = placement.translation().x();
    pose.position.y = placement.translation().y();
    pose.position.z = placement.translation().z();
    const Eigen::Quaterniond q(placement.rotation());
    pose.orientation.x = q.x();
    pose.orientation.y = q.y();
    pose.orientation.z = q.z();
    pose.orientation.w = q.w();
    publisher->publish(pose);
    rig.spin_for(300ms);
    AgimusControllerTestAccess::wait_idle(c);
    AgimusControllerTestAccess::before_solve(c);
    return AgimusControllerTestAccess::collision_value(c, x);
  };

  const pinocchio::SE3 configured =
      AgimusControllerTestAccess::configured_placement(c, geometry);
  const double at_configured = value_after(configured);
  pinocchio::SE3 moved = configured;
  moved.translation().x() += 0.1;
  const double at_moved = value_after(moved);
  EXPECT_NE(at_moved, at_configured);
  CHECK_RT_SAFE(AgimusControllerTestAccess::apply_poses(c));  // one geometry
  EXPECT_NEAR(value_after(configured), at_configured, 1e-12);
}

}  // namespace agimus_ros2_control

// The soft contact: the force-torque sensor and the contact force.
#include <gmock/gmock.h>

#include <agimus_controller/testing/rt_check.hpp>
#include <cstdio>
#include <fstream>

#include "controller_rig.hpp"

namespace agimus_ros2_control {

// ---- Force feedback ---------------------------------------------------------

TEST_F(AgimusControllerTest, SoftContactNeedsSensor) {
  Descriptions descriptions(true, true);
  {
    auto controller = make_controller(panda_parameters(kForceFeedback3d));
    ASSERT_NE(controller, nullptr);
    EXPECT_NE(controller->configure().id(), State::PRIMARY_STATE_INACTIVE);
    EXPECT_THAT(log_text(), ::testing::HasSubstr("force_torque_sensor.name"));
  }
  auto controller = make_controller(panda_parameters(
      kForceFeedback3d,
      {rclcpp::Parameter("force_torque_sensor.name", kSensor),
       rclcpp::Parameter("force_torque_sensor.frame", "no_such_frame")}));
  ASSERT_NE(controller, nullptr);
  EXPECT_NE(controller->configure().id(), State::PRIMARY_STATE_INACTIVE);
  EXPECT_THAT(log_text(), ::testing::HasSubstr("no_such_frame"));
}

// LFC's state has no force rows: refused at configure, not at the switch.
TEST_F(AgimusControllerTest, ChainedRejectsSoftContact) {
  Descriptions descriptions(true, true);
  auto controller = make_controller(panda_parameters(
      kForceFeedback3d,
      {rclcpp::Parameter("lfc_chained", true),
       rclcpp::Parameter("force_torque_sensor.name", kSensor),
       rclcpp::Parameter("force_torque_sensor.frame", kSensorFrame)}));
  ASSERT_NE(controller, nullptr);
  EXPECT_NE(controller->configure().id(), State::PRIMARY_STATE_INACTIVE);
  EXPECT_THAT(log_text(), ::testing::HasSubstr("lfc_chained"));
  EXPECT_THAT(log_text(), ::testing::HasSubstr("soft contact"));
}

TEST_F(AgimusControllerTest, ContactForceInContactFrame) {
  using agimus_controller::test::ScopedRtGuard;
  const std::vector<rclcpp::Parameter> sensor = {
      rclcpp::Parameter("force_torque_sensor.name", kSensor),
      rclcpp::Parameter("force_torque_sensor.frame", kSensorFrame)};
  // The sensor frame is the contact frame turned 90 degrees about z.
  const Eigen::Vector3d in_contact(-kWrench[1], kWrench[0], kWrench[2]);
  const auto contact_force_after_update = [](Rig& rig) {
    AgimusController& c = *rig.controller;
    AgimusControllerTestAccess::wait_idle(c);
    std::size_t calls = 0;
    {
      ScopedRtGuard guard(/*forbid_eigen_malloc=*/false);
      EXPECT_EQ(rig.update(), controller_interface::return_type::OK);
      calls = guard.allocations();
    }
    EXPECT_EQ(calls, 0u);
    AgimusControllerTestAccess::wait_idle(c);  // its solver cycle
    const Eigen::Vector3d force = AgimusControllerTestAccess::contact_force(c);
    // Again, on this thread: the solver thread's part never allocates.
    CHECK_RT_SAFE(AgimusControllerTestAccess::set_contact_force(c));
    EXPECT_EQ(AgimusControllerTestAccess::contact_force(c), force);
    return force;
  };

  {
    // 3D, ref = local_world_aligned: the world's axes.
    Rig rig(sensor, kForceFeedback3d);
    ASSERT_TRUE(rig.ready) << log_text();
    const Eigen::Vector3d expected =
        AgimusControllerTestAccess::frame_rotation(
            *rig.controller, "panda_hand_tcp",
            Eigen::Map<const Eigen::VectorXd>(kQ.data(), kJoints)) *
        in_contact;
    const Eigen::Vector3d force = contact_force_after_update(rig);
    EXPECT_TRUE(force.isApprox(expected, 1e-12))
        << force.transpose() << " != " << expected.transpose();
  }
  {
    // 3D, ref = local: the contact frame's axes.
    std::string text = read_file(kForceFeedback3d);
    const std::string lwa = "\"local_world_aligned\"";
    for (auto at = text.find(lwa); at != std::string::npos;
         at = text.find(lwa)) {
      text.replace(at, lwa.size(), "\"local\"");
    }
    const fs::path local =
        fs::temp_directory_path() / "agimus_force_feedback_3d_local.toml";
    std::ofstream(local) << text;
    Rig rig(sensor, local.string());
    ASSERT_TRUE(rig.ready) << log_text();
    const Eigen::Vector3d force = contact_force_after_update(rig);
    EXPECT_TRUE(force.isApprox(in_contact, 1e-12))
        << force.transpose() << " != " << in_contact.transpose();
    fs::remove(local);
  }
  {
    // 1D along z, ref = local: the contact frame's z only.
    Rig rig(sensor, kForceFeedback1d);
    ASSERT_TRUE(rig.ready) << log_text();
    const Eigen::Vector3d force = contact_force_after_update(rig);
    EXPECT_TRUE(
        force.isApprox(Eigen::Vector3d(0.0, 0.0, in_contact.z()), 1e-12))
        << force.transpose();
  }
}

TEST_F(AgimusControllerTest, NanSensorValueIsUnread) {
  Rig rig({rclcpp::Parameter("force_torque_sensor.name", kSensor),
           rclcpp::Parameter("force_torque_sensor.frame", kSensorFrame)},
          kForceFeedback3d);
  ASSERT_TRUE(rig.ready) << log_text();
  AgimusController& c = *rig.controller;
  // As a joint value: the state is not handed to the solver.
  rig.set_value(kSensor + "/force.y", std::numeric_limits<double>::quiet_NaN());
  AgimusControllerTestAccess::wait_idle(c);
  const std::size_t unread = AgimusControllerTestAccess::state_unread(c);
  EXPECT_EQ(rig.update(), controller_interface::return_type::OK);
  EXPECT_EQ(AgimusControllerTestAccess::state_unread(c), unread + 1);
  AgimusControllerTestAccess::wait_idle(c);
  EXPECT_EQ(AgimusControllerTestAccess::contact_force(c),
            Eigen::Vector3d::Zero());
}

}  // namespace agimus_ros2_control

// on_configure and its checks.
#include <filesystem>

#include "controller_rig.hpp"

namespace agimus_ros2_control {

TEST_F(AgimusControllerTest, ConfiguresOnPanda) {
  Descriptions descriptions(true, true);
  auto controller = make_controller(panda_parameters(kGoalReaching));
  ASSERT_NE(controller, nullptr);
  EXPECT_EQ(controller->configure().id(), State::PRIMARY_STATE_INACTIVE)
      << log_text();
}

// R21: Mpc::run drops one reference point per solve, and update starts one
// solve per ocp.dt: a rate below 1 / ocp.dt cannot keep up. 0 is the
// controller manager's rate.
TEST_F(AgimusControllerTest, UpdateRateBelowOneOverDtFails) {
  Descriptions descriptions(true, true);
  auto controller = make_controller(panda_parameters(kGoalReaching), 50);
  ASSERT_NE(controller, nullptr);
  EXPECT_EQ(controller->configure().id(), State::PRIMARY_STATE_UNCONFIGURED);
  EXPECT_TRUE(log_has("update_rate is 50") && log_has("ocp.dt is 0.01"))
      << log_text();
}

TEST_F(AgimusControllerTest, UpdateRateZeroOrAboveOneOverDtConfigures) {
  for (const int rate : {0, 100, 500, 1000}) {
    Descriptions descriptions(true, true);
    auto controller = make_controller(panda_parameters(kGoalReaching), rate);
    ASSERT_NE(controller, nullptr);
    EXPECT_EQ(controller->configure().id(), State::PRIMARY_STATE_INACTIVE)
        << "rate " << rate << "\n"
        << log_text();
  }
}

// Jazzy and newer give the controller the manager's rate at configure; Humble
// clamps it only after configure, so a slow manager goes unseen there.
TEST_F(AgimusControllerTest, ManagerBelowOneOverDtFails) {
#if !CONTROLLER_INTERFACE_VERSION_AT_LEAST(4, 0, 0)
  GTEST_SKIP() << "Humble sets the manager's rate after configure";
#endif
  Descriptions descriptions(true, true);
  auto controller = make_controller(panda_parameters(kGoalReaching), 0, 50);
  ASSERT_NE(controller, nullptr);
  EXPECT_EQ(controller->configure().id(), State::PRIMARY_STATE_UNCONFIGURED);
  EXPECT_TRUE(log_has("update_rate is 50")) << log_text();
}

TEST_F(AgimusControllerTest, NonPositiveDtFails) {
  for (const double dt : {0.0, -0.01}) {
    Descriptions descriptions(true, true);
    auto controller = make_controller(
        panda_parameters(kGoalReaching, {rclcpp::Parameter("ocp.dt", dt)}));
    ASSERT_NE(controller, nullptr);
    EXPECT_EQ(controller->configure().id(), State::PRIMARY_STATE_UNCONFIGURED)
        << "dt " << dt;
    EXPECT_TRUE(log_has("ocp.dt is")) << log_text();
  }
}

// The example configuration (config/agimus_controller.yaml) configures: it
// cannot rot. Only the OCP file path differs (package:// needs an install).
TEST_F(AgimusControllerTest, ConfiguresFromExampleConfig) {
  Descriptions descriptions(true, true);
  auto parameters = rclcpp::parameter_map_from_yaml_file(EXAMPLE_CONFIG)
                        .at("/agimus_controller");
  for (auto& p : parameters) {
    if (p.get_name() == "ocp.definition_file") {
      p = rclcpp::Parameter(p.get_name(), kGoalReaching);
    }
  }
  // update_rate, if the file sets one, is the controller's own parameter:
  // the controller manager reads only `type` and `params_file` there.
  auto controller = make_controller(parameters);
  ASSERT_NE(controller, nullptr);
  EXPECT_EQ(controller->configure().id(), State::PRIMARY_STATE_INACTIVE)
      << log_text();
}

TEST_F(AgimusControllerTest, ConfigureFailsWithoutSrdf) {
  Descriptions descriptions(true, false);
  auto controller = make_controller(panda_parameters(
      kGoalReaching, {rclcpp::Parameter("description_timeout", 0.2)}));
  ASSERT_NE(controller, nullptr);
  const auto start = std::chrono::steady_clock::now();
  EXPECT_NE(controller->configure().id(), State::PRIMARY_STATE_INACTIVE);
  EXPECT_LT(std::chrono::steady_clock::now() - start, std::chrono::seconds(1));
  EXPECT_THAT(log_text(), ::testing::HasSubstr("/robot_srdf_description"));
}

TEST_F(AgimusControllerTest, ConfigureFailsOnBadOcpFile) {
  // goal_reaching.toml with an unknown key in [agimus].
  std::string text = read_file(kGoalReaching);
  const std::string table = "[agimus]\n";
  const auto at = text.find(table);
  ASSERT_NE(at, std::string::npos);
  text.insert(at + table.size(), "foo = 1\n");
  const fs::path bad = fs::temp_directory_path() / "agimus_bad_ocp.toml";
  std::ofstream(bad) << text;

  Descriptions descriptions(true, true);
  auto controller = make_controller(panda_parameters(bad.string()));
  ASSERT_NE(controller, nullptr);
  EXPECT_NE(controller->configure().id(), State::PRIMARY_STATE_INACTIVE);
  EXPECT_THAT(log_text(),
              ::testing::ContainsRegex("agimus_bad_ocp\\.toml:[0-9]+:[0-9]+:"));
  EXPECT_THAT(log_text(), ::testing::HasSubstr("agimus.foo"));
  fs::remove(bad);
}

// goal_reaching: dt 0.01, 19 steps; two horizons = 38 points.
constexpr int kTwoHorizonPoints = 38;

TEST_F(AgimusControllerTest, BufferCapacityBelowTwoHorizonsFails) {
  Descriptions descriptions(true, true);
  auto controller = make_controller(panda_parameters(
      kGoalReaching,
      {rclcpp::Parameter("buffer_capacity", kTwoHorizonPoints - 1)}));
  ASSERT_NE(controller, nullptr);
  EXPECT_NE(controller->configure().id(), State::PRIMARY_STATE_INACTIVE);
  EXPECT_THAT(log_text(), ::testing::HasSubstr("buffer_capacity"));
}

TEST_F(AgimusControllerTest, BufferCapacityOfTwoHorizonsConfigures) {
  Descriptions descriptions(true, true);
  auto controller = make_controller(panda_parameters(
      kGoalReaching,
      {rclcpp::Parameter("buffer_capacity", kTwoHorizonPoints)}));
  ASSERT_NE(controller, nullptr);
  EXPECT_EQ(controller->configure().id(), State::PRIMARY_STATE_INACTIVE)
      << log_text();
}

// R19: an asynchronous update would hand LFC a control torn between two
// results.
TEST_F(AgimusControllerTest, ChainedNeedsSynchronousUpdate) {
#if !CONTROLLER_INTERFACE_VERSION_AT_LEAST(4, 0, 0)
  GTEST_SKIP() << "Humble has no asynchronous controllers";
#endif
  Descriptions descriptions(true, true);
  auto controller = make_controller(
      panda_parameters(kGoalReaching, {rclcpp::Parameter("lfc_chained", true),
                                       rclcpp::Parameter("is_async", true)}));
  ASSERT_NE(controller, nullptr);
  EXPECT_NE(controller->configure().id(), State::PRIMARY_STATE_INACTIVE);
  EXPECT_THAT(log_text(), ::testing::HasSubstr("lfc_chained"));
  EXPECT_THAT(log_text(), ::testing::HasSubstr("is_async"));
}

}  // namespace agimus_ros2_control

#include <gmock/gmock.h>
#include <rcutils/logging.h>

#include <chrono>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <vector>

#include "agimus_ros2_control/agimus_controller.hpp"
#include "agimus_ros2_control/ros_versions.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

using agimus_ros2_control::AgimusController;
using lifecycle_msgs::msg::State;

namespace fs = std::filesystem;

// ---- Log capture: the error messages of on_configure ------------------------

std::mutex g_log_mutex;
std::string g_log;
rcutils_logging_output_handler_t g_previous_handler = nullptr;

void capture(const rcutils_log_location_t* location, int severity,
             const char* name, rcutils_time_point_value_t timestamp,
             const char* format, va_list* args) {
  va_list copy;
  va_copy(copy, *args);
  char line[4096];
  std::vsnprintf(line, sizeof line, format, copy);
  va_end(copy);
  {
    std::lock_guard<std::mutex> lock(g_log_mutex);
    g_log += line;
    g_log += '\n';
  }
  if (g_previous_handler != nullptr) {
    g_previous_handler(location, severity, name, timestamp, format, args);
  }
}

std::string log_text() {
  std::lock_guard<std::mutex> lock(g_log_mutex);
  return g_log;
}

// ---- Fixtures ---------------------------------------------------------------

std::string read_file(const fs::path& path) {
  std::ifstream in(path);
  std::stringstream s;
  s << in.rdbuf();
  return s.str();
}

const fs::path kPanda =
    fs::path(EXAMPLE_ROBOT_DATA_DIR) / "robots" / "panda_description";

/// Publishes the given descriptions on their transient-local topics while
/// alive, as robot_state_publisher does.
class Descriptions {
 public:
  Descriptions(bool urdf, bool srdf)
      : node_(std::make_shared<rclcpp::Node>("test_descriptions")) {
    if (urdf) publish("/robot_description", kPanda / "urdf" / "panda.urdf");
    if (srdf) {
      publish("/robot_srdf_description", kPanda / "srdf" / "panda.srdf");
    }
  }

 private:
  void publish(const std::string& topic, const fs::path& file) {
    auto pub = node_->create_publisher<std_msgs::msg::String>(
        topic, rclcpp::QoS(1).transient_local().reliable());
    std_msgs::msg::String msg;
    msg.data = read_file(file);
    pub->publish(msg);
    publishers_.push_back(pub);
  }

  rclcpp::Node::SharedPtr node_;
  std::vector<rclcpp::Publisher<std_msgs::msg::String>::SharedPtr> publishers_;
};

/// The panda's parameters, as the goal-reaching tests of agimus_controller_cpp
/// (7 arm joints, capsules, no self collision, armature 0.1), plus `extra`.
std::vector<rclcpp::Parameter> panda_parameters(
    const std::string& ocp_file, std::vector<rclcpp::Parameter> extra = {}) {
  std::vector<std::string> joints;
  for (int i = 1; i <= 7; ++i)
    joints.push_back("panda_joint" + std::to_string(i));
  std::vector<rclcpp::Parameter> p = {
      rclcpp::Parameter("ocp.definition_file", ocp_file),
      rclcpp::Parameter("moving_joint_names", joints),
      rclcpp::Parameter("self_collision", false),
      rclcpp::Parameter("collision_as_capsule", true),
  };
  p.insert(p.end(), extra.begin(), extra.end());
  return p;
}

/// The controller, initialized outside a controller manager (init differs
/// between Humble and Jazzy). nullptr if init fails.
std::unique_ptr<AgimusController> make_controller(
    const std::vector<rclcpp::Parameter>& parameters) {
  auto controller = std::make_unique<AgimusController>();
  // As the controller manager.
  const auto options =
      rclcpp::NodeOptions()
          .allow_undeclared_parameters(true)
          .automatically_declare_parameters_from_overrides(true)
          .parameter_overrides(parameters);
#if CONTROLLER_INTERFACE_VERSION_AT_LEAST(4, 0, 0)
  controller_interface::ControllerInterfaceParams params;
  params.controller_name = "test_agimus";
  params.update_rate = 100;
  params.controller_manager_update_rate = 100;
  params.node_options = options;
  const auto ret = controller->init(params);
#else
  const auto ret = controller->init("test_agimus", "", options);
#endif
  if (ret != controller_interface::return_type::OK) return nullptr;
  return controller;
}

const std::string kGoalReaching =
    (fs::path(TEST_RESOURCES_DIR) / "goal_reaching.toml").string();

class AgimusControllerTest : public ::testing::Test {
 protected:
  static void SetUpTestSuite() {
    rclcpp::init(0, nullptr);
    // After rclcpp::init, which installs rcl's handler.
    g_previous_handler = rcutils_logging_get_output_handler();
    rcutils_logging_set_output_handler(capture);
    // The URDF's package://example-robot-data meshes.
    const std::string share = kPanda.parent_path().parent_path().parent_path();
    setenv("ROS_PACKAGE_PATH", share.c_str(), 1);
  }
  static void TearDownTestSuite() {
    rcutils_logging_set_output_handler(g_previous_handler);
    rclcpp::shutdown();
  }
  void SetUp() override {
    std::lock_guard<std::mutex> lock(g_log_mutex);
    g_log.clear();
  }
};

TEST_F(AgimusControllerTest, ConfiguresOnPanda) {
  Descriptions descriptions(true, true);
  auto controller = make_controller(panda_parameters(kGoalReaching));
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

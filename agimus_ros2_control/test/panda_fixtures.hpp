#pragma once

// The panda rig shared by test_agimus_controller.cpp and test_chained_lfc.cpp;
// each includes it once. Needs EXAMPLE_ROBOT_DATA_DIR and TEST_RESOURCES_DIR.

#include <gmock/gmock.h>
#include <rcutils/logging.h>

#include <agimus_controller/mpc.hpp>
#include <agimus_controller/ocp_builders.hpp>
#include <agimus_controller/ocp_definition.hpp>
#include <agimus_controller/robot_models.hpp>
#include <agimus_controller/warm_start.hpp>
#include <agimus_msgs/msg/mpc_input.hpp>
#include <array>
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

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

namespace agimus_ros2_control {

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

// The force-torque sensor's frame: the soft contact's frame (panda_hand_tcp)
// turned 90 degrees about z.
const std::string kSensorFrame = "ft_sensor_frame";

/// `urdf` with kSensorFrame added.
std::string with_sensor_frame(std::string urdf) {
  const std::string link =
      "<link name=\"" + kSensorFrame +
      "\"/>\n"
      "<joint name=\"ft_sensor_joint\" type=\"fixed\">\n"
      "  <origin rpy=\"0 0 1.5707963267948966\" xyz=\"0 0 0\"/>\n"
      "  <parent link=\"panda_hand_tcp\"/>\n"
      "  <child link=\"" +
      kSensorFrame + "\"/>\n</joint>\n";
  urdf.insert(urdf.rfind("</robot>"), link);
  return urdf;
}

/// Publishes the given descriptions on their transient-local topics while
/// alive, as robot_state_publisher does.
class Descriptions {
 public:
  Descriptions(bool urdf, bool srdf, bool environment = false)
      : node_(std::make_shared<rclcpp::Node>("test_descriptions")) {
    if (environment) {
      publish("/environment_description",
              read_file(fs::path(TEST_RESOURCES_DIR) /
                        "collision_environment.urdf"));
    }
    // The collision panda (capsules) goes with an environment.
    if (urdf) {
      publish("/robot_description",
              with_sensor_frame(read_file(
                  kPanda / "urdf" /
                  (environment ? "panda_collision.urdf" : "panda.urdf"))));
    }
    if (srdf) {
      publish("/robot_srdf_description",
              read_file(kPanda / "srdf" / "panda.srdf"));
    }
  }

 private:
  void publish(const std::string& topic, const std::string& text) {
    auto pub = node_->create_publisher<std_msgs::msg::String>(
        topic, rclcpp::QoS(1).transient_local().reliable());
    std_msgs::msg::String msg;
    msg.data = text;
    pub->publish(msg);
    publishers_.push_back(pub);
  }

  rclcpp::Node::SharedPtr node_;
  std::vector<rclcpp::Publisher<std_msgs::msg::String>::SharedPtr> publishers_;
};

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

constexpr int kJoints = 7;
constexpr int kHorizonPoints = 20;      // goal_reaching: 19 steps, 20 nodes
constexpr double kMaxSolveTime = 10.0;  // never reached: deterministic solves
const std::array<double, kJoints> kQ = {0.1, -0.7, 0.05, -2.2, 0.02, 1.5, 0.8};
const std::array<double, kJoints> kV = {0.01,  -0.02, 0.03, 0.0,
                                        -0.01, 0.02,  0.005};
const std::array<double, kJoints> kEffort = {1, 2, 3, 4, 5, 6, 7};

std::vector<std::string> panda_joints() {
  std::vector<std::string> joints;
  for (int i = 1; i <= kJoints; ++i) {
    joints.push_back("panda_joint" + std::to_string(i));
  }
  return joints;
}

/// agimus_controller_cpp's moving_target_point (test/mpc_fixtures.cpp) as an
/// mpc_input message.
agimus_msgs::msg::MpcInput moving_target_input(int k) {
  agimus_msgs::msg::MpcInput m;
  m.id = k;
  m.q = {0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785};
  m.w_q.assign(kJoints, 0.01);
  m.qdot.assign(kJoints, 0.0);
  m.w_qdot.assign(kJoints, 0.01);
  m.qddot.assign(kJoints, 0.0);
  m.w_qddot.assign(kJoints, 0.0);
  m.robot_effort.assign(kJoints, 0.0);
  m.w_robot_effort.assign(kJoints, 1e-4);
  m.ee_inputs.resize(1);
  auto& ee = m.ee_inputs[0];
  ee.frame_id = "panda_hand_tcp";
  ee.pose.position.x = 0.45;
  ee.pose.position.y = -0.05 + 0.005 * k;
  ee.pose.position.z = 0.45;
  ee.pose.orientation.x = 1.0;  // diag(1, -1, -1): pointing down
  ee.pose.orientation.w = 0.0;
  ee.w_pose.fill(1e3);
  return m;
}

/// The MPC of on_configure, built here from the same files and parameters.
struct ReferenceMpc {
  std::unique_ptr<agimus_controller::RobotModels> models;
  std::shared_ptr<agimus_controller::WarmStartShiftPreviousSolution> warm_start;
  std::unique_ptr<agimus_controller::Mpc> mpc;
};

ReferenceMpc make_reference_mpc() {
  using namespace agimus_controller;
  RobotModelParameters robot;
  robot.robot_urdf = read_file(kPanda / "urdf" / "panda.urdf");
  robot.srdf = read_file(kPanda / "srdf" / "panda.srdf");
  robot.moving_joint_names = panda_joints();
  robot.collision_as_capsule = true;
  robot.self_collision = false;
  robot.armature = Eigen::VectorXd::Constant(kJoints, 0.1);
  robot.robot_attachment_frame = "robot_attachment_link";
  ReferenceMpc r;
  r.models = std::make_unique<RobotModels>(std::move(robot));

  // The parameters' defaults, but max_solve_time.
  OcpParams p;
  p.dt = 0.01;
  p.dt_factor_n_seq.factors = {1};
  p.dt_factor_n_seq.n_steps = {19};
  p.horizon_size = 19;
  p.solver_iters = 10;
  p.callbacks = false;
  p.qp_iters = 100;
  p.use_debug_data = true;
  p.n_threads = 1;
  p.max_solve_time = kMaxSolveTime;
  p.termination_tolerance = 1e-3;
  p.finalize();

  auto ocp = std::make_shared<Ocp>(
      build_models_from_toml(load_ocp_file(kGoalReaching), *r.models, p), p);
  r.warm_start = std::make_shared<WarmStartShiftPreviousSolution>(*r.models, p);
  const pinocchio::Model& model = r.models->robot_model();
  auto buffer = std::make_shared<TrajectoryBuffer>(
      p.dt_factor_n_seq, 1000, BufferMode::kSliding,
      make_trajectory_point(model.nq, model.nv));
  r.mpc = std::make_unique<Mpc>(ocp, r.warm_start, buffer);
  return r;
}

std::vector<double> as_vector(const std::array<double, kJoints>& a) {
  return {a.begin(), a.end()};
}
}  // namespace agimus_ros2_control

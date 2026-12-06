#include <gmock/gmock.h>

#include <agimus_controller/testing/rt_check.hpp>
#include <atomic>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "agimus_ros2_control/agimus_controller.hpp"
#include "agimus_ros2_control/conversions.hpp"
#include "agimus_ros2_control/ros_versions.hpp"
#include "controller_manager/controller_manager.hpp"
#include "controller_manager_msgs/srv/switch_controller.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "linear_feedback_controller_msgs/msg/sensor.hpp"
#include "panda_fixtures.hpp"

using agimus_controller::Status;
using agimus_ros2_control::AgimusController;
using lifecycle_msgs::msg::State;
using namespace std::chrono_literals;

namespace agimus_ros2_control {

struct AgimusControllerTestAccess {
  static void wait_idle(AgimusController& c) {
    c.solver_.wait_for_trigger_cycle_to_finish();
  }
  static bool has_control_publisher(const AgimusController& c) {
    return c.control_publisher_ != nullptr;
  }
  /// The claimed command interfaces (LFC's control references) by name.
  static std::map<std::string, double> commands(const AgimusController& c) {
    std::map<std::string, double> values;
    for (const auto& command : c.command_interfaces_) {
#if CONTROLLER_INTERFACE_VERSION_AT_LEAST(4, 0, 0)
      values[command.get_name()] = command.get_optional().value_or(
          std::numeric_limits<double>::quiet_NaN());
#else
      values[command.get_name()] = command.get_value();
#endif
    }
    return values;
  }
  static bool before_solve(AgimusController& c) { return c.before_solve(); }
  static Status solve(AgimusController& c) {
    return c.mpc_->run(c.state_, c.state_.time);
  }
  static void after_solve(AgimusController& c, Status solved) {
    c.after_solve(solved);
  }
};

}  // namespace agimus_ros2_control

using agimus_ros2_control::AgimusControllerTestAccess;

const std::string kLfc = "linear_feedback_controller";
const std::string kEstimator = "joint_state_estimator";
const std::string kAgimus = "agimus";
const std::string kStamp = kLfc + "/control/stamp";

std::string number(double value) {
  std::ostringstream s;
  s << std::setprecision(17) << value;
  return s.str();
}

/// The panda with a mock_components system on its 7 arm joints: effort
/// commands, states at kQ, kV and kEffort. disable_commands: LFC's efforts
/// leave the states unchanged.
std::string hardware_urdf() {
  std::string urdf =
      with_sensor_frame(read_file(kPanda / "urdf" / "panda.urdf"));
  std::string block =
      "<ros2_control name=\"panda_mock\" type=\"system\">\n"
      "  <hardware>\n"
      "    <plugin>mock_components/GenericSystem</plugin>\n"
      "    <param name=\"disable_commands\">true</param>\n"
      "  </hardware>\n";
  for (int j = 0; j < kJoints; ++j) {
    const auto state = [&](const char* name, double value) {
      return std::string("    <state_interface name=\"") + name +
             "\"><param name=\"initial_value\">" + number(value) +
             "</param></state_interface>\n";
    };
    block += "  <joint name=\"panda_joint" + std::to_string(j + 1) +
             "\">\n"
             "    <command_interface name=\"effort\"/>\n" +
             state("position", kQ[j]) + state("velocity", kV[j]) +
             state("effort", kEffort[j]) + "  </joint>\n";
  }
  block += "</ros2_control>\n";
  urdf.insert(urdf.rfind("</robot>"), block);
  return urdf;
}

/// The three controllers' parameters: LFC chained, LFC's JointStateEstimator
/// forwarding the hardware state into LFC's state references, and this
/// controller as Task 6's rig (no velocity filter, deterministic solves).
std::string parameters_yaml() {
  const auto list = [](const std::string& prefix, const char* suffix) {
    std::string s = "[";
    for (const auto& j : panda_joints()) {
      s += (s.size() > 1 ? ", " : "") + prefix + j + suffix;
    }
    return s + "]";
  };
  std::string estimator_states;
  std::string estimator_commands;
  for (const char* type : {"/position", "/velocity", "/effort"}) {
    for (const auto& j : panda_joints()) {
      estimator_states += (estimator_states.empty() ? "" : ", ") + j + type;
      estimator_commands +=
          (estimator_commands.empty() ? "" : ", ") + kLfc + "/" + j + type;
    }
  }
  std::string gains;
  for (const auto& j : panda_joints()) {
    gains += "    " + j + ": {p: 100.0, d: 10.0}\n";
  }
  return kLfc +
         ":\n  ros__parameters:\n    moving_joint_names: " + list("", "") +
         "\n" + gains +
         "    robot_has_free_flyer: false\n"
         "    pd_to_lf_transition_duration: 0.05\n"
         "    remove_gravity_compensation_effort: false\n"
         "    chained_control: true\n"
         "    chainable_controller:\n"
         "      command_interfaces: " +
         list("", "/effort") + "\n" + kEstimator +
         ":\n  ros__parameters:\n    state_interfaces: [" + estimator_states +
         "]\n    command_interfaces: [" + estimator_commands + "]\n" + kAgimus +
         ":\n  ros__parameters:\n    ocp:\n"
         "      definition_file: " +
         kGoalReaching +
         "\n      max_solve_time: " + std::to_string(kMaxSolveTime) +
         "\n    moving_joint_names: " + list("", "") +
         "\n    self_collision: false\n    collision_as_capsule: true\n"
         "    joint_velocity_filter_coefficient: 1.0\n"
         "    lfc_chained: true\n"
         "    lfc_name: " +
         kLfc + "\n";
}

/// add_controller ignores `<name>.params_file`: the spec is given here.
struct TestControllerManager : controller_manager::ControllerManager {
  using controller_manager::ControllerManager::add_controller_impl;
  using controller_manager::ControllerManager::ControllerManager;
};

/// A controller manager at 1 kHz on the mock panda with LFC
/// (chained_control), LFC's JointStateEstimator and this controller
/// (lfc_chained), all three active. The loop runs on the test thread, cycle
/// by cycle. Jazzy's manager gives the controllers its own clock's time, so
/// the cycles run on the node's clock in both.
class ChainRig {
 public:
  ChainRig()
      : descriptions_(true, true),
        rsp_(std::make_shared<rclcpp::Node>(
            "robot_state_publisher",
            rclcpp::NodeOptions()
                .automatically_declare_parameters_from_overrides(true)
                .parameter_overrides(
                    {{"robot_description", hardware_urdf()}}))),
        node_(std::make_shared<rclcpp::Node>("test_chain_rig")),
        executor_(
            std::make_shared<rclcpp::executors::SingleThreadedExecutor>()) {
    // LFC's on_init asks robot_state_publisher for robot_description.
    rsp_executor_.add_node(rsp_);
    rsp_thread_ = std::thread([this] { rsp_executor_.spin(); });

    auto options = controller_manager::get_cm_node_options();
    options.parameter_overrides().emplace_back("update_rate", 1000);
#if CONTROLLER_INTERFACE_VERSION_AT_LEAST(4, 0, 0)
    cm_ = std::make_unique<TestControllerManager>(
        executor_, hardware_urdf(), true, "controller_manager", "", options);
#else
    cm_ = std::make_unique<TestControllerManager>(
        std::make_unique<hardware_interface::ResourceManager>(hardware_urdf(),
                                                              true, true),
        executor_, "controller_manager", "", options);
#endif
    const fs::path params = fs::temp_directory_path() / "agimus_chain.yaml";
    std::ofstream(params) << parameters_yaml();
    for (const auto& name : {kLfc, kEstimator}) {
      cm_->set_parameter(
          rclcpp::Parameter(name + ".params_file", params.string()));
    }

    // Not through pluginlib: the test reads the instance it links. The
    // controller manager owns it, as the others.
    controller_manager::ControllerSpec spec;
    auto agimus = std::make_shared<AgimusController>();
    controller = agimus.get();
    spec.c = agimus;
    spec.info.name = kAgimus;
    spec.info.type = "agimus_ros2_control/AgimusController";
    spec.info.parameters_files = {params.string()};
    if (!cm_->add_controller_impl(spec) ||
        !cm_->load_controller(kLfc,
                              "linear_feedback_controller/"
                              "LinearFeedbackController") ||
        !cm_->load_controller(kEstimator,
                              "linear_feedback_controller/"
                              "JointStateEstimator")) {
      ADD_FAILURE() << "load\n" << log_text();
      return;
    }
    for (const auto& name : {kLfc, kEstimator, kAgimus}) {
      if (cm_->configure_controller(name) !=
          controller_interface::return_type::OK) {
        ADD_FAILURE() << "configure " << name << "\n" << log_text();
        return;
      }
    }

    // switch_controller waits for the loop to do the switch.
    std::atomic<bool> switching{true};
    std::thread loop([&] {
      while (switching) {
        cycle();
        std::this_thread::sleep_for(1ms);
      }
    });
    const auto switched = cm_->switch_controller(
        {kLfc, kEstimator, kAgimus}, {},
        controller_manager_msgs::srv::SwitchController::Request::STRICT, true,
        rclcpp::Duration(5s));
    switching = false;
    loop.join();
    if (switched != controller_interface::return_type::OK) {
      ADD_FAILURE() << "switch\n" << log_text();
      return;
    }

    executor_->add_node(node_);
    input_ = node_->create_publisher<agimus_msgs::msg::MpcInput>(
        "mpc_input", rclcpp::QoS(1000).best_effort());
    // The stamp the topic mode would carry (ocp_x0 is the control's
    // initial_state).
    x0_ =
        node_
            ->create_subscription<linear_feedback_controller_msgs::msg::Sensor>(
                "ocp_x0", rclcpp::QoS(10).best_effort(),
                [this](
                    const linear_feedback_controller_msgs::msg::Sensor& msg) {
                  x0_stamps.push_back(rclcpp::Time(msg.header.stamp).seconds());
                });
    const auto deadline = std::chrono::steady_clock::now() + 5s;
    while (input_->get_subscription_count() == 0 ||
           x0_->get_publisher_count() == 0) {
      if (std::chrono::steady_clock::now() > deadline) return;
      spin_for(10ms);
    }
    ready = true;
  }

  ~ChainRig() {
    cm_.reset();
    rsp_executor_.cancel();
    rsp_thread_.join();
  }

  /// One controller-manager cycle (read, update, write) at the node's time,
  /// which it returns.
  rclcpp::Time cycle() {
    const rclcpp::Time now = cm_->now();
    cm_->read(now, kPeriod);
    cm_->update(now, kPeriod);
    cm_->write(now, kPeriod);
    return now;
  }

  /// The nodes' callbacks only, for `duration`.
  void spin_for(std::chrono::nanoseconds duration) {
    const auto end = std::chrono::steady_clock::now() + duration;
    do {
      executor_->spin_some();
      std::this_thread::sleep_for(1ms);
    } while (std::chrono::steady_clock::now() < end);
  }

  /// Publishes moving_target_input(k) for k in [0, count).
  void feed(int count) {
    for (int k = 0; k < count; ++k) {
      input_->publish(moving_target_input(k));
      spin_for(2ms);
    }
    spin_for(200ms);
  }

  std::map<std::string, double> commands() const {
    return AgimusControllerTestAccess::commands(*controller);
  }

  /// Cycles until control/stamp is set; the cycle's time, or nullopt.
  std::optional<rclcpp::Time> cycle_until_control(
      std::chrono::seconds timeout) {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
      const rclcpp::Time now = cycle();
      if (!std::isnan(commands().at(kStamp))) return now;
      std::this_thread::sleep_for(1ms);
    }
    return std::nullopt;
  }

  AgimusController* controller = nullptr;  // owned by the controller manager
  std::vector<double> x0_stamps;           // of ocp_x0, in seconds
  bool ready = false;

 private:
  const rclcpp::Duration kPeriod =
      rclcpp::Duration::from_nanoseconds(1'000'000);
  Descriptions descriptions_;
  rclcpp::Node::SharedPtr rsp_;
  rclcpp::executors::SingleThreadedExecutor rsp_executor_;
  std::thread rsp_thread_;
  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<agimus_msgs::msg::MpcInput>::SharedPtr input_;
  rclcpp::Subscription<linear_feedback_controller_msgs::msg::Sensor>::SharedPtr
      x0_;
  std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  std::unique_ptr<TestControllerManager> cm_;
};

using ChainedLfcTest = AgimusControllerTest;

TEST_F(ChainedLfcTest, ChainedLfcGetsSameControl) {
  ChainRig rig;
  ASSERT_TRUE(rig.ready) << log_text();
  AgimusController& c = *rig.controller;
  EXPECT_FALSE(AgimusControllerTestAccess::has_control_publisher(c));

  // Before the first solver result, nothing is written: LFC stays on its PD.
  for (int i = 0; i < 10; ++i) rig.cycle();
  EXPECT_TRUE(std::isnan(rig.commands().at(kStamp)));

  // As Task 6: the first control comes from the first cycle after the inputs.
  rig.feed(3 * kHorizonPoints);
  AgimusControllerTestAccess::wait_idle(c);
  const rclcpp::Time first = rig.cycle();
  ASSERT_TRUE(rig.cycle_until_control(30s).has_value()) << log_text();
  const std::map<std::string, double> refs = rig.commands();

  ReferenceMpc ref = make_reference_mpc();
  const pinocchio::Model& model = ref.models->robot_model();
  auto point = agimus_controller::make_trajectory_point(model.nq, model.nv);
  for (int k = 0; k < 3 * kHorizonPoints; ++k) {
    ASSERT_EQ(agimus_ros2_control::mpc_input_to_point(moving_target_input(k),
                                                      0ns, point),
              Status::kOk);
    ASSERT_EQ(ref.mpc->push_back(point), Status::kOk);
  }
  auto state = agimus_controller::make_robot_state(model.nq, model.nv);
  state.q = Eigen::Map<const Eigen::VectorXd>(kQ.data(), kJoints);
  state.v = Eigen::Map<const Eigen::VectorXd>(kV.data(), kJoints);
  agimus_controller::start_up(*ref.mpc, *ref.warm_start, state, model);
  ASSERT_EQ(ref.mpc->run(state, 0ns), Status::kOk);
  const auto& results = ref.mpc->ocp().results();
  const Eigen::MatrixXd& K = results.riccati_gains[0];
  const Eigen::VectorXd& ff = results.feed_forward_terms[0];

  // LFC's layout (its chained_control parameter), by name.
  const std::string control = kLfc + "/control/";
  const std::vector<std::string> joints = panda_joints();
  ASSERT_EQ(K.rows(), kJoints);
  ASSERT_EQ(K.cols(), 2 * kJoints);
  ASSERT_EQ(refs.size(),
            static_cast<std::size_t>(kJoints + K.size() + 3 * kJoints + 1));
  for (Eigen::Index r = 0; r < K.rows(); ++r) {
    EXPECT_EQ(refs.at(control + "feedforward/" + joints[r]), ff[r]) << r;
    for (Eigen::Index col = 0; col < K.cols(); ++col) {
      EXPECT_EQ(refs.at(control + "feedback_gain/" + std::to_string(r) + "/" +
                        std::to_string(col)),
                K(r, col))
          << r << ", " << col;
    }
  }
  for (int j = 0; j < kJoints; ++j) {
    const std::string x0 = control + "initial_state/" + joints[j];
    EXPECT_EQ(refs.at(x0 + "/position"), kQ[j]) << j;
    EXPECT_EQ(refs.at(x0 + "/velocity"), kV[j]) << j;
    EXPECT_EQ(refs.at(x0 + "/effort"), kEffort[j]) << j;
  }
  // The time of the state the solver used, as the topic mode stamps it, from
  // a cycle after the inputs.
  rig.spin_for(200ms);
  ASSERT_FALSE(rig.x0_stamps.empty());
  EXPECT_DOUBLE_EQ(refs.at(kStamp), rig.x0_stamps.front());
  EXPECT_GE(refs.at(kStamp), first.seconds());
}

// R21: at 1 kHz a solve starts every ocp.dt (about 10 cycles), and its
// result reaches LFC's references in the first cycle after the solve is done.
TEST_F(ChainedLfcTest, ResultReachesLfcInTheNextCycle) {
  ChainRig rig;
  ASSERT_TRUE(rig.ready) << log_text();
  rig.feed(3 * kHorizonPoints);
  ASSERT_TRUE(rig.cycle_until_control(30s).has_value()) << log_text();
  AgimusController& c = *rig.controller;
  int written = 0;
  // The node's time just before the previous cycle: the state of a solve it
  // started is stamped at or after it. None before the first: a solve still
  // running from cycle_until_control may land there.
  rclcpp::Time previous(0, 0, RCL_ROS_TIME);
  const rclcpp::Time start = c.get_node()->now();
  for (int i = 0; i < 300; ++i) {
    // Each solve done before the next cycle, as on a fast machine.
    AgimusControllerTestAccess::wait_idle(c);
    std::this_thread::sleep_for(1ms);
    const double before = rig.commands().at(kStamp);
    const rclcpp::Time now = rig.cycle();
    const double stamp = rig.commands().at(kStamp);
    if (stamp != before) {
      ++written;
      EXPECT_GE(stamp, previous.seconds()) << "cycle " << i;
    }
    previous = now;
  }
  // About one solve per 10 ms; fewer if a solve outlasts ocp.dt.
  const double expected = (previous - start).seconds() / 0.01;
  EXPECT_LE(written, expected + 1.0);
  EXPECT_GE(written, expected / 2.0);
}

TEST_F(ChainedLfcTest, UpdateIsRtSafe) {
  using agimus_controller::test::ScopedRtGuard;
  ChainRig rig;
  ASSERT_TRUE(rig.ready) << log_text();
  rig.feed(3 * kHorizonPoints);
  ASSERT_TRUE(rig.cycle_until_control(30s).has_value()) << log_text();
  AgimusController& c = *rig.controller;

  // update with a fresh result each time: it copies the result into LFC's
  // references, then triggers the solver thread. Counted on this thread only,
  // as Task 6's.
  const rclcpp::Duration period =
      rclcpp::Duration::from_nanoseconds(10'000'000);
  int copies = 0;
  for (int i = 0; i < 20; ++i) {
    AgimusControllerTestAccess::wait_idle(c);
    // A solve due at each update.
    std::this_thread::sleep_for(10ms);
    const double before = rig.commands().at(kStamp);
    const rclcpp::Time now = c.get_node()->now();
    std::size_t calls = 0;
    controller_interface::return_type ret;
    {
      ScopedRtGuard guard(/*forbid_eigen_malloc=*/false);
      ret = c.update(now, period);
      calls = guard.allocations();
    }
    EXPECT_EQ(calls, 0u) << "update, cycle " << i;
    EXPECT_EQ(ret, controller_interface::return_type::OK);
    copies += rig.commands().at(kStamp) != before;
  }
  EXPECT_GT(copies, 0);

  // The solver callback, which fills a slot instead of publishing; the solve
  // is the known violation, as in Task 6's test.
  AgimusControllerTestAccess::wait_idle(c);
  for (int i = 0; i < 5; ++i) {
    bool solve = false;
    CHECK_RT_SAFE(solve = AgimusControllerTestAccess::before_solve(c));
    ASSERT_TRUE(solve);
    const Status solved = AgimusControllerTestAccess::solve(c);
    ASSERT_EQ(solved, Status::kOk);
    CHECK_RT_SAFE(AgimusControllerTestAccess::after_solve(c, solved));
  }
}

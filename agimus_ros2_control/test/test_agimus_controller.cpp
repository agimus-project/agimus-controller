#include <gmock/gmock.h>
#include <rcutils/logging.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_ros/transform_broadcaster.h>

#include <agimus_controller/mpc.hpp>
#include <agimus_controller/ocp_builders.hpp>
#include <agimus_controller/ocp_definition.hpp>
#include <agimus_controller/robot_models.hpp>
#include <agimus_controller/testing/rt_check.hpp>
#include <agimus_controller/warm_start.hpp>
#include <algorithm>
#include <array>
#include <chrono>
#include <crocoddyl/core/integrator/euler.hpp>
#include <crocoddyl/core/optctrl/shooting.hpp>
#include <crocoddyl/multibody/actions/free-fwddyn.hpp>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <functional>
#include <geometry_msgs/msg/pose.hpp>
#include <iostream>
#include <limits>
#include <linear_feedback_controller_msgs/msg/sensor.hpp>
#include <memory>
#include <mutex>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <sstream>
#include <std_msgs/msg/int32.hpp>
#include <string>
#include <thread>
#include <vector>

#include "agimus_ros2_control/agimus_controller.hpp"
#include "agimus_ros2_control/conversions.hpp"
#include "agimus_ros2_control/ros_versions.hpp"
#include "hardware_interface/loaned_state_interface.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "panda_fixtures.hpp"
#include "rclcpp/parameter_map.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

using agimus_controller::Status;
using agimus_ros2_control::AgimusController;
using lifecycle_msgs::msg::State;
using linear_feedback_controller_msgs::msg::Control;
using namespace std::chrono_literals;

namespace agimus_ros2_control {

/// The solver callback's parts, run on the test thread while the solver
/// thread is idle.
struct AgimusControllerTestAccess {
  static void wait_idle(AgimusController& c) {
    c.solver_.wait_for_trigger_cycle_to_finish();
  }
  static bool before_solve(AgimusController& c) { return c.before_solve(); }
  static Status solve(AgimusController& c) { return c.core_->run(c.state_); }
  static void after_solve(AgimusController& c, Status solved) {
    c.after_solve(solved);
  }
  static void apply_poses(AgimusController& c) { c.apply_poses(); }
  static void publish_debug(AgimusController& c) { c.publish_debug(); }
  static void publish_buffer_size(AgimusController& c) {
    c.publish_buffer_size();
  }
  static std::size_t debug_failed(const AgimusController& c) {
    return c.debug_failed_.load();
  }
  static std::size_t state_unread(const AgimusController& c) {
    return c.state_unread_.load();
  }
  static std::size_t solve_missed(const AgimusController& c) {
    return c.solve_missed_.load();
  }
  static bool started(const AgimusController& c) { return c.started_.load(); }
  static bool solving(const AgimusController& c) {
    return c.solver_.is_trigger_cycle_in_progress();
  }
  static void set_contact_force(AgimusController& c) {
    c.core_->set_contact_force(c.state_, c.measured_force_);
  }
  static Eigen::Vector3d contact_force(const AgimusController& c) {
    return c.state_.contact_force;
  }
  static const pinocchio::Model& model(const AgimusController& c) {
    return c.core_->robot_models().robot_model();
  }
  /// Sets the OCP's reference to `horizon` (n_controls + 1 points).
  static Status set_reference(
      AgimusController& c,
      const std::vector<agimus_controller::WeightedTrajectoryPoint>& horizon) {
    std::vector<const agimus_controller::WeightedTrajectoryPoint*> pointers;
    for (const auto& p : horizon) pointers.push_back(&p);
    return c.core_->mpc().ocp().set_reference_weighted_trajectory(pointers);
  }
  /// The placement of a collision geometry as configured (not as moved).
  static pinocchio::SE3 configured_placement(AgimusController& c,
                                             const std::string& name) {
    const auto& model = c.core_->robot_models().collision_model();
    return model.geometryObjects[model.getGeometryId(name)].placement;
  }
  /// The first collision constraint's residual at node 0, for the state `x`
  /// held at every node: it follows the geometry's placement.
  static double collision_value(AgimusController& c, const Eigen::VectorXd& x) {
    const auto& problem = c.core_->mpc().ocp().problem();
    const std::size_t n = problem->get_runningModels().size();
    problem->calc(std::vector<Eigen::VectorXd>(n + 1, x),
                  std::vector<Eigen::VectorXd>(
                      n, Eigen::VectorXd::Zero(c.core_->mpc().ocp().nu())));
    const auto& euler =
        dynamic_cast<const crocoddyl::IntegratedActionDataEuler&>(
            *problem->get_runningDatas()[0]);
    const auto& dam =
        dynamic_cast<const crocoddyl::DifferentialActionDataFreeFwdDynamics&>(
            *euler.differential);
    return dam.constraints->constraints.at("collision")->residual->r[0];
  }
};

using agimus_ros2_control::AgimusControllerTestAccess;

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
/// between Humble and Jazzy). nullptr if init fails. `update_rate` is the
/// controller's own parameter (0: the manager's rate), `manager_rate` the
/// controller manager's.
std::unique_ptr<AgimusController> make_controller(
    std::vector<rclcpp::Parameter> parameters, int update_rate = 0,
    unsigned int manager_rate = 1000) {
  auto controller = std::make_unique<AgimusController>();
  parameters.emplace_back("update_rate", update_rate);
  // As the controller manager.
  const auto options =
      rclcpp::NodeOptions()
          .allow_undeclared_parameters(true)
          .automatically_declare_parameters_from_overrides(true)
          .parameter_overrides(parameters);
#if CONTROLLER_INTERFACE_VERSION_AT_LEAST(4, 0, 0)
  controller_interface::ControllerInterfaceParams params;
  params.controller_name = "test_agimus";
  // As the controller manager: its own rate in both; configure then reads
  // the controller's `update_rate` (0: the manager's).
  params.update_rate = manager_rate;
  params.controller_manager_update_rate = manager_rate;
  params.node_options = options;
  const auto ret = controller->init(params);
#else
  const auto ret = controller->init("test_agimus", "", options);
#endif
  if (ret != controller_interface::return_type::OK) return nullptr;
  return controller;
}

const std::string kVisualServoing =
    (fs::path(TEST_RESOURCES_DIR) / "visual_servoing.toml").string();
const std::string kCollisionAvoidance =
    (fs::path(TEST_RESOURCES_DIR) / "collision_avoidance.toml").string();
const std::string kForceFeedback1d =
    (fs::path(TEST_RESOURCES_DIR) / "force_feedback_1d.toml").string();
const std::string kForceFeedback3d =
    (fs::path(TEST_RESOURCES_DIR) / "force_feedback_3d.toml").string();

// ---- The real-time loop -----------------------------------------------------

// The floating base: pose (x y z qx qy qz qw, 45 degrees about z) then twist
// (linear, angular), under LFC's interface names.
const std::array<double, 13> kBase = {0.1,
                                      -0.2,
                                      0.9,
                                      0.0,
                                      0.0,
                                      0.3826834323650898,
                                      0.9238795325112867,
                                      0.05,
                                      -0.02,
                                      0.01,
                                      0.003,
                                      -0.004,
                                      0.02};
const std::array<const char*, 13> kBaseNames = {
    "base_translation_x",      "base_translation_y",
    "base_translation_z",      "base_orientation_qx",
    "base_orientation_qy",     "base_orientation_qz",
    "base_orientation_qw",     "base_linear_velocity_x",
    "base_linear_velocity_y",  "base_linear_velocity_z",
    "base_angular_velocity_x", "base_angular_velocity_y",
    "base_angular_velocity_z"};
const std::string kBasePrefix = "base";  // base_state_prefix (Jazzy+)
// The force-torque sensor: force then torque, distinct non-zero components.
const std::string kSensor = "ft_sensor";
const std::array<const char*, 6> kWrenchNames = {
    "force.x", "force.y", "force.z", "torque.x", "torque.y", "torque.z"};
const std::array<double, 6> kWrench = {3.0, -5.0, 11.0, 0.7, -0.2, 0.4};

/// kWrench's value for `name`, one of kWrenchNames.
double wrench_value(const std::string& name) {
  const auto it = std::find(kWrenchNames.begin(), kWrenchNames.end(), name);
  EXPECT_NE(it, kWrenchNames.end()) << name;
  return it == kWrenchNames.end()
             ? 0.0
             : kWrench[static_cast<std::size_t>(it - kWrenchNames.begin())];
}

/// kBase's value for `name`, one of kBaseNames.
double base_value(const std::string& name) {
  const auto it = std::find(kBaseNames.begin(), kBaseNames.end(), name);
  EXPECT_NE(it, kBaseNames.end()) << name;
  return it == kBaseNames.end()
             ? 0.0
             : kBase[static_cast<std::size_t>(it - kBaseNames.begin())];
}

/// moving_target_input(k) for the panda on a free flyer: the base first, at
/// kBase's pose.
agimus_msgs::msg::MpcInput free_flyer_input(int k) {
  auto m = moving_target_input(k);
  m.q.insert(m.q.begin(), kBase.begin(), kBase.begin() + 7);
  for (auto* v : {&m.qdot, &m.qddot, &m.w_qddot, &m.robot_effort}) {
    v->insert(v->begin(), 6, 0.0);
  }
  m.w_q.insert(m.w_q.begin(), 6, 0.01);
  m.w_qdot.insert(m.w_qdot.begin(), 6, 0.01);
  m.w_robot_effort.insert(m.w_robot_effort.begin(), 6, 1e-4);
  return m;
}

/// The controller configured on the panda and active, its state interfaces
/// reading kQ, kV and kEffort (and kBase, with a free flyer; kWrench for the
/// force-torque sensor), its node spun
/// with a test node that publishes mpc_input and records control.
class Rig {
 public:
  explicit Rig(std::vector<rclcpp::Parameter> extra = {},
               const std::string& ocp_file = kGoalReaching,
               bool environment = false)
      : descriptions_(true, true, environment),
        node_(std::make_shared<rclcpp::Node>("test_rig")) {
    extra.emplace_back("ocp.max_solve_time", kMaxSolveTime);
    extra.emplace_back("joint_velocity_filter_coefficient", 1.0);  // no filter
    controller = make_controller(panda_parameters(ocp_file, extra));
    if (!controller ||
        controller->configure().id() != State::PRIMARY_STATE_INACTIVE) {
      return;
    }
    assign_state_interfaces();
#if !CONTROLLER_INTERFACE_VERSION_AT_LEAST(4, 0, 0)
    // Humble: the base references are exported, free flyer or not (the
    // controller manager refuses a chainable controller that exports none);
    // with a free flyer, the estimator fills them, chained.
    auto references = controller->export_reference_interfaces();
    EXPECT_EQ(references.size(), kBaseNames.size());
    if (references.size() != kBaseNames.size()) return;
    for (auto& reference : references) {
      reference.set_value(base_value(reference.get_interface_name()));
    }
    if (controller->get_node()->get_parameter("free_flyer").as_bool()) {
      controller->set_chained_mode(true);
    }
#endif
    if (controller->get_node()->activate().id() !=
        State::PRIMARY_STATE_ACTIVE) {
      return;
    }
    executor_.add_node(controller->get_node()->get_node_base_interface());
    executor_.add_node(node_);
    input_ = node_->create_publisher<agimus_msgs::msg::MpcInput>(
        "mpc_input", rclcpp::QoS(1000).best_effort());
    control_ = node_->create_subscription<Control>(
        "control", rclcpp::QoS(1000).best_effort(),
        [this](const Control& msg) { controls.push_back(msg); });
    ready = spin_until(
        [this] {
          return input_->get_subscription_count() > 0 &&
                 control_->get_publisher_count() > 0;
        },
        5s);
  }

  /// Publishes input(k) for k in [first, first + count).
  void feed(int first, int count,
            const std::function<agimus_msgs::msg::MpcInput(int)>& input =
                moving_target_input) {
    for (int k = first; k < first + count; ++k) {
      input_->publish(input(k));
      spin_for(2ms);
    }
    spin_for(200ms);
  }

  /// One controller-manager cycle of `period`: update only.
  controller_interface::return_type update() {
    const auto ret = controller->update(now_, period);
    now_ += period;
    return ret;
  }

  /// Runs cycles until `done` or `timeout`.
  bool cycle_until(const std::function<bool()>& done,
                   std::chrono::seconds timeout) {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (!done()) {
      if (std::chrono::steady_clock::now() > deadline) return false;
      update();
      spin_for(1ms);
    }
    return true;
  }

  /// The nodes' callbacks only, for `duration`.
  void spin_for(std::chrono::nanoseconds duration) {
    const auto end = std::chrono::steady_clock::now() + duration;
    do {
      executor_.spin_some();
      std::this_thread::sleep_for(1ms);
    } while (std::chrono::steady_clock::now() < end);
  }

  const rclcpp::Node::SharedPtr& node() const { return node_; }

  /// Sets the value behind state interface `name`.
  void set_value(const std::string& name, double value) {
    const auto it = std::find(names_.begin(), names_.end(), name);
    ASSERT_NE(it, names_.end()) << name;
    values_[static_cast<std::size_t>(it - names_.begin())] = value;
  }

  std::unique_ptr<AgimusController> controller;
  bool ready = false;
  std::vector<Control> controls;
  // The controller manager's period: ocp.dt by default, a solve each cycle.
  rclcpp::Duration period = rclcpp::Duration::from_nanoseconds(10'000'000);

 private:
  bool spin_until(const std::function<bool()>& done,
                  std::chrono::seconds timeout) {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (!done()) {
      if (std::chrono::steady_clock::now() > deadline) return false;
      spin_for(10ms);
    }
    return true;
  }

  void assign_state_interfaces() {
    names_ = controller->state_interface_configuration().names;
    const auto& names = names_;
    values_.assign(names.size(), 0.0);
    std::vector<hardware_interface::LoanedStateInterface> loans;
    for (std::size_t i = 0; i < names.size(); ++i) {
      const auto slash = names[i].rfind('/');
      const std::string joint = names[i].substr(0, slash);
      const std::string type = names[i].substr(slash + 1);
      const auto j = static_cast<std::size_t>(joint.back() - '1');
      values_[i] = joint == kSensor       ? wrench_value(type)
                   : joint == kBasePrefix ? base_value(type)
                   : type == "position"   ? kQ[j]
                   : type == "velocity"   ? kV[j]
                                          : kEffort[j];
      storage_.push_back(std::make_shared<hardware_interface::StateInterface>(
          joint, type, &values_[i]));
#if CONTROLLER_INTERFACE_VERSION_AT_LEAST(4, 27, 0)
      loans.emplace_back(storage_.back());
#else
      loans.emplace_back(*storage_.back());
#endif
    }
    controller->assign_interfaces({}, std::move(loans));
  }

  rclcpp::Time now_{0, 0};
  Descriptions descriptions_;
  std::vector<std::string> names_;  // of the state interfaces
  std::vector<double> values_;      // behind them
  std::vector<std::shared_ptr<hardware_interface::StateInterface>> storage_;
  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<agimus_msgs::msg::MpcInput>::SharedPtr input_;
  rclcpp::Subscription<Control>::SharedPtr control_;
  // Last: it holds the nodes, released before them.
  rclcpp::executors::SingleThreadedExecutor executor_;
};

bool log_has(const std::string& text) {
  return log_text().find(text) != std::string::npos;
}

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

TEST_F(AgimusControllerTest, PublishesSameControlAsMpc) {
  Rig rig;
  ASSERT_TRUE(rig.ready) << log_text();
  rig.feed(0, 3 * kHorizonPoints);
  ASSERT_TRUE(rig.cycle_until([&] { return !rig.controls.empty(); }, 30s))
      << log_text();
  const Control& control = rig.controls.front();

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
  std::vector<double> gain(static_cast<std::size_t>(K.size()));
  Eigen::Map<
      Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>>(
      gain.data(), K.rows(), K.cols()) = K;
  EXPECT_EQ(control.feedback_gain.data, gain);
  EXPECT_EQ(control.feedforward.data,
            std::vector<double>(ff.data(), ff.data() + ff.size()));
  EXPECT_EQ(control.initial_state.joint_state.name, panda_joints());
  EXPECT_EQ(control.initial_state.joint_state.position, as_vector(kQ));
  EXPECT_EQ(control.initial_state.joint_state.velocity, as_vector(kV));
  EXPECT_EQ(control.initial_state.joint_state.effort, as_vector(kEffort));
}

TEST_F(AgimusControllerTest, SecondActivationFails) {
  Rig rig;
  ASSERT_TRUE(rig.ready) << log_text();
  rig.feed(0, 3 * kHorizonPoints);
  ASSERT_TRUE(rig.cycle_until([&] { return !rig.controls.empty(); }, 30s))
      << log_text();
  auto node = rig.controller->get_node();
  ASSERT_EQ(node->deactivate().id(), State::PRIMARY_STATE_INACTIVE);
  rig.spin_for(200ms);  // a control already handed to the publisher
  const std::size_t published = rig.controls.size();

  EXPECT_EQ(node->activate().id(), State::PRIMARY_STATE_INACTIVE);
  EXPECT_THAT(log_text(), ::testing::HasSubstr("cleanup and configure"));
  rig.spin_for(500ms);
  EXPECT_EQ(rig.controls.size(), published);

  // What the error asks for works.
  ASSERT_EQ(node->cleanup().id(), State::PRIMARY_STATE_UNCONFIGURED);
  ASSERT_EQ(rig.controller->configure().id(), State::PRIMARY_STATE_INACTIVE)
      << log_text();
  EXPECT_EQ(node->activate().id(), State::PRIMARY_STATE_ACTIVE);
}

TEST_F(AgimusControllerTest, DrainedBufferRepeatsLastPoint) {
  Rig rig;
  ASSERT_TRUE(rig.ready) << log_text();
  rig.feed(0, 3 * kHorizonPoints);
  ASSERT_TRUE(rig.cycle_until([&] { return !rig.controls.empty(); }, 30s))
      << log_text();
  // No more input: each solve takes a point; the 1 Hz timer logs the levels.
  ASSERT_TRUE(rig.cycle_until(
      [&] { return log_has("buffer does not have enough data"); }, 30s))
      << log_text();
  EXPECT_TRUE(log_has("buffer size becomes low")) << log_text();
  const std::size_t published = rig.controls.size();
  EXPECT_TRUE(rig.cycle_until(
      [&] { return rig.controls.size() >= published + 3 * kHorizonPoints; },
      30s))
      << "published " << rig.controls.size() - published;
}

// R21: update runs at the controller manager's rate (1 kHz here) and starts
// a solve every ocp.dt (10 ms): each solve consumes one reference point.
TEST_F(AgimusControllerTest, SolvesEveryDtAt1kHz) {
  Rig rig;
  ASSERT_TRUE(rig.ready) << log_text();
  rig.period = rclcpp::Duration::from_nanoseconds(1'000'000);
  rig.feed(0, 3 * kHorizonPoints);
  ASSERT_TRUE(rig.cycle_until([&] { return !rig.controls.empty(); }, 30s))
      << log_text();
  AgimusController& c = *rig.controller;
  // The solver idle at every cycle from here: no solve is late.
  AgimusControllerTestAccess::wait_idle(c);
  rig.spin_for(200ms);
  const std::size_t published = rig.controls.size();

  // 1000 cycles: 100 solves.
  for (int i = 0; i < 1000; ++i) {
    AgimusControllerTestAccess::wait_idle(c);
    rig.update();
    rig.spin_for(0ms);
  }
  AgimusControllerTestAccess::wait_idle(c);
  rig.spin_for(300ms);
  EXPECT_EQ(rig.controls.size() - published, 100u);
}

// R21: a solve due while the last one runs waits for the next cycle; one
// started more than ocp.dt late is counted and the schedule restarts from it.
TEST_F(AgimusControllerTest, LateSolveIsCounted) {
  // Solves of 100 iterations, the tolerance never met: longer than ocp.dt of
  // the cycles below.
  Rig rig({rclcpp::Parameter("ocp.max_iter", 100),
           rclcpp::Parameter("ocp.termination_tolerance", 0.0)});
  ASSERT_TRUE(rig.ready) << log_text();
  rig.period = rclcpp::Duration::from_nanoseconds(1'000'000);
  rig.feed(0, 3 * kHorizonPoints);
  ASSERT_TRUE(rig.cycle_until([&] { return !rig.controls.empty(); }, 30s))
      << log_text();
  AgimusController& c = *rig.controller;
  AgimusControllerTestAccess::wait_idle(c);
  rig.spin_for(200ms);
  const std::size_t published = rig.controls.size();
  // Read without spinning: the 1 Hz timer resets the count when it logs.
  const std::size_t missed = AgimusControllerTestAccess::solve_missed(c);

  // 1 ms of simulated time every 0.1 ms: a solve spans many ocp.dt.
  for (int i = 0; i < 1000; ++i) {
    rig.update();
    std::this_thread::sleep_for(100us);
  }
  AgimusControllerTestAccess::wait_idle(c);
  EXPECT_GT(AgimusControllerTestAccess::solve_missed(c), missed);
  rig.spin_for(300ms);
  const std::size_t solves = rig.controls.size() - published;
  EXPECT_GT(solves, 0u);
  EXPECT_LT(solves, 100u);
}

// R22: Humble deactivates in the controller manager's real-time loop, so
// on_deactivate never waits for a running solve; that solve publishes
// nothing. on_cleanup joins the solver thread.
TEST_F(AgimusControllerTest, DeactivateDoesNotWaitForSolve) {
  // Long solves: all iterations run, the tolerance is never met.
  Rig rig({rclcpp::Parameter("ocp.max_iter", 1000),
           rclcpp::Parameter("ocp.termination_tolerance", 0.0)});
  ASSERT_TRUE(rig.ready) << log_text();
  rig.feed(0, 3 * kHorizonPoints);
  ASSERT_TRUE(rig.cycle_until([&] { return !rig.controls.empty(); }, 60s))
      << log_text();
  AgimusController& c = *rig.controller;
  AgimusControllerTestAccess::wait_idle(c);
  rig.spin_for(200ms);
  const std::size_t published = rig.controls.size();

  rig.update();
  ASSERT_TRUE(AgimusControllerTestAccess::solving(c));
  auto node = rig.controller->get_node();
  ASSERT_EQ(node->deactivate().id(), State::PRIMARY_STATE_INACTIVE);
  EXPECT_TRUE(AgimusControllerTestAccess::solving(c))
      << "on_deactivate waited for the solve";
  AgimusControllerTestAccess::wait_idle(c);
  rig.spin_for(300ms);
  EXPECT_EQ(rig.controls.size(), published);
  EXPECT_EQ(node->cleanup().id(), State::PRIMARY_STATE_UNCONFIGURED);
}

// constant_delay (the Python node's delay compensation): each result is
// published one solver cycle late, and the next solve starts from the state
// integrated by one step with the held result's first control.
TEST_F(AgimusControllerTest, ConstantDelayPublishesOneCycleLate) {
  Rig rig({rclcpp::Parameter("constant_delay", true)});
  ASSERT_TRUE(rig.ready) << log_text();
  AgimusController& c = *rig.controller;
  rig.feed(0, 3 * kHorizonPoints);
  // Up to the start-up and the first solve, which publishes nothing.
  ASSERT_TRUE(rig.cycle_until(
      [&] {
        AgimusControllerTestAccess::wait_idle(c);
        return AgimusControllerTestAccess::started(c);
      },
      30s))
      << log_text();
  rig.spin_for(200ms);
  EXPECT_TRUE(rig.controls.empty());
  for (const std::size_t n : {1u, 2u}) {
    rig.update();
    AgimusControllerTestAccess::wait_idle(c);
    rig.spin_for(200ms);
    ASSERT_EQ(rig.controls.size(), n) << log_text();
  }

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
  const auto expect_control = [&](const Control& control) {
    const auto& results = ref.mpc->ocp().results();
    const Eigen::MatrixXd& K = results.riccati_gains[0];
    const Eigen::VectorXd& ff = results.feed_forward_terms[0];
    std::vector<double> gain(static_cast<std::size_t>(K.size()));
    Eigen::Map<
        Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>>(
        gain.data(), K.rows(), K.cols()) = K;
    EXPECT_EQ(control.feedback_gain.data, gain);
    EXPECT_EQ(control.feedforward.data,
              std::vector<double>(ff.data(), ff.data() + ff.size()));
    EXPECT_EQ(control.initial_state.joint_state.position,
              std::vector<double>(state.q.data(), state.q.data() + kJoints));
    EXPECT_EQ(control.initial_state.joint_state.velocity,
              std::vector<double>(state.v.data(), state.v.data() + kJoints));
  };
  // The first result: the measured state, published one cycle late.
  ASSERT_EQ(ref.mpc->run(state, 0ns), Status::kOk);
  expect_control(rig.controls[0]);
  // The second: from the state integrated with the first's control.
  const Eigen::VectorXd first = ref.mpc->ocp().results().feed_forward_terms[0];
  ASSERT_EQ(ref.mpc->integrate(state, first), Status::kOk);
  ASSERT_EQ(ref.mpc->run(state, state.time), Status::kOk);
  expect_control(rig.controls[1]);
}

TEST_F(AgimusControllerTest, UpdateIsRtSafe) {
  using agimus_controller::test::ScopedRtGuard;
  Rig rig;
  ASSERT_TRUE(rig.ready) << log_text();
  rig.feed(0, 3 * kHorizonPoints);
  ASSERT_TRUE(rig.cycle_until([&] { return !rig.controls.empty(); }, 30s))
      << log_text();
  AgimusController& c = *rig.controller;

  // update, which triggers the solver thread. Counted on this thread only;
  // Eigen's malloc check stays allowed, since that flag is global and the
  // solver thread starts while the guard is alive.
  for (int i = 0; i < 20; ++i) {
    AgimusControllerTestAccess::wait_idle(c);
    std::size_t calls = 0;
    controller_interface::return_type ret;
    {
      ScopedRtGuard guard(/*forbid_eigen_malloc=*/false);
      ret = rig.update();
      calls = guard.allocations();
    }
    EXPECT_EQ(calls, 0u) << "update, cycle " << i;
    EXPECT_EQ(ret, controller_interface::return_type::OK);
  }

  // The solver callback on this thread, solver thread idle, until the buffer
  // is below one horizon: every branch but start-up. The solve is the known
  // third-party violation (agimus_controller_cpp doc/rt_safety.md): counted,
  // reported, not checked.
  AgimusControllerTestAccess::wait_idle(c);
  std::size_t solve_calls = 0;
  for (int i = 0; i < 3 * kHorizonPoints; ++i) {
    bool solve = false;
    CHECK_RT_SAFE(solve = AgimusControllerTestAccess::before_solve(c));
    ASSERT_TRUE(solve);
    Status solved = Status::kOk;
    {
      ScopedRtGuard guard(/*forbid_eigen_malloc=*/false);
      solved = AgimusControllerTestAccess::solve(c);
      solve_calls += guard.allocations();
    }
    ASSERT_EQ(solved, Status::kOk);
    CHECK_RT_SAFE(AgimusControllerTestAccess::after_solve(c, solved));
  }
  std::cout << "Known violation, the solve: " << solve_calls
            << " allocation calls in " << 3 * kHorizonPoints << " cycles\n";
  // The hook counts in this executable. Red once the solve is fixed upstream:
  // then make it a CHECK_RT_SAFE.
  EXPECT_GT(solve_calls, 0u);
}

TEST_F(AgimusControllerTest, FreeFlyerStateFromBase) {
  // Reversed: the state keeps the reduced model's joint order, as LFC.
  std::vector<std::string> joints = panda_joints();
  std::reverse(joints.begin(), joints.end());
  Rig rig({rclcpp::Parameter("free_flyer", true),
           rclcpp::Parameter("base_state_prefix", kBasePrefix),
           rclcpp::Parameter("moving_joint_names", joints)});
  ASSERT_TRUE(rig.ready) << log_text();
  ASSERT_EQ(rig.controller->get_node()
                ->get_parameter("moving_joint_names")
                .as_string_array(),
            joints);
  rig.feed(0, 3 * kHorizonPoints, free_flyer_input);
  ASSERT_TRUE(rig.cycle_until([&] { return !rig.controls.empty(); }, 30s))
      << log_text();

  // As LFC's sensor: base pose and twist verbatim (LFC's convention, the
  // free flyer's velocity), joints in the model's order.
  const auto& s = rig.controls.front().initial_state;
  const auto& p = s.base_pose;
  EXPECT_EQ((std::vector<double>{p.position.x, p.position.y, p.position.z,
                                 p.orientation.x, p.orientation.y,
                                 p.orientation.z, p.orientation.w}),
            std::vector<double>(kBase.begin(), kBase.begin() + 7));
  const auto& t = s.base_twist;
  EXPECT_EQ((std::vector<double>{t.linear.x, t.linear.y, t.linear.z,
                                 t.angular.x, t.angular.y, t.angular.z}),
            std::vector<double>(kBase.begin() + 7, kBase.end()));
  EXPECT_EQ(s.joint_state.name, panda_joints());
  EXPECT_EQ(s.joint_state.position, as_vector(kQ));
  EXPECT_EQ(s.joint_state.velocity, as_vector(kV));
  EXPECT_EQ(s.joint_state.effort, as_vector(kEffort));
}

// ---- Transforms and moving geometries ---------------------------------------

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
  tf2_ros::StaticTransformBroadcaster broadcaster(rig.node());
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
  tf2_ros::TransformBroadcaster broadcaster(rig.node());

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
    const pinocchio::Model& model =
        AgimusControllerTestAccess::model(*rig.controller);
    pinocchio::Data data(model);
    pinocchio::framesForwardKinematics(
        model, data, Eigen::Map<const Eigen::VectorXd>(kQ.data(), kJoints));
    const Eigen::Vector3d expected =
        data.oMf[model.getFrameId("panda_hand_tcp")].rotation() * in_contact;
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

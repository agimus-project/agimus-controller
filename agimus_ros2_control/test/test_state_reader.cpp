#include <gtest/gtest.h>

#include <agimus_controller/trajectory_point.hpp>
#include <algorithm>
#include <hardware_interface/loaned_state_interface.hpp>
#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <map>
#include <memory>

#include "agimus_ros2_control/ros_versions.hpp"
#include "agimus_ros2_control/state_reader.hpp"
#include "state_interface.hpp"

using agimus_ros2_control::StateReader;

namespace agimus_ros2_control {

// Owns the doubles and interfaces behind the loans.
struct Bench {
  std::map<std::string, double> values;
  // The loans only reference these.
  std::vector<std::shared_ptr<hardware_interface::StateInterface>> storage;
  std::vector<hardware_interface::LoanedStateInterface> loans;

  void make(const std::vector<std::string>& names, bool reverse) {
    loans.clear();
    storage.clear();
    for (const auto& name : names) values.emplace(name, 0.0);
    auto ordered = names;
    if (reverse) std::reverse(ordered.begin(), ordered.end());
    for (const auto& name : ordered) {
      const auto slash = name.rfind('/');
      const auto prefix = name.substr(0, slash);
      const auto type = name.substr(slash + 1);
      storage.push_back(make_state_interface(prefix, type, &values[name]));
#if CONTROLLER_INTERFACE_VERSION_AT_LEAST(4, 27, 0)
      loans.emplace_back(storage.back());
#else
      loans.emplace_back(*storage.back());
#endif
    }
  }

  // The loans, with the values written since make.
  std::vector<hardware_interface::LoanedStateInterface>& synced() {
    for (const auto& s : storage) write(*s, values[s->get_name()]);
    return loans;
  }
};

constexpr double kBase[13] = {1, 2, 3, 0, 0, 0, 1, 4, 5, 6, 7, 8, 9};

TEST(StateReader, FollowsJointNamesOrder) {
  StateReader reader({"j1", "j2"}, false, "", 1.0);
  Bench bench;
  const auto names = reader.state_interface_names();
  ASSERT_EQ(names.size(), 6u);
  EXPECT_EQ(names[0], "j1/position");
  EXPECT_EQ(names[3], "j2/position");
  bench.make(names, true);
  ASSERT_TRUE(reader.assign(bench.loans));
  bench.values["j1/position"] = 1;
  bench.values["j2/position"] = 2;
  bench.values["j1/velocity"] = 3;
  bench.values["j2/velocity"] = 4;
  bench.values["j1/effort"] = 5;
  bench.values["j2/effort"] = 6;
  auto state = agimus_controller::make_robot_state(2, 2);
  Eigen::VectorXd effort = Eigen::VectorXd::Zero(2);
  ASSERT_TRUE(reader.read(bench.synced(), nullptr, state, effort));
  EXPECT_EQ(state.q, Eigen::Vector2d(1, 2));
  EXPECT_EQ(state.v, Eigen::Vector2d(3, 4));
  EXPECT_EQ(effort, Eigen::Vector2d(5, 6));
}

TEST(StateReader, AssignFailsOnMissingInterface) {
  StateReader reader({"j1"}, false, "", 1.0);
  Bench bench;
  bench.make({"j1/position", "j1/velocity"}, false);
  EXPECT_FALSE(reader.assign(bench.loans));
}

TEST(StateReader, FiltersVelocity) {
  StateReader reader({"j1"}, false, "", 0.5);
  Bench bench;
  bench.make(reader.state_interface_names(), false);
  ASSERT_TRUE(reader.assign(bench.loans));
  auto state = agimus_controller::make_robot_state(1, 1);
  Eigen::VectorXd effort = Eigen::VectorXd::Zero(1);
  bench.values["j1/velocity"] = 2;
  ASSERT_TRUE(reader.read(bench.synced(), nullptr, state, effort));
  EXPECT_DOUBLE_EQ(state.v[0], 1.0);  // from zero, as LFC
  bench.values["j1/velocity"] = 4;
  ASSERT_TRUE(reader.read(bench.synced(), nullptr, state, effort));
  EXPECT_DOUBLE_EQ(state.v[0], 2.5);
}

TEST(StateReader, FilterIgnoresCallerState) {
  StateReader reader({"j1"}, false, "", 0.5);
  Bench bench;
  bench.make(reader.state_interface_names(), false);
  ASSERT_TRUE(reader.assign(bench.loans));
  auto state = agimus_controller::make_robot_state(1, 1);
  Eigen::VectorXd effort = Eigen::VectorXd::Zero(1);
  bench.values["j1/velocity"] = 2;
  ASSERT_TRUE(reader.read(bench.synced(), nullptr, state, effort));
  state.v[0] = 100;  // e.g. integrated by the controller
  bench.values["j1/velocity"] = 4;
  ASSERT_TRUE(reader.read(bench.synced(), nullptr, state, effort));
  EXPECT_DOUBLE_EQ(state.v[0], 2.5);
}

TEST(StateReader, FreeFlyerFirst) {
  StateReader reader({"j1"}, true, "base", 1.0);
  Bench bench;
  const auto names = reader.state_interface_names();
  const bool base_in_interfaces = names.size() == 3 + 13;
#if CONTROLLER_INTERFACE_VERSION_AT_LEAST(4, 0, 0)
  EXPECT_TRUE(base_in_interfaces);
  EXPECT_EQ(names[3], "base/base_translation_x");
  EXPECT_EQ(names[15], "base/base_angular_velocity_z");
#else
  EXPECT_FALSE(base_in_interfaces);
#endif
  bench.make(names, true);
  ASSERT_TRUE(reader.assign(bench.loans));
  bench.values["j1/position"] = 0.5;
  bench.values["j1/velocity"] = 0.25;
  auto state = agimus_controller::make_robot_state(8, 7);
  Eigen::VectorXd effort = Eigen::VectorXd::Zero(1);

  // Base from reference values (Humble).
  ASSERT_TRUE(reader.read(bench.synced(), kBase, state, effort));
  EXPECT_EQ(state.q[0], 1);
  EXPECT_EQ(state.q[6], 1);
  EXPECT_EQ(state.q[7], 0.5);
  EXPECT_EQ(state.v[0], 4);
  EXPECT_EQ(state.v[5], 9);
  EXPECT_EQ(state.v[6], 0.25);

  if (base_in_interfaces) {  // base from state interfaces (Jazzy+)
    const char* kNames[13] = {
        "base_translation_x",      "base_translation_y",
        "base_translation_z",      "base_orientation_qx",
        "base_orientation_qy",     "base_orientation_qz",
        "base_orientation_qw",     "base_linear_velocity_x",
        "base_linear_velocity_y",  "base_linear_velocity_z",
        "base_angular_velocity_x", "base_angular_velocity_y",
        "base_angular_velocity_z"};
    for (int i = 0; i < 13; ++i) {
      bench.values[std::string("base/") + kNames[i]] = 10 + i;
    }
    ASSERT_TRUE(reader.read(bench.synced(), nullptr, state, effort));
    EXPECT_EQ(state.q[0], 10);
    EXPECT_EQ(state.q[6], 16);
    EXPECT_EQ(state.v[0], 17);
    EXPECT_EQ(state.v[5], 22);
    EXPECT_EQ(state.q[7], 0.5);
  } else {  // no base source: fails
    EXPECT_FALSE(reader.read(bench.synced(), nullptr, state, effort));
  }
}

}  // namespace agimus_ros2_control

#include <gmock/gmock.h>

#include <agimus_controller/testing/rt_check.hpp>
#include <algorithm>
#include <cmath>
#include <lifecycle_msgs/msg/state.hpp>

#include "chain_rig.hpp"
#include "reference_mpc.hpp"

namespace agimus_ros2_control {

using lifecycle_msgs::msg::State;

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

  ReferenceMpc ref;
  ASSERT_EQ(ref.run(0ns), Status::kOk);
  const Eigen::MatrixXd& K = ref.gain();
  const Eigen::VectorXd& ff = ref.feedforward();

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
  constexpr int kCycles = 300;
  int written = 0;
  // The node's time just before the previous cycle: the state of a solve it
  // started is stamped at or after it. None before the first: a solve still
  // running from cycle_until_control may land there.
  rclcpp::Time previous(0, 0, RCL_ROS_TIME);
  const rclcpp::Time start = c.get_node()->now();
  for (int i = 0; i < kCycles; ++i) {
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
  // About one solve per 10 ms, at most one per cycle (each cycle waits for
  // the solve: in a slow build, many ms); fewer if a solve outlasts ocp.dt.
  const double expected =
      std::min<double>(kCycles, (previous - start).seconds() / 0.01);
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

}  // namespace agimus_ros2_control

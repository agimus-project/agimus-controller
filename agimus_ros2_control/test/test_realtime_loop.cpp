// The real-time loop: update, the solver thread and the controls.
#include <gmock/gmock.h>

#include <agimus_controller/testing/rt_check.hpp>
#include <thread>

#include "controller_rig.hpp"
#include "reference_mpc.hpp"

namespace agimus_ros2_control {

TEST_F(AgimusControllerTest, PublishesSameControlAsMpc) {
  Rig rig;
  ASSERT_TRUE(rig.ready) << log_text();
  rig.feed(0, 3 * kHorizonPoints);
  ASSERT_TRUE(rig.cycle_until([&] { return !rig.controls.empty(); }, 30s))
      << log_text();
  const Control& control = rig.controls.front();

  ReferenceMpc ref;
  ASSERT_EQ(ref.run(0ns), Status::kOk);

  const Eigen::MatrixXd& K = ref.gain();
  const Eigen::VectorXd& ff = ref.feedforward();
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

  // 1 ms of simulated time every 0.1 ms: a solve spans many ocp.dt. Until a
  // solve starts late: in an unoptimised build one solve outlasts 1000 cycles.
  std::size_t cycles = 0;
  for (; cycles < 100'000 &&
         AgimusControllerTestAccess::solve_missed(c) == missed;
       ++cycles) {
    rig.update();
    std::this_thread::sleep_for(100us);
  }
  AgimusControllerTestAccess::wait_idle(c);
  EXPECT_GT(AgimusControllerTestAccess::solve_missed(c), missed);
  rig.spin_for(300ms);
  const std::size_t solves = rig.controls.size() - published;
  EXPECT_GT(solves, 0u);
  // ocp.dt is 10 cycles: cycles / 10 + 1 solves were due, some skipped.
  EXPECT_LE(solves, cycles / 10);
}

// R27: a clock stepped back past the last solve (NTP, a simulation reset)
// restarts the schedule: the solves go on at once, the step is counted.
TEST_F(AgimusControllerTest, ClockSteppedBackRestartsSchedule) {
  Rig rig;
  ASSERT_TRUE(rig.ready) << log_text();
  rig.feed(0, 3 * kHorizonPoints);
  ASSERT_TRUE(rig.cycle_until([&] { return !rig.controls.empty(); }, 30s))
      << log_text();
  AgimusController& c = *rig.controller;
  rig.set_clock(rclcpp::Time(100, 0));
  for (int i = 0; i < 5; ++i) {
    AgimusControllerTestAccess::wait_idle(c);
    rig.update();
  }
  AgimusControllerTestAccess::wait_idle(c);
  rig.spin_for(200ms);
  const std::size_t published = rig.controls.size();
  // Read without spinning: the 1 Hz timer resets the count when it logs.
  const std::size_t stepped = AgimusControllerTestAccess::clock_stepped_back(c);

  rig.set_clock(rclcpp::Time(50, 0));
  rig.update();
  EXPECT_EQ(AgimusControllerTestAccess::clock_stepped_back(c), stepped + 1);
  for (int i = 0; i < 9; ++i) {
    AgimusControllerTestAccess::wait_idle(c);
    rig.update();
  }
  AgimusControllerTestAccess::wait_idle(c);
  rig.spin_for(300ms);
  EXPECT_EQ(rig.controls.size() - published, 10u);
}

// R28: update_rate = 1/ocp.dt with a few microseconds of jitter either way:
// no solve is lost, none is counted late.
TEST_F(AgimusControllerTest, JitterAtOneOverDtLosesNoSolve) {
  Rig rig;  // period = ocp.dt: update_rate = 1/ocp.dt
  ASSERT_TRUE(rig.ready) << log_text();
  rig.feed(0, 3 * kHorizonPoints);
  ASSERT_TRUE(rig.cycle_until([&] { return !rig.controls.empty(); }, 30s))
      << log_text();
  AgimusController& c = *rig.controller;
  // Anchor the schedule at t = 100 s (a forward jump: one late start).
  rig.set_clock(rclcpp::Time(100, 0));
  AgimusControllerTestAccess::wait_idle(c);
  rig.update();
  AgimusControllerTestAccess::wait_idle(c);
  rig.spin_for(200ms);
  const std::size_t published = rig.controls.size();
  const std::size_t missed = AgimusControllerTestAccess::solve_missed(c);

  // Cycle k at k * ocp.dt, 5 us early (k odd) or late (k even).
  for (std::int64_t k = 1; k <= 100; ++k) {
    rig.set_clock(rclcpp::Time(100, 0) +
                  rclcpp::Duration::from_nanoseconds(k * 10'000'000 +
                                                     (k % 2 ? -5'000 : 5'000)));
    AgimusControllerTestAccess::wait_idle(c);
    rig.update();
  }
  EXPECT_EQ(AgimusControllerTestAccess::solve_missed(c), missed);
  AgimusControllerTestAccess::wait_idle(c);
  rig.spin_for(300ms);
  EXPECT_EQ(rig.controls.size() - published, 100u);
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

  ReferenceMpc ref;
  const auto expect_control = [&](const Control& control) {
    const Eigen::MatrixXd& K = ref.gain();
    const Eigen::VectorXd& ff = ref.feedforward();
    std::vector<double> gain(static_cast<std::size_t>(K.size()));
    Eigen::Map<
        Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>>(
        gain.data(), K.rows(), K.cols()) = K;
    EXPECT_EQ(control.feedback_gain.data, gain);
    EXPECT_EQ(control.feedforward.data,
              std::vector<double>(ff.data(), ff.data() + ff.size()));
    EXPECT_EQ(
        control.initial_state.joint_state.position,
        std::vector<double>(ref.state.q.data(), ref.state.q.data() + kJoints));
    EXPECT_EQ(
        control.initial_state.joint_state.velocity,
        std::vector<double>(ref.state.v.data(), ref.state.v.data() + kJoints));
  };
  // The first result: the measured state, published one cycle late.
  ASSERT_EQ(ref.run(0ns), Status::kOk);
  expect_control(rig.controls[0]);
  // The second: from the state integrated with the first's control.
  ASSERT_EQ(ref.integrate(), Status::kOk);
  ASSERT_EQ(ref.run(ref.state.time), Status::kOk);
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
  // Not checked: zero with Ubuntu's crocoddyl (no multithreading), not zero
  // with nix's (OpenMP).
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

}  // namespace agimus_ros2_control

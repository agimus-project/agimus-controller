// T7.2: build_models_from_toml (doc/ocp_files.md, "Building the horizon from
// the templates"). The goal-reaching file against build_goal_reaching_models on
// the problem of ocp_goal_reaching.toml, the other test files, the [agimus]
// lists and the errors.

#include <doctest/doctest.h>
#include <unistd.h>

#include <algorithm>
#include <cmath>
#include <crocoddyl-toml/build.hpp>
#include <crocoddyl/core/costs/cost-sum.hpp>
#include <crocoddyl/core/integrator/euler.hpp>
#include <crocoddyl/core/optctrl/shooting.hpp>
#include <crocoddyl/multibody/actions/free-fwddyn.hpp>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "agimus_controller/ocp_builders.hpp"
#include "agimus_controller/ocp_definition.hpp"
#include "agimus_controller/rt_residual_state.hpp"
#include "check_throws.hpp"
#include "goal_reaching_ocp.hpp"
#include "mpc_fixtures.hpp"
#include "panda_ocp.hpp"
#include "rt_guard.hpp"

using agimus_controller::build_goal_reaching_models;
using agimus_controller::build_models_from_toml;
using agimus_controller::CostUpdater;
using agimus_controller::EndEffectorInput;
using agimus_controller::FrameName;
using agimus_controller::load_ocp_file;
using agimus_controller::make_trajectory_point;
using agimus_controller::NodeUpdater;
using agimus_controller::Ocp;
using agimus_controller::OcpFile;
using agimus_controller::OcpModels;
using agimus_controller::OcpParams;
using agimus_controller::Status;
using agimus_controller::UpdateRule;
using agimus_controller::WeightedTrajectoryPoint;
using namespace agimus_controller::test;  // fixtures
using Names = std::vector<std::string>;

std::filesystem::path resource(const char* name) {
  return std::filesystem::path(AGIMUS_OCP_RESOURCES_DIR) / name;
}

// Writes `text` to a temporary file (named by pid: ctest runs cases in
// parallel) and loads it with load_ocp_file; the file is removed on return.
OcpFile load_text(const std::string& text) {
  static int counter = 0;
  const auto path = std::filesystem::temp_directory_path() /
                    ("agimus_t72_" + std::to_string(getpid()) + "_" +
                     std::to_string(counter++) + ".toml");
  {
    std::ofstream out(path);
    out << text;
  }
  struct Remove {
    std::filesystem::path p;
    ~Remove() { std::filesystem::remove(p); }
  } remove{path};
  return load_ocp_file(path);
}

// Finalized parameters with steps of 1, 2 and 3 dt: every node's dt is
// checked against them.
OcpParams uneven_params() {
  OcpParams p;
  p.dt = 0.01;
  p.solver_iters = 5;
  p.dt_factor_n_seq.factors = {1, 2, 3};
  p.dt_factor_n_seq.n_steps = {2, 2, 1};
  p.horizon_size = 5;
  p.finalize();
  return p;
}

const crocoddyl::DifferentialActionModelFreeFwdDynamics& dynamics(
    const crocoddyl::ActionModelAbstract& node) {
  return dynamic_cast<const crocoddyl::DifferentialActionModelFreeFwdDynamics&>(
      *dynamic_cast<const crocoddyl::IntegratedActionModelEuler&>(node)
           .get_differential());
}

double step(const crocoddyl::ActionModelAbstract& node) {
  return dynamic_cast<const crocoddyl::IntegratedActionModelEuler&>(node)
      .get_dt();
}

const crocoddyl::CostItem& item(const crocoddyl::ActionModelAbstract& node,
                                const std::string& name) {
  return *costs_of(node).get_costs().at(name);
}

// The (rule, cost, frame_from_trajectory) of each updater of a node.
struct Rule {
  UpdateRule rule;
  std::string cost;
  bool from_trajectory;
  bool operator==(const Rule& o) const {
    return rule == o.rule && cost == o.cost &&
           from_trajectory == o.from_trajectory;
  }
};
std::vector<Rule> rules(const NodeUpdater& node) {
  std::vector<Rule> out;
  for (const CostUpdater& u : node.costs) {
    out.push_back({u.rule, u.item->name, u.frame_from_trajectory});
  }
  return out;
}

double max_abs_diff(const std::vector<Eigen::VectorXd>& a,
                    const std::vector<Eigen::VectorXd>& b) {
  REQUIRE(a.size() == b.size());
  double d = 0.0;
  for (std::size_t i = 0; i < a.size(); ++i) {
    REQUIRE(a[i].size() == b[i].size());
    d = std::max(d, (a[i] - b[i]).cwiseAbs().maxCoeff());
  }
  return d;
}

// n + 1 points of the panda: neutral q, small regularisation weights, and
// one end effector `frame` (pose target x along the horizon).
std::vector<WeightedTrajectoryPoint> regulation_points(
    int n, const char* frame, double x, bool zero_state_weights = false) {
  const pinocchio::Model& model = panda().robot_model();
  std::vector<WeightedTrajectoryPoint> pts;
  for (int i = 0; i <= n; ++i) {
    auto p = make_trajectory_point(model.nq, model.nv);
    p.q.setZero();
    p.w_q.setConstant(zero_state_weights ? 0.0 : 0.01);
    p.w_qdot.setConstant(zero_state_weights ? 0.0 : 0.01);
    p.w_robot_effort.setConstant(1e-4);
    if (frame != nullptr) {
      EndEffectorInput ee;
      ee.frame_name = FrameName(frame);
      ee.pose = pinocchio::SE3(Eigen::Matrix3d::Identity(),
                               Eigen::Vector3d(x + 0.001 * i, 0.2, 0.5));
      ee.w_pose.setConstant(10.0);
      p.ee_inputs.push_back(ee);
    }
    pts.push_back(p);
  }
  return pts;
}

// A few ticks of references and solve; every result is finite.
void run_ticks(Ocp& ocp, const char* frame, int ticks = 3) {
  const pinocchio::Model& model = panda().robot_model();
  const std::size_t n = static_cast<std::size_t>(ocp.n_controls());
  const Eigen::VectorXd x0 = Eigen::VectorXd::Zero(model.nq + model.nv);
  const std::vector<Eigen::VectorXd> xs(n + 1, x0);
  const std::vector<Eigen::VectorXd> us(n, Eigen::VectorXd::Zero(model.nv));
  for (int tick = 0; tick < ticks; ++tick) {
    const auto pts =
        regulation_points(static_cast<int>(n), frame, 0.3 + 0.01 * tick);
    REQUIRE(ocp.set_reference_weighted_trajectory(pointers(pts)) ==
            Status::kOk);
    ocp.solve(x0, xs, us);
    for (const auto& x : ocp.results().states) REQUIRE(x.allFinite());
    for (const auto& u : ocp.results().feed_forward_terms) {
      REQUIRE(u.allFinite());
    }
  }
}

// Models with every list T7.1 accepts without colmpc types: the costs of
// test_ocp_definition.cpp plus a zero-weight control cost and visual
// servoing.
const char* const kModels = R"(
format = 1

[models.running]
dynamics = {type = "free_fwd"}
integrator = {type = "euler"}
actuation = {type = "full"}

[models.running.costs.state_reg]
residual = {type = "state"}
activation = {type = "weighted_quad", weights = 1.0}

[models.running.costs.control_reg]
weight = 0.0
residual = {type = "control"}
activation = {type = "weighted_quad", weights = 1.0}

[models.running.costs.goal]
residual = {type = "frame_placement", frame = "universe"}
activation = {type = "weighted_quad", weights = 1.0}

[models.running.costs.tip]
residual = {type = "frame_translation", frame = "panda_hand"}
activation = {type = "weighted_quad", weights = 1.0}

[models.running.costs.camera]
residual = {type = "frame_placement", frame = "panda_hand_tcp"}
activation = {type = "weighted_quad", weights = 1.0}

[models.running.costs.plain]
weight = 0.0
residual = {type = "state"}

[models.terminal]
dynamics = {type = "free_fwd"}
integrator = {type = "euler"}
actuation = {type = "full"}

[models.terminal.costs.state_reg]
residual = {type = "state"}
activation = {type = "weighted_quad", weights = 0.0}

[models.terminal.costs.camera]
residual = {type = "frame_placement", frame = "panda_hand_tcp"}
activation = {type = "weighted_quad", weights = 1.0}
)";

const char* const kHead = R"(
[agimus]
running_model = "running"
terminal_model = "terminal"
)";

OcpFile with_agimus(const std::string& agimus) {
  return load_text(std::string(kModels) + kHead + agimus);
}

// ---- Parity: goal_reaching.toml against build_goal_reaching_models ---------

TEST_CASE(
    "build_models_from_toml: goal_reaching.toml equals the hand-built "
    "OCP on ocp_goal_reaching.toml") {
  const GoalReachingData& goal_reaching = goal_reaching_data();
  const OcpParams& params = goal_reaching.params;
  const OcpFile file = load_ocp_file(resource("goal_reaching.toml"));
  Ocp toml_ocp(build_models_from_toml(file, panda(), params), params);
  Ocp hand_ocp(build_goal_reaching_models(panda(), params), params);

  const std::size_t n = static_cast<std::size_t>(params.n_controls);
  const std::vector<Eigen::VectorXd> xs(n + 1, goal_reaching.warm_start_x);
  const std::vector<Eigen::VectorXd> us(n, goal_reaching.warm_start_u);
  const auto horizon = pointers(goal_reaching.reference);
  REQUIRE(toml_ocp.set_reference_weighted_trajectory(horizon) == Status::kOk);
  REQUIRE(hand_ocp.set_reference_weighted_trajectory(horizon) == Status::kOk);
  const bool toml_solved = toml_ocp.solve(goal_reaching.x0, xs, us);
  const bool hand_solved = hand_ocp.solve(goal_reaching.x0, xs, us);

  const auto& a = toml_ocp.results();
  const auto& b = hand_ocp.results();
  const double d_xs = max_abs_diff(a.states, b.states);
  const double d_us = max_abs_diff(a.feed_forward_terms, b.feed_forward_terms);
  const double d_k =
      (a.riccati_gains.at(0) - b.riccati_gains.at(0)).cwiseAbs().maxCoeff();
  const double d_kkt =
      std::abs(toml_ocp.debug_data().kkt_norm - hand_ocp.debug_data().kkt_norm);
  MESSAGE(
      "goal_reaching.toml vs build_goal_reaching_models on "
      "ocp_goal_reaching.toml, max "
      "|difference|: xs "
      << d_xs << ", us " << d_us << ", K0 " << d_k << ", kkt " << d_kkt
      << "; iterations " << toml_ocp.debug_data().nb_iter << " and "
      << hand_ocp.debug_data().nb_iter);
  const double tol = 1e-10;
  CHECK(d_xs <= tol);
  CHECK(d_us <= tol);
  CHECK(d_k <= tol);
  CHECK(d_kkt <= tol);
  CHECK(toml_solved == hand_solved);
  CHECK(toml_ocp.debug_data().nb_iter == hand_ocp.debug_data().nb_iter);
  CHECK(toml_ocp.debug_data().nb_qp_iter == hand_ocp.debug_data().nb_qp_iter);
}

TEST_CASE(
    "build_models_from_toml: goal_reaching.toml follows the hand-built "
    "OCP over ticks with frame changes") {
  const OcpParams params = make_params(kN, 5);
  const OcpFile file = load_ocp_file(resource("goal_reaching.toml"));
  Ocp toml_ocp(build_models_from_toml(file, panda(), params), params);
  Ocp hand_ocp(build_goal_reaching_models(panda(), params), params);
  const pinocchio::Model& model = panda().robot_model();
  const Eigen::VectorXd x0 = Eigen::VectorXd::Zero(model.nq + model.nv);
  std::vector<Eigen::VectorXd> xs(kN + 1, x0);
  std::vector<Eigen::VectorXd> us(kN, Eigen::VectorXd::Zero(model.nv));
  double d = 0.0;
  for (int tick = 0; tick < 6; ++tick) {
    const auto pts =
        regulation_points(kN, tick < 3 ? kTcp : kLink7, 0.3 + 0.01 * tick);
    REQUIRE(toml_ocp.set_reference_weighted_trajectory(pointers(pts)) ==
            Status::kOk);
    REQUIRE(hand_ocp.set_reference_weighted_trajectory(pointers(pts)) ==
            Status::kOk);
    toml_ocp.solve(x0, xs, us);
    hand_ocp.solve(x0, xs, us);
    d = std::max(
        d, max_abs_diff(toml_ocp.results().states, hand_ocp.results().states));
    d = std::max(d, max_abs_diff(toml_ocp.results().feed_forward_terms,
                                 hand_ocp.results().feed_forward_terms));
    xs = toml_ocp.results().states;
    us = toml_ocp.results().feed_forward_terms;
  }
  MESSAGE("6 ticks, max |xs, us difference| " << d);
  CHECK(d <= 1e-10);
}

// ---- Structure
// ---------------------------------------------------------------

TEST_CASE("build_models_from_toml: goal_reaching.toml structure") {
  const OcpParams params = uneven_params();
  REQUIRE(params.n_controls == 5);
  const OcpModels models = build_models_from_toml(
      load_ocp_file(resource("goal_reaching.toml")), panda(), params);
  REQUIRE(models.running.size() == 5);
  REQUIRE(models.running_updaters.size() == 5);
  for (std::size_t i = 0; i < 5; ++i) {
    CAPTURE(i);
    for (std::size_t j = 0; j < i; ++j) {
      CHECK(models.running[i] != models.running[j]);
    }
    CHECK(models.running[i] != models.terminal);
    CHECK(step(*models.running[i]) == params.timesteps[i]);
    CHECK(dynamics(*models.running[i]).get_armature() == panda().armature());
    // rt_residual_state.hpp, until crocoddyl releases #1553.
    CHECK(
        dynamic_cast<const agimus_controller::RtResidualModelState*>(
            item(*models.running[i], "state_reg").cost->get_residual().get()) !=
        nullptr);
    CHECK(rules(models.running_updaters[i]) ==
          std::vector<Rule>{
              {UpdateRule::kControl, "control_reg", false},
              {UpdateRule::kState, "state_reg", false},
              {UpdateRule::kFramePlacement, "goal_tracking", true}});
  }
  CHECK(params.timesteps[0] == doctest::Approx(0.01));
  CHECK(params.timesteps[4] == doctest::Approx(0.03));
  CHECK(step(*models.terminal) == 0.0);
  CHECK(dynamics(*models.terminal).get_armature() == panda().armature());
  CHECK(
      rules(models.terminal_updater) ==
      std::vector<Rule>{{UpdateRule::kState, "state_reg", false},
                        {UpdateRule::kFramePlacement, "goal_tracking", true}});
  CHECK(models.reference_costs ==
        Names{"control_reg", "state_reg", "goal_tracking"});
  CHECK(models.residual_costs.empty());
  CHECK(models.input_transforms.empty());
  CHECK(models.geometry == nullptr);
  CHECK(models.force_dim == 0);
  CHECK_FALSE(models.rolling_buffer);
  CHECK(models.state->get_nx() ==
        static_cast<std::size_t>(panda().robot_model().nq +
                                 panda().robot_model().nv));
}

TEST_CASE("build_models_from_toml: panda_pick_and_place.toml") {
  const OcpParams params = uneven_params();
  OcpModels models = build_models_from_toml(
      load_ocp_file(resource("panda_pick_and_place.toml")), panda(), params);
  REQUIRE(models.running.size() == 5);
  for (std::size_t i = 0; i < 5; ++i) {
    CHECK(step(*models.running[i]) == params.timesteps[i]);
    CHECK(dynamics(*models.running[i]).get_armature() == panda().armature());
    CHECK(rules(models.running_updaters[i]) ==
          std::vector<Rule>{{UpdateRule::kControl, "control_reg", false},
                            {UpdateRule::kState, "state_reg", false}});
    CHECK(item(*models.running[i], "state_reg").active);
  }
  CHECK(step(*models.terminal) == 0.0);
  CHECK(dynamics(*models.terminal).get_armature() == panda().armature());
  CHECK(rules(models.terminal_updater) ==
        std::vector<Rule>{{UpdateRule::kState, "state_reg", false}});
  CHECK(models.reference_costs == Names{"control_reg", "state_reg"});

  // B10: the terminal state_reg has weight 0 in the file.
  CHECK_FALSE(item(*models.terminal, "state_reg").active);
  CHECK(costs_of(*models.terminal).get_inactive_set().count("state_reg") == 1);

  const auto terminal = models.terminal;
  Ocp ocp(std::move(models), params);
  run_ticks(ocp, nullptr);
  CHECK_FALSE(item(*terminal, "state_reg").active);  // the weight stays 0
}

TEST_CASE("build_models_from_toml: visual_servoing.toml") {
  const OcpParams params = uneven_params();
  OcpModels models = build_models_from_toml(
      load_ocp_file(resource("visual_servoing.toml")), panda(), params);
  // One input for the pair, used by the running nodes only (as demo 04).
  REQUIRE(models.input_transforms.size() == 1);
  CHECK(models.input_transforms[0].parent == FrameName("universe"));
  CHECK(models.input_transforms[0].child == FrameName("object"));
  for (const NodeUpdater* node :
       {&models.running_updaters[0], &models.running_updaters[4]}) {
    const CostUpdater& vs = node->costs.back();
    CHECK(vs.rule == UpdateRule::kVisualServoing);
    CHECK(vs.item->name == "visual_servoing");
    CHECK(vs.transform_index == 0);
    CHECK(vs.frame_name == FrameName(kTcpVs));
  }
  CHECK(rules(models.running_updaters[2]) ==
        std::vector<Rule>{
            {UpdateRule::kControl, "control_reg", false},
            {UpdateRule::kState, "state_reg", false},
            {UpdateRule::kVisualServoing, "visual_servoing", false}});
  CHECK(rules(models.terminal_updater) ==
        std::vector<Rule>{{UpdateRule::kState, "state_reg", false}});
  CHECK(models.reference_costs ==
        Names{"control_reg", "state_reg", "visual_servoing"});

  Ocp ocp(std::move(models), params);
  const pinocchio::SE3 world_object(Eigen::Matrix3d::Identity(),
                                    Eigen::Vector3d(0.1, -0.2, 0.0));
  ocp.set_input_transform(0, world_object);
  run_ticks(ocp, kTcpVs);
  // The last tick's reference at node 1: world_T_object * object_T_frame.
  const auto pts = regulation_points(5, kTcpVs, 0.3 + 0.01 * 2);
  const pinocchio::SE3 expected = world_object * pts[1].ee_inputs[0].pose;
  CHECK(placement_reference(*ocp.problem()->get_runningModels()[1],
                            "visual_servoing")
            .isApprox(expected));
}

TEST_CASE("build_models_from_toml: control_grav has an updater, no reference") {
  const OcpFile file = load_text(R"(format = 1

[models.running]
dynamics = {type = "free_fwd"}
integrator = {type = "euler"}
actuation = {type = "full"}

[models.running.costs.grav]
residual = {type = "control_grav"}
activation = {type = "weighted_quad", weights = 1.0}

[models.running.costs.state_reg]
residual = {type = "state"}
activation = {type = "weighted_quad", weights = 1.0}

[models.terminal]
dynamics = {type = "free_fwd"}
integrator = {type = "euler"}
actuation = {type = "full"}

[models.terminal.costs.state_reg]
residual = {type = "state"}
activation = {type = "weighted_quad", weights = 1.0}

[agimus]
running_model = "running"
terminal_model = "terminal"

[agimus.running]
update = ["grav", "state_reg"]
)");
  const OcpModels models =
      build_models_from_toml(file, panda(), make_params(4, 3));
  REQUIRE(models.running_updaters[0].costs.size() == 2);
  CHECK(models.running_updaters[0].costs[0].rule == UpdateRule::kControlGrav);
  // r = u - g(q) has no reference: left out of the debug references, as in
  // the merged Python (#338).
  CHECK(models.reference_costs == Names{"state_reg"});
}

// ---- The [agimus] lists
// ------------------------------------------------------

TEST_CASE("build_models_from_toml: reference and residual costs, B10") {
  const OcpFile file = with_agimus(R"(
[agimus.running]
update = ["state_reg", "goal"]
update_frame_from_trajectory = ["tip", "goal"]
visual_servoing = [
  {cost = "camera", world_frame = "universe", object_frame = "box"}
]
publish_residuals = ["control_reg", "state_reg", "plain"]

[agimus.terminal]
update = ["state_reg"]
visual_servoing = [
  {cost = "camera", world_frame = "universe", object_frame = "table"}
]
)");
  const OcpParams params = make_params(4, 3);
  OcpModels models = build_models_from_toml(file, panda(), params);

  // The order of the [agimus] arrays; "goal" keeps its place in `update`
  // but follows the trajectory's frame.
  CHECK(models.reference_costs == Names{"state_reg", "goal", "tip", "camera"});
  CHECK(rules(models.running_updaters[0]) ==
        std::vector<Rule>{{UpdateRule::kState, "state_reg", false},
                          {UpdateRule::kFramePlacement, "goal", true},
                          {UpdateRule::kFrameTranslation, "tip", true},
                          {UpdateRule::kVisualServoing, "camera", false}});
  CHECK(models.residual_costs == Names{"control_reg", "state_reg", "plain"});
  // Two pairs: the running and the terminal object differ.
  REQUIRE(models.input_transforms.size() == 2);
  CHECK(models.input_transforms[1].child == FrameName("table"));
  CHECK(models.running_updaters[0].costs.back().transform_index == 0);
  CHECK(models.terminal_updater.costs.back().transform_index == 1);

  // Published residuals are never switched off: control_reg (weight 0, no
  // updater) and plain (weight 0) stay active, state_reg does not toggle.
  for (const auto& node : models.running) {
    CHECK(item(*node, "control_reg").active);
    CHECK(item(*node, "plain").active);
  }
  CHECK_FALSE(models.running_updaters[0].costs[0].toggles_active);
  // The terminal state_reg (weights 0, not published) starts inactive and
  // still toggles.
  CHECK_FALSE(item(*models.terminal, "state_reg").active);
  CHECK(models.terminal_updater.costs[0].toggles_active);

  // Ocp publishes them in that order.
  const Ocp ocp(std::move(models), params);
  Names references, residuals;
  for (const auto& r : ocp.debug_data().references)
    references.push_back(r.name);
  for (const auto& r : ocp.debug_data().residuals) residuals.push_back(r.name);
  CHECK(references == Names{"state_reg", "goal", "tip", "camera"});
  CHECK(residuals == Names{"control_reg", "state_reg", "plain"});
}

TEST_CASE(
    "build_models_from_toml: a published residual is never switched "
    "off") {
  const OcpFile file = with_agimus(R"(
[agimus.running]
update = ["state_reg", "control_reg"]
publish_residuals = ["state_reg"]

[agimus.terminal]
update = ["state_reg"]
)");
  const OcpParams params = make_params(4, 3);
  OcpModels models = build_models_from_toml(file, panda(), params);
  const auto nodes = models.running;
  const auto terminal = models.terminal;
  // Not published: control_reg (weight 0) starts inactive, as the
  // unpublished zero-weight "plain" without updater.
  CHECK_FALSE(item(*nodes[0], "control_reg").active);
  CHECK_FALSE(item(*nodes[0], "plain").active);

  Ocp ocp(std::move(models), params);
  run_ticks(ocp, nullptr, 1);
  for (const auto& node : nodes) {
    CHECK(item(*node, "state_reg").active);
  }
  CHECK(item(*terminal, "state_reg").active);  // non-zero weights
  // Zero state weights: the published state_reg stays active, the terminal
  // one is switched off.
  const auto pts = regulation_points(4, nullptr, 0.0, true);
  REQUIRE(ocp.set_reference_weighted_trajectory(pointers(pts)) == Status::kOk);
  for (const auto& node : nodes) {
    CHECK(item(*node, "state_reg").active);
  }
  CHECK_FALSE(item(*terminal, "state_reg").active);
  const auto pts_on = regulation_points(4, nullptr, 0.0);
  REQUIRE(ocp.set_reference_weighted_trajectory(pointers(pts_on)) ==
          Status::kOk);
  CHECK(item(*terminal, "state_reg").active);  // B10 still applies there
}

// ---- Errors
// --------------------------------------------------------------------

TEST_CASE("build_models_from_toml: errors") {
  const OcpParams params = make_params(4, 3);
  SUBCASE("unknown frame: BuildError at its key") {
    std::string text = std::string(kModels) + kHead;
    const auto at = text.find("frame = \"panda_hand\"");
    REQUIRE(at != std::string::npos);
    text.replace(at, std::string("frame = \"panda_hand\"").size(),
                 "frame = \"no_such_frame\"");
    const OcpFile file = load_text(text);
    CHECK_THROWS_CONTAINING(build_models_from_toml(file, panda(), params),
                            crocoddyl_toml::BuildError,
                            "models.running.costs.tip.residual");
    CHECK_THROWS_CONTAINING(build_models_from_toml(file, panda(), params),
                            crocoddyl_toml::BuildError, ".toml:");
  }
  SUBCASE("rolling_buffer: built and accepted by Ocp") {
    const OcpFile file = with_agimus("rolling_buffer = true\n");
    OcpModels models = build_models_from_toml(file, panda(), params);
    CHECK(models.rolling_buffer);
    CHECK_NOTHROW(Ocp(std::move(models), params));
  }
  SUBCASE("parameters not finalized") {
    const OcpFile file = with_agimus("");
    CHECK_THROWS_CONTAINING(build_models_from_toml(file, panda(), OcpParams()),
                            std::invalid_argument, "finalized");
  }
  SUBCASE("visual servoing: world frame not attached to the universe") {
    const OcpFile file = with_agimus(R"(
[agimus.running]
visual_servoing = [
  {cost = "camera", world_frame = "panda_link7", object_frame = "box"}
]
)");
    CHECK_THROWS_CONTAINING(build_models_from_toml(file, panda(), params),
                            std::invalid_argument, "'camera'");
    CHECK_THROWS_CONTAINING(build_models_from_toml(file, panda(), params),
                            std::invalid_argument, "parent joint 0");
  }
  SUBCASE("visual servoing: unknown world frame") {
    const OcpFile file = with_agimus(R"(
[agimus.running]
visual_servoing = [
  {cost = "camera", world_frame = "nowhere", object_frame = "box"}
]
)");
    CHECK_THROWS_CONTAINING(build_models_from_toml(file, panda(), params),
                            std::invalid_argument, "'nowhere'");
  }
  SUBCASE("a definition edited after loading is checked again") {
    OcpFile file = with_agimus("");
    file.definition.running.update = {"nope"};
    CHECK_THROWS_CONTAINING(build_models_from_toml(file, panda(), params),
                            std::invalid_argument,
                            "model 'running': no cost 'nope'");
    file.definition.running.update = {"plain"};
    file.definition.terminal.update_frame_from_trajectory = {"state_reg"};
    CHECK_THROWS_CONTAINING(build_models_from_toml(file, panda(), params),
                            std::invalid_argument, "model 'terminal'");
    file.definition.terminal.update_frame_from_trajectory.clear();
    file.definition.running_model = "missing";
    CHECK_THROWS_CONTAINING(build_models_from_toml(file, panda(), params),
                            std::invalid_argument, "'missing'");
  }
}

// ---- RT
// ------------------------------------------------------------------------

TEST_CASE("RtOcp.set_reference_weighted_trajectory: TOML goal reaching") {
  const OcpParams params = make_params(kN, 5);
  Ocp ocp(build_models_from_toml(load_ocp_file(resource("goal_reaching.toml")),
                                 panda(), params),
          params);
  const pinocchio::Model& model = panda().robot_model();
  const Eigen::VectorXd x0 = Eigen::VectorXd::Zero(model.nq + model.nv);
  const std::vector<Eigen::VectorXd> xs(kN + 1, x0);
  const std::vector<Eigen::VectorXd> us(kN, Eigen::VectorXd::Zero(model.nv));
  const auto tcp = regulation_points(kN, kTcp, 0.3);
  const auto link7 = regulation_points(kN, kLink7, 0.4);
  const auto zero = regulation_points(kN, kTcp, 0.3, true);
  const auto short_horizon = regulation_points(kN - 1, kTcp, 0.3);
  REQUIRE(ocp.set_reference_weighted_trajectory(pointers(tcp)) == Status::kOk);
  ocp.solve_without_limits(x0, xs, us);  // warm-up (not RT: third party)

  const auto tcp_ptrs = pointers(tcp);
  const auto link7_ptrs = pointers(link7);
  const auto zero_ptrs = pointers(zero);
  const auto short_ptrs = pointers(short_horizon);
  Status status = Status::kOk;
  CHECK_RT_SAFE(status = ocp.set_reference_weighted_trajectory(link7_ptrs));
  CHECK(status == Status::kOk);  // every node switches frame
  CHECK_RT_SAFE(status = ocp.set_reference_weighted_trajectory(zero_ptrs));
  CHECK(status == Status::kOk);  // B10 switches state_reg off
  CHECK_RT_SAFE(status = ocp.set_reference_weighted_trajectory(tcp_ptrs));
  CHECK(status == Status::kOk);  // and on, with a frame switch back
  CHECK_RT_SAFE(status = ocp.set_reference_weighted_trajectory(short_ptrs));
  CHECK(status == Status::kSizeMismatch);
}

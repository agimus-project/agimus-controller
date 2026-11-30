// T7.4 and T7.5: parity of the TOML OCP files with Python's OCPCrocoGeneric
// (ocp_goal_reaching_generic.toml, ocp_visual_servoing.toml; the closed loop of
// mpc_goal_reaching_generic.toml is in test_mpc.cpp), and the port of
// agimus_controller/tests/test_ocp_croco_generic.py on the TOML files.
// ocp_collision_avoidance.toml (demo 08 collisions) waits for colmpc_free_fwd
// and colmpc_distance_collision2 (P6: colmpc 0.4.0 does not install their
// headers).

#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <crocoddyl/core/activations/weighted-quadratic.hpp>
#include <crocoddyl/core/costs/cost-sum.hpp>
#include <crocoddyl/core/integrator/euler.hpp>
#include <crocoddyl/core/optctrl/shooting.hpp>
#include <crocoddyl/multibody/actions/free-fwddyn.hpp>
#include <memory>
#include <string>
#include <vector>

#include "agimus_controller/ocp_builders.hpp"
#include "agimus_controller/ocp_definition.hpp"
#include "check_throws.hpp"
#include "mpc_fixtures.hpp"
#include "panda_ocp.hpp"
#include "rt_guard.hpp"

using agimus_controller::build_models_from_toml;
using agimus_controller::FrameName;
using agimus_controller::make_trajectory_point;
using agimus_controller::Ocp;
using agimus_controller::OcpFile;
using agimus_controller::OcpParams;
using agimus_controller::Status;
using agimus_controller::WeightedTrajectoryPoint;
using namespace agimus_controller::test;  // fixtures
using Vectors = std::vector<Eigen::VectorXd>;

constexpr double kTol = 1e-6;  // design.md, Python data: solver outputs

double max_abs(const Eigen::MatrixXd& a, const Eigen::MatrixXd& b) {
  REQUIRE(a.rows() == b.rows());
  REQUIRE(a.cols() == b.cols());
  return (a - b).cwiseAbs().maxCoeff();
}

double max_abs(const Vectors& a, const Vectors& b) {
  REQUIRE(a.size() == b.size());
  double d = 0.0;
  for (std::size_t i = 0; i < a.size(); ++i)
    d = std::max(d, max_abs(a[i], b[i]));
  return d;
}

// Max |difference| of two placements: translation norm, rotation entries.
double max_abs(const pinocchio::SE3& a, const pinocchio::SE3& b) {
  return std::max((a.translation() - b.translation()).norm(),
                  max_abs(a.rotation(), b.rotation()));
}

// Sets the reference of `g` and solves from its x0 and warm start.
bool solve(Ocp& ocp, const GoalReachingData& g) {
  REQUIRE(ocp.set_reference_weighted_trajectory(pointers(g.reference)) ==
          Status::kOk);
  const auto n = static_cast<std::size_t>(g.params.n_controls);
  return ocp.solve(g.x0, Vectors(n + 1, g.warm_start_x),
                   Vectors(n, g.warm_start_u));
}

// A C++ solve against Python's solution: convergence flag, iteration counts,
// and max |difference| of xs, us, K0 and kkt.
void check_solution(const char* set, const Ocp& ocp, bool solved,
                    const PythonSolution& python) {
  const auto& r = ocp.results();
  const auto& dbg = ocp.debug_data();
  CHECK(solved == python.problem_solved);
  CHECK(dbg.nb_iter == python.iterations);
  CHECK(dbg.nb_qp_iter == python.qp_iterations);
  const double xs = max_abs(r.states, python.xs);
  const double us = max_abs(r.feed_forward_terms, python.us);
  const double k0 = max_abs(r.riccati_gains.at(0), python.K0);
  const double kkt = std::abs(dbg.kkt_norm - python.kkt);
  MESSAGE("" << set << " max |C++ - Python|: xs " << xs << ", us " << us
             << ", K0 " << k0 << ", kkt " << kkt);
  CHECK(xs <= kTol);
  CHECK(us <= kTol);
  CHECK(k0 <= kTol);
  CHECK(kkt <= kTol);
}

std::shared_ptr<crocoddyl::DifferentialActionModelFreeFwdDynamics> differential(
    const crocoddyl::ActionModelAbstract& node) {
  auto dam = std::dynamic_pointer_cast<
      crocoddyl::DifferentialActionModelFreeFwdDynamics>(
      dynamic_cast<const crocoddyl::IntegratedActionModelEuler&>(node)
          .get_differential());
  REQUIRE(dam != nullptr);
  return dam;
}

// A running node with one cost, residual `type`, in `update`, and a terminal
// node with a state cost.
OcpFile single_cost_file(const std::string& type, bool weighted = true) {
  const std::string node = R"(
dynamics = {type = "free_fwd"}
integrator = {type = "euler"}
actuation = {type = "full"}
)";
  const std::string weights =
      "activation = {type = \"weighted_quad\", weights = 1.0}\n";
  return load_ocp_text(
      "format = 1\n[models.running]" + node + "[models.running.costs." + type +
      "]\nresidual = {type = \"" + type + "\"}\n" + (weighted ? weights : "") +
      "[models.terminal]" + node +
      "[models.terminal.costs.state]\nresidual = {type = \"state\"}\n" +
      weights +
      "[agimus]\nrunning_model = \"running\"\nterminal_model = "
      "\"terminal\"\n[agimus.running]\nupdate = [\"" +
      type + "\"]\n");
}

// A deterministic stand-in for numpy's random vectors.
Eigen::VectorXd pseudo_random(Eigen::Index n, double seed) {
  Eigen::VectorXd v(n);
  for (Eigen::Index i = 0; i < n; ++i) {
    v[i] = 0.5 + 0.4 * std::sin(seed + 1.7 * static_cast<double>(i));
  }
  return v;
}

// ---- goal_reaching.toml against OCPCrocoGeneric -----------------------------

TEST_CASE("goal_reaching.toml equals OCPCrocoGeneric(ocp_goal_reaching.yaml)") {
  const GoalReachingData& g = goal_reaching_generic_data();
  Ocp ocp(toml_models("goal_reaching.toml", g.params), g.params);
  check_solution("ocp_goal_reaching_generic", ocp, solve(ocp, g), g.solution);

  // The Python OCPCrocoGeneric on the YAML gives the solution of
  // ocp_goal_reaching.toml too: the goal-reaching class, the generic one and
  // the TOML file agree.
  const PythonSolution& goal_reaching = goal_reaching_data().solution;
  const double d = max_abs(ocp.results().states, goal_reaching.xs);
  MESSAGE(
      "ocp_goal_reaching_generic.toml C++ vs ocp_goal_reaching.toml Python "
      "(OCPCrocoGoalReaching): xs "
      << d);
  CHECK(d <= kTol);
  CHECK(max_abs(g.solution.xs, goal_reaching.xs) <= kTol);
  CHECK(g.solution.iterations == goal_reaching.iterations);
}

// test_ocp_croco_generic.py, OCPCrocoGenericTest.test_ocp_solution, on the
// TOML file: the last end-effector position is within 0.05 (places=1) of the
// target.
TEST_CASE("OCPCrocoGeneric port: test_ocp_solution on goal_reaching.toml") {
  const GoalReachingData& g = goal_reaching_data();
  Ocp ocp(toml_models("goal_reaching.toml", g.params), g.params);
  solve(ocp, g);
  const pinocchio::Model& model = panda().robot_model();
  pinocchio::Data data(model);
  pinocchio::framesForwardKinematics(
      model, data, ocp.results().states.back().head(model.nq));
  const double error = (data.oMf[model.getFrameId(kTcp)].translation() -
                        g.reference[0].ee_inputs[0].pose.translation())
                           .norm();
  MESSAGE("distance of the last tcp position to the target: " << error);
  CHECK(error < 0.05);
}

// ---- visual_servoing.toml ---------------------------------------------------

TEST_CASE("visual_servoing.toml equals OCPCrocoGeneric with visual servoing") {
  const VisualServoingData& g = visual_servoing_data();
  Ocp ocp(toml_models("visual_servoing.toml", g.params), g.params);
  REQUIRE(ocp.input_transforms().size() == 1);
  CHECK(ocp.input_transforms()[0].parent == FrameName(g.world_frame));
  CHECK(ocp.input_transforms()[0].child == FrameName(g.object_frame));
  ocp.set_input_transform(0, g.world_T_object);
  const bool solved = solve(ocp, g);
  // wMo * oMf at node 1, Python's stored reference (to rounding).
  const double d_ref =
      max_abs(placement_reference(*ocp.problem()->get_runningModels()[1],
                                  "visual_servoing"),
              g.reference_node1);
  MESSAGE("ocp_visual_servoing.toml node 1 reference, max |C++ - Python|: "
          << d_ref);
  CHECK(d_ref <= 1e-12);
  check_solution("ocp_visual_servoing", ocp, solved, g.solution);
}

TEST_CASE("visual_servoing.toml: missing transform") {
  const VisualServoingData& g = visual_servoing_data();
  CHECK(g.missing_transform_exception == "AssertionError");
  Ocp ocp(toml_models("visual_servoing.toml", g.params), g.params);

  SUBCASE("no transform and non-zero weights: kMissingTransform") {
    CHECK(ocp.set_reference_weighted_trajectory(pointers(g.reference)) ==
          Status::kMissingTransform);
  }
  SUBCASE("a transform cleared again: kMissingTransform") {
    ocp.set_input_transform(0, g.world_T_object);
    REQUIRE(ocp.set_reference_weighted_trajectory(pointers(g.reference)) ==
            Status::kOk);
    ocp.clear_input_transform(0);
    CHECK(ocp.set_reference_weighted_trajectory(pointers(g.reference)) ==
          Status::kMissingTransform);
  }
  SUBCASE("no transform and all-zero pose weights: the target as is") {
    auto zero = g.reference;
    for (auto& p : zero) p.ee_inputs[0].w_pose.setZero();
    REQUIRE(ocp.set_reference_weighted_trajectory(pointers(zero)) ==
            Status::kOk);
    const double d =
        max_abs(placement_reference(*ocp.problem()->get_runningModels()[1],
                                    "visual_servoing"),
                g.reference_zero_weights_node1);
    MESSAGE(
        "ocp_visual_servoing.toml zero-weight reference at node 1, "
        "max |C++ - Python|: "
        << d);
    CHECK(d <= 1e-12);
  }
}

// ---- Port of test_ocp_croco_generic.py on TOML files ------------------------

// OCPCrocoGenericBuilderTest.test_residual_model_state: the cost is
// 1/2 sum (x - xref)^2 before an update, 1/2 sum w (x - xref)^2 after it.
TEST_CASE("OCPCrocoGeneric port: state cost and its update") {
  const OcpParams params = make_params(3, 3);
  Ocp ocp(build_models_from_toml(single_cost_file("state"), panda(), params),
          params);
  const pinocchio::Model& model = panda().robot_model();
  const auto dam = differential(*ocp.problem()->get_runningModels()[0]);
  const auto data = std::dynamic_pointer_cast<
      crocoddyl::DifferentialActionDataFreeFwdDynamics>(dam->createData());
  REQUIRE(data != nullptr);
  const Eigen::VectorXd x = pseudo_random(model.nq + model.nv, 0.3);
  const Eigen::VectorXd u = Eigen::VectorXd::Zero(model.nv);

  dam->calc(data, x, u);
  const auto& cost = data->costs->costs.at("state");
  CHECK(cost->residual->r == x);  // xref = 0
  CHECK(cost->cost == doctest::Approx(0.5 * x.squaredNorm()).epsilon(1e-12));

  const Eigen::VectorXd xref = pseudo_random(model.nq + model.nv, 2.0);
  auto p = make_trajectory_point(model.nq, model.nv);
  p.q = xref.head(model.nq);
  p.qdot = xref.tail(model.nv);
  p.w_q.setConstant(0.5);
  p.w_qdot.setConstant(10.0);
  const std::vector<WeightedTrajectoryPoint> pts(4, p);
  REQUIRE(ocp.set_reference_weighted_trajectory(pointers(pts)) == Status::kOk);
  dam->calc(data, x, u);
  Eigen::VectorXd w(model.nq + model.nv);
  w << Eigen::VectorXd::Constant(model.nq, 0.5),
      Eigen::VectorXd::Constant(model.nv, 10.0);
  CHECK(cost->residual->r == x - xref);
  CHECK(cost->cost ==
        doctest::Approx(0.5 * (w.array() * (x - xref).array().square()).sum())
            .epsilon(1e-12));
}

// test_residual_model_control.
TEST_CASE("OCPCrocoGeneric port: control cost and its update") {
  const OcpParams params = make_params(3, 3);
  Ocp ocp(build_models_from_toml(single_cost_file("control"), panda(), params),
          params);
  const pinocchio::Model& model = panda().robot_model();
  const auto dam = differential(*ocp.problem()->get_runningModels()[0]);
  const auto data = std::dynamic_pointer_cast<
      crocoddyl::DifferentialActionDataFreeFwdDynamics>(dam->createData());
  REQUIRE(data != nullptr);
  const Eigen::VectorXd x = pseudo_random(model.nq + model.nv, 0.3);
  const Eigen::VectorXd u = pseudo_random(model.nv, 1.1);

  dam->calc(data, x, u);
  const auto& cost = data->costs->costs.at("control");
  CHECK(cost->residual->r == u);  // uref = 0
  CHECK(cost->cost == doctest::Approx(0.5 * u.squaredNorm()).epsilon(1e-12));

  const Eigen::VectorXd uref = pseudo_random(model.nv, 2.5);
  auto p = make_trajectory_point(model.nq, model.nv);
  p.robot_effort = uref;
  p.w_robot_effort.setConstant(0.5);
  const std::vector<WeightedTrajectoryPoint> pts(4, p);
  REQUIRE(ocp.set_reference_weighted_trajectory(pointers(pts)) == Status::kOk);
  dam->calc(data, x, u);
  CHECK(cost->residual->r == u - uref);
  CHECK(cost->cost ==
        doctest::Approx(0.5 * 0.5 * (u - uref).squaredNorm()).epsilon(1e-12));
}

// test_residual_model_control_grav: the update writes the effort weights into
// the activation; the residual has no reference to write.
TEST_CASE("OCPCrocoGeneric port: control_grav cost, weights only") {
  const OcpParams params = make_params(3, 3);
  Ocp ocp(
      build_models_from_toml(single_cost_file("control_grav"), panda(), params),
      params);
  const pinocchio::Model& model = panda().robot_model();
  const Eigen::VectorXd w = Eigen::VectorXd::LinSpaced(model.nv, 1.0, model.nv);
  auto p = make_trajectory_point(model.nq, model.nv);
  p.robot_effort = pseudo_random(model.nv, 0.9);
  p.w_robot_effort = w;
  const std::vector<WeightedTrajectoryPoint> pts(4, p);
  REQUIRE(ocp.set_reference_weighted_trajectory(pointers(pts)) == Status::kOk);
  const auto activation =
      std::dynamic_pointer_cast<crocoddyl::ActivationModelWeightedQuad>(
          costs_of(*ocp.problem()->get_runningModels()[0])
              .get_costs()
              .at("control_grav")
              ->cost->get_activation());
  REQUIRE(activation != nullptr);
  CHECK(activation->get_weights() == w);
}

// test_no_constraint_manager_without_constraints (audit A9): a model without
// a `constraints` table has no constraint manager.
TEST_CASE("OCPCrocoGeneric port: no constraint manager without constraints") {
  const OcpParams params = make_params(3, 3);
  for (const char* name : {"goal_reaching.toml", "visual_servoing.toml"}) {
    CAPTURE(name);
    const auto models = toml_models(name, params);
    for (const auto& node : models.running) {
      CHECK(differential(*node)->get_constraints() == nullptr);
    }
    CHECK(differential(*models.terminal)->get_constraints() == nullptr);
  }
}

// test_update_requires_weighted_activation (audit A10, B17): a cost with
// `update` needs an activation that takes weights. The collision exemption of
// the Python test is in test_ocp_colmpc.cpp.
TEST_CASE("OCPCrocoGeneric port: update requires a weighted activation") {
  SUBCASE("default quadratic activation") {
    // Rejected when the file is loaded (crocoddyl-toml and [agimus] checks).
    CHECK_THROWS_CONTAINING(single_cost_file("control", false), std::exception,
                            "needs \"weighted_quad\"");
  }
}

// ---- RT ---------------------------------------------------------------------

TEST_CASE("RtOcp.set_reference_weighted_trajectory: TOML visual servoing") {
  const VisualServoingData& g = visual_servoing_data();
  const OcpParams params = make_params(kN, 5);
  Ocp ocp(toml_models("visual_servoing.toml", params), params);
  const pinocchio::Model& model = panda().robot_model();
  const Eigen::VectorXd x0 = Eigen::VectorXd::Zero(model.nq + model.nv);
  const Vectors xs(kN + 1, x0), us(kN, Eigen::VectorXd::Zero(model.nv));

  // kN + 1 points of the reference of ocp_visual_servoing.toml (one end
  // effector "panda_hand_tcp_vs"), then the same with zero pose weights (B10
  // switches the cost off), and a short horizon.
  auto points = g.reference;
  points.resize(kN + 1, g.reference.back());
  auto zero = points;
  for (auto& p : zero) p.ee_inputs[0].w_pose.setZero();
  auto short_horizon = points;
  short_horizon.pop_back();
  const auto horizon = pointers(points);
  const auto zero_horizon = pointers(zero);
  const auto short_ptrs = pointers(short_horizon);

  ocp.set_input_transform(0, g.world_T_object);
  REQUIRE(ocp.set_reference_weighted_trajectory(horizon) == Status::kOk);
  ocp.solve_without_limits(x0, xs, us);  // warm-up (not RT: third party)

  const pinocchio::SE3 other(Eigen::Matrix3d::Identity(),
                             Eigen::Vector3d(0.0, 0.1, 0.0));
  Status status = Status::kOk;
  CHECK_RT_SAFE(status = ocp.set_reference_weighted_trajectory(horizon));
  CHECK(status == Status::kOk);
  CHECK_RT_SAFE(ocp.set_input_transform(0, other));
  CHECK_RT_SAFE(status = ocp.set_reference_weighted_trajectory(horizon));
  CHECK(status == Status::kOk);
  CHECK_RT_SAFE(status = ocp.set_reference_weighted_trajectory(zero_horizon));
  CHECK(status == Status::kOk);  // zero weights: the cost is switched off
  CHECK_RT_SAFE(ocp.clear_input_transform(0));
  CHECK_RT_SAFE(status = ocp.set_reference_weighted_trajectory(zero_horizon));
  CHECK(status == Status::kOk);  // zero weights need no transform
  CHECK_RT_SAFE(status = ocp.set_reference_weighted_trajectory(horizon));
  CHECK(status == Status::kMissingTransform);  // early return
  CHECK_RT_SAFE(status = ocp.set_reference_weighted_trajectory(short_ptrs));
  CHECK(status == Status::kSizeMismatch);
}

// R3: third-party allocation (crocoddyl and mim_solvers inside
// Ocp::solve, rt_safety.md, Known violations): the same sites as test_ocp.cpp.
TEST_CASE("RtOcp.solve: TOML visual servoing" * doctest::may_fail()) {
  const VisualServoingData& g = visual_servoing_data();
  const OcpParams params = make_params(kN, 5);
  Ocp ocp(toml_models("visual_servoing.toml", params), params);
  const pinocchio::Model& model = panda().robot_model();
  const Eigen::VectorXd x0 = Eigen::VectorXd::Zero(model.nq + model.nv);
  const Vectors xs(kN + 1, x0), us(kN, Eigen::VectorXd::Zero(model.nv));
  auto points = g.reference;
  points.resize(kN + 1, g.reference.back());
  ocp.set_input_transform(0, g.world_T_object);
  REQUIRE(ocp.set_reference_weighted_trajectory(pointers(points)) ==
          Status::kOk);
  ocp.solve_without_limits(x0, xs, us);
  ocp.solve(x0, xs, us);
  CHECK_RT_SAFE_KNOWN_VIOLATION(
      for (int tick = 0; tick < 5; ++tick) { ocp.solve(x0, xs, us); });
}

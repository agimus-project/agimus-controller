// T7.4 and T7.5: parity of the TOML OCP files with Python's OCPCrocoGeneric.
// The Python data ocp_goal_reaching_generic.toml (goal_reaching.toml, the
// problem of ocp_goal_reaching.toml), ocp_visual_servoing.toml
// (visual_servoing.toml, with a given input transform and the missing-transform
// case) and mpc_goal_reaching_generic.toml (the closed loop of
// mpc_goal_reaching.toml on goal_reaching.toml), and the port of
// agimus_controller/tests/test_ocp_croco_generic.py on the TOML files.
// ocp_collision_avoidance.toml (demo 08 collisions) waits for colmpc_free_fwd
// and colmpc_distance_collision2 (P6: colmpc 0.4.0 does not install their
// headers).

#include <doctest/doctest.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <crocoddyl/core/activations/weighted-quadratic.hpp>
#include <crocoddyl/core/costs/cost-sum.hpp>
#include <crocoddyl/core/costs/residual.hpp>
#include <crocoddyl/core/integrator/euler.hpp>
#include <crocoddyl/core/optctrl/shooting.hpp>
#include <crocoddyl/multibody/actions/free-fwddyn.hpp>
#include <filesystem>
#include <fstream>
#include <memory>
#include <string>
#include <vector>

#include "agimus_controller/mpc.hpp"
#include "agimus_controller/ocp_builders.hpp"
#include "agimus_controller/ocp_definition.hpp"
#include "check_throws.hpp"
#include "mpc_fixtures.hpp"
#include "panda_ocp.hpp"
#include "rt_guard.hpp"

using agimus_controller::build_models_from_toml;
using agimus_controller::EndEffectorInput;
using agimus_controller::FrameName;
using agimus_controller::load_ocp_file;
using agimus_controller::make_robot_state;
using agimus_controller::make_trajectory_point;
using agimus_controller::Mpc;
using agimus_controller::Ocp;
using agimus_controller::OcpFile;
using agimus_controller::OcpParams;
using agimus_controller::RobotState;
using agimus_controller::Status;
using agimus_controller::TrajectoryBuffer;
using agimus_controller::WarmStartShiftPreviousSolution;
using agimus_controller::WeightedTrajectoryPoint;
using namespace agimus_controller::test;  // fixtures
using std::chrono::nanoseconds;

constexpr double kTol = 1e-6;  // design.md, Python data: solver outputs

std::filesystem::path resource(const char* name) {
  return std::filesystem::path(AGIMUS_OCP_RESOURCES_DIR) / name;
}

OcpFile load_text(const std::string& text) {
  static int counter = 0;
  const auto path = std::filesystem::temp_directory_path() /
                    ("agimus_t74_" + std::to_string(getpid()) + "_" +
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

double max_abs(const Eigen::MatrixXd& a, const Eigen::MatrixXd& b) {
  REQUIRE(a.rows() == b.rows());
  REQUIRE(a.cols() == b.cols());
  return (a - b).cwiseAbs().maxCoeff();
}

double max_abs(const std::vector<Eigen::VectorXd>& a,
               const std::vector<Eigen::VectorXd>& b) {
  REQUIRE(a.size() == b.size());
  double d = 0.0;
  for (std::size_t i = 0; i < a.size(); ++i)
    d = std::max(d, max_abs(a[i], b[i]));
  return d;
}

// Max |difference| of a C++ solve with Python's solution, plus the convergence
// flag and the iteration counts.
struct Errors {
  double xs, us, k0, kkt;
};
Errors compare(const Ocp& ocp, bool solved, const PythonSolution& python) {
  const auto& r = ocp.results();
  CHECK(solved == python.problem_solved);
  CHECK(ocp.debug_data().nb_iter == python.iterations);
  CHECK(ocp.debug_data().nb_qp_iter == python.qp_iterations);
  return {max_abs(r.states, python.xs),
          max_abs(r.feed_forward_terms, python.us),
          max_abs(r.riccati_gains.at(0), python.K0),
          std::abs(ocp.debug_data().kkt_norm - python.kkt)};
}

void check_errors(const char* set, const Errors& e) {
  MESSAGE("" << set << " max |C++ - Python|: xs " << e.xs << ", us " << e.us
             << ", K0 " << e.k0 << ", kkt " << e.kkt);
  CHECK(e.xs <= kTol);
  CHECK(e.us <= kTol);
  CHECK(e.k0 <= kTol);
  CHECK(e.kkt <= kTol);
}

std::vector<Eigen::VectorXd> repeat(const Eigen::VectorXd& v, std::size_t n) {
  return std::vector<Eigen::VectorXd>(n, v);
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

// A running and a terminal node holding the named costs, [agimus] lists
// `update` on the running node. Costs are `name = residual type` pairs.
OcpFile single_cost_file(const std::string& cost_table,
                         const std::string& update) {
  std::string text = R"(format = 1

[models.running]
dynamics = {type = "free_fwd"}
integrator = {type = "euler"}
actuation = {type = "full"}
)";
  text += cost_table;
  text += R"(
[models.terminal]
dynamics = {type = "free_fwd"}
integrator = {type = "euler"}
actuation = {type = "full"}

[models.terminal.costs.state]
residual = {type = "state"}
activation = {type = "weighted_quad", weights = 1.0}

[agimus]
running_model = "running"
terminal_model = "terminal"

[agimus.running]
)";
  text += "update = [" + update + "]\n";
  return load_text(text);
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
  const OcpParams& params = g.params;
  Ocp ocp(build_models_from_toml(load_ocp_file(resource("goal_reaching.toml")),
                                 panda(), params),
          params);
  const auto n = static_cast<std::size_t>(params.n_controls);
  const auto xs = repeat(g.warm_start_x, n + 1);
  const auto us = repeat(g.warm_start_u, n);
  REQUIRE(ocp.set_reference_weighted_trajectory(pointers(g.reference)) ==
          Status::kOk);
  const bool solved = ocp.solve(g.x0, xs, us);
  check_errors("ocp_goal_reaching_generic", compare(ocp, solved, g.solution));

  // The Python OCPCrocoGeneric on the YAML gives the solution of
  // ocp_goal_reaching.toml too: the goal-reaching class, the generic one and
  // the TOML file agree.
  const GoalReachingData& goal_reaching = goal_reaching_data();
  const double d_goal_reaching =
      max_abs(ocp.results().states, goal_reaching.solution.xs);
  MESSAGE(
      "ocp_goal_reaching_generic.toml C++ vs ocp_goal_reaching.toml Python "
      "(OCPCrocoGoalReaching): xs "
      << d_goal_reaching);
  CHECK(d_goal_reaching <= kTol);
  CHECK(max_abs(g.solution.xs, goal_reaching.solution.xs) <= kTol);
  CHECK(g.solution.iterations == goal_reaching.solution.iterations);
}

// test_ocp_croco_generic.py, OCPCrocoGenericTest.test_ocp_solution, on the
// TOML file: the last end-effector position is within 0.05 (places=1) of the
// target.
TEST_CASE("OCPCrocoGeneric port: test_ocp_solution on goal_reaching.toml") {
  const GoalReachingData& g = goal_reaching_data();
  Ocp ocp(build_models_from_toml(load_ocp_file(resource("goal_reaching.toml")),
                                 panda(), g.params),
          g.params);
  const auto n = static_cast<std::size_t>(g.params.n_controls);
  REQUIRE(ocp.set_reference_weighted_trajectory(pointers(g.reference)) ==
          Status::kOk);
  ocp.solve(g.x0, repeat(g.warm_start_x, n + 1), repeat(g.warm_start_u, n));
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
  const OcpParams& params = g.params;
  Ocp ocp(build_models_from_toml(
              load_ocp_file(resource("visual_servoing.toml")), panda(), params),
          params);
  REQUIRE(ocp.input_transforms().size() == 1);
  CHECK(ocp.input_transforms()[0].parent == FrameName(g.world_frame));
  CHECK(ocp.input_transforms()[0].child == FrameName(g.object_frame));
  ocp.set_input_transform(0, g.world_T_object);
  const auto n = static_cast<std::size_t>(params.n_controls);
  REQUIRE(ocp.set_reference_weighted_trajectory(pointers(g.reference)) ==
          Status::kOk);
  // wMo * oMf at node 1, Python's stored reference (to rounding).
  const pinocchio::SE3 ref1 = placement_reference(
      *ocp.problem()->get_runningModels()[1], "visual_servoing");
  const double d_ref = std::max(
      (ref1.translation() - g.reference_node1.translation()).norm(),
      (ref1.rotation() - g.reference_node1.rotation()).cwiseAbs().maxCoeff());
  MESSAGE("ocp_visual_servoing.toml node 1 reference, max |C++ - Python|: "
          << d_ref);
  CHECK(d_ref <= 1e-12);

  const bool solved =
      ocp.solve(g.x0, repeat(g.warm_start_x, n + 1), repeat(g.warm_start_u, n));
  check_errors("ocp_visual_servoing", compare(ocp, solved, g.solution));
}

TEST_CASE("visual_servoing.toml: missing transform") {
  const VisualServoingData& g = visual_servoing_data();
  CHECK(g.missing_transform_exception == "AssertionError");
  const OcpFile file = load_ocp_file(resource("visual_servoing.toml"));
  auto fresh = [&] {
    return std::make_unique<Ocp>(
        build_models_from_toml(file, panda(), g.params), g.params);
  };

  SUBCASE("no transform and non-zero weights: kMissingTransform") {
    auto ocp = fresh();
    CHECK(ocp->set_reference_weighted_trajectory(pointers(g.reference)) ==
          Status::kMissingTransform);
  }
  SUBCASE("a transform cleared again: kMissingTransform") {
    auto ocp = fresh();
    ocp->set_input_transform(0, g.world_T_object);
    REQUIRE(ocp->set_reference_weighted_trajectory(pointers(g.reference)) ==
            Status::kOk);
    ocp->clear_input_transform(0);
    CHECK(ocp->set_reference_weighted_trajectory(pointers(g.reference)) ==
          Status::kMissingTransform);
  }
  SUBCASE("no transform and all-zero pose weights: the target as is") {
    auto ocp = fresh();
    auto zero = g.reference;
    for (auto& p : zero) p.ee_inputs[0].w_pose.setZero();
    REQUIRE(ocp->set_reference_weighted_trajectory(pointers(zero)) ==
            Status::kOk);
    const pinocchio::SE3 ref1 = placement_reference(
        *ocp->problem()->get_runningModels()[1], "visual_servoing");
    const double d = std::max(
        (ref1.translation() - g.reference_zero_weights_node1.translation())
            .norm(),
        (ref1.rotation() - g.reference_zero_weights_node1.rotation())
            .cwiseAbs()
            .maxCoeff());
    MESSAGE(
        "ocp_visual_servoing.toml zero-weight reference at node 1, max |C++ - "
        "Python|: "
        << d);
    CHECK(d <= 1e-12);
  }
}

// ---- The mpc_goal_reaching.toml closed loop on goal_reaching.toml -----------

TEST_CASE("20 ticks of closed loop on goal_reaching.toml") {
  const MpcGoalReachingData& g = mpc_goal_reaching_generic_data();
  const OcpParams& params = g.params;
  auto ocp = std::make_shared<Ocp>(
      build_models_from_toml(load_ocp_file(resource("goal_reaching.toml")),
                             panda(), params),
      params);
  auto warm_start =
      std::make_shared<WarmStartShiftPreviousSolution>(panda(), params);
  const pinocchio::Model& model = panda().robot_model();
  auto buffer = std::make_shared<TrajectoryBuffer>(
      params.dt_factor_n_seq, 2 * g.reference.size(),
      agimus_controller::BufferMode::kSliding,
      make_trajectory_point(model.nq, model.nv));
  Mpc mpc(ocp, warm_start, buffer);
  for (const auto& p : g.reference) REQUIRE(mpc.push_back(p) == Status::kOk);
  RobotState state = g.initial_state;

  const bool startup_solved = start_up(mpc, *warm_start, state);
  const auto& r0 = ocp->results();
  double d_startup = 0.0;
  for (std::size_t i = 0; i < r0.states.size(); ++i) {
    d_startup = std::max(d_startup, max_abs(r0.states[i], g.startup_xs.at(i)));
  }
  for (std::size_t i = 0; i < r0.feed_forward_terms.size(); ++i) {
    d_startup = std::max(d_startup,
                         max_abs(r0.feed_forward_terms[i], g.startup_us.at(i)));
  }
  CHECK(startup_solved == g.startup_solved);
  CHECK(ocp->debug_data().nb_iter == g.startup_iterations);
  CHECK(std::abs(ocp->debug_data().kkt_norm - g.startup_kkt) <= kTol);
  CHECK(d_startup <= kTol);

  double d_state = 0.0, d_u0 = 0.0, d_k0 = 0.0, d_x1 = 0.0, d_kkt = 0.0,
         d_next = 0.0;
  int iter_mismatch = 0, solved_mismatch = 0, id_mismatch = 0;
  for (std::size_t k = 0; k < g.ticks.size(); ++k) {
    const MpcGoalReachingTick& t = g.ticks[k];
    d_state = std::max({d_state, max_abs(state.q, t.q), max_abs(state.v, t.v)});
    REQUIRE(mpc.run(state, state.time) == Status::kOk);
    const auto& res = ocp->results();
    const auto& dbg = mpc.debug_data();
    d_u0 = std::max(d_u0, max_abs(res.feed_forward_terms[0], t.u0));
    d_k0 = std::max(d_k0, max_abs(res.riccati_gains[0], t.K0));
    d_x1 = std::max(d_x1, max_abs(res.states[1], t.x1));
    d_kkt = std::max(d_kkt, std::abs(dbg.ocp.kkt_norm - t.kkt));
    iter_mismatch += dbg.ocp.nb_iter != t.nb_iter;
    solved_mismatch += dbg.ocp.problem_solved != t.problem_solved;
    id_mismatch += dbg.reference_id != t.reference_id;
    const Eigen::VectorXd u0 = res.feed_forward_terms[0];
    REQUIRE(mpc.integrate(state, u0) == Status::kOk);
    d_next = std::max(
        {d_next, max_abs(state.q, t.q_next), max_abs(state.v, t.v_next)});
  }
  MESSAGE("mpc_goal_reaching_generic.toml max |C++ - Python|: startup "
          << d_startup << ", state " << d_state << ", u0 " << d_u0 << ", K0 "
          << d_k0 << ", x1 " << d_x1 << ", kkt " << d_kkt << ", q/v next "
          << d_next);
  CHECK(d_state <= kTol);
  CHECK(d_u0 <= kTol);
  CHECK(d_k0 <= kTol);
  CHECK(d_x1 <= kTol);
  CHECK(d_kkt <= kTol);
  CHECK(d_next <= kTol);
  CHECK(iter_mismatch == 0);
  CHECK(solved_mismatch == 0);
  CHECK(id_mismatch == 0);
}

// ---- Port of test_ocp_croco_generic.py on TOML files ------------------------

// OCPCrocoGenericBuilderTest.test_residual_model_state: the cost is
// 1/2 sum (x - xref)^2 before an update, 1/2 sum w (x - xref)^2 after it.
TEST_CASE("OCPCrocoGeneric port: state cost and its update") {
  const OcpFile file = single_cost_file(R"(
[models.running.costs.state]
residual = {type = "state"}
activation = {type = "weighted_quad", weights = 1.0}
)",
                                        R"("state")");
  const OcpParams params = make_params(3, 3);
  Ocp ocp(build_models_from_toml(file, panda(), params), params);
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
  std::vector<WeightedTrajectoryPoint> pts;
  for (int i = 0; i < 4; ++i) {
    auto p = make_trajectory_point(model.nq, model.nv);
    p.q = xref.head(model.nq);
    p.qdot = xref.tail(model.nv);
    p.w_q.setConstant(0.5);
    p.w_qdot.setConstant(10.0);
    pts.push_back(p);
  }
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
  const OcpFile file = single_cost_file(R"(
[models.running.costs.control]
residual = {type = "control"}
activation = {type = "weighted_quad", weights = 1.0}
)",
                                        R"("control")");
  const OcpParams params = make_params(3, 3);
  Ocp ocp(build_models_from_toml(file, panda(), params), params);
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
  std::vector<WeightedTrajectoryPoint> pts;
  for (int i = 0; i < 4; ++i) {
    auto p = make_trajectory_point(model.nq, model.nv);
    p.robot_effort = uref;
    p.w_robot_effort.setConstant(0.5);
    pts.push_back(p);
  }
  REQUIRE(ocp.set_reference_weighted_trajectory(pointers(pts)) == Status::kOk);
  dam->calc(data, x, u);
  CHECK(cost->residual->r == u - uref);
  CHECK(cost->cost ==
        doctest::Approx(0.5 * 0.5 * (u - uref).squaredNorm()).epsilon(1e-12));
}

// test_residual_model_control_grav: the update writes the effort weights into
// the activation; the residual has no reference to write.
TEST_CASE("OCPCrocoGeneric port: control_grav cost, weights only") {
  const OcpFile file = single_cost_file(R"(
[models.running.costs.control_grav]
residual = {type = "control_grav"}
activation = {type = "weighted_quad", weights = 1.0}
)",
                                        R"("control_grav")");
  const OcpParams params = make_params(3, 3);
  Ocp ocp(build_models_from_toml(file, panda(), params), params);
  const pinocchio::Model& model = panda().robot_model();
  Eigen::VectorXd w(model.nv);
  for (Eigen::Index i = 0; i < w.size(); ++i)
    w[i] = 1.0 + static_cast<double>(i);
  std::vector<WeightedTrajectoryPoint> pts;
  for (int i = 0; i < 4; ++i) {
    auto p = make_trajectory_point(model.nq, model.nv);
    p.robot_effort = pseudo_random(model.nv, 0.9);
    p.w_robot_effort = w;
    pts.push_back(p);
  }
  REQUIRE(ocp.set_reference_weighted_trajectory(pointers(pts)) == Status::kOk);
  const auto sum_ptr =
      differential(*ocp.problem()->get_runningModels()[0])->get_costs();
  const auto& sum = *sum_ptr;
  const auto cost = std::dynamic_pointer_cast<crocoddyl::CostModelResidual>(
      sum.get_costs().at("control_grav")->cost);
  REQUIRE(cost != nullptr);
  const auto activation =
      std::dynamic_pointer_cast<crocoddyl::ActivationModelWeightedQuad>(
          cost->get_activation());
  REQUIRE(activation != nullptr);
  CHECK(activation->get_weights() == w);
}

// test_no_constraint_manager_without_constraints (audit A9): a model without
// a `constraints` table has no constraint manager.
TEST_CASE("OCPCrocoGeneric port: no constraint manager without constraints") {
  const OcpParams params = make_params(3, 3);
  for (const char* name : {"goal_reaching.toml", "visual_servoing.toml"}) {
    CAPTURE(name);
    const auto models =
        build_models_from_toml(load_ocp_file(resource(name)), panda(), params);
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
    CHECK_THROWS_CONTAINING(single_cost_file(R"(
[models.running.costs.control]
residual = {type = "control"}
)",
                                             R"("control")"),
                            std::exception, "needs \"weighted_quad\"");
  }
}

// ---- RT ---------------------------------------------------------------------

TEST_CASE("RtOcp.set_reference_weighted_trajectory: TOML visual servoing") {
  const VisualServoingData& g = visual_servoing_data();
  const OcpParams params = make_params(kN, 5);
  Ocp ocp(build_models_from_toml(
              load_ocp_file(resource("visual_servoing.toml")), panda(), params),
          params);
  const pinocchio::Model& model = panda().robot_model();
  const Eigen::VectorXd x0 = Eigen::VectorXd::Zero(model.nq + model.nv);
  const auto xs = repeat(x0, kN + 1);
  const auto us = repeat(Eigen::VectorXd::Zero(model.nv), kN);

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
  Ocp ocp(build_models_from_toml(
              load_ocp_file(resource("visual_servoing.toml")), panda(), params),
          params);
  const pinocchio::Model& model = panda().robot_model();
  const Eigen::VectorXd x0 = Eigen::VectorXd::Zero(model.nq + model.nv);
  const auto xs = repeat(x0, kN + 1);
  const auto us = repeat(Eigen::VectorXd::Zero(model.nv), kN);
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

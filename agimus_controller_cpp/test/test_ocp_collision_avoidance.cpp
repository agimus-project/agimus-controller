// P6 and T7.4: demo 08's collision OCP, test/resources/ocp/
// collision_avoidance.toml (colmpc_free_fwd and a colmpc_distance_collision2
// constraint), on the collision panda (panda_with_obstacle()):
// build_models_from_toml with colmpc's state sharing the geometry model, the
// BuildError of colmpc_distance_collision2 under other dynamics, a solve, the
// comparison with ocp_collision_avoidance.toml (Python OCPCrocoGeneric on the
// YAML equivalent) and the Rt tests.

#include <doctest/doctest.h>
#include <unistd.h>

#include <algorithm>
#include <cmath>
#include <colmpc/free-fwddyn.hpp>
#include <colmpc/multibody.hpp>
#include <colmpc/residual-distance-collision-2.hpp>
#include <crocoddyl-toml/build.hpp>
#include <crocoddyl/core/constraints/constraint-manager.hpp>
#include <crocoddyl/core/constraints/residual.hpp>
#include <crocoddyl/core/integrator/euler.hpp>
#include <crocoddyl/core/optctrl/shooting.hpp>
#include <crocoddyl/multibody/actions/free-fwddyn.hpp>
#include <filesystem>
#include <fstream>
#include <memory>
#include <pinocchio/algorithm/geometry.hpp>
#include <pinocchio/multibody/geometry.hpp>
#include <sstream>
#include <string>
#include <vector>

#include "agimus_controller/ocp.hpp"
#include "agimus_controller/ocp_builders.hpp"
#include "agimus_controller/ocp_definition.hpp"
#include "check_throws.hpp"
#include "mpc_fixtures.hpp"
#include "panda_ocp.hpp"
#include "rt_guard.hpp"

using agimus_controller::build_models_from_toml;
using agimus_controller::load_ocp_file;
using agimus_controller::Ocp;
using agimus_controller::OcpFile;
using agimus_controller::OcpModels;
using agimus_controller::OcpParams;
using agimus_controller::Status;
using agimus_controller::WeightedTrajectoryPoint;
using crocoddyl_toml::BuildError;
using namespace agimus_controller::test;  // fixtures

constexpr double kTol = 1e-6;  // design.md, Python data: solver outputs
constexpr const char* kHand = "panda_hand_capsule_0";
constexpr const char* kObstacle = "obstacle1_capsule_0";

std::filesystem::path resource(const char* name) {
  return std::filesystem::path(AGIMUS_OCP_RESOURCES_DIR) / name;
}

std::string read_resource(const char* name) {
  std::ifstream in(resource(name));
  std::stringstream text;
  text << in.rdbuf();
  return text.str();
}

OcpFile load_text(const std::string& text) {
  static int counter = 0;
  const auto path = std::filesystem::temp_directory_path() /
                    ("agimus_collision_avoidance_" + std::to_string(getpid()) +
                     "_" + std::to_string(counter++) + ".toml");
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

// `text` with the first `from` replaced by `to`.
std::string replace_first(std::string text, const std::string& from,
                          const std::string& to) {
  const auto at = text.find(from);
  REQUIRE(at != std::string::npos);
  return text.replace(at, from.size(), to);
}

OcpModels demo08_models(const OcpParams& params) {
  return build_models_from_toml(
      load_ocp_file(resource("collision_avoidance.toml")),
      panda_with_obstacle(), params);
}

const colmpc::DifferentialActionModelFreeFwdDynamics& differential(
    const crocoddyl::ActionModelAbstract& node) {
  return dynamic_cast<const colmpc::DifferentialActionModelFreeFwdDynamics&>(
      *dynamic_cast<const crocoddyl::IntegratedActionModelEuler&>(node)
           .get_differential());
}

const colmpc::ResidualDistanceCollision2& collision_residual(
    const crocoddyl::ActionModelAbstract& node) {
  return dynamic_cast<const colmpc::ResidualDistanceCollision2&>(
      *differential(node)
           .get_constraints()
           ->get_constraints()
           .at("collision")
           ->constraint->get_residual());
}

// The collision constraint's residual in the data of `data` (an Euler node
// over free forward dynamics).
double collision_value(const crocoddyl::ActionDataAbstract& data) {
  const auto& euler =
      dynamic_cast<const crocoddyl::IntegratedActionDataEuler&>(data);
  const auto& dam =
      dynamic_cast<const crocoddyl::DifferentialActionDataFreeFwdDynamics&>(
          *euler.differential);
  return dam.constraints->constraints.at("collision")->residual->r[0];
}

// The collision residual of every node at (xs, us): problem calc, then the
// constraint data of the running nodes and of the terminal node.
std::vector<double> collision_values(Ocp& ocp,
                                     const std::vector<Eigen::VectorXd>& xs,
                                     const std::vector<Eigen::VectorXd>& us) {
  const auto& problem = ocp.problem();
  problem->calc(xs, us);
  std::vector<double> values;
  for (const auto& data : problem->get_runningDatas()) {
    values.push_back(collision_value(*data));
  }
  values.push_back(collision_value(*problem->get_terminalData()));
  return values;
}

// The distance of the pair at configuration q, from pinocchio and coal.
double distance(const pinocchio::GeometryModel& geometry,
                const Eigen::VectorXd& q) {
  const pinocchio::Model& model = panda_with_obstacle().robot_model();
  pinocchio::Data data(model);
  pinocchio::GeometryData geometry_data(geometry);
  pinocchio::updateGeometryPlacements(model, data, geometry, geometry_data, q);
  const auto pair = geometry.findCollisionPair(pinocchio::CollisionPair(
      geometry.getGeometryId(kHand), geometry.getGeometryId(kObstacle)));
  return pinocchio::computeDistance(geometry, geometry_data, pair).min_distance;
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

std::vector<Eigen::VectorXd> repeat(const Eigen::VectorXd& v, std::size_t n) {
  return std::vector<Eigen::VectorXd>(n, v);
}

TEST_CASE("build_models_from_toml: collision_avoidance.toml (demo 08)") {
  const OcpParams params = make_params(kN, 5);
  const OcpModels models = demo08_models(params);

  // colmpc's state, over the OCP's geometry model, a copy of the robot's
  // with the pair added once for every node.
  const auto state =
      std::dynamic_pointer_cast<colmpc::StateMultibody>(models.state);
  REQUIRE(state != nullptr);
  REQUIRE(models.geometry != nullptr);
  CHECK(state->get_geometry() == models.geometry);
  CHECK(models.geometry.get() != &panda_with_obstacle().collision_model());
  const std::size_t pairs =
      panda_with_obstacle().collision_model().collisionPairs.size();
  REQUIRE(models.geometry->collisionPairs.size() == pairs + 1);
  CHECK(models.geometry->collisionPairs.back() ==
        pinocchio::CollisionPair(models.geometry->getGeometryId(kHand),
                                 models.geometry->getGeometryId(kObstacle)));

  auto nodes = models.running;
  nodes.push_back(models.terminal);
  for (const auto& node : nodes) {
    const auto& dam = differential(*node);
    CHECK(&dam.get_geometry() == models.geometry.get());
    CHECK(dam.get_armature() == panda_with_obstacle().armature());
    CHECK(dam.get_state() == models.state);
    CHECK(collision_residual(*node).get_pair_id() == pairs);
  }
  CHECK(models.running_updaters.size() == static_cast<std::size_t>(kN));
  CHECK(models.reference_costs ==
        std::vector<std::string>{"state_reg", "target_pose_tracking",
                                 "target_rotation_tracking"});
  CHECK(models.residual_costs.empty());
}

TEST_CASE(
    "build_models_from_toml: colmpc_distance_collision2 under other "
    "dynamics") {
  const OcpParams params = make_params(kN, 5);
  const std::string demo08 = read_resource("collision_avoidance.toml");
  const std::string colmpc_dynamics =
      R"(dynamics = {type = "colmpc_free_fwd"})";
  const std::string free_fwd = R"(dynamics = {type = "free_fwd"})";

  // The running constraint, under free_fwd (the terminal model still uses
  // colmpc_free_fwd, so the state is colmpc's).
  CHECK_THROWS_CONTAINING(
      build_models_from_toml(
          load_text(replace_first(demo08, colmpc_dynamics, free_fwd)),
          panda_with_obstacle(), params),
      BuildError,
      "models.running.constraints.collision.residual: needs dynamics = "
      "{type = \"colmpc_free_fwd\"} in its model, got \"free_fwd\"");
  // At the residual's position in the file.
  CHECK_THROWS_CONTAINING(
      build_models_from_toml(
          load_text(replace_first(demo08, colmpc_dynamics, free_fwd)),
          panda_with_obstacle(), params),
      BuildError, ".toml:29:12: models.running.constraints.collision");

  // A cost, in the terminal model.
  std::string terminal_cost =
      replace_first(demo08, "[models.terminal]\n" + colmpc_dynamics,
                    "[models.terminal]\n" + free_fwd);
  terminal_cost =
      replace_first(terminal_cost, "[models.terminal.constraints.collision]",
                    R"([models.terminal.costs.distance]
residual = {type = "colmpc_distance_collision2", geometry_1 = "panda_hand_capsule_0", geometry_2 = "obstacle1_capsule_0"}

[models.terminal.constraints.collision])");
  CHECK_THROWS_CONTAINING(
      build_models_from_toml(load_text(terminal_cost), panda_with_obstacle(),
                             params),
      BuildError,
      "models.terminal.costs.distance.residual: needs dynamics = "
      "{type = \"colmpc_free_fwd\"} in its model, got \"free_fwd\"");

  // colmpc_distance_collision under free_fwd next to colmpc_free_fwd: one
  // colmpc state, one geometry model for both residual types.
  const std::string mixed =
      replace_first(replace_first(demo08, colmpc_dynamics, free_fwd),
                    "colmpc_distance_collision2", "colmpc_distance_collision");
  const OcpModels models =
      build_models_from_toml(load_text(mixed), panda_with_obstacle(), params);
  const auto state =
      std::dynamic_pointer_cast<colmpc::StateMultibody>(models.state);
  REQUIRE(state != nullptr);
  CHECK(state->get_geometry() == models.geometry);
  CHECK(models.geometry->collisionPairs.size() ==
        panda_with_obstacle().collision_model().collisionPairs.size() + 1);
}

TEST_CASE("Ocp: solves demo 08's collision OCP") {
  const CollisionAvoidanceData& g = collision_avoidance_data();
  const OcpParams& params = g.params;
  const OcpModels models = demo08_models(params);
  const auto geometry = models.geometry;
  Ocp ocp(models, params);
  const auto n = static_cast<std::size_t>(params.n_controls);
  REQUIRE(ocp.set_reference_weighted_trajectory(pointers(g.reference)) ==
          Status::kOk);
  // The hand starts 2.8 cm above the obstacle; the target pulls it down.
  const pinocchio::Model& model = panda_with_obstacle().robot_model();
  REQUIRE(distance(*geometry, g.x0.head(model.nq)) ==
          doctest::Approx(0.028).epsilon(0.01));
  CHECK(ocp.solve(g.x0, repeat(g.warm_start_x, n + 1),
                  repeat(g.warm_start_u, n)));
  const auto xs = ocp.results().states;
  const auto us = ocp.results().feed_forward_terms;
  for (const auto& x : xs) REQUIRE(x.allFinite());

  // The constraint is active and holds (CSQP's tolerance); the residual is
  // the coal distance at each node's state.
  const std::vector<double> values = collision_values(ocp, xs, us);
  REQUIRE(values.size() == n + 1);
  for (std::size_t i = 0; i <= n; ++i) {
    CHECK(values[i] >= 0.01 - 1e-4);
    CHECK(values[i] ==
          doctest::Approx(distance(*geometry, xs[i].head(model.nq)))
              .epsilon(1e-9));
  }
  CHECK(*std::min_element(values.begin(), values.end()) ==
        doctest::Approx(0.01).epsilon(1e-3));

  // Ocp::set_geometry_placement moves the object that colmpc's dynamics
  // computes the distances of (the state's geometry model).
  const auto index = ocp.geometry_index(kObstacle, pinocchio::COLLISION);
  pinocchio::SE3 moved = geometry->geometryObjects[index].placement;
  moved.translation().x() += 0.1;
  ocp.set_geometry_placement(index, moved, pinocchio::COLLISION);
  const std::vector<double> after = collision_values(ocp, xs, us);
  CHECK(after[0] != doctest::Approx(values[0]));
  CHECK(
      after[0] ==
      doctest::Approx(distance(*geometry, xs[0].head(model.nq))).epsilon(1e-9));
}

TEST_CASE(
    "collision_avoidance.toml equals OCPCrocoGeneric on demo 08's "
    "collision OCP") {
  const CollisionAvoidanceData& g = collision_avoidance_data();
  const OcpParams& params = g.params;
  Ocp ocp(demo08_models(params), params);
  const auto n = static_cast<std::size_t>(params.n_controls);
  REQUIRE(ocp.set_reference_weighted_trajectory(pointers(g.reference)) ==
          Status::kOk);
  const bool solved =
      ocp.solve(g.x0, repeat(g.warm_start_x, n + 1), repeat(g.warm_start_u, n));
  const auto& r = ocp.results();
  CHECK(solved == g.solution.problem_solved);
  CHECK(ocp.debug_data().nb_iter == g.solution.iterations);
  CHECK(ocp.debug_data().nb_qp_iter == g.solution.qp_iterations);
  const double d_xs = max_abs(r.states, g.solution.xs);
  const double d_us = max_abs(r.feed_forward_terms, g.solution.us);
  const double d_k0 = max_abs(r.riccati_gains.at(0), g.solution.K0);
  const double d_kkt = std::abs(ocp.debug_data().kkt_norm - g.solution.kkt);

  const std::vector<double> values =
      collision_values(ocp, r.states, r.feed_forward_terms);
  REQUIRE(values.size() == g.collision_residuals.size());
  double d_collision = 0.0;
  for (std::size_t i = 0; i < values.size(); ++i) {
    d_collision =
        std::max(d_collision, std::abs(values[i] - g.collision_residuals[i]));
  }
  MESSAGE("ocp_collision_avoidance.toml max |C++ - Python|: xs "
          << d_xs << ", us " << d_us << ", K0 " << d_k0 << ", kkt " << d_kkt
          << ", collision residuals " << d_collision);
  CHECK(d_xs <= kTol);
  CHECK(d_us <= kTol);
  CHECK(d_k0 <= kTol);
  CHECK(d_kkt <= kTol);
  CHECK(d_collision <= kTol);
}

// ---- RT ---------------------------------------------------------------------

TEST_CASE("RtOcp.set_reference_weighted_trajectory: demo 08 collision OCP") {
  const CollisionAvoidanceData& g = collision_avoidance_data();
  const OcpParams params = make_params(kN, 5);
  Ocp ocp(demo08_models(params), params);
  auto points = g.reference;
  points.resize(static_cast<std::size_t>(kN) + 1, g.reference.front());
  auto moved = points;
  for (auto& p : moved) p.ee_inputs[0].pose.translation().y() += 0.05;
  const auto ptrs = pointers(points);
  const auto moved_ptrs = pointers(moved);
  REQUIRE(ocp.set_reference_weighted_trajectory(ptrs) == Status::kOk);
  const auto n = static_cast<std::size_t>(kN);
  ocp.solve_without_limits(g.x0, repeat(g.x0, n + 1),
                           repeat(g.warm_start_u, n));

  Status status = Status::kOk;
  CHECK_RT_SAFE(status = ocp.set_reference_weighted_trajectory(moved_ptrs));
  CHECK(status == Status::kOk);
  CHECK_RT_SAFE(status = ocp.set_reference_weighted_trajectory(ptrs));
  CHECK(status == Status::kOk);
}

TEST_CASE("RtOcp.set_geometry_placement: demo 08 collision OCP") {
  const OcpParams params = make_params(kN, 5);
  Ocp ocp(demo08_models(params), params);
  const auto index = ocp.geometry_index(kObstacle, pinocchio::COLLISION);
  pinocchio::SE3 placement = pinocchio::SE3::Identity();
  placement.translation() << 0.7, 0.0, 0.3;
  CHECK_RT_SAFE(
      ocp.set_geometry_placement(index, placement, pinocchio::COLLISION));
}

// R3: third-party allocation (rt_safety.md, Known violations): the crocoddyl
// and mim_solvers sites of test_ocp.cpp, plus coal's distance computations
// in colmpc's free forward dynamics (pinocchio::computeDistances).
TEST_CASE("RtOcp.solve: demo 08 collision OCP" * doctest::may_fail()) {
  const CollisionAvoidanceData& g = collision_avoidance_data();
  const OcpParams params = make_params(kN, 5);
  Ocp ocp(demo08_models(params), params);
  auto points = g.reference;
  points.resize(static_cast<std::size_t>(kN) + 1, g.reference.front());
  REQUIRE(ocp.set_reference_weighted_trajectory(pointers(points)) ==
          Status::kOk);
  const auto n = static_cast<std::size_t>(kN);
  const auto xs = repeat(g.x0, n + 1);
  const auto us = repeat(g.warm_start_u, n);
  ocp.solve_without_limits(g.x0, xs, us);
  ocp.solve(g.x0, xs, us);
  CHECK_RT_SAFE_KNOWN_VIOLATION(
      for (int tick = 0; tick < 5; ++tick) { ocp.solve(g.x0, xs, us); });
}

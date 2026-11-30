// P6: an OCP file with colmpc types through load_ocp_file,
// build_models_from_toml and Ocp: the shared geometry model and its collision
// pair, a solve, the kCollisionWeight updater on a colmpc cost, and the
// collision half of test_ocp_croco_generic.py's
// test_update_requires_weighted_activation (the other half is in
// test_toml_parity.cpp).
//
// The cost and constraint use colmpc_distance_collision under free_fwd
// between the hand and the obstacle of the collision panda
// (panda_with_obstacle()). colmpc_distance_collision2, colmpc_free_fwd and
// demo 08's collision_avoidance.toml need colmpc headers that colmpc 0.4.0
// does not install (P6 report).

#include <doctest/doctest.h>
#include <unistd.h>

#include <cmath>
#include <colmpc/residual-distance-collision.hpp>
#include <crocoddyl-toml/errors.hpp>
#include <crocoddyl/core/constraints/constraint-manager.hpp>
#include <crocoddyl/core/constraints/residual.hpp>
#include <crocoddyl/core/costs/cost-sum.hpp>
#include <crocoddyl/core/integrator/euler.hpp>
#include <crocoddyl/core/optctrl/shooting.hpp>
#include <crocoddyl/multibody/actions/free-fwddyn.hpp>
#include <filesystem>
#include <fstream>
#include <memory>
#include <pinocchio/algorithm/geometry.hpp>
#include <pinocchio/multibody/geometry.hpp>
#include <string>
#include <vector>

#include "agimus_controller/ocp.hpp"
#include "agimus_controller/ocp_builders.hpp"
#include "agimus_controller/ocp_definition.hpp"
#include "check_throws.hpp"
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
using crocoddyl_toml::ParseError;
using namespace agimus_controller::test;  // fixtures

namespace {

constexpr const char* kHand = "panda_hand_capsule_0";
constexpr const char* kObstacle = "obstacle1_capsule_0";

OcpFile load_text(const std::string& text) {
  static int counter = 0;
  const auto path = std::filesystem::temp_directory_path() /
                    ("agimus_p6_" + std::to_string(getpid()) + "_" +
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

// A node template: state and (running only) control_grav regularisation, a
// collision cost with colmpc_exp and a collision constraint on the same pair.
std::string model(const std::string& name, bool running) {
  const std::string m = "[models." + name + "]";
  const std::string costs = "[models." + name + ".costs.";
  const std::string residual =
      std::string(R"(residual = {type = "colmpc_distance_collision", )") +
      "geometry_1 = \"" + kHand + "\", geometry_2 = \"" + kObstacle + "\"}\n";
  std::string text = m + R"(
dynamics = {type = "free_fwd"}
integrator = {type = "euler"}
actuation = {type = "full"}

)" + costs + R"(state_reg]
residual = {type = "state"}
activation = {type = "weighted_quad", weights = 1.0}

)" + costs + "collision]\n" +
                     residual +
                     R"(activation = {type = "colmpc_exp", alpha = 0.1}

[models.)" + name + ".constraints.min_distance]\n" +
                     residual + "lower = 0.01\n\n";
  if (running) {
    text += costs + R"(control_reg]
residual = {type = "control_grav"}
activation = {type = "weighted_quad", weights = 1.0}

)";
  }
  return text;
}

// The collision OCP, with `running_lists` as the [agimus.running] table.
std::string collision_ocp(const std::string& running_lists) {
  return R"(format = 1

[agimus]
running_model = "running"
terminal_model = "terminal"

[agimus.running]
)" + running_lists +
         R"(
[agimus.terminal]
update = ["state_reg"]
collision_weight_from_trajectory = ["collision"]

)" + model("running", true) +
         model("terminal", false);
}

const char* const kRunningLists = R"(update = ["state_reg", "control_reg"]
collision_weight_from_trajectory = ["collision"]
publish_residuals = ["collision"]
)";

const crocoddyl::DifferentialActionModelFreeFwdDynamics& differential(
    const crocoddyl::ActionModelAbstract& node) {
  return dynamic_cast<const crocoddyl::DifferentialActionModelFreeFwdDynamics&>(
      *dynamic_cast<const crocoddyl::IntegratedActionModelEuler&>(node)
           .get_differential());
}

const colmpc::ResidualDistanceCollision& collision_cost_residual(
    const crocoddyl::ActionModelAbstract& node) {
  return dynamic_cast<const colmpc::ResidualDistanceCollision&>(
      *differential(node)
           .get_costs()
           ->get_costs()
           .at("collision")
           ->cost->get_residual());
}

const colmpc::ResidualDistanceCollision& collision_constraint_residual(
    const crocoddyl::ActionModelAbstract& node) {
  return dynamic_cast<const colmpc::ResidualDistanceCollision&>(
      *differential(node)
           .get_constraints()
           ->get_constraints()
           .at("min_distance")
           ->constraint->get_residual());
}

crocoddyl::CostItem& collision_item(
    const crocoddyl::ActionModelAbstract& node) {
  return *differential(node).get_costs()->get_costs().at("collision");
}

std::vector<Eigen::VectorXd> repeat(const Eigen::VectorXd& v, std::size_t n) {
  return std::vector<Eigen::VectorXd>(n, v);
}

std::vector<WeightedTrajectoryPoint> points_with_collision_weight(
    const pinocchio::Model& model, double w) {
  auto points = make_points(model, kN, Frames::kFixed);
  for (auto& p : points) p.w_collision_avoidance = w;
  return points;
}

// The distance between the two capsules at configuration q, from pinocchio
// and coal directly.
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

}  // namespace

TEST_CASE("build_models_from_toml: colmpc collision OCP") {
  const OcpParams params = make_params(kN, 5);
  const OcpModels models = build_models_from_toml(
      load_text(collision_ocp(kRunningLists)), panda_with_obstacle(), params);

  // One geometry model, a copy of the robot's, with the pair added once for
  // every node, cost and constraint.
  REQUIRE(models.geometry != nullptr);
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
    for (const auto* residual : {&collision_cost_residual(*node),
                                 &collision_constraint_residual(*node)}) {
      CHECK(&residual->get_geometry() == models.geometry.get());
      CHECK(residual->get_pair_id() == pairs);
    }
  }

  // Debug: the collision cost is published; it has no reference (nor has
  // control_grav).
  CHECK(models.reference_costs == std::vector<std::string>{"state_reg"});
  CHECK(models.residual_costs == std::vector<std::string>{"collision"});
}

TEST_CASE("Ocp: solves the colmpc collision OCP") {
  const OcpParams params = make_params(kN, 5);
  const OcpModels models = build_models_from_toml(
      load_text(collision_ocp(kRunningLists)), panda_with_obstacle(), params);
  const auto geometry = models.geometry;
  Ocp ocp(models, params);
  const pinocchio::Model& model = panda_with_obstacle().robot_model();
  const auto points = points_with_collision_weight(model, 1.0);
  REQUIRE(ocp.set_reference_weighted_trajectory(pointers(points)) ==
          Status::kOk);

  // The hand starts 2.8 cm from the obstacle; the collision cost pushes it
  // away while the state cost pulls it to q = 0.
  Eigen::VectorXd x0 = Eigen::VectorXd::Zero(model.nq + model.nv);
  x0.head(model.nq) << 0.0, 0.3, 0.0, -1.5, 0.0, 1.8, 0.8;
  REQUIRE(distance(*geometry, x0.head(model.nq)) ==
          doctest::Approx(0.028).epsilon(0.01));
  auto xs = repeat(x0, kN + 1);
  auto us = repeat(Eigen::VectorXd::Zero(model.nv), kN);
  for (int tick = 0; tick < 3; ++tick) {
    ocp.solve(x0, xs, us);
    xs = ocp.results().states;
    us = ocp.results().feed_forward_terms;
    for (const auto& x : xs) REQUIRE(x.allFinite());
    for (const auto& u : us) REQUIRE(u.allFinite());
    // The constraint holds along the solution (CSQP's tolerance).
    for (const auto& x : xs) {
      CHECK(distance(*geometry, x.head(model.nq)) >= 0.01 - 1e-4);
    }
  }

  // The published residual is the coal distance at each node's state.
  const auto& residuals = ocp.debug_data().residuals;
  REQUIRE(residuals.size() == 1);
  CHECK(residuals[0].name == "collision");
  REQUIRE(residuals[0].data.rows() == kN);
  REQUIRE(residuals[0].data.cols() == 1);
  for (int i = 0; i < kN; ++i) {
    CHECK(residuals[0].data(i, 0) ==
          doctest::Approx(distance(*geometry, xs[i].head(model.nq)))
              .epsilon(1e-9));
  }

  // Ocp::set_geometry_placement moves the object the residuals use.
  const auto index = ocp.geometry_index(kObstacle, pinocchio::COLLISION);
  pinocchio::SE3 moved = geometry->geometryObjects[index].placement;
  moved.translation().z() += 0.05;
  const double before = node_residual(ocp, 0, "collision")[0];
  ocp.set_geometry_placement(index, moved, pinocchio::COLLISION);
  ocp.problem()->calc(xs, us);
  const double after = node_residual(ocp, 0, "collision")[0];
  CHECK(after != doctest::Approx(before));
  CHECK(
      after ==
      doctest::Approx(distance(*geometry, xs[0].head(model.nq))).epsilon(1e-9));
}

TEST_CASE("Ocp: kCollisionWeight on a colmpc cost") {
  // With the running collision cost published, B10 never switches it off
  // there (never_switch_off); unpublished, a zero weight switches it off.
  for (const bool published : {true, false}) {
    CAPTURE(published);
    const std::string lists =
        published ? kRunningLists : R"(update = ["state_reg", "control_reg"]
collision_weight_from_trajectory = ["collision"]
)";
    const OcpParams params = make_params(kN, 5);
    Ocp ocp(build_models_from_toml(load_text(collision_ocp(lists)),
                                   panda_with_obstacle(), params),
            params);
    const pinocchio::Model& model = panda_with_obstacle().robot_model();
    const auto& running = ocp.problem()->get_runningModels();
    const auto& terminal = ocp.problem()->get_terminalModel();
    for (const double w : {3.5, 0.0, 2.0}) {
      CAPTURE(w);
      const auto points = points_with_collision_weight(model, w);
      REQUIRE(ocp.set_reference_weighted_trajectory(pointers(points)) ==
              Status::kOk);
      for (const auto& node : running) {
        const crocoddyl::CostItem& item = collision_item(*node);
        CHECK(item.weight == w);
        CHECK(item.active == (w != 0.0 || published));
      }
      const crocoddyl::CostItem& item = collision_item(*terminal);
      CHECK(item.weight == w);
      CHECK(item.active == (w != 0.0));  // B10
    }
  }
}

// test_update_requires_weighted_activation, collision half: a collision cost
// updated from the trajectory keeps its colmpc activation (only its scalar
// weight follows the trajectory); listed in `update`, it is rejected.
TEST_CASE("OCPCrocoGeneric port: collision costs need no weighted activation") {
  const OcpFile file = load_text(collision_ocp(kRunningLists));
  CHECK(file.definition.running.collision_weight_from_trajectory ==
        std::vector<std::string>{"collision"});
  CHECK(file.document.models.at("running")
            .costs.at("collision")
            .activation.type == "colmpc_exp");
  CHECK_THROWS_CONTAINING(
      load_text(collision_ocp(R"(update = ["state_reg", "collision"]
)")),
      ParseError,
      "cost \"collision\" has residual type \"colmpc_distance_collision\", "
      "which has no update rule");
}

// ---- RT ---------------------------------------------------------------------

TEST_CASE("RtOcp.set_reference_weighted_trajectory: colmpc collision weight") {
  const OcpParams params = make_params(kN, 5);
  Ocp ocp(build_models_from_toml(load_text(collision_ocp(kRunningLists)),
                                 panda_with_obstacle(), params),
          params);
  const pinocchio::Model& model = panda_with_obstacle().robot_model();
  const auto on = points_with_collision_weight(model, 1.5);
  const auto off = points_with_collision_weight(model, 0.0);
  const auto on_ptrs = pointers(on);
  const auto off_ptrs = pointers(off);
  const Eigen::VectorXd x0 = Eigen::VectorXd::Zero(model.nq + model.nv);
  REQUIRE(ocp.set_reference_weighted_trajectory(on_ptrs) == Status::kOk);
  ocp.solve_without_limits(x0, repeat(x0, kN + 1),
                           repeat(Eigen::VectorXd::Zero(model.nv), kN));

  Status status = Status::kOk;
  CHECK_RT_SAFE(status = ocp.set_reference_weighted_trajectory(on_ptrs));
  CHECK(status == Status::kOk);
  CHECK_RT_SAFE(status = ocp.set_reference_weighted_trajectory(off_ptrs));
  CHECK(status == Status::kOk);  // zero weight: switched off (B10)
  CHECK_RT_SAFE(status = ocp.set_reference_weighted_trajectory(on_ptrs));
  CHECK(status == Status::kOk);  // and on again
  CHECK(collision_item(*ocp.problem()->get_terminalModel()).weight == 1.5);
}

// R3: third-party allocation (rt_safety.md, Known violations): the crocoddyl
// and mim_solvers sites of test_ocp.cpp, plus colmpc's
// ResidualDistanceCollision::calcDiff (an aliased product of dynamic
// matrices, `J1 = f1Mp1.toActionMatrixInverse() * J1`).
TEST_CASE("RtOcp.solve: colmpc collision OCP" * doctest::may_fail()) {
  const OcpParams params = make_params(kN, 5);
  Ocp ocp(build_models_from_toml(load_text(collision_ocp(kRunningLists)),
                                 panda_with_obstacle(), params),
          params);
  const pinocchio::Model& model = panda_with_obstacle().robot_model();
  const auto points = points_with_collision_weight(model, 1.0);
  REQUIRE(ocp.set_reference_weighted_trajectory(pointers(points)) ==
          Status::kOk);
  const Eigen::VectorXd x0 = Eigen::VectorXd::Zero(model.nq + model.nv);
  const auto xs = repeat(x0, kN + 1);
  const auto us = repeat(Eigen::VectorXd::Zero(model.nv), kN);
  ocp.solve_without_limits(x0, xs, us);
  ocp.solve(x0, xs, us);
  CHECK_RT_SAFE_KNOWN_VIOLATION(
      for (int tick = 0; tick < 5; ++tick) { ocp.solve(x0, xs, us); });
}

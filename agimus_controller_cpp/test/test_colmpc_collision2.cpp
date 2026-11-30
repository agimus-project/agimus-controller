// T6.2: the colmpc dynamics colmpc_free_fwd and residual
// colmpc_distance_collision2 of OCP files (doc/ocp_files.md, "Types
// registered by agimus_controller_cpp"). Loaded from TOML and built by
// crocoddyl-toml over colmpc's state, they give the same calc/calcDiff as the
// same model built by hand with colmpc (crocoddyl_toml.md, Unit tests); the
// residual registers its pair once in the state's geometry model, and their
// errors name the key.

#include <doctest/doctest.h>

#include <cmath>
#include <colmpc/free-fwddyn.hpp>
#include <colmpc/multibody.hpp>
#include <colmpc/quadratic-exp.hpp>
#include <colmpc/residual-distance-collision-2.hpp>
#include <crocoddyl-toml/errors.hpp>
#include <crocoddyl/core/constraints/constraint-manager.hpp>
#include <crocoddyl/core/constraints/residual.hpp>
#include <crocoddyl/core/costs/cost-sum.hpp>
#include <crocoddyl/core/costs/residual.hpp>
#include <crocoddyl/core/integrator/euler.hpp>
#include <crocoddyl/multibody/residuals/state.hpp>
#include <memory>
#include <pinocchio/multibody/geometry.hpp>
#include <string>

#include "check_throws.hpp"
#include "colmpc_fixtures.hpp"

using crocoddyl_toml::BuildContext;
using crocoddyl_toml::BuildError;
using crocoddyl_toml::Document;
using crocoddyl_toml::ParseError;
using namespace colmpc_test;  // fixtures

namespace {

const colmpc::DifferentialActionModelFreeFwdDynamics* colmpc_dynamics(
    const crocoddyl::ActionModelAbstract& node) {
  return dynamic_cast<const colmpc::DifferentialActionModelFreeFwdDynamics*>(
      dynamic_cast<const crocoddyl::IntegratedActionModelEuler&>(node)
          .get_differential()
          .get());
}

std::shared_ptr<crocoddyl::CostModelSum> state_cost(
    const std::shared_ptr<crocoddyl::StateMultibody>& state) {
  auto costs = std::make_shared<crocoddyl::CostModelSum>(state);
  costs->addCost("s",
                 std::make_shared<crocoddyl::CostModelResidual>(
                     state, std::make_shared<crocoddyl::ResidualModelState>(
                                state, state->get_nv())),
                 1.5);
  return costs;
}

}  // namespace

TEST_CASE(
    "colmpc_free_fwd: as colmpc's free forward dynamics built by hand, "
    "without constraints") {
  const Document doc = load(R"(
[models.m.costs.s]
weight = 1.5
residual = {type = "state"}
)",
                            "colmpc_free_fwd");
  const auto geometry = panda_geometry();
  const auto state = colmpc_state(geometry);
  const auto node =
      crocoddyl_toml::build_model(doc, "m", {state, nullptr, geometry}, kDt);
  const auto* dynamics = colmpc_dynamics(*node);
  REQUIRE(dynamics != nullptr);
  CHECK(&dynamics->get_geometry() == geometry.get());
  // An empty constraint manager: colmpc's data needs one.
  REQUIRE(dynamics->get_constraints() != nullptr);
  CHECK(dynamics->get_constraints()->get_constraints().empty());

  const auto expected = hand_built_colmpc(state, state_cost(state));
  check_same(*node, *expected, *state);
}

TEST_CASE(
    "colmpc_distance_collision2: as colmpc::ResidualDistanceCollision2 built "
    "by hand, in a cost and a constraint") {
  const Document doc = load(R"(
[models.m.costs.c]
weight = 2.0
residual = )" + collision2_residual(kHand, kObstacle) +
                                R"(
activation = {type = "colmpc_exp", alpha = 0.1}

[models.m.costs.s]
weight = 1.5
residual = {type = "state"}

[models.m.constraints.k]
residual = )" + collision2_residual(kObstacle, kHand) +
                                R"(
lower = 0.01
)",
                            "colmpc_free_fwd");
  const auto geometry = panda_geometry();
  const auto state = colmpc_state(geometry);
  const std::size_t pairs = geometry->collisionPairs.size();
  // The context's geometry may be left out: the state holds it.
  const auto node =
      crocoddyl_toml::build_model(doc, "m", {state, nullptr, nullptr}, kDt);

  // One pair, added once (the constraint names it in the other order), in
  // the state's geometry model.
  REQUIRE(geometry->collisionPairs.size() == pairs + 1);
  const pinocchio::CollisionPair pair(geometry->getGeometryId(kHand),
                                      geometry->getGeometryId(kObstacle));
  CHECK(geometry->collisionPairs.back() == pair);
  const auto residual =
      std::dynamic_pointer_cast<colmpc::ResidualDistanceCollision2>(
          costs_of(*node).get_costs().at("c")->cost->get_residual());
  REQUIRE(residual != nullptr);
  CHECK(residual->get_pair_id() == pairs);
  CHECK(residual->get_nr() == 1);
  REQUIRE(colmpc_dynamics(*node) != nullptr);

  // Built by hand over the same state (the pair already exists).
  auto costs = state_cost(state);
  costs->addCost(
      "c",
      std::make_shared<crocoddyl::CostModelResidual>(
          state, std::make_shared<colmpc::ActivationModelExp>(1, 0.1),
          std::make_shared<colmpc::ResidualDistanceCollision2>(
              state, state->get_nv(), pairs)),
      2.0);
  auto constraints = std::make_shared<crocoddyl::ConstraintModelManager>(
      state, state->get_nv());
  constraints->addConstraint(
      "k", std::make_shared<crocoddyl::ConstraintModelResidual>(
               state,
               std::make_shared<colmpc::ResidualDistanceCollision2>(
                   state, state->get_nv(), pairs),
               Eigen::VectorXd::Constant(1, 0.01),
               Eigen::VectorXd::Constant(1, INFINITY)));
  const auto expected = hand_built_colmpc(state, costs, constraints);
  check_same(*node, *expected, *state);

  // The residual is the distance colmpc's dynamics computed (not 0: the
  // data's geometry is wired).
  auto data = node->createData();
  const Eigen::VectorXd x =
      Eigen::VectorXd::Zero(static_cast<Eigen::Index>(state->get_nx()));
  node->calc(data, x, Eigen::VectorXd::Zero(state->get_nv()));
  CHECK(data->g[0] > 0.01);

  // A second node reuses the pair.
  crocoddyl_toml::build_model(doc, "m", {state, nullptr, geometry}, kDt);
  CHECK(geometry->collisionPairs.size() == pairs + 1);
}

TEST_CASE("colmpc_free_fwd and colmpc_distance_collision2: errors") {
  const auto geometry = panda_geometry();
  const auto state = colmpc_state(geometry);
  const std::size_t pairs = geometry->collisionPairs.size();
  const auto cost = [](const std::string& g1, const std::string& g2) {
    return load(R"(
[models.m.costs.c]
residual = )" + collision2_residual(g1, g2) +
                    "\n",
                "colmpc_free_fwd");
  };
  const BuildContext context{state, nullptr, geometry};

  // crocoddyl's state: neither type can be built.
  const BuildContext crocoddyl_state{panda_state(), nullptr, geometry};
  CHECK_THROWS_CONTAINING(
      crocoddyl_toml::build_model(cost(kHand, kObstacle), "m", crocoddyl_state,
                                  kDt),
      BuildError,
      "models.m.costs.c.residual: needs colmpc's StateMultibody "
      "(BuildContext::state) and dynamics = {type = \"colmpc_free_fwd\"}");
  CHECK_THROWS_CONTAINING(
      crocoddyl_toml::build_model(load("", "colmpc_free_fwd"), "m",
                                  crocoddyl_state, kDt),
      BuildError,
      "models.m.dynamics: needs colmpc's StateMultibody "
      "(BuildContext::state)");
  CHECK(geometry->collisionPairs.size() == pairs);

  // A context geometry that is not the state's.
  const BuildContext other{state, nullptr, panda_geometry()};
  CHECK_THROWS_CONTAINING(
      crocoddyl_toml::build_model(cost(kHand, kObstacle), "m", other, kDt),
      BuildError,
      "models.m.costs.c.residual: BuildContext::geometry is not the collision "
      "model of colmpc's StateMultibody");
  CHECK_THROWS_CONTAINING(
      crocoddyl_toml::build_model(load("", "colmpc_free_fwd"), "m", other, kDt),
      BuildError,
      "models.m.dynamics: BuildContext::geometry is not the collision model "
      "of colmpc's StateMultibody");

  // Names, as colmpc_distance_collision.
  CHECK_THROWS_CONTAINING(
      crocoddyl_toml::build_model(cost("nope", kObstacle), "m", context, kDt),
      BuildError,
      "models.m.costs.c.residual.geometry_1: no object \"nope\" in the "
      "collision model");
  CHECK_THROWS_CONTAINING(
      crocoddyl_toml::build_model(cost(kHand, kHand), "m", context, kDt),
      BuildError,
      "models.m.costs.c.residual.geometry_2: the same object as geometry_1");
  CHECK(geometry->collisionPairs.size() == pairs);  // nothing added
  CHECK_THROWS_CONTAINING(load(R"(
[models.m.costs.c]
residual = {type = "colmpc_distance_collision2", geometry_1 = "a"}
)"),
                          ParseError, "geometry_2");
  CHECK_THROWS_CONTAINING(load("", "colmpc_free_fwd\", unknown = \"1"),
                          ParseError, "unknown");
}

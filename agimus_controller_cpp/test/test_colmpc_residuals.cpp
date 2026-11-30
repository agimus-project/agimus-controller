// T6.2: the colmpc residual colmpc_distance_collision of OCP files
// (doc/ocp_files.md, "Types registered by agimus_controller_cpp"). Loaded from
// TOML and built by crocoddyl-toml, in a cost and a constraint, it gives the
// same calc/calcDiff as the same model built by hand with colmpc
// (crocoddyl_toml.md, Unit tests), registers its collision pair once in the
// context's geometry model, and its errors name the key.

#include <doctest/doctest.h>

#include <cmath>
#include <colmpc/quadratic-exp.hpp>
#include <colmpc/residual-distance-collision.hpp>
#include <crocoddyl-toml/errors.hpp>
#include <crocoddyl/core/constraints/constraint-manager.hpp>
#include <crocoddyl/core/constraints/residual.hpp>
#include <crocoddyl/core/costs/cost-sum.hpp>
#include <crocoddyl/core/costs/residual.hpp>
#include <crocoddyl/multibody/states/multibody.hpp>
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

TEST_CASE(
    "colmpc_distance_collision: as colmpc::ResidualDistanceCollision built "
    "by hand, in a cost and a constraint") {
  const Document doc = load(R"(
[models.m.costs.c]
weight = 2.0
residual = )" + collision_residual(kHand, kObstacle) +
                            R"(
activation = {type = "colmpc_exp", alpha = 0.1}

[models.m.constraints.k]
residual = )" + collision_residual(kObstacle, kHand) +
                            R"(
lower = 0.01
)");
  const auto state = panda_state();
  const auto geometry = panda_geometry();
  const std::size_t pairs = geometry->collisionPairs.size();
  const auto node =
      crocoddyl_toml::build_model(doc, "m", {state, nullptr, geometry}, kDt);

  // One pair, added once (the constraint names it in the other order), in
  // the context's geometry model, which the residual shares.
  REQUIRE(geometry->collisionPairs.size() == pairs + 1);
  const pinocchio::CollisionPair pair(geometry->getGeometryId(kHand),
                                      geometry->getGeometryId(kObstacle));
  CHECK(geometry->collisionPairs.back() == pair);
  const auto residual =
      std::dynamic_pointer_cast<colmpc::ResidualDistanceCollision>(
          costs_of(*node).get_costs().at("c")->cost->get_residual());
  REQUIRE(residual != nullptr);
  CHECK(&residual->get_geometry() == geometry.get());
  CHECK(residual->get_pair_id() == pairs);
  CHECK(residual->get_nr() == 1);

  // Built by hand over the same geometry model (the pair already exists).
  auto costs = std::make_shared<crocoddyl::CostModelSum>(state);
  costs->addCost(
      "c",
      std::make_shared<crocoddyl::CostModelResidual>(
          state, std::make_shared<colmpc::ActivationModelExp>(1, 0.1),
          std::make_shared<colmpc::ResidualDistanceCollision>(
              state, state->get_nv(), geometry, pairs)),
      2.0);
  auto constraints = std::make_shared<crocoddyl::ConstraintModelManager>(
      state, state->get_nv());
  constraints->addConstraint(
      "k", std::make_shared<crocoddyl::ConstraintModelResidual>(
               state,
               std::make_shared<colmpc::ResidualDistanceCollision>(
                   state, state->get_nv(), geometry, pairs),
               Eigen::VectorXd::Constant(1, 0.01),
               Eigen::VectorXd::Constant(1, INFINITY)));
  const auto expected = hand_built(state, costs, constraints);
  check_same(*node, *expected, *state);

  // A second node reuses the pair.
  crocoddyl_toml::build_model(doc, "m", {state, nullptr, geometry}, kDt);
  CHECK(geometry->collisionPairs.size() == pairs + 1);
}

TEST_CASE("colmpc_distance_collision: errors") {
  const auto state = panda_state();
  const auto cost = [](const std::string& g1, const std::string& g2) {
    return load(R"(
[models.m.costs.c]
residual = )" + collision_residual(g1, g2) +
                "\n");
  };
  const auto geometry = panda_geometry();
  const std::size_t pairs = geometry->collisionPairs.size();
  const BuildContext context{state, nullptr, geometry};

  CHECK_THROWS_CONTAINING(
      crocoddyl_toml::build_model(cost("nope", kObstacle), "m", context, kDt),
      BuildError,
      "models.m.costs.c.residual.geometry_1: no object \"nope\" in the "
      "collision model");
  CHECK_THROWS_CONTAINING(
      crocoddyl_toml::build_model(cost(kHand, "nope"), "m", context, kDt),
      BuildError, "models.m.costs.c.residual.geometry_2: no object \"nope\"");
  CHECK_THROWS_CONTAINING(
      crocoddyl_toml::build_model(cost(kHand, kHand), "m", context, kDt),
      BuildError,
      "models.m.costs.c.residual.geometry_2: the same object as geometry_1");
  CHECK(geometry->collisionPairs.size() == pairs);  // nothing added
  CHECK_THROWS_CONTAINING(
      crocoddyl_toml::build_model(cost(kHand, kObstacle), "m",
                                  {state, nullptr, nullptr}, kDt),
      BuildError,
      "models.m.costs.c.residual: needs a collision model "
      "(BuildContext::geometry)");
  CHECK_THROWS_CONTAINING(load(R"(
[models.m.costs.c]
residual = {type = "colmpc_distance_collision", geometry_1 = "a"}
)"),
                          ParseError, "geometry_2");
}

// T6.1: the colmpc activations of OCP files (doc/ocp_files.md, "Types
// registered by agimus_controller_cpp"). Each, loaded from TOML and built by
// crocoddyl-toml, gives the same calc/calcDiff as the same model built by hand
// with colmpc (crocoddyl_toml.md, Unit tests); alpha follows the schema.

#include <doctest/doctest.h>

#include <colmpc/quadratic-exp.hpp>
#include <crocoddyl-toml/errors.hpp>
#include <crocoddyl/core/costs/cost-sum.hpp>
#include <crocoddyl/core/costs/residual.hpp>
#include <crocoddyl/core/residuals/control.hpp>
#include <crocoddyl/multibody/states/multibody.hpp>
#include <memory>
#include <string>

#include "check_throws.hpp"
#include "colmpc_fixtures.hpp"

using crocoddyl_toml::Document;
using crocoddyl_toml::ParseError;
using namespace colmpc_test;  // fixtures

namespace {

// A control cost (nr = nu = 7), weight 2, with `activation`.
std::shared_ptr<crocoddyl::CostModelSum> control_cost(
    const std::shared_ptr<crocoddyl::StateMultibody>& state,
    std::shared_ptr<crocoddyl::ActivationModelAbstract> activation) {
  auto costs = std::make_shared<crocoddyl::CostModelSum>(state);
  costs->addCost("c",
                 std::make_shared<crocoddyl::CostModelResidual>(
                     state, std::move(activation),
                     std::make_shared<crocoddyl::ResidualModelControl>(
                         state, state->get_nv())),
                 2.0);
  return costs;
}

}  // namespace

TEST_CASE("colmpc_exp: as colmpc::ActivationModelExp built by hand") {
  const Document doc = load(R"(
[models.m.costs.c]
weight = 2.0
residual = {type = "control"}
activation = {type = "colmpc_exp", alpha = 0.5}
)");
  const auto state = panda_state();
  const auto node =
      crocoddyl_toml::build_model(doc, "m", {state, nullptr, nullptr}, kDt);
  const auto activation = std::dynamic_pointer_cast<colmpc::ActivationModelExp>(
      costs_of(*node).get_costs().at("c")->cost->get_activation());
  REQUIRE(activation != nullptr);
  CHECK(activation->get_alpha() == 0.5);
  const auto expected = hand_built(
      state, control_cost(
                 state, std::make_shared<colmpc::ActivationModelExp>(7, 0.5)));
  check_same(*node, *expected, *state);
}

TEST_CASE("colmpc_quad_exp: as colmpc::ActivationModelQuadExp built by hand") {
  const Document doc = load(R"(
[models.m.costs.c]
weight = 2.0
residual = {type = "control"}
activation = {type = "colmpc_quad_exp", alpha = 0.3}
)");
  const auto state = panda_state();
  const auto node =
      crocoddyl_toml::build_model(doc, "m", {state, nullptr, nullptr}, kDt);
  const auto activation =
      std::dynamic_pointer_cast<colmpc::ActivationModelQuadExp>(
          costs_of(*node).get_costs().at("c")->cost->get_activation());
  REQUIRE(activation != nullptr);
  CHECK(activation->get_alpha() == 0.3);
  const auto expected = hand_built(
      state,
      control_cost(state,
                   std::make_shared<colmpc::ActivationModelQuadExp>(7, 0.3)));
  check_same(*node, *expected, *state);
}

TEST_CASE("colmpc activations: alpha") {
  const auto state = panda_state();
  for (const char* type : {"colmpc_exp", "colmpc_quad_exp"}) {
    CAPTURE(type);
    const std::string cost = R"(
[models.m.costs.c]
residual = {type = "control"}
activation = {type = ")" + std::string(type);
    SUBCASE("default 1.0") {
      const auto node = crocoddyl_toml::build_model(
          load(cost + R"("})"), "m", {state, nullptr, nullptr}, kDt);
      const auto& activation =
          costs_of(*node).get_costs().at("c")->cost->get_activation();
      const double alpha =
          std::string(type) == "colmpc_exp"
              ? std::dynamic_pointer_cast<colmpc::ActivationModelExp>(
                    activation)
                    ->get_alpha()
              : std::dynamic_pointer_cast<colmpc::ActivationModelQuadExp>(
                    activation)
                    ->get_alpha();
      CHECK(alpha == 1.0);
    }
    SUBCASE("strictly positive") {
      CHECK_THROWS_CONTAINING(load(cost + R"(", alpha = 0.0})"), ParseError,
                              "models.m.costs.c.activation.alpha");
    }
    SUBCASE("no other key") {
      CHECK_THROWS_CONTAINING(load(cost + R"(", exponent = 2})"), ParseError,
                              "models.m.costs.c.activation.exponent");
    }
  }
}

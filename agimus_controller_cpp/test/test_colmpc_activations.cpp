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

using crocoddyl_toml::ParseError;
using namespace colmpc_test;  // fixtures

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

template <class Activation>
double alpha_of(const crocoddyl::ActionModelAbstract& node) {
  const auto activation = std::dynamic_pointer_cast<Activation>(
      costs_of(node).get_costs().at("c")->cost->get_activation());
  REQUIRE(activation != nullptr);
  return activation->get_alpha();
}

// Cost "c" with activation `type` and `alpha`, against the same cost built by
// hand with `Activation`.
template <class Activation>
void check_activation(const std::string& type, double alpha) {
  const auto state = panda_state();
  const auto node = crocoddyl_toml::build_model(
      load("[models.m.costs.c]\nweight = 2.0\nresidual = {type = "
           "\"control\"}\nactivation = {type = \"" +
           type + "\", alpha = " + std::to_string(alpha) + "}\n"),
      "m", {state, nullptr, nullptr}, kDt);
  CHECK(alpha_of<Activation>(*node) == alpha);
  check_same(
      *node,
      *hand_built(state,
                  control_cost(state, std::make_shared<Activation>(7, alpha))),
      *state);
}

TEST_CASE("colmpc_exp: as colmpc::ActivationModelExp built by hand") {
  check_activation<colmpc::ActivationModelExp>("colmpc_exp", 0.5);
}

TEST_CASE("colmpc_quad_exp: as colmpc::ActivationModelQuadExp built by hand") {
  check_activation<colmpc::ActivationModelQuadExp>("colmpc_quad_exp", 0.3);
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
      CHECK((std::string(type) == "colmpc_exp"
                 ? alpha_of<colmpc::ActivationModelExp>(*node)
                 : alpha_of<colmpc::ActivationModelQuadExp>(*node)) == 1.0);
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

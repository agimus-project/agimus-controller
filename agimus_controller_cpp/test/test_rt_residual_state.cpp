// RtResidualModelState (rt_residual_state.hpp): crocoddyl's state residual
// cost derivatives, without allocating. ActivationModelQuad, not WeightedQuad:
// the latter's layout depends on NDEBUG (rt_safety.md).

#include <crocoddyl/core/activations/quadratic.hpp>
#include <crocoddyl/core/costs/residual.hpp>
#include <crocoddyl/core/data-collector-base.hpp>
#include <pinocchio/multibody/sample-models.hpp>

#include "agimus_controller/rt_residual_state.hpp"
#include "rt_guard.hpp"

namespace agimus_controller {

struct StateCostPair {
  std::shared_ptr<crocoddyl::StateMultibody> state;
  crocoddyl::DataCollectorAbstract collector;
  std::shared_ptr<crocoddyl::CostModelResidual> crocoddyl_cost, rt_cost;
  std::shared_ptr<crocoddyl::CostDataAbstract> crocoddyl_data, rt_data;
  Eigen::VectorXd x, u;

  explicit StateCostPair(bool free_flyer) {
    auto model = std::make_shared<pinocchio::Model>();
    pinocchio::buildModels::humanoidRandom(*model, free_flyer);
    state = std::make_shared<crocoddyl::StateMultibody>(model);
    std::srand(3);
    const Eigen::VectorXd xref = state->rand();
    const auto nu = static_cast<std::size_t>(model->nv);
    auto activation =
        std::make_shared<crocoddyl::ActivationModelQuad>(state->get_ndx());
    crocoddyl_cost = std::make_shared<crocoddyl::CostModelResidual>(
        state, activation,
        std::make_shared<crocoddyl::ResidualModelState>(state, xref, nu));
    rt_cost = std::make_shared<crocoddyl::CostModelResidual>(
        state, activation,
        std::make_shared<RtResidualModelState>(state, xref, nu));
    crocoddyl_data = crocoddyl_cost->createData(&collector);
    rt_data = rt_cost->createData(&collector);
    x = state->rand();
    u = Eigen::VectorXd::Zero(model->nv);
  }
};

TEST_CASE("RtResidualModelState: same cost derivatives as crocoddyl's") {
  for (const bool free_flyer : {false, true}) {
    CAPTURE(free_flyer);
    StateCostPair c(free_flyer);
    c.crocoddyl_cost->calc(c.crocoddyl_data, c.x, c.u);
    c.crocoddyl_cost->calcDiff(c.crocoddyl_data, c.x, c.u);
    c.rt_cost->calc(c.rt_data, c.x, c.u);
    c.rt_cost->calcDiff(c.rt_data, c.x, c.u);
    CHECK(c.rt_data->cost == c.crocoddyl_data->cost);
    CHECK(c.rt_data->Lx.isApprox(c.crocoddyl_data->Lx, 1e-14));
    CHECK(c.rt_data->Lxx.isApprox(c.crocoddyl_data->Lxx, 1e-14));
  }
}

TEST_CASE("RtRtResidualModelState.calcCostDiff: no allocation") {
  StateCostPair c(true);
  c.rt_cost->calc(c.rt_data, c.x, c.u);
  CHECK_RT_SAFE(c.rt_cost->calcDiff(c.rt_data, c.x, c.u));
}

TEST_CASE("use_rt_state_residuals: swaps state residuals, keeps the rest") {
  StateCostPair c(false);
  crocoddyl::CostModelSum costs(c.state, c.state->get_nv());
  costs.addCost("state", c.crocoddyl_cost, 2.5, false);
  const auto other = std::make_shared<crocoddyl::CostModelResidual>(
      c.state, std::make_shared<RtResidualModelState>(c.state, c.state->zero(),
                                                      c.state->get_nv()));
  costs.addCost("other", other, 1.0);
  use_rt_state_residuals(costs);
  const auto& state = *costs.get_costs().at("state");
  CHECK(dynamic_cast<const RtResidualModelState*>(
            state.cost->get_residual().get()) != nullptr);
  CHECK(state.weight == 2.5);
  CHECK_FALSE(state.active);
  CHECK(state.cost->get_activation() == c.crocoddyl_cost->get_activation());
  CHECK(static_cast<const crocoddyl::ResidualModelState&>(
            *state.cost->get_residual())
            .get_reference() ==
        static_cast<const crocoddyl::ResidualModelState&>(
            *c.crocoddyl_cost->get_residual())
            .get_reference());
  CHECK(costs.get_costs().at("other")->cost == other);  // not a plain one
}

}  // namespace agimus_controller

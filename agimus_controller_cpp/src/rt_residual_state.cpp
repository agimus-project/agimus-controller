#include "agimus_controller/rt_residual_state.hpp"

#include <crocoddyl/core/costs/residual.hpp>
#include <string>
#include <typeinfo>
#include <vector>

namespace agimus_controller {

RtResidualModelState::RtResidualModelState(
    std::shared_ptr<crocoddyl::StateMultibody> state,
    const Eigen::VectorXd& xref, std::size_t nu)
    : crocoddyl::ResidualModelState(state, xref, nu),
      model_(state->get_pinocchio()) {}

// crocoddyl 3.2's loop with #1553's change: Arr * Rx goes to rdata->Arr_Rx.
void RtResidualModelState::calcCostDiff(
    const std::shared_ptr<crocoddyl::CostDataAbstract>& cdata,
    const std::shared_ptr<crocoddyl::ResidualDataAbstract>& rdata,
    const std::shared_ptr<crocoddyl::ActivationDataAbstract>& adata, bool) {
  const auto nv = static_cast<Eigen::Index>(state_->get_nv());
  for (pinocchio::JointIndex i = 1;
       i < static_cast<pinocchio::JointIndex>(model_->njoints); ++i) {
    const Eigen::Index idx = model_->idx_vs[i];
    const Eigen::Index nvi = model_->nvs[i];
    const auto rx = rdata->Rx.block(idx, idx, nvi, nvi);
    auto arr_rx = rdata->Arr_Rx.block(idx, idx, nvi, nvi);
    cdata->Lx.segment(idx, nvi).noalias() =
        rx.transpose() * adata->Ar.segment(idx, nvi);
    arr_rx.noalias() =
        adata->Arr.diagonal().segment(idx, nvi).asDiagonal() * rx;
    cdata->Lxx.block(idx, idx, nvi, nvi).noalias() = rx.transpose() * arr_rx;
  }
  cdata->Lx.tail(nv) = adata->Ar.tail(nv);
  cdata->Lxx.diagonal().tail(nv) = adata->Arr.diagonal().tail(nv);
}

void use_rt_state_residuals(crocoddyl::CostModelSum& costs) {
  std::vector<std::string> names;
  for (const auto& [name, item] : costs.get_costs()) {
    const auto& residual = item->cost->get_residual();
    if (residual != nullptr &&
        typeid(*residual) == typeid(crocoddyl::ResidualModelState) &&
        std::dynamic_pointer_cast<crocoddyl::StateMultibody>(
            residual->get_state()) != nullptr) {
      names.push_back(name);
    }
  }
  for (const std::string& name : names) {
    const auto item = costs.get_costs().at(name);
    const auto& old = static_cast<const crocoddyl::ResidualModelState&>(
        *item->cost->get_residual());
    auto residual = std::make_shared<RtResidualModelState>(
        std::static_pointer_cast<crocoddyl::StateMultibody>(old.get_state()),
        old.get_reference(), old.get_nu());
    costs.removeCost(name);
    costs.addCost(
        name,
        std::make_shared<crocoddyl::CostModelResidual>(
            item->cost->get_state(), item->cost->get_activation(), residual),
        item->weight, item->active);
  }
}

}  // namespace agimus_controller

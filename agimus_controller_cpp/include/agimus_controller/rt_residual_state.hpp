#pragma once

// shortcut: a copy of loco-3d/crocoddyl#1553's ResidualModelState::
// calcCostDiff, which makes no Eigen temporary per joint (rt_safety.md, known
// violations). Remove this file, and its use in ocp_builders.cpp, once a
// crocoddyl release has the fix.

#include <crocoddyl/core/costs/cost-sum.hpp>
#include <crocoddyl/multibody/residuals/state.hpp>

namespace agimus_controller {

/// crocoddyl::ResidualModelState with an allocation-free calcCostDiff.
class RtResidualModelState : public crocoddyl::ResidualModelState {
 public:
  RtResidualModelState(std::shared_ptr<crocoddyl::StateMultibody> state,
                       const Eigen::VectorXd& xref, std::size_t nu);

  /// @rt RtResidualModelState::calcCostDiff
  void calcCostDiff(
      const std::shared_ptr<crocoddyl::CostDataAbstract>& cdata,
      const std::shared_ptr<crocoddyl::ResidualDataAbstract>& rdata,
      const std::shared_ptr<crocoddyl::ActivationDataAbstract>& adata,
      bool update_u) override;

 private:
  std::shared_ptr<pinocchio::Model> model_;
};

/// Setup: replaces each cost of `costs` whose residual is exactly a
/// crocoddyl::ResidualModelState on a StateMultibody by the same cost
/// (activation, weight, status, reference) on an RtResidualModelState.
void use_rt_state_residuals(crocoddyl::CostModelSum& costs);

}  // namespace agimus_controller

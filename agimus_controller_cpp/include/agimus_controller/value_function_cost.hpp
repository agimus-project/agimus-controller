#pragma once

// A value function as a crocoddyl cost: the cascade's terminal cost
// (cascade.md). The outer MPC's cost-to-go at the inner horizon's end,
//   L(x) = 0.5 dx' H dx + g' dx,  dx = x ⊖ x̄,
// with x̄ the outer's predicted state, g = Vx and H = Vxx at that time.
// crocoddyl 3's activations have a diagonal Hessian, so this is a cost model
// of its own, on a state residual (r = dx, Rx = Jdiff).

#include <crocoddyl/core/cost-base.hpp>
#include <memory>

namespace agimus_controller {

class ValueFunctionCost : public crocoddyl::CostModelAbstract {
 public:
  /// Setup: x̄ = state's zero, g = 0, H = 0.
  ValueFunctionCost(std::shared_ptr<crocoddyl::StateAbstract> state,
                    std::size_t nu);

  void calc(const std::shared_ptr<crocoddyl::CostDataAbstract>& data,
            const Eigen::Ref<const Eigen::VectorXd>& x,
            const Eigen::Ref<const Eigen::VectorXd>& u) override;
  void calcDiff(const std::shared_ptr<crocoddyl::CostDataAbstract>& data,
                const Eigen::Ref<const Eigen::VectorXd>& x,
                const Eigen::Ref<const Eigen::VectorXd>& u) override;
  std::shared_ptr<crocoddyl::CostDataAbstract> createData(
      crocoddyl::DataCollectorAbstract* data) override;
  /// A copy (it shares the state residual). Double only: cloneAsFloat throws.
  std::shared_ptr<crocoddyl::CostModelBase> cloneAsDouble() const override;
  std::shared_ptr<crocoddyl::CostModelBase> cloneAsFloat() const override;

  /// Sets x̄ (size nx), g (size ndx) and H (ndx x ndx). False, and nothing
  /// changed, on a wrong size.
  /// @rt ValueFunctionCost::set
  bool set(const Eigen::VectorXd& reference,
           const Eigen::Ref<const Eigen::VectorXd>& gradient,
           const Eigen::Ref<const Eigen::MatrixXd>& hessian) noexcept;

  const Eigen::VectorXd& gradient() const { return gradient_; }
  const Eigen::MatrixXd& hessian() const { return hessian_; }

 private:
  Eigen::VectorXd gradient_;
  Eigen::MatrixXd hessian_;
};

}  // namespace agimus_controller

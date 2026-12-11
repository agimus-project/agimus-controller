#include "agimus_controller/value_function_cost.hpp"

#include <crocoddyl/core/activations/quadratic.hpp>
#include <crocoddyl/multibody/residuals/state.hpp>
#include <stdexcept>

namespace agimus_controller {

// The temporaries of calc and calcDiff.
struct ValueFunctionCostData : public crocoddyl::CostDataAbstract {
  ValueFunctionCostData(ValueFunctionCost* const model,
                        crocoddyl::DataCollectorAbstract* data)
      : crocoddyl::CostDataAbstract(model, data),
        hr(Eigen::VectorXd::Zero(model->get_state()->get_ndx())),
        hrx(Eigen::MatrixXd::Zero(model->get_state()->get_ndx(),
                                  model->get_state()->get_ndx())) {}
  Eigen::VectorXd hr;   // H r + g
  Eigen::MatrixXd hrx;  // H Rx
};

ValueFunctionCost::ValueFunctionCost(
    std::shared_ptr<crocoddyl::StateAbstract> state, std::size_t nu)
    : crocoddyl::CostModelAbstract(
          state,
          std::make_shared<crocoddyl::ActivationModelQuad>(state->get_ndx()),
          std::make_shared<crocoddyl::ResidualModelState>(state, nu)),
      gradient_(Eigen::VectorXd::Zero(state->get_ndx())),
      hessian_(Eigen::MatrixXd::Zero(state->get_ndx(), state->get_ndx())) {}

void ValueFunctionCost::calc(
    const std::shared_ptr<crocoddyl::CostDataAbstract>& data,
    const Eigen::Ref<const Eigen::VectorXd>& x,
    const Eigen::Ref<const Eigen::VectorXd>& u) {
  auto* d = static_cast<ValueFunctionCostData*>(data.get());
  residual_->calc(d->residual, x, u);
  const Eigen::VectorXd& r = d->residual->r;
  d->hr.noalias() = hessian_ * r;
  d->cost = 0.5 * r.dot(d->hr) + gradient_.dot(r);
  d->hr += gradient_;
}

void ValueFunctionCost::calcDiff(
    const std::shared_ptr<crocoddyl::CostDataAbstract>& data,
    const Eigen::Ref<const Eigen::VectorXd>& x,
    const Eigen::Ref<const Eigen::VectorXd>& u) {
  auto* d = static_cast<ValueFunctionCostData*>(data.get());
  residual_->calcDiff(d->residual, x, u);
  const Eigen::MatrixXd& rx = d->residual->Rx;
  d->Lx.noalias() = rx.transpose() * d->hr;  // hr from calc
  // lazyProduct: Eigen's blocked product allocates a workspace (64 x 64).
  d->hrx.noalias() = hessian_.lazyProduct(rx);
  d->Lxx.noalias() = rx.transpose().lazyProduct(d->hrx);
}

std::shared_ptr<crocoddyl::CostDataAbstract> ValueFunctionCost::createData(
    crocoddyl::DataCollectorAbstract* data) {
  return std::allocate_shared<ValueFunctionCostData>(
      Eigen::aligned_allocator<ValueFunctionCostData>(), this, data);
}

std::shared_ptr<crocoddyl::CostModelBase> ValueFunctionCost::cloneAsDouble()
    const {
  return std::make_shared<ValueFunctionCost>(*this);
}

std::shared_ptr<crocoddyl::CostModelBase> ValueFunctionCost::cloneAsFloat()
    const {
  throw std::logic_error("ValueFunctionCost: double only");
}

bool ValueFunctionCost::set(
    const Eigen::VectorXd& reference,
    const Eigen::Ref<const Eigen::VectorXd>& gradient,
    const Eigen::Ref<const Eigen::MatrixXd>& hessian) noexcept {
  const auto nx = static_cast<Eigen::Index>(state_->get_nx());
  const auto ndx = static_cast<Eigen::Index>(state_->get_ndx());
  if (reference.size() != nx || gradient.size() != ndx ||
      hessian.rows() != ndx || hessian.cols() != ndx) {
    return false;
  }
  static_cast<crocoddyl::ResidualModelState*>(residual_.get())
      ->set_reference(reference);
  gradient_ = gradient;
  hessian_ = hessian;
  return true;
}

}  // namespace agimus_controller

// ValueFunctionCost (cascade.md): value and derivatives against finite
// differences on the state manifold, fixed base and free flyer.

#include <crocoddyl/core/data-collector-base.hpp>
#include <crocoddyl/multibody/states/multibody.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/multibody/sample-models.hpp>

#include "agimus_controller/value_function_cost.hpp"
#include "rt_guard.hpp"

using agimus_controller::ValueFunctionCost;

namespace agimus_controller {

struct ValueFunctionCostCase {
  std::shared_ptr<crocoddyl::StateMultibody> state;
  std::shared_ptr<ValueFunctionCost> cost;
  crocoddyl::DataCollectorAbstract collector;
  std::shared_ptr<crocoddyl::CostDataAbstract> data;
  Eigen::VectorXd reference, x, u;

  explicit ValueFunctionCostCase(bool free_flyer) {
    auto model = std::make_shared<pinocchio::Model>();
    pinocchio::buildModels::humanoidRandom(*model, free_flyer);
    state = std::make_shared<crocoddyl::StateMultibody>(model);
    const auto ndx = static_cast<Eigen::Index>(state->get_ndx());
    cost = std::make_shared<ValueFunctionCost>(state, model->nv);
    data = cost->createData(&collector);
    std::srand(7);
    reference = state->rand();
    x = state->rand();
    u = Eigen::VectorXd::Zero(model->nv);
    const Eigen::MatrixXd a = Eigen::MatrixXd::Random(ndx, ndx);
    REQUIRE(
        cost->set(reference, Eigen::VectorXd::Random(ndx), a * a.transpose()));
  }

  double value(const Eigen::VectorXd& at) {
    cost->calc(data, at, u);
    return data->cost;
  }
  Eigen::VectorXd gradient(const Eigen::VectorXd& at) {
    cost->calc(data, at, u);
    cost->calcDiff(data, at, u);
    return data->Lx;
  }
  // x ⊕ eps e_i.
  Eigen::VectorXd moved(Eigen::Index i, double eps) const {
    Eigen::VectorXd dx = Eigen::VectorXd::Zero(state->get_ndx());
    dx[i] = eps;
    Eigen::VectorXd out(state->get_nx());
    state->integrate(x, dx, out);
    return out;
  }
};

TEST_CASE("ValueFunctionCost: value, gradient and Hessian") {
  for (const bool free_flyer : {false, true}) {
    CAPTURE(free_flyer);
    ValueFunctionCostCase c(free_flyer);
    const auto ndx = static_cast<Eigen::Index>(c.state->get_ndx());
    Eigen::VectorXd r(ndx);
    c.state->diff(c.reference, c.x, r);
    const double expected =
        0.5 * r.dot(c.cost->hessian() * r) + c.cost->gradient().dot(r);
    CHECK(c.value(c.x) == doctest::Approx(expected).epsilon(1e-12));

    const Eigen::VectorXd lx = c.gradient(c.x);
    const Eigen::MatrixXd lxx = c.data->Lxx;
    const double eps = 1e-6;
    for (Eigen::Index i = 0; i < ndx; ++i) {
      const double fd =
          (c.value(c.moved(i, eps)) - c.value(c.moved(i, -eps))) / (2 * eps);
      CHECK(lx[i] == doctest::Approx(fd).epsilon(1e-6).scale(1.0));
    }
    if (!free_flyer) {
      // A vector space: the Gauss-Newton Hessian is the Hessian.
      for (Eigen::Index i = 0; i < ndx; ++i) {
        const Eigen::VectorXd fd =
            (c.gradient(c.moved(i, eps)) - c.gradient(c.moved(i, -eps))) /
            (2 * eps);
        CHECK((lxx.col(i) - fd).cwiseAbs().maxCoeff() <
              1e-5 * (1.0 + lxx.cwiseAbs().maxCoeff()));
      }
    } else {
      // On SE(3), crocoddyl drops diff's second derivatives (Gauss-Newton).
      Eigen::MatrixXd j0 = Eigen::MatrixXd::Zero(ndx, ndx);
      Eigen::MatrixXd j1 = Eigen::MatrixXd::Zero(ndx, ndx);
      c.state->Jdiff(c.reference, c.x, j0, j1, crocoddyl::both);
      CHECK(lxx.isApprox(j1.transpose() * c.cost->hessian() * j1));
    }
  }
}

TEST_CASE("RtValueFunctionCost.set: then calc and calcDiff, no allocation") {
  ValueFunctionCostCase c(true);
  const auto ndx = static_cast<Eigen::Index>(c.state->get_ndx());
  const Eigen::VectorXd g = Eigen::VectorXd::Ones(ndx);
  const Eigen::MatrixXd h = Eigen::MatrixXd::Identity(ndx, ndx);
  bool ok = false;
  CHECK_RT_SAFE(ok = c.cost->set(c.x, g, h));
  CHECK(ok);
  CHECK_RT_SAFE(c.cost->calc(c.data, c.reference, c.u));
  CHECK_RT_SAFE(c.cost->calcDiff(c.data, c.reference, c.u));
  CHECK(c.cost->gradient() == g);

  // Wrong sizes: refused, nothing changed.
  CHECK_FALSE(c.cost->set(c.x, Eigen::VectorXd::Zero(ndx + 1), h));
  CHECK_FALSE(c.cost->set(c.x, g, Eigen::MatrixXd::Zero(ndx, ndx - 1)));
  CHECK(c.cost->gradient() == g);
}

}  // namespace agimus_controller

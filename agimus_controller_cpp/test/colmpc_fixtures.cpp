// Fixtures of the colmpc type tests (colmpc_fixtures.hpp).

#include "colmpc_fixtures.hpp"

#include <doctest/doctest.h>

#include <cmath>
#include <colmpc/free-fwddyn.hpp>
#include <colmpc/multibody.hpp>
#include <crocoddyl/core/constraints/constraint-manager.hpp>
#include <crocoddyl/core/costs/cost-sum.hpp>
#include <crocoddyl/core/integrator/euler.hpp>
#include <crocoddyl/multibody/actions/free-fwddyn.hpp>
#include <crocoddyl/multibody/actuations/full.hpp>
#include <crocoddyl/multibody/states/multibody.hpp>
#include <cstdlib>
#include <pinocchio/multibody/geometry.hpp>

#include "agimus_controller_cpp/types.hpp"
#include "panda_ocp.hpp"

namespace colmpc_test {
namespace {

constexpr double kTol = 1e-12;

double max_abs(const Eigen::MatrixXd& a, const Eigen::MatrixXd& b) {
  REQUIRE(a.rows() == b.rows());
  REQUIRE(a.cols() == b.cols());
  return a.size() == 0 ? 0.0 : (a - b).cwiseAbs().maxCoeff();
}

}  // namespace

crocoddyl_toml::Document load(const std::string& model_tables,
                              const std::string& dynamics) {
  agimus_controller_cpp::register_agimus_controller_cpp_types();
  return crocoddyl_toml::load_string(R"(format = 1

[models.m]
dynamics = {type = ")" + dynamics + R"("}
integrator = {type = "euler"}
actuation = {type = "full"}
)" + model_tables,
                                     "colmpc.toml");
}

std::shared_ptr<crocoddyl::StateMultibody> panda_state() {
  return std::make_shared<crocoddyl::StateMultibody>(
      std::make_shared<pinocchio::Model>(
          agimus_controller::test::panda_with_obstacle().robot_model()));
}

std::shared_ptr<pinocchio::GeometryModel> panda_geometry() {
  return std::make_shared<pinocchio::GeometryModel>(
      agimus_controller::test::panda_with_obstacle().collision_model());
}

std::shared_ptr<colmpc::StateMultibody> colmpc_state(
    const std::shared_ptr<pinocchio::GeometryModel>& geometry) {
  return std::make_shared<colmpc::StateMultibody>(
      std::make_shared<pinocchio::Model>(
          agimus_controller::test::panda_with_obstacle().robot_model()),
      geometry);
}

std::shared_ptr<crocoddyl::ActionModelAbstract> hand_built_colmpc(
    const std::shared_ptr<colmpc::StateMultibody>& state,
    const std::shared_ptr<crocoddyl::CostModelSum>& costs,
    std::shared_ptr<crocoddyl::ConstraintModelManager> constraints) {
  auto actuation = std::make_shared<crocoddyl::ActuationModelFull>(state);
  if (constraints == nullptr) {
    constraints = std::make_shared<crocoddyl::ConstraintModelManager>(
        state, actuation->get_nu());
  }
  return std::make_shared<crocoddyl::IntegratedActionModelEuler>(
      std::make_shared<colmpc::DifferentialActionModelFreeFwdDynamics>(
          state, actuation, costs, constraints),
      kDt);
}

std::shared_ptr<crocoddyl::ActionModelAbstract> hand_built(
    const std::shared_ptr<crocoddyl::StateMultibody>& state,
    const std::shared_ptr<crocoddyl::CostModelSum>& costs,
    const std::shared_ptr<crocoddyl::ConstraintModelManager>& constraints) {
  auto actuation = std::make_shared<crocoddyl::ActuationModelFull>(state);
  return std::make_shared<crocoddyl::IntegratedActionModelEuler>(
      std::make_shared<crocoddyl::DifferentialActionModelFreeFwdDynamics>(
          state, actuation, costs, constraints),
      kDt);
}

void check_same(crocoddyl::ActionModelAbstract& a,
                crocoddyl::ActionModelAbstract& b,
                const crocoddyl::StateMultibody& state) {
  auto da = a.createData();
  auto db = b.createData();
  std::srand(7);
  for (int trial = 0; trial < 5; ++trial) {
    const Eigen::VectorXd x = state.rand();
    const Eigen::VectorXd u =
        Eigen::VectorXd::Random(static_cast<Eigen::Index>(a.get_nu()));
    a.calc(da, x, u);
    b.calc(db, x, u);
    a.calcDiff(da, x, u);
    b.calcDiff(db, x, u);
    REQUIRE(std::isfinite(da->cost));
    CHECK(std::abs(da->cost - db->cost) <= kTol);
    CHECK(max_abs(da->xnext, db->xnext) <= kTol);
    CHECK(max_abs(da->g, db->g) <= kTol);
    CHECK(max_abs(da->Lx, db->Lx) <= kTol);
    CHECK(max_abs(da->Lu, db->Lu) <= kTol);
    CHECK(max_abs(da->Lxx, db->Lxx) <= kTol);
    CHECK(max_abs(da->Lxu, db->Lxu) <= kTol);
    CHECK(max_abs(da->Luu, db->Luu) <= kTol);
    CHECK(max_abs(da->Fx, db->Fx) <= kTol);
    CHECK(max_abs(da->Fu, db->Fu) <= kTol);
    CHECK(max_abs(da->Gx, db->Gx) <= kTol);
    CHECK(max_abs(da->Gu, db->Gu) <= kTol);
  }
}

const crocoddyl::CostModelSum& costs_of(
    const crocoddyl::ActionModelAbstract& node) {
  const auto& dam =
      dynamic_cast<const crocoddyl::DifferentialActionModelFreeFwdDynamics&>(
          *dynamic_cast<const crocoddyl::IntegratedActionModelEuler&>(node)
               .get_differential());
  return *dam.get_costs();
}

std::string collision_residual(const std::string& g1, const std::string& g2) {
  return R"({type = "colmpc_distance_collision", geometry_1 = ")" + g1 +
         R"(", geometry_2 = ")" + g2 + R"("})";
}

std::string collision2_residual(const std::string& g1, const std::string& g2) {
  return R"({type = "colmpc_distance_collision2", geometry_1 = ")" + g1 +
         R"(", geometry_2 = ")" + g2 + R"("})";
}

}  // namespace colmpc_test

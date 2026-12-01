// T8.1: the soft-contact types of OCP files (doc/ocp_files.md, "Types
// registered by agimus_controller_cpp"). Loaded from TOML and built by
// crocoddyl-toml, a model has the settings of its keys and the same
// calc/calcDiff as the same model built by hand with force_feedback_mpc.

#include <doctest/doctest.h>

#include <crocoddyl-toml/build.hpp>
#include <crocoddyl-toml/document.hpp>
#include <crocoddyl-toml/errors.hpp>
#include <crocoddyl/core/costs/cost-sum.hpp>
#include <crocoddyl/multibody/actuations/full.hpp>
#include <force_feedback_mpc/softcontact/dam1d-augmented.hpp>
#include <force_feedback_mpc/softcontact/dam3d-augmented.hpp>
#include <force_feedback_mpc/softcontact/iam-augmented.hpp>
#include <limits>
#include <memory>
#include <string>

#include "agimus_controller_cpp/types.hpp"
#include "check_throws.hpp"
#include "panda_ocp.hpp"

using crocoddyl_toml::BuildError;
using force_feedback_mpc::softcontact::DAMSoftContact1DAugmentedFwdDynamics;
using force_feedback_mpc::softcontact::DAMSoftContact3DAugmentedFwdDynamics;
using force_feedback_mpc::softcontact::IAMSoftContactAugmented;

namespace {

constexpr double kDt = 0.01;
constexpr double kInf = std::numeric_limits<double>::infinity();

// Model "m": `dynamics` and `integrator` tables, full actuation, no cost.
std::shared_ptr<crocoddyl::ActionModelAbstract> build(
    const std::string& dynamics, const std::string& integrator) {
  agimus_controller_cpp::register_agimus_controller_cpp_types();
  const auto doc = crocoddyl_toml::load_string(R"(format = 1

[models.m]
dynamics = )" + dynamics + R"(
integrator = )" + integrator + R"(
actuation = {type = "full"}
)",
                                               "soft_contact.toml");
  return crocoddyl_toml::build_model(
      doc, "m", {agimus_controller::test::panda_state(), nullptr, nullptr},
      kDt);
}

std::shared_ptr<IAMSoftContactAugmented> as_iam(
    const std::shared_ptr<crocoddyl::ActionModelAbstract>& node) {
  auto iam = std::dynamic_pointer_cast<IAMSoftContactAugmented>(node);
  REQUIRE(iam != nullptr);
  return iam;
}

// calc and calcDiff of `a` and `b` agree on a random state [x; f] and control.
void check_same(crocoddyl::ActionModelAbstract& a,
                crocoddyl::ActionModelAbstract& b,
                const crocoddyl::StateMultibody& state, std::size_t nc) {
  Eigen::VectorXd y(state.get_nx() + nc);
  y << state.rand(), Eigen::VectorXd::Random(nc);
  const Eigen::VectorXd u = Eigen::VectorXd::Random(a.get_nu());
  auto da = a.createData();
  auto db = b.createData();
  a.calc(da, y, u);
  b.calc(db, y, u);
  a.calcDiff(da, y, u);
  b.calcDiff(db, y, u);
  CHECK(da->cost == doctest::Approx(db->cost).epsilon(1e-12));
  CHECK(da->xnext.isApprox(db->xnext, 1e-12));
  CHECK(da->Fx.isApprox(db->Fx, 1e-12));
  CHECK(da->Fu.isApprox(db->Fu, 1e-12));
  CHECK(da->Lx.isApprox(db->Lx, 1e-12));
  CHECK(da->Lu.isApprox(db->Lu, 1e-12));
}

}  // namespace

TEST_CASE("soft_contact_3d with soft_contact_euler: keys and calc") {
  const auto iam = as_iam(build(
      R"({type = "soft_contact_3d", frame = "panda_hand_tcp", kp = [100.0, 200.0, 300.0], kv = [1.0, 2.0, 3.0], oPc = [0.4, 0.0, 0.3], ref = "local_world_aligned", cost_ref = "world", with_gravity_torque_reg = true})",
      R"({type = "soft_contact_euler", force_lb = [-1.0, -2.0, 0.0]})"));
  const auto dam =
      std::dynamic_pointer_cast<DAMSoftContact3DAugmentedFwdDynamics>(
          iam->get_differential());
  REQUIRE(dam != nullptr);
  const auto state =
      std::static_pointer_cast<crocoddyl::StateMultibody>(dam->get_state());
  CHECK(dam->get_id() == state->get_pinocchio()->getFrameId("panda_hand_tcp"));
  CHECK(dam->get_Kp() == Eigen::Vector3d(100., 200., 300.));
  CHECK(dam->get_Kv() == Eigen::Vector3d(1., 2., 3.));
  CHECK(dam->get_oPc() == Eigen::Vector3d(0.4, 0., 0.3));
  CHECK(dam->get_ref() == pinocchio::LOCAL_WORLD_ALIGNED);
  CHECK(dam->get_cost_ref() == pinocchio::WORLD);
  CHECK(dam->get_with_gravity_torque_reg());
  CHECK(dam->get_with_force_cost());
  CHECK(dam->get_force_weight().isZero());
  CHECK(iam->get_dt() == kDt);
  CHECK(iam->get_with_force_constraint());
  CHECK(iam->get_force_lb() == Eigen::Vector3d(-1., -2., 0.));
  CHECK(iam->get_force_ub() == Eigen::Vector3d::Constant(kInf));

  // The same by hand.
  auto actuation = std::make_shared<crocoddyl::ActuationModelFull>(state);
  auto hand_dam = std::make_shared<DAMSoftContact3DAugmentedFwdDynamics>(
      state, actuation,
      std::make_shared<crocoddyl::CostModelSum>(state, actuation->get_nu()),
      dam->get_id(), Eigen::Vector3d(100., 200., 300.),
      Eigen::Vector3d(1., 2., 3.), Eigen::Vector3d(0.4, 0., 0.3));
  hand_dam->set_ref(pinocchio::LOCAL_WORLD_ALIGNED);
  hand_dam->set_cost_ref(pinocchio::WORLD);
  hand_dam->set_with_gravity_torque_reg(true);
  hand_dam->set_with_force_cost(true);
  hand_dam->set_force_weight(Eigen::Vector3d::Zero());
  IAMSoftContactAugmented hand(hand_dam, kDt);
  hand.set_with_force_constraint(true);
  hand.set_force_lb(Eigen::Vector3d(-1., -2., 0.));
  check_same(*iam, hand, *state, 3);
}

TEST_CASE("soft_contact_1d: axis and defaults, no bound means no constraint") {
  const auto iam = as_iam(build(
      R"({type = "soft_contact_1d", frame = "panda_hand_tcp", kp = 100.0, kv = 1.0, oPc = [0.4, 0.0, 0.3], axis = "y"})",
      R"({type = "soft_contact_euler"})"));
  const auto dam =
      std::dynamic_pointer_cast<DAMSoftContact1DAugmentedFwdDynamics>(
          iam->get_differential());
  REQUIRE(dam != nullptr);
  CHECK(dam->get_type() == force_feedback_mpc::softcontact::y);
  CHECK(dam->get_nc() == 1);
  CHECK(dam->get_Kp() == Eigen::VectorXd::Constant(1, 100.));
  CHECK(dam->get_ref() == pinocchio::LOCAL);
  CHECK(dam->get_cost_ref() == pinocchio::LOCAL);
  CHECK_FALSE(dam->get_with_gravity_torque_reg());
  CHECK_FALSE(iam->get_with_force_constraint());
}

TEST_CASE("soft_contact_euler: build errors") {
  CHECK_THROWS_CONTAINING(
      build(R"({type = "free_fwd"})", R"({type = "soft_contact_euler"})"),
      BuildError, "needs soft_contact_1d or soft_contact_3d dynamics");
  CHECK_THROWS_CONTAINING(
      build(
          R"({type = "soft_contact_1d", frame = "panda_hand_tcp", kp = 1.0, kv = 1.0, oPc = [0.0, 0.0, 0.0], axis = "z"})",
          R"({type = "soft_contact_euler", force_ub = [1.0, 2.0, 3.0]})"),
      BuildError, "force_ub");
}

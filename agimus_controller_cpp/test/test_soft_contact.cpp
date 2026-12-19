// T8.1: the soft-contact types of OCP files (doc/ocp_files.md, "Types
// registered by agimus_controller_cpp"). Loaded from TOML and built by
// crocoddyl-toml, a model has the settings of its keys and the same
// calc/calcDiff as the same model built by hand with force_feedback_mpc.

#include <doctest/doctest.h>
#include <unistd.h>

#include <crocoddyl-toml/build.hpp>
#include <crocoddyl-toml/document.hpp>
#include <crocoddyl-toml/errors.hpp>
#include <crocoddyl/core/costs/cost-sum.hpp>
#include <crocoddyl/multibody/actuations/full.hpp>
#include <filesystem>
#include <force_feedback_mpc/softcontact/dam1d-augmented.hpp>
#include <force_feedback_mpc/softcontact/dam3d-augmented.hpp>
#include <force_feedback_mpc/softcontact/iam-augmented.hpp>
#include <fstream>
#include <limits>
#include <memory>
#include <string>
#include <tuple>
#include <vector>

#include "agimus_controller/ocp.hpp"
#include "agimus_controller/ocp_builders.hpp"
#include "agimus_controller/ocp_definition.hpp"
#include "agimus_controller/warm_start.hpp"
#include "agimus_controller_cpp/types.hpp"
#include "check_throws.hpp"
#include "panda_ocp.hpp"
#include "rt_guard.hpp"

using agimus_controller::OcpModels;
using agimus_controller::Status;
using agimus_controller::WeightedTrajectoryPoint;
using crocoddyl_toml::BuildError;
using force_feedback_mpc::softcontact::DAMSoftContact1DAugmentedFwdDynamics;
using force_feedback_mpc::softcontact::DAMSoftContact3DAugmentedFwdDynamics;
using force_feedback_mpc::softcontact::IAMSoftContactAugmented;

constexpr double kDt = 0.01;
constexpr double kInf = std::numeric_limits<double>::infinity();

// Model "m": `dynamics` and `integrator` tables, full actuation, no cost.
std::shared_ptr<crocoddyl::ActionModelAbstract> build(
    const std::string& dynamics, const std::string& integrator,
    const std::string& tables = "") {
  agimus_controller_cpp::register_agimus_controller_cpp_types();
  const auto doc = crocoddyl_toml::load_string(R"(format = 1

[models.m]
dynamics = )" + dynamics + R"(
integrator = )" + integrator + R"(
actuation = {type = "full"}
)" + tables,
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
  // Off at build: the updater turns it on for the nodes in contact (#396).
  CHECK_FALSE(iam->get_with_force_constraint());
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

TEST_CASE("soft_contact_euler: keeps the bounds of the dynamics' constraints") {
  const auto iam = as_iam(build(
      R"({type = "soft_contact_1d", frame = "panda_hand_tcp", kp = 1.0, kv = 1.0, oPc = [0.0, 0.0, 0.0], axis = "z"})",
      R"({type = "soft_contact_euler", force_ub = [5.0]})", R"(
[models.m.constraints.c]
residual = {type = "control"}
lower = [-1.0, -1.0, -1.0, -1.0, -1.0, -1.0, -1.0]
upper = [2.0, 2.0, 2.0, 2.0, 2.0, 2.0, 2.0]
)"));
  REQUIRE(iam->get_ng() == 8);
  Eigen::VectorXd lb(8), ub(8);
  lb << Eigen::VectorXd::Constant(7, -1.), -kInf;
  ub << Eigen::VectorXd::Constant(7, 2.), 5.;
  CHECK(iam->get_g_lb() == lb);
  CHECK(iam->get_g_ub() == ub);
}

// ---- T8.2: OCP files with soft contact --------------------------------------

// Running and terminal models: state regularization over `dynamics`.
agimus_controller::OcpFile soft_contact_ocp(
    const std::string& dynamics,
    const std::string& integrator = R"({type = "soft_contact_euler"})") {
  std::string text = R"(format = 1

[agimus]
running_model = "running"
terminal_model = "terminal"

[agimus.running]
update = ["state_reg"]

[agimus.terminal]
update = ["state_reg"]
)";
  for (const char* name : {"running", "terminal"}) {
    text += std::string("\n[models.") + name + "]\ndynamics = " + dynamics +
            "\nintegrator = " + integrator + R"(
actuation = {type = "full"}

[models.)" + name +
            R"(.costs.state_reg]
residual = {type = "state"}
activation = {type = "weighted_quad", weights = 1.0}
)";
  }
  const auto path = std::filesystem::temp_directory_path() /
                    ("agimus_t82_" + std::to_string(::getpid()) + ".toml");
  {
    std::ofstream out(path);
    out << text;
  }
  auto file = agimus_controller::load_ocp_file(path);
  std::filesystem::remove(path);
  return file;
}

const char* const k3d =
    R"({type = "soft_contact_3d", frame = "panda_hand_tcp", kp = [100.0, 100.0, 100.0], kv = [10.0, 10.0, 10.0], oPc = [0.4, 0.0, 0.3]})";
const char* const k1dTauGrav =
    R"({type = "soft_contact_1d", frame = "panda_hand_tcp", kp = 100.0, kv = 10.0, oPc = [0.4, 0.0, 0.3], axis = "y", with_gravity_torque_reg = true})";

// A point with the tcp input: force (1, 2, 3), force weights `w`.
WeightedTrajectoryPoint contact_point(const pinocchio::Model& model,
                                      const Eigen::Vector3d& w) {
  auto p = agimus_controller::make_trajectory_point(model.nq, model.nv);
  agimus_controller::EndEffectorInput ee;
  ee.frame_name = agimus_controller::FrameName(agimus_controller::test::kTcp);
  ee.force.linear() << 1., 2., 3.;
  ee.w_force.head<3>() = w;
  p.ee_inputs.push_back(ee);
  p.w_robot_effort.setConstant(0.5);
  return p;
}

TEST_CASE("build_models_from_toml: soft-contact OCP, sizes and a solve") {
  const auto& robot = agimus_controller::test::panda();
  const auto params = agimus_controller::test::make_params(5, 3);
  OcpModels models = agimus_controller::build_models_from_toml(
      soft_contact_ocp(k3d), robot, params);
  CHECK(models.force_dim == 3);
  REQUIRE(models.terminal_updater.soft_contact);
  for (const auto& u : models.running_updaters) {
    REQUIRE(u.soft_contact);
    CHECK(u.soft_contact->frame_name.view() == "panda_hand_tcp");
    CHECK(u.soft_contact->axes == std::vector<Eigen::Index>{0, 1, 2});
    CHECK(u.soft_contact->dynamics->get_armature() == robot.armature());
  }

  agimus_controller::Ocp ocp(std::move(models), params);
  const pinocchio::Model& model = robot.robot_model();
  CHECK(ocp.nx() == model.nq + model.nv + 3);
  const auto point = contact_point(model, Eigen::Vector3d::Ones());
  std::vector<const WeightedTrajectoryPoint*> horizon(6, &point);
  REQUIRE(ocp.set_reference_weighted_trajectory(horizon) == Status::kOk);
  Eigen::VectorXd x0 = Eigen::VectorXd::Zero(ocp.nx());
  x0.head(model.nq) = agimus_controller::test::neutral(model);
  const std::vector<Eigen::VectorXd> xs(6, x0);
  const std::vector<Eigen::VectorXd> us(5, Eigen::VectorXd::Zero(model.nv));
  ocp.solve_without_limits(x0, xs, us);
  CHECK(ocp.results().states.size() == 6);
  CHECK(ocp.results().states[0].size() == ocp.nx());
  CHECK(ocp.results().states.back().allFinite());
}

TEST_CASE("RtFree.apply_soft_contact: force, weights, contact on and off") {
  const auto& robot = agimus_controller::test::panda();
  const pinocchio::Model& model = robot.robot_model();
  OcpModels models = agimus_controller::build_models_from_toml(
      soft_contact_ocp(k1dTauGrav), robot,
      agimus_controller::test::make_params(2, 1));
  CHECK(models.force_dim == 1);
  auto& u = *models.running_updaters[0].soft_contact;
  CHECK(u.axes == std::vector<Eigen::Index>{1});
  auto& dynamics = *u.dynamics;

  const auto on = contact_point(model, Eigen::Vector3d(0., 4., 0.));
  Status status = Status::kSizeMismatch;
  CHECK_RT_SAFE(status = agimus_controller::apply(u, on));
  CHECK(status == Status::kOk);
  CHECK(dynamics.get_active_contact());
  CHECK(dynamics.get_with_force_cost());
  CHECK(dynamics.get_force_des() == Eigen::VectorXd::Constant(1, 2.));
  CHECK(dynamics.get_force_weight() == Eigen::VectorXd::Constant(1, 4.));
  CHECK(dynamics.get_tau_grav_weight() == 0.5);

  // As Python, the weights of every direction decide.
  const auto off_axis = contact_point(model, Eigen::Vector3d(1., 0., 0.));
  CHECK_RT_SAFE(status = agimus_controller::apply(u, off_axis));
  CHECK(dynamics.get_active_contact());
  CHECK(dynamics.get_force_weight() == Eigen::VectorXd::Zero(1));

  const auto off = contact_point(model, Eigen::Vector3d::Zero());
  CHECK_RT_SAFE(status = agimus_controller::apply(u, off));
  CHECK(status == Status::kOk);
  CHECK_FALSE(dynamics.get_active_contact());
  CHECK_FALSE(dynamics.get_with_force_cost());
  CHECK(dynamics.get_force_des() == Eigen::VectorXd::Zero(1));

  // Errors leave the dynamics unchanged.
  auto negative = contact_point(model, Eigen::Vector3d(0., -1., 0.));
  CHECK_RT_SAFE(status = agimus_controller::apply(u, negative));
  CHECK(status == Status::kNegativeWeight);
  negative = contact_point(model, Eigen::Vector3d(0., 1., 0.));
  negative.w_robot_effort[0] = -1.;
  CHECK_RT_SAFE(status = agimus_controller::apply(u, negative));
  CHECK(status == Status::kNegativeWeight);
  auto missing = on;
  missing.ee_inputs.clear();
  CHECK_RT_SAFE(status = agimus_controller::apply(u, missing));
  CHECK(status == Status::kUnknownFrame);
  CHECK_FALSE(dynamics.get_active_contact());
}

TEST_CASE("RtFree.apply_soft_contact: force box on the nodes in contact only") {
  // As Python (#396): with f frozen out of contact, a measured f outside the
  // box would be an infeasibility the solver cannot fix.
  const auto& robot = agimus_controller::test::panda();
  const pinocchio::Model& model = robot.robot_model();
  const auto params = agimus_controller::test::make_params(2, 1);
  const auto on = contact_point(model, Eigen::Vector3d(0., 4., 0.));
  const auto off = contact_point(model, Eigen::Vector3d::Zero());
  Status status = Status::kSizeMismatch;

  OcpModels bounded = agimus_controller::build_models_from_toml(
      soft_contact_ocp(k1dTauGrav,
                       R"({type = "soft_contact_euler", force_lb = [-12.5]})"),
      robot, params);
  auto& u = *bounded.running_updaters[0].soft_contact;
  CHECK(u.force_box);
  CHECK_FALSE(u.integrator->get_with_force_constraint());
  CHECK_RT_SAFE(status = agimus_controller::apply(u, on));
  CHECK(status == Status::kOk);
  CHECK(u.integrator->get_with_force_constraint());
  CHECK_RT_SAFE(status = agimus_controller::apply(u, off));
  CHECK_FALSE(u.integrator->get_with_force_constraint());

  OcpModels unbounded = agimus_controller::build_models_from_toml(
      soft_contact_ocp(k1dTauGrav), robot, params);
  auto& free = *unbounded.running_updaters[0].soft_contact;
  CHECK_FALSE(free.force_box);
  CHECK_RT_SAFE(status = agimus_controller::apply(free, on));
  CHECK_FALSE(free.integrator->get_with_force_constraint());
}

// ---- T8.3: the force-feedback warm start
// -------------------------------------

// A previous solution whose states and controls are all different.
agimus_controller::OcpResults previous_solution(std::size_t n, Eigen::Index nx,
                                                Eigen::Index ndx,
                                                Eigen::Index nu) {
  agimus_controller::OcpResults r;
  r.resize(n, nx, ndx, nu);
  for (std::size_t i = 0; i <= n; ++i) {
    r.states[i] = Eigen::VectorXd::Constant(nx, 0.01 * static_cast<double>(i));
  }
  for (std::size_t i = 0; i < n; ++i) {
    r.feed_forward_terms[i] = Eigen::VectorXd::Constant(nu, 0.1);
  }
  return r;
}

TEST_CASE(
    "RtWarmStartShiftPreviousSolution.generate: force feedback, x0 ends with "
    "the contact force") {
  const auto& robot = agimus_controller::test::panda();
  const pinocchio::Model& model = robot.robot_model();
  const auto params = agimus_controller::test::make_params(4, 1);
  const std::size_t n = 4;
  for (const auto& [dynamics, nc, force] :
       {std::tuple{std::string(k3d), Eigen::Index{3},
                   Eigen::VectorXd(Eigen::Vector3d(1., 2., 3.))},
        std::tuple{std::string(k1dTauGrav), Eigen::Index{1},
                   Eigen::VectorXd(Eigen::VectorXd::Constant(1, 2.))}}) {
    CAPTURE(nc);
    agimus_controller::WarmStartShiftPreviousSolution ws(
        robot, params, soft_contact_ocp(dynamics));
    const Eigen::Index nx = model.nq + model.nv + nc;
    const auto previous = previous_solution(n, nx, 2 * model.nv + nc, model.nv);
    ws.update_previous_solution(previous);

    auto state = agimus_controller::make_robot_state(model.nq, model.nv);
    state.q.setConstant(0.5);
    state.v.setConstant(-0.5);
    state.contact_force = Eigen::Vector3d(1., 2., 3.);
    Eigen::VectorXd x0 = Eigen::VectorXd::Zero(nx);
    std::vector<Eigen::VectorXd> xs(n + 1, Eigen::VectorXd::Zero(nx));
    std::vector<Eigen::VectorXd> us(n, Eigen::VectorXd::Zero(model.nv));
    const std::vector<const WeightedTrajectoryPoint*> horizon;
    Status status = Status::kSizeMismatch;
    CHECK_RT_SAFE(status = ws.generate(state, horizon, x0, xs, us));
    REQUIRE(status == Status::kOk);
    CHECK(x0.head(model.nq) == state.q);
    CHECK(x0.segment(model.nq, model.nv) == state.v);
    CHECK(x0.tail(nc) == force);
    // Equal time steps: the solution moves by one node.
    for (std::size_t i = 0; i < n; ++i) {
      CHECK(xs[i] == previous.states[i + 1]);
    }
    CHECK(xs[n].size() == nx);
    CHECK(xs[n].allFinite());
  }
}

TEST_CASE("WarmStartShiftPreviousSolution: force feedback needs soft contact") {
  CHECK_THROWS_CONTAINING(
      agimus_controller::WarmStartShiftPreviousSolution(
          agimus_controller::test::panda(),
          agimus_controller::test::make_params(4, 1),
          soft_contact_ocp(R"({type = "free_fwd"})", R"({type = "euler"})")),
      std::invalid_argument, "not a soft-contact model");
}

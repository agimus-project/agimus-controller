// Build functions of the soft-contact types of OCP files (doc/ocp_files.md,
// "Types registered by agimus_controller_cpp"). Their structs, parsing and
// registration are generated from schemas/toml/{dynamics,integrator}/ in
// namespace agimus_controller_cpp (crocoddyl_toml_add_types). Port of
// PY/ocp/ocp_croco_generic_force_feedback.py:94-129 and 190-224.
#include <crocoddyl/core/actuation-base.hpp>
#include <crocoddyl/core/constraints/constraint-manager.hpp>
#include <crocoddyl/core/costs/cost-sum.hpp>
#include <force_feedback_mpc/softcontact/dam1d-augmented.hpp>
#include <force_feedback_mpc/softcontact/dam3d-augmented.hpp>
#include <force_feedback_mpc/softcontact/iam-augmented.hpp>

#include "agimus_controller_cpp/dynamics/soft_contact_1d.hpp"
#include "agimus_controller_cpp/dynamics/soft_contact_3d.hpp"
#include "agimus_controller_cpp/integrator/soft_contact_euler.hpp"

namespace agimus_controller_cpp {
namespace {

using force_feedback_mpc::softcontact::
    DAMSoftContactAbstractAugmentedFwdDynamics;

pinocchio::ReferenceFrame reference_frame(const std::string& name) {
  if (name == "world") return pinocchio::WORLD;
  if (name == "local") return pinocchio::LOCAL;
  return pinocchio::LOCAL_WORLD_ALIGNED;  // the schema allows nothing else
}

template <typename Spec>
std::shared_ptr<crocoddyl::DifferentialActionModelAbstract> configure(
    std::shared_ptr<DAMSoftContactAbstractAugmentedFwdDynamics> dam,
    const Spec& spec) {
  dam->set_ref(reference_frame(spec.ref));
  dam->set_cost_ref(reference_frame(spec.cost_ref));
  dam->set_with_gravity_torque_reg(spec.with_gravity_torque_reg);
  // As Python: the force cost is on, with zero weights until the soft-contact
  // updater sets them every tick.
  dam->set_tau_grav_weight(0.);
  dam->set_with_force_cost(true);
  dam->set_force_des(Eigen::VectorXd::Zero(dam->get_nc()));
  dam->set_force_weight(Eigen::VectorXd::Zero(dam->get_nc()));
  return dam;
}

}  // namespace

std::shared_ptr<crocoddyl::DifferentialActionModelAbstract> build(
    const SoftContact1dDynamicsSpec& spec,
    const crocoddyl_toml::DynamicsArgs& args,
    const crocoddyl_toml::Where& where) {
  const auto& state = args.context.state;
  const auto axis = spec.axis == "x"   ? force_feedback_mpc::softcontact::x
                    : spec.axis == "y" ? force_feedback_mpc::softcontact::y
                                       : force_feedback_mpc::softcontact::z;
  return configure(std::make_shared<force_feedback_mpc::softcontact::
                                        DAMSoftContact1DAugmentedFwdDynamics>(
                       state, args.actuation, args.costs,
                       crocoddyl_toml::frame_id(*state, spec.frame, where),
                       Eigen::VectorXd::Constant(1, spec.kp),
                       Eigen::VectorXd::Constant(1, spec.kv),
                       Eigen::Vector3d(spec.oPc), axis, args.constraints),
                   spec);
}

std::shared_ptr<crocoddyl::DifferentialActionModelAbstract> build(
    const SoftContact3dDynamicsSpec& spec,
    const crocoddyl_toml::DynamicsArgs& args,
    const crocoddyl_toml::Where& where) {
  const auto& state = args.context.state;
  return configure(
      std::make_shared<force_feedback_mpc::softcontact::
                           DAMSoftContact3DAugmentedFwdDynamics>(
          state, args.actuation, args.costs,
          crocoddyl_toml::frame_id(*state, spec.frame, where), spec.kp, spec.kv,
          Eigen::Vector3d(spec.oPc), args.constraints),
      spec);
}

std::shared_ptr<crocoddyl::ActionModelAbstract> build(
    const SoftContactEulerIntegratorSpec& spec,
    const crocoddyl_toml::IntegratorArgs& args,
    const crocoddyl_toml::Where& where) {
  auto dam =
      std::dynamic_pointer_cast<DAMSoftContactAbstractAugmentedFwdDynamics>(
          args.dynamics);
  if (dam == nullptr) {
    where.fail("needs soft_contact_1d or soft_contact_3d dynamics");
  }
  const std::size_t nc = dam->get_nc();
  auto iam = std::make_shared<
      force_feedback_mpc::softcontact::IAMSoftContactAugmented>(
      dam, args.dt, spec.with_cost_residual);
  // The constructor sets every bound to -inf/inf and the model keeps its own
  // copy: put back those of the dynamics' constraints, first in g. They come
  // from the constraints themselves, in the order of crocoddyl's manager
  // (active ones, by name): the manager's own bounds are only filled by its
  // calc. Python copies the manager's bounds on every update,
  // PY/ocp/ocp_croco_generic_force_feedback.py:186-188 (ledger.md, T8.2).
  if (const auto& constraints = dam->get_constraints()) {
    Eigen::VectorXd g_lb = iam->get_g_lb();
    Eigen::VectorXd g_ub = iam->get_g_ub();
    Eigen::Index row = 0;
    for (const auto& [name, item] : constraints->get_constraints()) {
      if (!item->active) continue;
      const auto ng = static_cast<Eigen::Index>(item->constraint->get_ng());
      g_lb.segment(row, ng) = item->constraint->get_lb();
      g_ub.segment(row, ng) = item->constraint->get_ub();
      row += ng;
    }
    iam->set_g_lb(g_lb);
    iam->set_g_ub(g_ub);
  }
  // The library does not check the sizes.
  if (spec.force_lb) {
    iam->set_force_lb(
        where.sized("force_lb", *spec.force_lb, nc, "nc of the dynamics"));
  }
  if (spec.force_ub) {
    iam->set_force_ub(
        where.sized("force_ub", *spec.force_ub, nc, "nc of the dynamics"));
  }
  // As Python: the box constraint is evaluated only when a bound is finite.
  iam->set_with_force_constraint(iam->get_force_lb().array().isFinite().any() ||
                                 iam->get_force_ub().array().isFinite().any());
  return iam;
}

}  // namespace agimus_controller_cpp

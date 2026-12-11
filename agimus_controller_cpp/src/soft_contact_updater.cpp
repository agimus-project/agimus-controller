// The soft-contact updater (cost_updater.hpp). Port of Python's
// DAMSoftContactAugmentedFwdDynamics.update and IAMSoftContactAugmented.update,
// PY/ocp/ocp_croco_generic_force_feedback.py:159-191,246-256.
#include <force_feedback_mpc/softcontact/dam-augmented.hpp>
#include <force_feedback_mpc/softcontact/dam1d-augmented.hpp>
#include <force_feedback_mpc/softcontact/iam-augmented.hpp>

#include "agimus_controller/cost_updater.hpp"
#include "soft_contact_node.hpp"

namespace agimus_controller {

Status apply(SoftContactUpdater& u,
             const WeightedTrajectoryPoint& point) noexcept {
  const EndEffectorInput* ee = find_ee_input(point, u.frame_name.view());
  if (ee == nullptr) return Status::kUnknownFrame;
  auto& dynamics = *u.dynamics;
  const bool with_tau_grav = dynamics.get_with_gravity_torque_reg();
  if (with_tau_grav && point.w_robot_effort.size() == 0) {
    return Status::kSizeMismatch;
  }
  // The library throws on negative weights: check them first.
  const auto w = ee->w_force.head<3>();
  if ((w.array() < 0.0).any() ||
      (with_tau_grav && point.w_robot_effort[0] < 0.0)) {
    return Status::kNegativeWeight;
  }
  // As Python, all three weights decide, whatever the contact's components.
  const bool active = w.cwiseAbs().sum() > 1e-9;
  for (std::size_t i = 0; i < u.axes.size(); ++i) {
    const auto k = static_cast<Eigen::Index>(i);
    u.force_buffer[k] = active ? ee->force.linear()[u.axes[i]] : 0.0;
    u.weight_buffer[k] = active ? w[u.axes[i]] : 0.0;
  }
  // As Python (#396): with f frozen out of contact, a measured f outside the
  // box would be an infeasibility the solver cannot fix.
  if (u.force_box) u.integrator->set_with_force_constraint(active);
  dynamics.set_active_contact(active);
  dynamics.set_with_force_cost(active);
  dynamics.set_force_des(u.force_buffer);
  dynamics.set_force_weight(u.weight_buffer);
  if (with_tau_grav) dynamics.set_tau_grav_weight(point.w_robot_effort[0]);
  return Status::kOk;
}

crocoddyl::CostModelSum* prepare_soft_contact_node(
    const std::shared_ptr<crocoddyl::ActionModelAbstract>& node,
    const Eigen::VectorXd& armature, NodeUpdater& updater) {
  auto iam = std::dynamic_pointer_cast<
      force_feedback_mpc::softcontact::IAMSoftContactAugmented>(node);
  if (iam == nullptr) return nullptr;
  auto& dynamics = *iam->get_differential();
  // As Python: the armature is set but `with_armature` stays false, so the
  // library ignores it (ledger.md, T8.2).
  dynamics.set_armature(armature);
  SoftContactUpdater u;
  u.dynamics = iam->get_differential();
  // The IAM's bounds are -inf/inf unless the OCP file gives some.
  u.force_box = iam->get_force_lb().array().isFinite().any() ||
                iam->get_force_ub().array().isFinite().any();
  u.integrator = iam;
  const auto& model =
      *std::static_pointer_cast<crocoddyl::StateMultibody>(dynamics.get_state())
           ->get_pinocchio();
  u.frame_name = FrameName(model.frames[dynamics.get_id()].name);
  const auto* one_d = dynamic_cast<
      force_feedback_mpc::softcontact::DAMSoftContact1DAugmentedFwdDynamics*>(
      &dynamics);
  if (one_d != nullptr) {
    u.axes = {static_cast<Eigen::Index>(one_d->get_type())};
  } else {
    u.axes = {0, 1, 2};
  }
  u.force_buffer = Eigen::VectorXd::Zero(dynamics.get_nc());
  u.weight_buffer = Eigen::VectorXd::Zero(dynamics.get_nc());
  updater.soft_contact = std::move(u);
  return dynamics.get_costs().get();
}

}  // namespace agimus_controller

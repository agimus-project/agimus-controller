#pragma once

#include <Eigen/Core>
#include <crocoddyl/core/fwd.hpp>

#include "agimus_controller/cost_updater.hpp"

namespace agimus_controller {

/// Setup. If `node` is a soft-contact node (soft_contact_euler), sets the
/// armature of its dynamics, stores its SoftContactUpdater in `updater` and
/// returns its costs; returns nullptr otherwise. Defined in
/// soft_contact_updater.cpp (AGIMUS_CONTROLLER_WITH_FORCE_FEEDBACK only).
crocoddyl::CostModelSum* prepare_soft_contact_node(
    const std::shared_ptr<crocoddyl::ActionModelAbstract>& node,
    const Eigen::VectorXd& armature, NodeUpdater& updater);

}  // namespace agimus_controller

// The force-feedback constructor of WarmStartShiftPreviousSolution
// (warm_start.hpp). Port of
// PY/warm_start_shift_previous_solution_force_feedback.py.
#include <crocoddyl-toml/build.hpp>
#include <crocoddyl/multibody/states/multibody.hpp>
#include <stdexcept>

#include "agimus_controller/ocp_definition.hpp"
#include "agimus_controller/warm_start.hpp"
#include "soft_contact_node.hpp"

namespace agimus_controller {

WarmStartShiftPreviousSolution::WarmStartShiftPreviousSolution(
    const RobotModels& robot_models, const OcpParams& params,
    const OcpFile& file)
    : WarmStartShiftPreviousSolution(params) {
  // The running model without its costs, as Python, nor its constraints:
  // neither changes the next state, and the model then needs no geometry.
  crocoddyl_toml::Document document = file.document;
  auto& model = document.models.at(file.definition.running_model);
  model.costs.clear();
  model.constraints.clear();
  const pinocchio::Model& robot = robot_models.robot_model();
  auto state = std::make_shared<crocoddyl::StateMultibody>(
      std::make_shared<pinocchio::Model>(robot));
  auto integrator = crocoddyl_toml::build_model(
      document, file.definition.running_model, {state, nullptr, nullptr}, dt_);
  NodeUpdater updater;  // for the contact's force axes only
  if (prepare_soft_contact_node(*integrator, robot_models.armature(),
                                updater) == nullptr) {
    throw std::invalid_argument(
        "WarmStartShiftPreviousSolution: the running model '" +
        file.definition.running_model +
        "' is not a soft-contact model (soft_contact_euler).");
  }
  force_axes_ = updater.soft_contact->axes;
  set_integrator(std::move(integrator), static_cast<std::size_t>(robot.nq),
                 static_cast<std::size_t>(robot.nv));
}

}  // namespace agimus_controller

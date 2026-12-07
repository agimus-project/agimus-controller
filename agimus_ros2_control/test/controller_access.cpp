// The test access that reads the solver's objects.
#include "controller_access.hpp"

#include <agimus_controller/mpc.hpp>
#include <agimus_controller/robot_models.hpp>
#include <crocoddyl/core/integrator/euler.hpp>
#include <crocoddyl/core/optctrl/shooting.hpp>
#include <crocoddyl/multibody/actions/free-fwddyn.hpp>
#include <pinocchio/algorithm/frames.hpp>

namespace agimus_ros2_control {

Eigen::Matrix3d AgimusControllerTestAccess::frame_rotation(
    const AgimusController& c, const std::string& frame,
    const Eigen::VectorXd& q) {
  const pinocchio::Model& model = c.core_->robot_models().robot_model();
  pinocchio::Data data(model);
  pinocchio::framesForwardKinematics(model, data, q);
  return data.oMf[model.getFrameId(frame)].rotation();
}

Status AgimusControllerTestAccess::set_reference(
    AgimusController& c,
    const std::vector<agimus_controller::WeightedTrajectoryPoint>& horizon) {
  std::vector<const agimus_controller::WeightedTrajectoryPoint*> pointers;
  for (const auto& p : horizon) pointers.push_back(&p);
  return c.core_->mpc().ocp().set_reference_weighted_trajectory(pointers);
}

pinocchio::SE3 AgimusControllerTestAccess::configured_placement(
    AgimusController& c, const std::string& name) {
  const auto& model = c.core_->robot_models().collision_model();
  return model.geometryObjects[model.getGeometryId(name)].placement;
}

double AgimusControllerTestAccess::collision_value(AgimusController& c,
                                                   const Eigen::VectorXd& x) {
  const auto& problem = c.core_->mpc().ocp().problem();
  const std::size_t n = problem->get_runningModels().size();
  problem->calc(std::vector<Eigen::VectorXd>(n + 1, x),
                std::vector<Eigen::VectorXd>(
                    n, Eigen::VectorXd::Zero(c.core_->mpc().ocp().nu())));
  const auto& euler = dynamic_cast<const crocoddyl::IntegratedActionDataEuler&>(
      *problem->get_runningDatas()[0]);
  const auto& dam =
      dynamic_cast<const crocoddyl::DifferentialActionDataFreeFwdDynamics&>(
          *euler.differential);
  return dam.constraints->constraints.at("collision")->residual->r[0];
}

}  // namespace agimus_ros2_control

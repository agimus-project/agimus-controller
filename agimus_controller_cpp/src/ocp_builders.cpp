#include "agimus_controller/ocp_builders.hpp"

#include <algorithm>
#include <crocoddyl-toml/build.hpp>
#include <crocoddyl-toml/constraint/residual.hpp>
#include <crocoddyl-toml/residual/frame_placement.hpp>
#include <crocoddyl-toml/residual/frame_rotation.hpp>
#include <crocoddyl-toml/residual/frame_translation.hpp>
#include <crocoddyl-toml/residual/frame_velocity.hpp>
#include <crocoddyl/core/activations/weighted-quadratic.hpp>
#include <crocoddyl/core/costs/cost-sum.hpp>
#include <crocoddyl/core/costs/residual.hpp>
#include <crocoddyl/core/integ-action-base.hpp>
#include <crocoddyl/core/integrator/euler.hpp>
#include <crocoddyl/core/residuals/control.hpp>
#include <crocoddyl/multibody/actions/free-fwddyn.hpp>
#include <crocoddyl/multibody/actuations/full.hpp>
#include <crocoddyl/multibody/residuals/frame-placement.hpp>
#include <crocoddyl/multibody/residuals/state.hpp>
#include <crocoddyl/multibody/states/multibody.hpp>
#include <memory>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "agimus_controller/ocp_definition.hpp"

#ifdef AGIMUS_CONTROLLER_WITH_COLMPC
#include <colmpc/multibody.hpp>
#endif
#ifdef AGIMUS_CONTROLLER_WITH_FORCE_FEEDBACK
#include "soft_contact_node.hpp"
#endif

namespace agimus_controller {
namespace {

void add_weighted_cost(
    crocoddyl::CostModelSum& costs, const char* name,
    const std::shared_ptr<crocoddyl::StateMultibody>& state,
    const std::shared_ptr<crocoddyl::ResidualModelAbstract>& residual) {
  auto activation = std::make_shared<crocoddyl::ActivationModelWeightedQuad>(
      Eigen::VectorXd::Ones(static_cast<Eigen::Index>(residual->get_nr())));
  costs.addCost(name,
                std::make_shared<crocoddyl::CostModelResidual>(
                    state, activation, residual),
                1.0);
}

void check_finalized(const OcpParams& params, const char* who) {
  if (params.n_controls <= 0 ||
      params.timesteps.size() != static_cast<std::size_t>(params.n_controls)) {
    throw std::invalid_argument(std::string(who) +
                                ": OcpParams must be finalized.");
  }
}

void check_armature(const RobotModels& robot_models, const char* who) {
  const auto nv = robot_models.robot_model().nv;
  if (robot_models.armature().size() != nv) {
    throw std::invalid_argument(
        std::string(who) + ": armature has size " +
        std::to_string(robot_models.armature().size()) +
        ", the robot model has nv = " + std::to_string(nv) + ".");
  }
}

// ---- build_models_from_toml -------------------------------------------------

constexpr const char* kFromToml = "build_models_from_toml";

bool contains(const std::vector<std::string>& names, const std::string& name) {
  return std::find(names.begin(), names.end(), name) != names.end();
}

bool is_collision_residual(const std::string& type) {
  return type == "colmpc_distance_collision" ||
         type == "colmpc_distance_collision2";
}

// True if a cost or a residual constraint of `model` is a collision residual:
// the residuals then need BuildContext::geometry.
bool uses_geometry(const crocoddyl_toml::ModelSpec& model) {
  for (const auto& [name, cost] : model.costs) {
    if (is_collision_residual(cost.residual.type)) return true;
  }
  for (const auto& [name, item] : model.constraints) {
    if (item.constraint.type == "residual" &&
        is_collision_residual(
            item.constraint.as<crocoddyl_toml::ResidualConstraintSpec>()
                .residual.type)) {
      return true;
    }
  }
  return false;
}

// colmpc's free forward dynamics: the state must then be colmpc's
// (ocp_files.md, Collision rules).
bool uses_colmpc_state(const crocoddyl_toml::ModelSpec& model) {
  return model.dynamics.type == "colmpc_free_fwd";
}

// colmpc_distance_collision2 reads the distances that colmpc_free_fwd
// computes: under other dynamics, a BuildError at the residual's table.
// crocoddyl-toml gives no dynamics type to a residual's build function, so
// the check is here, on the document.
void check_collision2_dynamics(const crocoddyl_toml::Document& doc,
                               const crocoddyl_toml::ModelSpec& model) {
  if (uses_colmpc_state(model)) return;
  auto check = [&](const crocoddyl_toml::TypedSpec& residual) {
    if (residual.type == "colmpc_distance_collision2") {
      crocoddyl_toml::Where(doc.source, residual)
          .fail(
              "needs dynamics = {type = \"colmpc_free_fwd\"} in its model, "
              "got \"" +
              model.dynamics.type + "\"");
    }
  };
  for (const auto& [name, cost] : model.costs) check(cost.residual);
  for (const auto& [name, item] : model.constraints) {
    if (item.constraint.type == "residual") {
      check(item.constraint.as<crocoddyl_toml::ResidualConstraintSpec>()
                .residual);
    }
  }
}

// One cost of a node's updater, resolved once from [agimus] and the template;
// make_cost_updater then runs it on each node.
struct UpdatedCost {
  std::string name;
  UpdateRule rule = UpdateRule::kState;
  std::string frame;  // fixed-frame rules and kVisualServoing
  bool frame_from_trajectory = false;
  std::size_t transform_index = 0;
};

// Where the errors of one template are reported.
std::string in_model(const std::string& model) {
  return std::string(kFromToml) + ": model '" + model + "': ";
}

const crocoddyl_toml::CostSpec& cost_spec(
    const crocoddyl_toml::ModelSpec& model, const std::string& model_name,
    const std::string& cost) {
  const auto it = model.costs.find(cost);
  if (it == model.costs.end()) {
    throw std::invalid_argument(in_model(model_name) + "no cost '" + cost +
                                "'.");
  }
  return it->second;
}

// The rule of `update` for a residual type (design.md, Cost updaters).
UpdateRule rule_of(const crocoddyl_toml::CostSpec& cost,
                   const std::string& model_name, const std::string& name) {
  const std::string& type = cost.residual.type;
  if (type == "state") return UpdateRule::kState;
  if (type == "control") return UpdateRule::kControl;
  if (type == "control_grav") return UpdateRule::kControlGrav;
  if (type == "frame_placement") return UpdateRule::kFramePlacement;
  if (type == "frame_translation") return UpdateRule::kFrameTranslation;
  if (type == "frame_rotation") return UpdateRule::kFrameRotation;
  if (type == "frame_velocity") return UpdateRule::kFrameVelocity;
  throw std::invalid_argument(in_model(model_name) + "cost '" + name +
                              "': residual type '" + type +
                              "' has no update rule.");
}

// The `frame` key of a frame residual, or "" for other residuals.
std::string frame_of(const crocoddyl_toml::CostSpec& cost) {
  const crocoddyl_toml::TypedSpec& r = cost.residual;
  if (r.type == "frame_placement") {
    return r.as<crocoddyl_toml::FramePlacementResidualSpec>().frame;
  }
  if (r.type == "frame_translation") {
    return r.as<crocoddyl_toml::FrameTranslationResidualSpec>().frame;
  }
  if (r.type == "frame_rotation") {
    return r.as<crocoddyl_toml::FrameRotationResidualSpec>().frame;
  }
  if (r.type == "frame_velocity") {
    return r.as<crocoddyl_toml::FrameVelocityResidualSpec>().frame;
  }
  return {};
}

// The index of the (world_frame, object_frame) pair in `transforms`, added
// if new (Python data.transforms.setdefault). The world frame must be a
// child of the universe with an identity placement
// (PY/ocp/ocp_croco_generic.py:478-486).
std::size_t transform_index(const VisualServoingSpec& vs,
                            const pinocchio::Model& model,
                            const std::string& model_name,
                            std::vector<TransformInput>& transforms) {
  const std::string where = in_model(model_name) + "visual servoing cost '" +
                            vs.cost + "': world frame '" + vs.world_frame +
                            "' ";
  if (!model.existFrame(vs.world_frame)) {
    throw std::invalid_argument(where + "is not in the robot model.");
  }
  const pinocchio::Frame& frame =
      model.frames[model.getFrameId(vs.world_frame)];
  if (frame.parentJoint != 0 || !frame.placement.isIdentity()) {
    throw std::invalid_argument(
        where + "must have parent joint 0 and an identity placement.");
  }
  const TransformInput input{FrameName(vs.world_frame),
                             FrameName(vs.object_frame)};
  for (std::size_t i = 0; i < transforms.size(); ++i) {
    if (transforms[i].parent == input.parent &&
        transforms[i].child == input.child) {
      return i;
    }
  }
  transforms.push_back(input);
  return transforms.size() - 1;
}

// The updated costs of one node, in the order of the [agimus] arrays
// (update, update_frame_from_trajectory, collision_weight_from_trajectory,
// visual_servoing). A cost listed twice keeps its first place and takes the
// rule of the later, more specific list.
std::vector<UpdatedCost> plan_node(const NodeDefinition& node,
                                   const crocoddyl_toml::ModelSpec& model,
                                   const std::string& model_name,
                                   const pinocchio::Model& robot,
                                   std::vector<TransformInput>& transforms) {
  std::vector<UpdatedCost> plan;
  auto entry = [&plan](const std::string& name) -> UpdatedCost& {
    for (UpdatedCost& u : plan) {
      if (u.name == name) return u;
    }
    plan.push_back({});
    plan.back().name = name;
    return plan.back();
  };
  for (const std::string& name : node.update) {
    const auto& cost = cost_spec(model, model_name, name);
    UpdatedCost& u = entry(name);
    u.rule = rule_of(cost, model_name, name);
    u.frame = frame_of(cost);
  }
  for (const std::string& name : node.update_frame_from_trajectory) {
    UpdatedCost& u = entry(name);
    u.rule = rule_of(cost_spec(model, model_name, name), model_name, name);
    u.frame.clear();
    u.frame_from_trajectory = true;
  }
  for (const std::string& name : node.collision_weight_from_trajectory) {
    cost_spec(model, model_name, name);
    UpdatedCost& u = entry(name);
    u.rule = UpdateRule::kCollisionWeight;
    u.frame.clear();
  }
  for (const VisualServoingSpec& vs : node.visual_servoing) {
    const auto& cost = cost_spec(model, model_name, vs.cost);
    UpdatedCost& u = entry(vs.cost);
    u.rule = UpdateRule::kVisualServoing;
    u.frame = frame_of(cost);
    u.frame_from_trajectory = false;
    u.transform_index = transform_index(vs, robot, model_name, transforms);
  }
  return plan;
}

crocoddyl::DifferentialActionModelFreeFwdDynamics& free_fwd_dynamics(
    crocoddyl::ActionModelAbstract& node, const std::string& model_name) {
  auto* integrated =
      dynamic_cast<crocoddyl::IntegratedActionModelAbstract*>(&node);
  auto* dynamics =
      integrated == nullptr
          ? nullptr
          : dynamic_cast<crocoddyl::DifferentialActionModelFreeFwdDynamics*>(
                integrated->get_differential().get());
  if (dynamics == nullptr) {
    throw std::invalid_argument(
        in_model(model_name) +
        "the armature needs an integrated free_fwd dynamics model, or "
        "soft-contact dynamics under soft_contact_euler.");
  }
  return *dynamics;
}

// Builds one node from its template, with its updaters and B10 at setup.
std::shared_ptr<crocoddyl::ActionModelAbstract> build_node(
    const OcpFile& file, const std::string& model_name,
    const std::vector<UpdatedCost>& plan,
    const std::vector<std::string>& published,
    const crocoddyl_toml::BuildContext& context,
    const Eigen::VectorXd& armature, double dt, NodeUpdater& updater) {
  auto node =
      crocoddyl_toml::build_model(file.document, model_name, context, dt);
  crocoddyl::CostModelSum* node_costs = nullptr;
#ifdef AGIMUS_CONTROLLER_WITH_FORCE_FEEDBACK
  node_costs = prepare_soft_contact_node(*node, armature, updater);
#endif
  if (node_costs == nullptr) {
    auto& dynamics = free_fwd_dynamics(*node, model_name);
    dynamics.set_armature(armature);
    node_costs = dynamics.get_costs().get();
  }
  crocoddyl::CostModelSum& costs = *node_costs;
  const pinocchio::Model& robot = *context.state->get_pinocchio();
  try {
    for (const UpdatedCost& u : plan) {
      updater.costs.push_back(make_cost_updater(
          u.rule, costs, u.name, robot, u.frame, u.frame_from_trajectory,
          u.transform_index, contains(published, u.name)));
    }
  } catch (const std::invalid_argument& e) {
    throw std::invalid_argument(in_model(model_name) + e.what());
  }
  // B10 for the costs without an updater: zero in the file, inactive from
  // the start (design.md, Cost updaters).
  std::vector<std::string> zero;
  for (const auto& [name, item] : costs.get_costs()) {
    const bool updated = std::any_of(
        plan.begin(), plan.end(),
        [&name = name](const UpdatedCost& u) { return u.name == name; });
    if (updated || !item->active || contains(published, name)) continue;
    const auto* activation =
        dynamic_cast<const crocoddyl::ActivationModelWeightedQuad*>(
            item->cost->get_activation().get());
    if (item->weight == 0.0 ||
        (activation != nullptr &&
         (activation->get_weights().array() == 0.0).all())) {
      zero.push_back(name);
    }
  }
  for (const std::string& name : zero) costs.changeCostStatus(name, false);
  return node;
}

}  // namespace

OcpModels build_goal_reaching_models(const RobotModels& robot_models,
                                     const OcpParams& params) {
  check_finalized(params, "build_goal_reaching_models");
  check_armature(robot_models, "build_goal_reaching_models");
  const pinocchio::Model& robot = robot_models.robot_model();

  auto state = std::make_shared<crocoddyl::StateMultibody>(
      std::make_shared<pinocchio::Model>(robot));
  auto actuation = std::make_shared<crocoddyl::ActuationModelFull>(state);
  const pinocchio::Model& model = *state->get_pinocchio();

  Eigen::VectorXd x_reference = Eigen::VectorXd::Zero(state->get_nx());
  x_reference.head(model.nq) = pinocchio::neutral(model);

  // One node: the costs share nothing between nodes (references differ).
  auto make_node = [&](bool terminal, double dt, NodeUpdater& updater) {
    auto costs = std::make_shared<crocoddyl::CostModelSum>(state);
    add_weighted_cost(
        *costs, "stateReg", state,
        std::make_shared<crocoddyl::ResidualModelState>(state, x_reference));
    if (!terminal) {
      add_weighted_cost(
          *costs, "ctrlReg", state,
          std::make_shared<crocoddyl::ResidualModelControl>(state));
    }
    add_weighted_cost(*costs, "goalTracking", state,
                      std::make_shared<crocoddyl::ResidualModelFramePlacement>(
                          state, 0, pinocchio::SE3::Identity()));

    updater.costs.push_back(
        make_cost_updater(UpdateRule::kState, *costs, "stateReg", model));
    if (!terminal) {
      updater.costs.push_back(
          make_cost_updater(UpdateRule::kControl, *costs, "ctrlReg", model));
    }
    updater.costs.push_back(make_cost_updater(
        UpdateRule::kFramePlacement, *costs, "goalTracking", model, {}, true));

    auto dam =
        std::make_shared<crocoddyl::DifferentialActionModelFreeFwdDynamics>(
            state, actuation, costs);
    dam->set_armature(robot_models.armature());
    return std::make_shared<crocoddyl::IntegratedActionModelEuler>(dam, dt);
  };

  OcpModels models;
  models.state = state;
  models.running.reserve(params.timesteps.size());
  models.running_updaters.reserve(params.timesteps.size());
  for (const double dt : params.timesteps) {
    NodeUpdater updater;
    models.running.push_back(make_node(false, dt, updater));
    models.running_updaters.push_back(std::move(updater));
  }
  models.terminal = make_node(true, 0.0, models.terminal_updater);
  return models;
}

OcpModels build_models_from_toml(const OcpFile& file,
                                 const RobotModels& robot_models,
                                 const OcpParams& params) {
  check_finalized(params, kFromToml);
  check_armature(robot_models, kFromToml);
  const OcpDefinition& def = file.definition;
  const crocoddyl_toml::Document& doc = file.document;
  const auto running_spec = doc.models.find(def.running_model);
  const auto terminal_spec = doc.models.find(def.terminal_model);
  if (running_spec == doc.models.end() || terminal_spec == doc.models.end()) {
    throw std::invalid_argument(in_model(running_spec == doc.models.end()
                                             ? def.running_model
                                             : def.terminal_model) +
                                "not in [models].");
  }

  const crocoddyl_toml::ModelSpec& running_model = running_spec->second;
  const crocoddyl_toml::ModelSpec& terminal_model = terminal_spec->second;
  check_collision2_dynamics(doc, running_model);
  check_collision2_dynamics(doc, terminal_model);

  OcpModels models;
  const bool colmpc_state =
      uses_colmpc_state(running_model) || uses_colmpc_state(terminal_model);
  if (colmpc_state || uses_geometry(running_model) ||
      uses_geometry(terminal_model)) {
    models.geometry = std::make_shared<pinocchio::GeometryModel>(
        robot_models.collision_model());
  }
  auto model = std::make_shared<pinocchio::Model>(robot_models.robot_model());
  std::shared_ptr<crocoddyl::StateMultibody> state;
  if (colmpc_state) {
#ifdef AGIMUS_CONTROLLER_WITH_COLMPC
    // colmpc's state shares the geometry model (design.md, OcpModels): the
    // pairs the residuals add and the placements Ocp::set_geometry_placement
    // sets are those its dynamics computes the distances of.
    state = std::make_shared<colmpc::StateMultibody>(model, models.geometry);
#endif
  } else {
    state = std::make_shared<crocoddyl::StateMultibody>(model);
  }
  models.state = state;
  // No actuation: the file gives it (ocp_files.md, Rulings from T7.3).
  const crocoddyl_toml::BuildContext context{state, nullptr, models.geometry};
  const pinocchio::Model& robot = *state->get_pinocchio();

  const std::vector<UpdatedCost> running_plan =
      plan_node(def.running, running_model, def.running_model, robot,
                models.input_transforms);
  const std::vector<UpdatedCost> terminal_plan =
      plan_node(def.terminal, terminal_model, def.terminal_model, robot,
                models.input_transforms);

  models.running.reserve(params.timesteps.size());
  models.running_updaters.reserve(params.timesteps.size());
  for (const double dt : params.timesteps) {
    NodeUpdater updater;
    models.running.push_back(build_node(file, def.running_model, running_plan,
                                        def.running.publish_residuals, context,
                                        robot_models.armature(), dt, updater));
    models.running_updaters.push_back(std::move(updater));
  }
  models.terminal = build_node(
      file, def.terminal_model, terminal_plan, def.terminal.publish_residuals,
      context, robot_models.armature(), 0.0, models.terminal_updater);
  // The contact force is part of the state; crocoddyl's ShootingProblem
  // rejects nodes whose state sizes differ.
  if (models.terminal_updater.soft_contact) {
    models.force_dim = static_cast<std::size_t>(
        models.terminal_updater.soft_contact->force_buffer.size());
  }

  // Debug references: updated costs, except collision weights (no reference)
  // and control_grav (r = u - g(q) has none; Python leaves it out too, #338).
  for (const UpdatedCost& u : running_plan) {
    if (u.rule != UpdateRule::kCollisionWeight &&
        u.rule != UpdateRule::kControlGrav) {
      models.reference_costs.push_back(u.name);
    }
  }
  models.residual_costs = def.running.publish_residuals;
  models.rolling_buffer = def.rolling_buffer;
  return models;
}

}  // namespace agimus_controller

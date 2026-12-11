#pragma once

#include "agimus_controller/ocp.hpp"
#include "agimus_controller/ocp_params.hpp"
#include "agimus_controller/robot_models.hpp"

namespace agimus_controller {

struct OcpFile;  // ocp_definition.hpp (which pulls in toml++)

/// Setup: the models of an OCP file (Python OCPCrocoGeneric), see
/// doc/ocp_files.md, "Building the horizon from the templates".
///
/// - Running node i is a new crocoddyl_toml::build_model of the [agimus]
///   running template with step `params.timesteps[i]`; the terminal node is
///   built from the terminal template with step 0. The state is a
///   crocoddyl StateMultibody over a copy of the reduced model, the actuation
///   comes from the file, and every differential model gets
///   `robot_models.armature()`.
/// - Geometry: a copy of `robot_models.collision_model()`, shared by
///   BuildContext and OcpModels::geometry, when a template has a collision
///   residual (colmpc types, P6); nullptr otherwise.
/// - Updaters (make_cost_updater): `update` takes the rule of the cost's
///   residual type (a frame rule keeps the residual's frame);
///   `update_frame_from_trajectory` the frame rule with the frame from the
///   trajectory; `visual_servoing` kVisualServoing with the index of its
///   (world_frame, object_frame) pair in OcpModels::input_transforms;
///   `collision_weight_from_trajectory` kCollisionWeight.
/// - reference_costs: the running node's updated costs except collision
///   ones, in the order of the [agimus] arrays (update,
///   update_frame_from_trajectory, collision_weight_from_trajectory,
///   visual_servoing; a cost listed twice keeps its first place).
///   residual_costs: `publish_residuals`, in its order; B10 never switches
///   these off. Other costs with zero weight in the file start inactive.
/// - rolling_buffer is copied; Ocp rejects it until T8.3.
///
/// Throws std::invalid_argument naming the model and cost (unfinalized
/// `params`, armature size, a cost or rule that does not fit, a visual
/// servoing world frame that is not a child of the universe with identity
/// placement) and lets crocoddyl_toml::BuildError through (unknown frame,
/// sizes).
OcpModels build_models_from_toml(const OcpFile& file,
                                 const RobotModels& robot_models,
                                 const OcpParams& params);

}  // namespace agimus_controller

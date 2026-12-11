#pragma once

#include <Eigen/Core>
#include <crocoddyl/core/fwd.hpp>
#include <cstddef>
#include <memory>
#include <optional>
#include <pinocchio/multibody/fwd.hpp>
#include <string_view>
#include <vector>

#include "agimus_controller/status.hpp"
#include "agimus_controller/trajectory_point.hpp"

namespace force_feedback_mpc::softcontact {
class DAMSoftContactAbstractAugmentedFwdDynamics;
class IAMSoftContactAugmented;
}  // namespace force_feedback_mpc::softcontact

namespace agimus_controller {

/// A frame pair (parent, child) whose transform the OCP needs as input
/// (visual servoing). Setup only.
struct TransformInput {
  FrameName parent, child;
};

/// One entry per OcpModels::input_transforms, sized at setup. An empty
/// optional is a cleared transform (Python None). std::optional<SE3> never
/// allocates.
using InputTransforms = std::vector<std::optional<pinocchio::SE3>>;

/// How a cost follows the reference trajectory (Python: the `update` methods
/// of PY/ocp/ocp_croco_generic.py). See design.md, "Cost updaters".
enum class UpdateRule {
  kState,             // ResidualModelState: [q; qdot], weights [w_q; w_qdot]
  kControl,           // ResidualModelControl: robot_effort, w_robot_effort
  kControlGrav,       // ResidualModelControlGrav: weights only (B4)
  kFramePlacement,    // ResidualModelFramePlacement: ee.pose, ee.w_pose
  kFrameTranslation,  // ResidualModelFrameTranslation: translation, w_pose[:3]
  kFrameRotation,     // ResidualModelFrameRotation: rotation, w_pose[3:]
  kFrameVelocity,     // ResidualModelFrameVelocity: ee.twist, ee.w_twist
  kVisualServoing,    // ResidualModelFramePlacement: T * ee.pose, ee.w_pose
  kCollisionWeight,   // any residual: the item's weight w_collision_avoidance
};

/// Updates one cost of one node. Everything is resolved at setup by
/// make_cost_updater(); apply() only writes through the cached pointers.
struct CostUpdater {
  UpdateRule rule = UpdateRule::kState;
  // Shared with the cost model. apply() only dereferences them: no reference
  // count changes in the real-time loop.
  std::shared_ptr<crocoddyl::CostItem> item;  // weight and active flag
  std::shared_ptr<crocoddyl::ResidualModelAbstract> residual;  // cast per rule
  /// nullptr if the activation is not weighted-quad: weights are then ignored.
  std::shared_ptr<crocoddyl::ActivationModelWeightedQuad> activation;
  /// Fixed frame: the key into ee_inputs (for kVisualServoing, the robot
  /// frame + "_vs"). Frame from the trajectory: the name of the residual's
  /// current frame, used as a cache key.
  FrameName frame_name;
  pinocchio::FrameIndex frame_id = 0;
  bool frame_from_trajectory = false;  // Python non-Static residuals
  std::size_t transform_index = 0;     // kVisualServoing
  /// Model whose frames a trajectory-driven frame name is looked up in.
  std::shared_ptr<const pinocchio::Model> model;
  /// B10 may change `item->active`. False when the cost was inactive at
  /// setup (the OCP file's choice): the updater then never activates it.
  /// False too for a cost whose residual is published (never switched off).
  bool toggles_active = true;
  /// Storage sized at setup: crocoddyl's setters take `const VectorXd&`, so
  /// fixed-size or concatenated values are assembled here (no temporaries).
  Eigen::VectorXd reference_buffer;  // kState: [q; qdot]
  Eigen::VectorXd weights_buffer;    // the weights the rule writes
};

/// Updates the soft-contact dynamics of one node (force feedback, Python
/// DAMSoftContactAugmentedFwdDynamics.update): the desired force and its
/// weights from the end-effector input of the contact frame, the gravity
/// torque weight, and the force box of the node (Python
/// IAMSoftContactAugmented.update). Built by build_models_from_toml.
struct SoftContactUpdater {
  std::shared_ptr<force_feedback_mpc::softcontact::
                      DAMSoftContactAbstractAugmentedFwdDynamics>
      dynamics;
  std::shared_ptr<force_feedback_mpc::softcontact::IAMSoftContactAugmented>
      integrator;
  /// The OCP file bounds the force (force_lb/force_ub): the box constraint
  /// is then on for the nodes in contact only.
  bool force_box = false;
  FrameName frame_name;  // the key into ee_inputs
  /// The force components the contact has: {0, 1, 2} in 3D, the axis in 1D.
  std::vector<Eigen::Index> axes;
  Eigen::VectorXd force_buffer, weight_buffer;  // nc, sized at setup
};

/// The updaters of one node (one per updated cost, and the soft contact if
/// its dynamics have one).
struct NodeUpdater {
  std::vector<CostUpdater> costs;
  std::optional<SoftContactUpdater> soft_contact;
};

/// Setup: builds the updater of the cost `cost_name` of `costs`.
///
/// - `model` is the pinocchio model of the residual's state (pass
///   `state->get_pinocchio()`).
/// - Frame rules (kFramePlacement, kFrameTranslation, kFrameRotation,
///   kFrameVelocity): give either `frame` (Python `*Static`, the residual
///   must already point at that frame; empty: the residual's frame) or
///   `frame_from_trajectory = true` (Python non-Static: the point holds one
///   end effector, whose frame the residual follows) with an empty `frame`.
/// - kVisualServoing: `frame` is the robot frame of the residual (empty: the
///   residual's); the input read is `frame + "_vs"`, transformed by
///   `transform_index`.
/// - Other rules take no frame.
///
/// B10 at setup: an active cost whose effective weight is zero (scalar weight
/// 0, or all its weighted-quad weights 0) is made inactive with
/// `changeCostStatus`. A cost already inactive is never activated.
/// `never_switch_off` (a cost in OcpModels::residual_costs, whose published
/// residual must stay current): B10 leaves the cost as it is, at setup and
/// in apply() (`toggles_active` false).
///
/// Throws std::invalid_argument naming the cost if it does not exist, if its
/// residual does not match the rule, or if the frame arguments are wrong.
CostUpdater make_cost_updater(UpdateRule rule, crocoddyl::CostModelSum& costs,
                              std::string_view cost_name,
                              std::shared_ptr<const pinocchio::Model> model,
                              std::string_view frame = {},
                              bool frame_from_trajectory = false,
                              std::size_t transform_index = 0,
                              bool never_switch_off = false);

/// Writes the references and weights of `point` into the costs of one node,
/// then applies B10: a cost whose effective weight is zero is made inactive
/// through `CostItem::active` (never `changeCostStatus`, which allocates),
/// and active again once a weight is non-zero.
///
/// Returns at the first failing cost (the costs before it are updated):
/// - kUnknownFrame: a fixed frame is not in `point.ee_inputs`, or a
///   trajectory frame is not in the model;
/// - kSizeMismatch: a frame from the trajectory with not exactly one
///   ee_input, or a point vector not sized like the residual;
/// - kMissingTransform: kVisualServoing with a cleared transform and
///   non-zero weights (Python's assert).
/// The failing cost itself is left unchanged.
/// @rt apply
Status apply(NodeUpdater& node, const WeightedTrajectoryPoint& point,
             const InputTransforms& transforms) noexcept;

/// Writes the contact force of `point` into the soft-contact dynamics, as
/// Python: with non-zero force weights (w_force[:3], all three directions),
/// the contact and its force cost are on, with the desired force and weights
/// of the contact's components; otherwise both are off, with zero force and
/// weights. With gravity torque regularization, its weight is
/// w_robot_effort[0]. Returns kUnknownFrame if the contact frame is not in
/// `point.ee_inputs`, kSizeMismatch if w_robot_effort is empty and needed,
/// kNegativeWeight for a negative weight; the dynamics are then unchanged.
/// Only with AGIMUS_CONTROLLER_WITH_FORCE_FEEDBACK.
/// @rt apply_soft_contact
Status apply(SoftContactUpdater& updater,
             const WeightedTrajectoryPoint& point) noexcept;

}  // namespace agimus_controller

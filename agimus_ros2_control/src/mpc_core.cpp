#include "agimus_ros2_control/mpc_core.hpp"

#include <agimus_controller/mpc.hpp>
#include <agimus_controller/ocp_builders.hpp>
#include <agimus_controller/ocp_definition.hpp>
#include <agimus_controller/robot_models.hpp>
#include <agimus_controller/warm_start.hpp>
#include <algorithm>
// get_package_share_directory is gone in rolling; humble has only it.
#if __has_include(<ament_index_cpp/get_package_share_path.hpp>)
#include <ament_index_cpp/get_package_share_path.hpp>
#else
#include <ament_index_cpp/get_package_share_directory.hpp>
#endif
#include <crocoddyl/core/optctrl/shooting.hpp>
#include <force_feedback_mpc/softcontact/dam-augmented.hpp>
#include <iterator>
#include <numeric>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/multibody/data.hpp>
#include <stdexcept>

#include "agimus_ros2_control/agimus_ros2_control_parameters.hpp"

namespace agimus_ros2_control {

using namespace agimus_controller;

// The horizon's length in steps of dt: sum of factors[i] * n_steps[i].
int horizon_in_dt(const OcpParams& p) noexcept {
  const auto& seq = p.dt_factor_n_seq;
  return std::inner_product(seq.factors.begin(), seq.factors.end(),
                            seq.n_steps.begin(), 0);
}

/// `package://<pkg>/<path>` through ament_index (throws if <pkg> is not
/// found), anything else as a plain path.
std::string resolve_package_uri(const std::string& uri) {
  const std::string prefix = "package://";
  if (uri.rfind(prefix, 0) != 0) return uri;
  const std::string rest = uri.substr(prefix.size());
  const std::size_t slash = rest.find('/');
  const std::string path = slash == std::string::npos ? "" : rest.substr(slash);
  const std::string package = rest.substr(0, slash);
#if __has_include(<ament_index_cpp/get_package_share_path.hpp>)
  return ament_index_cpp::get_package_share_path(package).string() + path;
#else
  return ament_index_cpp::get_package_share_directory(package) + path;
#endif
}

std::vector<std::string> non_empty(const std::vector<std::string>& names) {
  std::vector<std::string> out;
  std::copy_if(names.begin(), names.end(), std::back_inserter(out),
               [](const std::string& n) { return !n.empty(); });
  return out;
}

/// A soft-contact OCP's force: how the sensor's becomes
/// RobotState::contact_force.
struct MpcCore::Contact {
  explicit Contact(const pinocchio::Model& model) : data(model) {}
  pinocchio::FrameIndex sensor_frame = 0;   // force_torque_sensor.frame
  pinocchio::FrameIndex contact_frame = 0;  // the soft contact's frame
  /// The OCP's force is in the contact frame's axes (ref = local), else in
  /// the world's (local_world_aligned, world).
  bool local = true;
  Eigen::Index axis = -1;  // 1D: the contact's axis; 3D: -1
  pinocchio::Data data;    // the reduced model's, for the solver thread
};

MpcCore::MpcCore(const Params& params, std::string robot_urdf, std::string srdf,
                 std::string env_urdf, const char*& step) {
  step = "robot models";
  RobotModelParameters robot;
  robot.robot_urdf = std::move(robot_urdf);
  robot.srdf = std::move(srdf);
  robot.env_urdf = std::move(env_urdf);
  robot.moving_joint_names = params.moving_joint_names;
  // As LFC: the free flyer moves, listed or not.
  if (params.free_flyer &&
      std::count(robot.moving_joint_names.begin(),
                 robot.moving_joint_names.end(), "root_joint") == 0) {
    robot.moving_joint_names.push_back("root_joint");
  }
  robot.q0 = Eigen::Map<const Eigen::VectorXd>(
      params.q0.data(), static_cast<Eigen::Index>(params.q0.size()));
  robot.free_flyer = params.free_flyer;
  robot.collision_as_capsule = params.collision_as_capsule;
  robot.self_collision = params.self_collision;
  robot.armature = Eigen::Map<const Eigen::VectorXd>(
      params.ocp.armature.data(),
      static_cast<Eigen::Index>(params.ocp.armature.size()));
  if (robot.moving_joint_names.size() == params.moving_joint_names.size() + 1 &&
      robot.armature.size() > 0) {
    // The free flyer appended above: one armature value per moving
    // joint, 0 for it (the user lists the armature of their joints).
    robot.armature.conservativeResize(robot.armature.size() + 1);
    robot.armature.tail<1>().setZero();
  }
  for (const auto& name : non_empty(params.collision_pairs_names)) {
    const auto& pair = params.collision_pairs_names_map.at(name);
    robot.collision_pairs.emplace_back(pair.first, pair.second);
  }
  robot.robot_attachment_frame = params.robot_attachment_frame;
  robot_models_ = std::make_unique<RobotModels>(std::move(robot));
  const pinocchio::Model& model = robot_models_->robot_model();

  step = "OCP file";
  const OcpFile file =
      load_ocp_file(resolve_package_uri(params.ocp.definition_file));

  step = "OCP parameters";
  OcpParams ocp_params;
  ocp_params.dt = params.ocp.dt;
  ocp_params.dt_factor_n_seq.factors.assign(
      params.ocp.dt_factor_n_seq.factors.begin(),
      params.ocp.dt_factor_n_seq.factors.end());
  ocp_params.dt_factor_n_seq.n_steps.assign(
      params.ocp.dt_factor_n_seq.n_steps.begin(),
      params.ocp.dt_factor_n_seq.n_steps.end());
  ocp_params.horizon_size = static_cast<int>(params.ocp.horizon_size);
  ocp_params.solver_iters = static_cast<int>(params.ocp.max_iter);
  ocp_params.callbacks = params.ocp.activate_callback;
  ocp_params.qp_iters = static_cast<int>(params.ocp.max_qp_iter);
  ocp_params.use_debug_data = params.publish_debug_data;
  ocp_params.n_threads = static_cast<int>(params.ocp.n_threads);
  ocp_params.max_solve_time = params.ocp.max_solve_time;
  ocp_params.termination_tolerance = params.ocp.termination_tolerance;
  ocp_params.finalize();

  step = "OCP models";
  OcpModels models = build_models_from_toml(file, *robot_models_, ocp_params);
  const bool soft_contact = models.force_dim > 0;
  const std::string& ocp_file = params.ocp.definition_file;
  if (soft_contact && params.constant_delay) {
    // Mpc::integrate does not advance the contact force.
    throw std::invalid_argument(
        "constant_delay is not supported with a soft-contact OCP (" + ocp_file +
        ")");
  }

  step = "force-torque sensor";
  if (soft_contact) {
    const auto& sensor = params.force_torque_sensor;
    if (sensor.name.empty()) {
      throw std::invalid_argument("the soft-contact OCP " + ocp_file +
                                  " needs force_torque_sensor.name");
    }
    if (!model.existFrame(sensor.frame)) {
      throw std::invalid_argument("force_torque_sensor.frame '" + sensor.frame +
                                  "' is not a frame of the reduced model");
    }
    // Running node 0 gives x0, whose force the warm start takes from the
    // state.
    const auto& soft = models.running_updaters.at(0).soft_contact;
    if (!soft) {
      throw std::invalid_argument("the running model has no soft contact");
    }
    contact_ = std::make_unique<Contact>(model);
    contact_->sensor_frame = model.getFrameId(sensor.frame);
    contact_->contact_frame = soft->dynamics->get_id();
    contact_->local = soft->dynamics->get_ref() == pinocchio::LOCAL;
    if (soft->axes.size() == 1) contact_->axis = soft->axes[0];
  }

  step = "OCP";
  auto ocp = std::make_shared<Ocp>(std::move(models), ocp_params);

  step = "warm start";
  warm_start_ = soft_contact ? std::make_shared<WarmStartShiftPreviousSolution>(
                                   *robot_models_, ocp_params, file)
                             : std::make_shared<WarmStartShiftPreviousSolution>(
                                   *robot_models_, ocp_params);

  step = "trajectory buffer";
  std::copy_if(model.names.begin() + 1, model.names.end(),
               std::back_inserter(joint_names_),
               [](const std::string& n) { return n != "root_joint"; });
  const auto capacity = static_cast<std::size_t>(params.buffer_capacity);
  if (params.trajectory_buffer == "standard") {
    // Two horizons, counted in steps of dt (integers: no rounding edge).
    const auto min_capacity =
        static_cast<std::size_t>(2 * horizon_in_dt(ocp_params));
    if (capacity < min_capacity) {
      throw std::invalid_argument(
          "buffer_capacity " + std::to_string(capacity) +
          " is below two horizons: at least " + std::to_string(min_capacity) +
          " points needed");
    }
  }
  auto buffer = std::make_shared<TrajectoryBuffer>(
      ocp_params.dt_factor_n_seq, capacity,
      params.trajectory_buffer == "standard" ? BufferMode::kSliding
                                             : BufferMode::kConstant,
      make_trajectory_point(model.nq, model.nv));

  step = "MPC";
  mpc_ = std::make_unique<Mpc>(ocp, warm_start_, buffer);
}

MpcCore::~MpcCore() = default;

Eigen::Index MpcCore::nq() const { return robot_models_->robot_model().nq; }
Eigen::Index MpcCore::nv() const { return robot_models_->robot_model().nv; }
std::size_t MpcCore::nu() const {
  return static_cast<std::size_t>(mpc_->ocp().nu());
}
std::size_t MpcCore::ndx() const { return mpc_->ocp().problem()->get_ndx(); }
double MpcCore::total_time() const { return mpc_->ocp().params().total_time; }

pinocchio::GeomIndex MpcCore::collision_geometry_index(
    const std::string& name) const {
  return mpc_->ocp().geometry_index(name, pinocchio::COLLISION);
}

std::vector<std::pair<std::string, std::string>> MpcCore::input_transforms()
    const {
  std::vector<std::pair<std::string, std::string>> pairs;
  for (const auto& t : mpc_->ocp().input_transforms()) {
    pairs.emplace_back(std::string(t.parent.view()),
                       std::string(t.child.view()));
  }
  return pairs;
}

const OcpResults& MpcCore::results() const { return mpc_->ocp().results(); }
const MpcDebugData& MpcCore::debug_data() const { return mpc_->debug_data(); }

Status MpcCore::push_back(const WeightedTrajectoryPoint& point) noexcept {
  return mpc_->push_back(point);
}

std::size_t MpcCore::buffer_size() const noexcept {
  return mpc_->buffer().size();
}

bool MpcCore::has_horizons(double ratio) const noexcept {
  return static_cast<double>(mpc_->buffer().size()) >=
         ratio * horizon_in_dt(mpc_->ocp().params());
}

bool MpcCore::start_up(const RobotState& state) {
  return agimus_controller::start_up(*mpc_, *warm_start_, state,
                                     robot_models_->robot_model());
}

MpcCore::Level MpcCore::keep_level() noexcept {
  if (has_horizons(1.5)) return Level::kOk;
  const TrajectoryBuffer& buffer = mpc_->buffer();
  if (has_horizons(1.0) && buffer.has_horizon()) return Level::kLow;
  // Not empty: a solve leaves at least a horizon minus one point.
  (void)mpc_->push_back(buffer.back());
  return Level::kEmpty;
}

Status MpcCore::run(const RobotState& state) noexcept {
  return mpc_->run(state, state.time);
}

Status MpcCore::integrate(RobotState& state,
                          const Eigen::VectorXd& u) noexcept {
  return mpc_->integrate(state, u);
}

void MpcCore::set_contact_force(RobotState& state,
                                const Eigen::Vector3d& measured) noexcept {
  Contact& c = *contact_;
  const pinocchio::Model& model = robot_models_->robot_model();
  pinocchio::forwardKinematics(model, c.data, state.q);
  // The world's axes, then the contact frame's for ref = local (as
  // force_feedback_mpc's soft-contact dynamics).
  Eigen::Vector3d force =
      pinocchio::updateFramePlacement(model, c.data, c.sensor_frame)
          .rotation() *
      measured;
  if (c.local) {
    force = pinocchio::updateFramePlacement(model, c.data, c.contact_frame)
                .rotation()
                .transpose() *
            force;
  }
  if (c.axis >= 0) {
    const double along = force[c.axis];
    force.setZero();
    force[c.axis] = along;
  }
  state.contact_force = force;
}

void MpcCore::set_input_transform(
    std::size_t i, const std::optional<pinocchio::SE3>& transform) noexcept {
  if (transform) {
    mpc_->ocp().set_input_transform(i, *transform);
  } else {
    mpc_->ocp().clear_input_transform(i);
  }
}

void MpcCore::set_geometry_placement(pinocchio::GeomIndex index,
                                     const pinocchio::SE3& placement) noexcept {
  mpc_->ocp().set_geometry_placement(index, placement, pinocchio::COLLISION);
}

}  // namespace agimus_ros2_control

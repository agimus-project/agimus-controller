#pragma once

#include <Eigen/Core>
#include <agimus_controller/status.hpp>
#include <agimus_controller/trajectory_point.hpp>
#include <cstddef>
#include <memory>
#include <optional>
#include <pinocchio/multibody/fwd.hpp>
#include <pinocchio/spatial/se3.hpp>
#include <string>
#include <utility>
#include <vector>

namespace agimus_controller {
class Mpc;
class RobotModels;
class WarmStartShiftPreviousSolution;
struct OcpResults;
struct MpcDebugData;
}  // namespace agimus_controller

namespace agimus_ros2_control {

struct Params;

/// The entries of `names` but the empty ones (R4: the Python node's [""]).
std::vector<std::string> non_empty(const std::vector<std::string>& names);

/// The controller's solver side: the robot models, the OCP, its warm start,
/// the MPC and the soft contact's kinematics. It includes no ROS header and
/// agimus_controller.cpp no solver header, so that neither translation unit
/// needs both (compile memory).
class MpcCore {
 public:
  /// Setup: the robot models from the descriptions (env_urdf empty: no
  /// environment), then the OCP and the MPC. `step` names the part being
  /// built, for the caller's error message. Throws std::exception.
  MpcCore(const Params& params, std::string robot_urdf, std::string srdf,
          std::string env_urdf, const char*& step);
  ~MpcCore();

  // Setup.
  /// The joints in the reduced model's order, without the free flyer: LFC's
  /// order, and RobotState's.
  const std::vector<std::string>& joint_names() const { return joint_names_; }
  Eigen::Index nq() const;
  Eigen::Index nv() const;
  std::size_t nu() const;
  std::size_t ndx() const;
  double total_time() const;
  bool soft_contact() const { return contact_ != nullptr; }
  pinocchio::GeomIndex collision_geometry_index(const std::string& name) const;
  /// Ocp::input_transforms() as (parent, child) frame names.
  std::vector<std::pair<std::string, std::string>> input_transforms() const;
  agimus_controller::Mpc& mpc() { return *mpc_; }
  const agimus_controller::RobotModels& robot_models() const {
    return *robot_models_;
  }

  // Solver thread (start_up excepted, which allocates).
  const agimus_controller::OcpResults& results() const;
  const agimus_controller::MpcDebugData& debug_data() const;
  agimus_controller::Status push_back(
      const agimus_controller::WeightedTrajectoryPoint& point) noexcept;
  std::size_t buffer_size() const noexcept;
  /// Python buffer_has_enough_data: buffer length * dt >= ratio * total_time.
  bool has_horizons(double ratio) const noexcept;
  /// Once per activation. True if the start-up solve converged.
  bool start_up(const agimus_controller::RobotState& state);
  enum class Level { kOk, kLow, kEmpty };
  /// The buffer level, as the Python node. Python's horizon is total_time / dt
  /// points but Mpc::run needs one more (has_horizon): without it, the buffer
  /// would stall one point short and stop the controls. kEmpty pads it with
  /// its last point.
  Level keep_level() noexcept;
  agimus_controller::Status run(
      const agimus_controller::RobotState& state) noexcept;
  agimus_controller::Status integrate(agimus_controller::RobotState& state,
                                      const Eigen::VectorXd& u) noexcept;
  /// `measured` (sensor frame) into state.contact_force, in the OCP's frame
  /// and axes (forward kinematics at state.q). Soft contact only.
  void set_contact_force(agimus_controller::RobotState& state,
                         const Eigen::Vector3d& measured) noexcept;
  /// nullopt clears it.
  void set_input_transform(
      std::size_t i, const std::optional<pinocchio::SE3>& transform) noexcept;
  void set_geometry_placement(pinocchio::GeomIndex index,
                              const pinocchio::SE3& placement) noexcept;

 private:
  struct Contact;  // mpc_core.cpp
  std::unique_ptr<agimus_controller::RobotModels> robot_models_;
  std::shared_ptr<agimus_controller::WarmStartShiftPreviousSolution>
      warm_start_;
  std::unique_ptr<agimus_controller::Mpc> mpc_;
  std::unique_ptr<Contact> contact_;  // null: no soft contact
  std::vector<std::string> joint_names_;
};

}  // namespace agimus_ros2_control

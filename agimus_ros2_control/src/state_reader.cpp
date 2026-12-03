#include "agimus_ros2_control/state_reader.hpp"

#include <cmath>
#include <control_toolbox/filters.hpp>
#include <optional>
#include <utility>

#include "agimus_ros2_control/ros_versions.hpp"

namespace agimus_ros2_control {

constexpr Eigen::Index kBasePose = 7;
constexpr Eigen::Index kBaseTwist = 6;
static_assert(static_cast<Eigen::Index>(kBaseInterfaceNames.size()) ==
              kBasePose + kBaseTwist);

std::optional<double> value_of(
    const hardware_interface::LoanedStateInterface& interface) {
#if CONTROLLER_INTERFACE_VERSION_AT_LEAST(4, 27, 0)
  return interface.get_optional();
#else
  return interface.get_value();
#endif
}

StateReader::StateReader(std::vector<std::string> joint_names, bool free_flyer,
                         std::string base_state_prefix,
                         double velocity_filter_coefficient)
    : joint_names_(std::move(joint_names)),
      free_flyer_(free_flyer),
      base_state_prefix_(std::move(base_state_prefix)),
      alpha_(velocity_filter_coefficient) {
  for (const auto& joint : joint_names_) {
    for (const char* type : {"/position", "/velocity", "/effort"}) {
      names_.push_back(joint + type);
    }
  }
#if CONTROLLER_INTERFACE_VERSION_AT_LEAST(4, 0, 0)
  // Jazzy+: the base comes from state interfaces; Humble: from references.
  if (free_flyer_) {
    for (const char* name : kBaseInterfaceNames) {
      names_.push_back(base_state_prefix_ + "/" + name);
    }
  }
#endif
  values_.assign(names_.size(), 0.0);
  velocity_ = Eigen::VectorXd::Zero(joint_names_.size());
}

bool ForceSensor::read_force(Eigen::Vector3d& force) const noexcept {
  // The name constructor orders force.x, .y, .z first.
  if (state_interfaces_.size() < 3) return false;
  Eigen::Vector3d f;
  for (Eigen::Index i = 0; i < 3; ++i) {
    const auto value = value_of(state_interfaces_[static_cast<std::size_t>(i)]);
    if (!value || std::isnan(*value)) return false;
    f[i] = *value;
  }
  force = f;
  return true;
}

std::vector<std::string> StateReader::state_interface_names() const {
  return names_;
}

bool StateReader::assign(
    const std::vector<hardware_interface::LoanedStateInterface>& interfaces) {
  index_.clear();
  for (const auto& name : names_) {
    std::size_t i = 0;
    while (i < interfaces.size() && interfaces[i].get_name() != name) ++i;
    if (i == interfaces.size()) {
      index_.clear();
      return false;
    }
    index_.push_back(i);
  }
  return true;
}

bool StateReader::read(
    const std::vector<hardware_interface::LoanedStateInterface>& interfaces,
    const double* base_references, agimus_controller::RobotState& state,
    Eigen::VectorXd& joint_effort) noexcept {
  const Eigen::Index nj = static_cast<Eigen::Index>(joint_names_.size());
  const Eigen::Index nq = nj + (free_flyer_ ? kBasePose : 0);
  const Eigen::Index nv = nj + (free_flyer_ ? kBaseTwist : 0);
  if (index_.size() != names_.size() || state.q.size() != nq ||
      state.v.size() != nv || joint_effort.size() != nj) {
    return false;
  }
  const double* base = base_references;
  if (free_flyer_ && base == nullptr) {
    if (names_.size() !=
        static_cast<std::size_t>(3 * nj + kBasePose + kBaseTwist)) {
      return false;  // Humble: no base state interface
    }
    base = values_.data() + 3 * nj;
  }
  // Read everything first so that `state` is untouched on failure.
  for (std::size_t k = 0; k < index_.size(); ++k) {
    if (index_[k] >= interfaces.size()) return false;
    const auto value = value_of(interfaces[index_[k]]);
    if (!value) return false;
    values_[k] = *value;
  }

  // Processing of LFC read_state_from_references() (linear-feedback-controller
  // src/linear_feedback_controller_ros.cpp, 235c551): positions and efforts
  // copied, joint velocities smoothed against velocity_ (zero before the
  // first read, as LFC's setZero), base twist copied unfiltered.
  const Eigen::Index q0 = free_flyer_ ? kBasePose : 0;
  const Eigen::Index v0 = free_flyer_ ? kBaseTwist : 0;
  for (Eigen::Index j = 0; j < nj; ++j) {
    state.q[q0 + j] = values_[3 * j];
    velocity_[j] =
        filters::exponentialSmoothing(values_[3 * j + 1], velocity_[j], alpha_);
    state.v[v0 + j] = velocity_[j];
    joint_effort[j] = values_[3 * j + 2];
  }
  if (free_flyer_) {
    for (Eigen::Index i = 0; i < kBasePose; ++i) state.q[i] = base[i];
    for (Eigen::Index i = 0; i < kBaseTwist; ++i) {
      state.v[i] = base[kBasePose + i];
    }
  }
  return true;
}

}  // namespace agimus_ros2_control

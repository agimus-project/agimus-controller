#pragma once

// hardware_interface 6 (rolling): a StateInterface owns its value, no longer
// a pointer to the test's double; write copies the double into it.
#include <hardware_interface/handle.hpp>
#include <memory>
#include <string>

#include "agimus_ros2_control/ros_versions.hpp"

namespace agimus_ros2_control {

inline std::shared_ptr<hardware_interface::StateInterface> make_state_interface(
    const std::string& prefix, const std::string& name, double* value) {
#if CONTROLLER_INTERFACE_VERSION_AT_LEAST(6, 0, 0)
  auto i = std::make_shared<hardware_interface::StateInterface>(prefix, name);
  (void)i->set_value(*value);
  return i;
#else
  return std::make_shared<hardware_interface::StateInterface>(prefix, name,
                                                              value);
#endif
}

inline void write(hardware_interface::StateInterface& i, double value) {
#if CONTROLLER_INTERFACE_VERSION_AT_LEAST(6, 0, 0)
  (void)i.set_value(value);
#else
  (void)i;
  (void)value;
#endif
}

}  // namespace agimus_ros2_control

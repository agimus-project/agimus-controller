#pragma once

// Private. LFC's switch (linear_feedback_controller handle_ros_versions.hpp),
// built on controller_interface's own version macro. Guarded: LFC's header
// defines the same name.
#include <controller_interface/version.h>

#ifndef CONTROLLER_INTERFACE_VERSION_AT_LEAST
#define CONTROLLER_INTERFACE_VERSION_AT_LEAST(major, minor, patch) \
  CONTROLLER_INTERFACE_VERSION_GTE(major, minor, patch)
#endif

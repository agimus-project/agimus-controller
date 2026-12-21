#pragma once

// Private. LFC's switch (linear_feedback_controller handle_ros_versions.hpp),
// built on controller_interface's own version macro. Guarded: LFC's header
// defines the same name.
#include <controller_interface/version.h>

#ifndef CONTROLLER_INTERFACE_VERSION_AT_LEAST
#define CONTROLLER_INTERFACE_VERSION_AT_LEAST(major, minor, patch) \
  CONTROLLER_INTERFACE_VERSION_GTE(major, minor, patch)
#endif

// realtime_tools 4 (rolling) dropped trylock and msg_; 2 (humble) has only
// them. With them, presize sizes msg_ once, so the copies never allocate.
// AGIMUS_REALTIME_TOOLS_LOCK_API: CMakeLists.txt.
#include <realtime_tools/realtime_publisher.hpp>

namespace agimus_ros2_control {

template <class Msg>
void presize(realtime_tools::RealtimePublisher<Msg>& p, const Msg& m) {
#if AGIMUS_REALTIME_TOOLS_LOCK_API
  p.lock();
  p.msg_ = m;
  p.unlock();
#else
  // shortcut: msg_ is private, the first publish allocates; until
  // realtime_tools can size it without publishing.
  (void)p;
  (void)m;
#endif
}

/// @rt try_publish, once presize ran (with the lock API)
template <class Msg>
bool try_publish(realtime_tools::RealtimePublisher<Msg>& p,
                 const Msg& m) noexcept {
#if AGIMUS_REALTIME_TOOLS_LOCK_API
  if (!p.trylock()) return false;
  p.msg_ = m;
  p.unlockAndPublish();
  return true;
#else
  return p.try_publish(m);
#endif
}

}  // namespace agimus_ros2_control

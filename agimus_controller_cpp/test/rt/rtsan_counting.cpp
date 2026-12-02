// RTSan build (AGIMUS_CONTROLLER_RTSAN): replaces allocation_hook.cpp, whose
// malloc would clash with RTSan's interceptors. Nothing is counted: RTSan
// itself aborts on an allocation, lock or blocking call inside CHECK_RT_SAFE
// (rt_guard.hpp runs the statement in a [[clang::nonblocking]] lambda).

#include "agimus_controller/testing/rt_check.hpp"

namespace agimus_controller::test {

void start_counting() noexcept {}
AllocationCount stop_counting() noexcept { return {}; }
AllocationCount current_count() noexcept { return {}; }

}  // namespace agimus_controller::test

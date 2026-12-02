#include <fcntl.h>
#include <sys/wait.h>
#include <unistd.h>

#include <Eigen/Core>
#include <csignal>

#include "agimus_controller/testing/rt_check.hpp"

namespace agimus_controller::test {

ScopedRtGuard::ScopedRtGuard(bool forbid_eigen_malloc) noexcept
    : forbid_eigen_malloc_(forbid_eigen_malloc) {
#ifdef EIGEN_RUNTIME_NO_MALLOC
  if (forbid_eigen_malloc_) {
    eigen_malloc_was_allowed_ = Eigen::internal::is_malloc_allowed();
    Eigen::internal::set_is_malloc_allowed(false);
  }
#endif
  start_counting();
}

ScopedRtGuard::~ScopedRtGuard() {
  stop_counting();
#ifdef EIGEN_RUNTIME_NO_MALLOC
  if (forbid_eigen_malloc_) {
    Eigen::internal::set_is_malloc_allowed(eigen_malloc_was_allowed_);
  }
#endif
}

bool aborts(void (*fn)(void*), void* context) {
  const pid_t pid = fork();
  if (pid == 0) {
    // Child: default SIGABRT handling (doctest installs its own) and no
    // assertion message on the test output.
    std::signal(SIGABRT, SIG_DFL);
    const int devnull = open("/dev/null", O_WRONLY);
    if (devnull >= 0) {
      dup2(devnull, STDERR_FILENO);
    }
    fn(context);
    _exit(0);
  }
  int status = 0;
  if (pid < 0 || waitpid(pid, &status, 0) != pid) {
    return false;
  }
  return WIFSIGNALED(status) && WTERMSIG(status) == SIGABRT;
}

#ifdef AGIMUS_RTSAN
// Replaces allocation_hook.cpp. Nothing is counted: RTSan itself aborts on an
// allocation, lock or blocking call inside CHECK_RT_SAFE (rt_guard.hpp).
void start_counting() noexcept {}
AllocationCount stop_counting() noexcept { return {}; }
AllocationCount current_count() noexcept { return {}; }
#endif

}  // namespace agimus_controller::test

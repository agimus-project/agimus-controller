#pragma once

// Real-time test harness. See doc/rt_safety.md. Installed with the static
// library agimus_controller_cpp::rt_check (the allocation hook), for doctest or
// GoogleTest: include the framework's header before this one.
//
// CHECK_RT_SAFE(stmt)   stmt must not allocate or free (counted by the hook in
//                       allocation_hook.cpp). An Eigen allocation in code
//                       compiled with EIGEN_RUNTIME_NO_MALLOC aborts instead.
// CHECK_RT_SAFE_KNOWN_VIOLATION(stmt)  as CHECK_RT_SAFE, for a statement with a
//                       known third-party allocation (doc/rt_safety.md, Known
//                       violations): it only counts, without forbidding Eigen
//                       allocations, so that Eigen code compiled into the test
//                       reports instead of aborting the process. Use it only
//                       in tests marked doctest::may_fail().
// CHECK_ALLOCATES(stmt) stmt must allocate or free (negative tests).
// CHECK_ABORTS(stmt)    stmt must abort (Eigen asserts); runs in a fork. The
//                       statement cannot use the test's local variables.
//
// Never put test assertions inside these statements: the frameworks allocate.
// AGIMUS_RT_ABORT_ON_ALLOC=1 aborts on the first counted allocation, to get a
// backtrace under gdb.
//
// RTSan build (AGIMUS_RTSAN): CHECK_RT_SAFE runs its statement in a
// [[clang::nonblocking]] lambda, so RealtimeSanitizer aborts on allocations,
// locks and blocking system calls; nothing is counted (rtsan_counting.cpp).

#include <cstddef>

namespace agimus_controller::test {

struct AllocationCount {
  std::size_t calls = 0;
  std::size_t bytes = 0;
};

// Implemented in allocation_hook.cpp. Counting is per thread.
void start_counting() noexcept;
AllocationCount stop_counting() noexcept;
AllocationCount current_count() noexcept;

/// Counts allocations of this thread while alive and, unless told otherwise,
/// forbids Eigen allocations (EIGEN_RUNTIME_NO_MALLOC builds).
class ScopedRtGuard {
 public:
  explicit ScopedRtGuard(bool forbid_eigen_malloc = true) noexcept;
  ~ScopedRtGuard();
  ScopedRtGuard(const ScopedRtGuard&) = delete;
  ScopedRtGuard& operator=(const ScopedRtGuard&) = delete;

  std::size_t allocations() const noexcept { return current_count().calls; }
  std::size_t bytes() const noexcept { return current_count().bytes; }

 private:
  bool forbid_eigen_malloc_ = true;
  bool eigen_malloc_was_allowed_ = true;
};

/// Runs `fn` in a forked child with stderr silenced; true if the child was
/// killed by SIGABRT.
bool aborts(void (*fn)(void*), void* context);

}  // namespace agimus_controller::test

// The report: doctest's CHECK_MESSAGE or GoogleTest's EXPECT_TRUE. Without a
// framework (the library's own sources), no CHECK_* macro is defined.
#if defined(DOCTEST_VERSION)
#define AGIMUS_RT_EXPECT_(cond, message) CHECK_MESSAGE(cond, message)
#elif defined(EXPECT_TRUE)
#define AGIMUS_RT_EXPECT_(cond, message) EXPECT_TRUE(cond) << message
#endif

#define AGIMUS_RT_COUNT_FORBID_(count_var, forbid_eigen, ...)                \
  ::agimus_controller::test::AllocationCount count_var;                      \
  {                                                                          \
    ::agimus_controller::test::ScopedRtGuard agimus_rt_guard_(forbid_eigen); \
    __VA_ARGS__;                                                             \
    count_var = ::agimus_controller::test::current_count();                  \
  }

#ifdef AGIMUS_RTSAN
#define AGIMUS_RT_NONBLOCKING_(...) \
  [&]() [[clang::nonblocking]] { __VA_ARGS__; }()
#else
#define AGIMUS_RT_NONBLOCKING_(...) __VA_ARGS__
#endif

#define AGIMUS_RT_COUNT_(count_var, ...) \
  AGIMUS_RT_COUNT_FORBID_(count_var, true, __VA_ARGS__)

#ifdef AGIMUS_RT_EXPECT_
#define CHECK_RT_SAFE(...)                                                     \
  do {                                                                         \
    AGIMUS_RT_COUNT_(agimus_rt_count_, AGIMUS_RT_NONBLOCKING_(__VA_ARGS__))    \
    AGIMUS_RT_EXPECT_(agimus_rt_count_.calls == 0u,                            \
                      "RT violation in `" #__VA_ARGS__ "`: "                   \
                          << agimus_rt_count_.calls << " allocation call(s), " \
                          << agimus_rt_count_.bytes << " bytes");              \
  } while (0)

#define CHECK_RT_SAFE_KNOWN_VIOLATION(...)                          \
  do {                                                              \
    AGIMUS_RT_COUNT_FORBID_(agimus_rt_count_, false, __VA_ARGS__)   \
    AGIMUS_RT_EXPECT_(                                              \
        agimus_rt_count_.calls == 0u,                               \
        "RT violation (known, third party) in `" #__VA_ARGS__ "`: " \
            << agimus_rt_count_.calls << " allocation call(s), "    \
            << agimus_rt_count_.bytes << " bytes");                 \
  } while (0)

#define CHECK_ALLOCATES(...)                                           \
  do {                                                                 \
    AGIMUS_RT_COUNT_(agimus_rt_count_, __VA_ARGS__)                    \
    AGIMUS_RT_EXPECT_(agimus_rt_count_.calls > 0u,                     \
                      "expected an allocation in `" #__VA_ARGS__ "`"); \
  } while (0)

#define CHECK_ABORTS(...)                                          \
  do {                                                             \
    auto agimus_rt_fn_ = [](void*) { __VA_ARGS__; };               \
    AGIMUS_RT_EXPECT_(                                             \
        ::agimus_controller::test::aborts(agimus_rt_fn_, nullptr), \
        "expected `" #__VA_ARGS__ "` to abort");                   \
  } while (0)
#endif  // AGIMUS_RT_EXPECT_

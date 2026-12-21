#pragma once

#include <array>
#include <atomic>

namespace agimus_ros2_control {

/// Hands the latest value of one writer thread to one reader thread, without a
/// lock. The writer owns one slot (back), the reader another (front); the
/// third (middle) changes hands only through one atomic exchange, so the two
/// threads never touch the same slot. Never allocates after construction.
template <class T>
class TripleBuffer {
 public:
  /// Setup: three copies of `prototype`.
  explicit TripleBuffer(const T& prototype)
      : slots_{prototype, prototype, prototype} {}

  /// Writer: the slot to fill.
  /// @rt TripleBuffer::back
  T& back() noexcept { return slots_[back_]; }

  /// Writer: hands back() over as the latest value; back() is then another
  /// slot, with stale content.
  /// @rt TripleBuffer::publish
  void publish() noexcept { back_ = middle_.exchange(back_ | kFresh) & kIndex; }

  /// Reader: makes the latest published value front(). False, front()
  /// unchanged, if none was published since the last take.
  /// @rt TripleBuffer::take
  bool take() noexcept {
    // Only take() clears kFresh: once seen, it stays until the exchange.
    if ((middle_.load() & kFresh) == 0) return false;
    front_ = middle_.exchange(front_) & kIndex;
    return true;
  }

  /// Reader: the value taken last (the prototype before the first take).
  const T& front() const noexcept { return slots_[front_]; }

 private:
  static constexpr int kIndex = 3;  // the middle slot's index
  static constexpr int kFresh = 4;  // published, not taken yet
  std::array<T, 3> slots_;
  int back_ = 0;   // the writer's
  int front_ = 1;  // the reader's
  // Its seq_cst exchanges order the slots' contents: the writer's writes
  // happen before the reader's exchange that takes the slot, and the reader's
  // reads before the writer's exchange that gets it back.
  std::atomic<int> middle_{2};
};

}  // namespace agimus_ros2_control

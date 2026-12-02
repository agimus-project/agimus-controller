#pragma once

#include <agimus_controller/trajectory_point.hpp>
#include <atomic>
#include <cstddef>
#include <realtime_tools/lock_free_queue.hpp>
#include <vector>

namespace agimus_ros2_control {

/// Preallocated trajectory points handed from one producer thread (the
/// mpc_input subscription) to one consumer thread (the solver) without lock or
/// allocation: two lock-free single-producer single-consumer queues of slot
/// indices, the published slots and the free ones.
class InputSlots {
 public:
  /// Setup: `capacity` slots, each a copy of `prototype` (sized by
  /// make_trajectory_point), all free.
  InputSlots(std::size_t capacity,
             const agimus_controller::WeightedTrajectoryPoint& prototype);

  /// Producer: a free slot to write into, or nullptr (counted in dropped())
  /// when every slot is published.
  /// @rt InputSlots::acquire
  agimus_controller::WeightedTrajectoryPoint* acquire() noexcept;

  /// Producer: hands a slot from acquire() to the consumer.
  /// @rt InputSlots::publish
  void publish(agimus_controller::WeightedTrajectoryPoint* slot) noexcept;

  /// Producer: gives back a slot from acquire() unpublished (a point that
  /// could not be converted) and counts it in dropped().
  /// @rt InputSlots::drop
  void drop(agimus_controller::WeightedTrajectoryPoint* slot) noexcept;

  /// Consumer: calls `f(const WeightedTrajectoryPoint&)` on each published
  /// slot, in publication order, then frees it. Returns the number drained.
  /// @rt InputSlots::drain
  template <class F>
  std::size_t drain(F&& f) noexcept {
    std::size_t n = 0;
    std::size_t i = 0;
    while (published_.pop(i)) {
      f(static_cast<const agimus_controller::WeightedTrajectoryPoint&>(
          slots_[i]));
      // Cannot fail: there are as many places as slots.
      (void)free_.push(i);
      ++n;
    }
    return n;
  }

  /// Points dropped by the producer. Any thread.
  std::size_t dropped() const noexcept {
    return dropped_.load(std::memory_order_relaxed);
  }

 private:
  using Queue = realtime_tools::LockFreeSPSCQueue<std::size_t>;

  std::vector<agimus_controller::WeightedTrajectoryPoint> slots_;
  Queue published_;  // producer -> consumer
  Queue free_;       // consumer -> producer
  // A dropped slot stays with the producer: pushing it to free_ would make the
  // producer a second producer of that queue.
  std::size_t spare_ = kNone;
  std::atomic<std::size_t> dropped_{0};

  static constexpr std::size_t kNone = static_cast<std::size_t>(-1);
};

}  // namespace agimus_ros2_control

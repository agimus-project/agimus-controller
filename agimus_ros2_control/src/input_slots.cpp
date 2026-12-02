#include "agimus_ros2_control/input_slots.hpp"

namespace agimus_ros2_control {

using agimus_controller::WeightedTrajectoryPoint;

InputSlots::InputSlots(std::size_t capacity,
                       const WeightedTrajectoryPoint& prototype)
    : slots_(capacity, prototype), published_(capacity), free_(capacity) {
  for (std::size_t i = 0; i < capacity; ++i) {
    (void)free_.push(i);
  }
}

WeightedTrajectoryPoint* InputSlots::acquire() noexcept {
  std::size_t i = spare_;
  if (i != kNone) {
    spare_ = kNone;
  } else if (!free_.pop(i)) {
    dropped_.fetch_add(1, std::memory_order_relaxed);
    return nullptr;
  }
  return &slots_[i];
}

void InputSlots::publish(WeightedTrajectoryPoint* slot) noexcept {
  // Cannot fail: there are as many places as slots.
  (void)published_.push(static_cast<std::size_t>(slot - slots_.data()));
}

void InputSlots::drop(WeightedTrajectoryPoint* slot) noexcept {
  spare_ = static_cast<std::size_t>(slot - slots_.data());
  dropped_.fetch_add(1, std::memory_order_relaxed);
}

}  // namespace agimus_ros2_control

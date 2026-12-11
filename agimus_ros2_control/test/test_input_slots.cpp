#include <gtest/gtest.h>

#include <agimus_controller/testing/rt_check.hpp>
#include <vector>

#include "agimus_ros2_control/input_slots.hpp"

using agimus_controller::make_trajectory_point;
using agimus_controller::WeightedTrajectoryPoint;
using agimus_ros2_control::InputSlots;

namespace agimus_ros2_control {

bool publish_id(InputSlots& slots, int id) {
  WeightedTrajectoryPoint* p = slots.acquire();
  if (p == nullptr) return false;
  p->id = id;
  slots.publish(p);
  return true;
}

std::vector<int> drain_ids(InputSlots& slots) {
  std::vector<int> ids;
  slots.drain([&](const WeightedTrajectoryPoint& p) { ids.push_back(p.id); });
  return ids;
}

TEST(InputSlots, DrainsInOrder) {
  InputSlots slots(4, make_trajectory_point(7, 7));
  for (int id : {1, 2, 3}) ASSERT_TRUE(publish_id(slots, id));
  EXPECT_EQ(drain_ids(slots), (std::vector<int>{1, 2, 3}));
  EXPECT_TRUE(drain_ids(slots).empty());
  // The drained slots are free again, and the slots keep their sizes.
  for (int id : {4, 5, 6, 7}) ASSERT_TRUE(publish_id(slots, id));
  std::vector<int> ids;
  slots.drain([&](const WeightedTrajectoryPoint& p) {
    ids.push_back(p.id);
    EXPECT_EQ(p.q.size(), 7);
  });
  EXPECT_EQ(ids, (std::vector<int>{4, 5, 6, 7}));
  EXPECT_EQ(slots.dropped(), 0u);
}

TEST(InputSlots, DropsWhenFull) {
  InputSlots slots(2, make_trajectory_point(7, 7));
  ASSERT_TRUE(publish_id(slots, 1));
  ASSERT_TRUE(publish_id(slots, 2));
  EXPECT_EQ(slots.acquire(), nullptr);
  EXPECT_EQ(slots.dropped(), 1u);
  EXPECT_EQ(drain_ids(slots), (std::vector<int>{1, 2}));
  // A dropped slot (a point that could not be converted) is reused.
  WeightedTrajectoryPoint* p = slots.acquire();
  ASSERT_NE(p, nullptr);
  slots.drop(p);
  EXPECT_EQ(slots.dropped(), 2u);
  EXPECT_TRUE(drain_ids(slots).empty());
  ASSERT_TRUE(publish_id(slots, 3));
  ASSERT_TRUE(publish_id(slots, 4));
  EXPECT_EQ(slots.acquire(), nullptr);
  EXPECT_EQ(drain_ids(slots), (std::vector<int>{3, 4}));
}

TEST(InputSlots, NoAllocationOnAcquirePublishDrain) {
  InputSlots slots(3, make_trajectory_point(7, 7));
  WeightedTrajectoryPoint* p = nullptr;
  int sum = 0;
  std::size_t n = 0;
  CHECK_RT_SAFE(p = slots.acquire());
  ASSERT_NE(p, nullptr);
  p->id = 5;
  CHECK_RT_SAFE(slots.publish(p));
  CHECK_RT_SAFE(
      n = slots.drain([&](const WeightedTrajectoryPoint& q) { sum += q.id; }));
  EXPECT_EQ(n, 1u);
  EXPECT_EQ(sum, 5);
  CHECK_RT_SAFE(p = slots.acquire());
  CHECK_RT_SAFE(slots.drop(p));
  for (int i = 0; i < 3; ++i) ASSERT_TRUE(publish_id(slots, i));
  CHECK_RT_SAFE(p = slots.acquire());  // full
  EXPECT_EQ(p, nullptr);
}

// The check itself sees an allocation. Volatile: the compiler may elide a
// new/delete pair whose pointer does not escape.
static int* volatile g_sink = nullptr;
TEST(InputSlots, AllocationCheckSeesAnAllocation) {
  CHECK_ALLOCATES(g_sink = new int(1); delete g_sink);
}

}  // namespace agimus_ros2_control

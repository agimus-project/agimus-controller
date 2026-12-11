#include <gmock/gmock.h>

#include <algorithm>
#include <atomic>
#include <thread>
#include <vector>

#include "agimus_ros2_control/triple_buffer.hpp"

using agimus_ros2_control::TripleBuffer;

TEST(TripleBuffer, TakesNothingBeforePublish) {
  TripleBuffer<int> buffer(7);
  EXPECT_FALSE(buffer.take());
  EXPECT_EQ(buffer.front(), 7);
  buffer.back() = 1;
  buffer.publish();
  buffer.back() = 2;
  buffer.publish();
  ASSERT_TRUE(buffer.take());
  EXPECT_EQ(buffer.front(), 2);  // the latest only
  EXPECT_FALSE(buffer.take());
  EXPECT_EQ(buffer.front(), 2);
}

// One writer fills every element of a slot with k, the reader checks that
// each slot it takes holds a single k (none torn) and that k never decreases.
TEST(TripleBuffer, OneWriterOneReaderNoTornSlot) {
  constexpr long kWrites = 200000;
  TripleBuffer<std::vector<long>> buffer(std::vector<long>(256, 0));
  std::atomic<bool> done{false};
  std::thread writer([&] {
    for (long k = 1; k <= kWrites; ++k) {
      std::vector<long>& slot = buffer.back();
      std::fill(slot.begin(), slot.end(), k);
      buffer.publish();
    }
    done = true;
  });
  long last = 0;
  long taken = 0;
  long torn = 0;
  for (;;) {
    // Read before take: once the writer is done, a failed take means its last
    // write was taken already.
    const bool writer_done = done;
    if (!buffer.take()) {
      if (writer_done) break;
      continue;
    }
    const std::vector<long>& slot = buffer.front();
    if (std::count(slot.begin(), slot.end(), slot.front()) !=
        static_cast<long>(slot.size())) {
      ++torn;
    }
    EXPECT_GE(slot.front(), last);
    last = slot.front();
    ++taken;
  }
  writer.join();
  EXPECT_EQ(torn, 0);
  EXPECT_GT(taken, 1);
  EXPECT_EQ(last, kWrites);  // the last write is always taken
}

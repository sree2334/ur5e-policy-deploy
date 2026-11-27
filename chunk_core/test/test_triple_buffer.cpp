#include <gtest/gtest.h>

#include <atomic>
#include <thread>

#include "chunk_core/triple_buffer.hpp"
#include "chunk_core/types.hpp"

using chunk_core::TripleBuffer;

TEST(TripleBuffer, NothingToReadBeforePublish) {
  TripleBuffer<int> buf;
  EXPECT_FALSE(buf.update());
}

TEST(TripleBuffer, ReadsLatestValueOnly) {
  TripleBuffer<int> buf;
  for (int v : {1, 2, 3}) {
    buf.write_slot() = v;
    buf.publish();
  }
  ASSERT_TRUE(buf.update());
  EXPECT_EQ(buf.read(), 3);    // 1 and 2 were overwritten: latest-value semantics
  EXPECT_FALSE(buf.update());  // nothing new since
  EXPECT_EQ(buf.read(), 3);    // the front slot stays stable for the consumer
}

TEST(TripleBuffer, ConsumerSlotIsNeverOverwrittenByProducer) {
  TripleBuffer<int> buf;
  buf.write_slot() = 10;
  buf.publish();
  ASSERT_TRUE(buf.update());
  const int* front = &buf.read();
  for (int v = 0; v < 10; ++v) {  // producer keeps going while the consumer reads
    buf.write_slot() = 100 + v;
    EXPECT_NE(&buf.write_slot(), front);
    buf.publish();
  }
  EXPECT_EQ(*front, 10);
}

// A torn read would show up as a chunk whose fields disagree with each other.
// Run this under ThreadSanitizer in CI.
TEST(TripleBuffer, ConcurrentProducerConsumerNeverTears) {
  TripleBuffer<chunk_core::ActionChunk> buf;
  constexpr std::uint64_t kN = 20000;
  std::atomic<bool> done{false};

  std::thread producer([&] {
    for (std::uint64_t i = 1; i <= kN; ++i) {
      auto& c = buf.write_slot();
      c.seq = i;
      c.steps = 10;
      c.joints = 6;
      for (std::size_t s = 0; s < c.steps; ++s) {
        c.actions[s].fill(static_cast<double>(i));
      }
      buf.publish();
    }
    done.store(true, std::memory_order_release);
  });

  std::uint64_t last_seq = 0;
  std::uint64_t reads = 0;
  while (true) {
    const bool finished = done.load(std::memory_order_acquire);
    if (buf.update()) {
      const auto& c = buf.read();
      ASSERT_GT(c.seq, last_seq) << "sequence went backwards";
      for (std::size_t s = 0; s < c.steps; ++s) {
        for (std::size_t j = 0; j < c.joints; ++j) {
          ASSERT_EQ(c.actions[s][j], static_cast<double>(c.seq)) << "torn read";
        }
      }
      last_seq = c.seq;
      ++reads;
    } else if (finished) {
      break;
    }
  }
  producer.join();
  EXPECT_EQ(last_seq, kN) << "consumer must eventually see the final value";
  EXPECT_GT(reads, 0u);
}

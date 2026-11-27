// Proves the control-tick path never touches the heap. An allocation inside a 1 kHz loop
// can take microseconds to milliseconds (it may take a lock or page-fault), so a single one
// is a deadline miss waiting to happen.
#include <gtest/gtest.h>

#include <atomic>
#include <cstdlib>
#include <new>

#include "chunk_core/executor.hpp"
#include "chunk_core/triple_buffer.hpp"

namespace {
std::atomic<bool> g_armed{false};
std::atomic<int> g_allocations{0};
}  // namespace

// Replace the global allocator for this test binary only.
void* operator new(std::size_t n) {
  if (g_armed.load(std::memory_order_relaxed)) g_allocations.fetch_add(1);
  if (void* p = std::malloc(n == 0 ? 1 : n)) return p;
  throw std::bad_alloc();
}
void operator delete(void* p) noexcept { std::free(p); }
void operator delete(void* p, std::size_t) noexcept { std::free(p); }

using namespace chunk_core;

TEST(RealTime, UpdatePathDoesNotAllocate) {
  for (auto strategy : {Strategy::kSwitchOnArrival, Strategy::kLatencySkip, Strategy::kCrossFade,
                        Strategy::kTemporalEnsemble}) {
    ExecutorConfig cfg;
    cfg.strategy = strategy;
    cfg.max_velocity.fill(3.0);
    cfg.max_acceleration.fill(20.0);
    // Heap-allocate the big objects up front, as the controller does in on_configure().
    auto ex = std::make_unique<ChunkExecutor>(cfg);
    auto buf = std::make_unique<TripleBuffer<ActionChunk>>();
    ex->reset(JointVec{});

    g_allocations = 0;
    g_armed = true;
    for (std::int64_t t = 0; t < 5'000'000'000; t += 1'000'000) {
      if (t % 100'000'000 == 0) {  // a new chunk every 100 ms, produced and consumed
        auto& c = buf->write_slot();
        c.t0_ns = t - 50'000'000;
        c.step_ns = 33'000'000;
        c.steps = 50;
        c.joints = 6;
        buf->publish();
      }
      const ActionChunk* fresh = buf->update() ? &buf->read() : nullptr;
      ex->update(t, fresh);
    }
    g_armed = false;
    EXPECT_EQ(g_allocations.load(), 0) << "strategy " << static_cast<int>(strategy);
  }
}

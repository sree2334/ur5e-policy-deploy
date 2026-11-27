// Worst-case cost of one control tick per strategy. Prints p50 / p99 / max in microseconds.
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <memory>
#include <vector>

#include "chunk_core/executor.hpp"

using namespace chunk_core;

int main() {
  const char* names[] = {"switch_on_arrival", "latency_skip", "cross_fade", "temporal_ensemble"};
  for (int s = 0; s < 4; ++s) {
    ExecutorConfig cfg;
    cfg.strategy = static_cast<Strategy>(s);
    cfg.max_velocity.fill(3.0);
    cfg.max_acceleration.fill(20.0);
    auto ex = std::make_unique<ChunkExecutor>(cfg);
    ex->reset(JointVec{});
    ActionChunk c;
    c.step_ns = 33'000'000;
    c.steps = 100;  // ACT-sized chunks: worst case for ensembling
    c.joints = 6;
    constexpr int kTicks = 200000;
    std::vector<double> us(kTicks);
    for (int i = 0; i < kTicks; ++i) {
      const std::int64_t t = static_cast<std::int64_t>(i) * 1'000'000;
      const bool fresh = (i % 100 == 0);
      if (fresh) c.t0_ns = t - 80'000'000;
      const auto a = std::chrono::steady_clock::now();
      ex->update(t, fresh ? &c : nullptr);
      const auto b = std::chrono::steady_clock::now();
      us[i] = std::chrono::duration<double, std::micro>(b - a).count();
    }
    std::sort(us.begin(), us.end());
    std::printf("%-18s p50 %.2f us  p99 %.2f us  max %.2f us\n", names[s], us[kTicks / 2],
                us[kTicks * 99 / 100], us.back());
  }
}

// Runs every execution strategy on the same synthetic chunk stream and prints a CSV of the
// 1 kHz command for joint 0, plus per-strategy error and jump statistics on stderr.
//
// The stream imitates a policy tracking q(t) = 0.5 sin(2 pi 0.4 t): a 50-step chunk at 30 Hz
// arrives every 300 ms, planned from an observation that is 150 ms old, and each chunk is off
// by a random constant (+-0.06 rad) because consecutive chunks of a real policy disagree.
#include <cmath>
#include <cstdio>
#include <memory>
#include <random>

#include "chunk_core/executor.hpp"

using namespace chunk_core;

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr std::int64_t kMs = 1'000'000;
double reference(std::int64_t t_ns) { return 0.5 * std::sin(2 * kPi * 0.4 * t_ns * 1e-9); }
}  // namespace

int main() {
  constexpr std::int64_t kDuration = 4000 * kMs, kPeriod = 300 * kMs, kLatency = 150 * kMs;
  constexpr int kStrategies = 4;
  const char* names[kStrategies] = {"switch_on_arrival", "latency_skip", "cross_fade",
                                    "temporal_ensemble"};
  std::unique_ptr<ChunkExecutor> ex[kStrategies];
  for (int s = 0; s < kStrategies; ++s) {
    ExecutorConfig cfg;
    cfg.strategy = static_cast<Strategy>(s);
    cfg.joints = 1;
    ex[s] = std::make_unique<ChunkExecutor>(cfg);
    ex[s]->reset(JointVec{});
  }
  std::mt19937 rng(7);
  std::uniform_real_distribution<double> offset(-0.06, 0.06);
  double sq_err[kStrategies] = {}, max_jump[kStrategies] = {}, prev[kStrategies] = {};
  long samples = 0;
  ActionChunk chunk;
  chunk.joints = 1;
  chunk.steps = 50;
  chunk.step_ns = 33'333'333;

  std::printf("t_s,reference");
  for (const char* n : names) std::printf(",%s", n);
  std::printf("\n");
  for (std::int64_t t = 0; t <= kDuration; t += kMs) {
    const bool fresh = t >= kLatency && (t - kLatency) % kPeriod == 0;
    if (fresh) {
      chunk.seq++;
      chunk.t0_ns = t - kLatency;
      const double b = offset(rng);
      for (std::size_t i = 0; i < chunk.steps; ++i)
        chunk.actions[i][0] =
            reference(chunk.t0_ns + static_cast<std::int64_t>(i) * chunk.step_ns) + b;
    }
    std::printf("%.3f,%.5f", t * 1e-9, reference(t));
    for (int s = 0; s < kStrategies; ++s) {
      const double q = ex[s]->update(t, fresh ? &chunk : nullptr)[0];
      std::printf(",%.5f", q);
      if (t >= 1000 * kMs) {  // skip the start-up second
        sq_err[s] += (q - reference(t)) * (q - reference(t));
        max_jump[s] = std::fmax(max_jump[s], std::fabs(q - prev[s]));
      }
      prev[s] = q;
    }
    if (t >= 1000 * kMs) ++samples;
    std::printf("\n");
  }
  for (int s = 0; s < kStrategies; ++s)
    std::fprintf(stderr, "%-18s rms_error_mrad %.1f  max_step_mrad %.2f\n", names[s],
                 1e3 * std::sqrt(sq_err[s] / samples), 1e3 * max_jump[s]);
}

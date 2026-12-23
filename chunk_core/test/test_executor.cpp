#include <gtest/gtest.h>

#include <cmath>

#include "chunk_core/executor.hpp"

using namespace chunk_core;

namespace {

constexpr std::int64_t kMs = 1'000'000;

// A chunk that follows q(t) = slope * t (t in seconds) for every joint, sampled from t0.
ActionChunk line_chunk(std::int64_t t0_ns, double slope, double offset = 0.0) {
  ActionChunk c;
  c.t0_ns = t0_ns;
  c.step_ns = 33 * kMs;
  c.steps = 50;
  c.joints = 6;
  for (std::size_t s = 0; s < c.steps; ++s) {
    const double t = static_cast<double>(t0_ns + static_cast<std::int64_t>(s) * c.step_ns) * 1e-9;
    c.actions[s].fill(offset + slope * t);
  }
  return c;
}

ExecutorConfig config(Strategy s) {
  ExecutorConfig cfg;
  cfg.strategy = s;
  cfg.interpolation = Interpolation::kLinear;
  return cfg;
}

}  // namespace

TEST(Executor, HoldsMeasuredPositionBeforeFirstChunk) {
  ChunkExecutor ex(config(Strategy::kCrossFade));
  JointVec q0{};
  q0.fill(0.7);
  ex.reset(q0);
  for (int i = 0; i < 10; ++i) {
    EXPECT_DOUBLE_EQ(ex.update(i * kMs, nullptr)[0], 0.7);
  }
}

TEST(Executor, LatencySkipStartsAtTheCurrentTimeInTheChunk) {
  ChunkExecutor ex(config(Strategy::kLatencySkip));
  ex.reset(JointVec{});
  const auto c = line_chunk(/*t0=*/0, /*slope=*/1.0);
  const std::int64_t arrival = 200 * kMs;  // 200 ms inference latency
  const double q = ex.update(arrival, &c)[0];
  EXPECT_NEAR(q, 0.2, 1e-9);  // tracks the trajectory at t = 0.2 s
  EXPECT_EQ(ex.stats().last_latency_ns, arrival);
}

TEST(Executor, SwitchOnArrivalReplaysTheStalePrefix) {
  ChunkExecutor ex(config(Strategy::kSwitchOnArrival));
  ex.reset(JointVec{});
  const auto c = line_chunk(0, 1.0);
  const double q = ex.update(200 * kMs, &c)[0];
  EXPECT_NEAR(q, 0.0, 1e-9);  // starts from actions[0]: 200 ms behind the plan
}

TEST(Executor, CrossFadeIsContinuousAcrossASwitch) {
  auto cfg = config(Strategy::kCrossFade);
  cfg.blend_ns = 100 * kMs;
  ChunkExecutor ex(cfg);
  ex.reset(JointVec{});
  const auto a = line_chunk(0, 1.0);
  const auto b = line_chunk(300 * kMs, 1.0, /*offset=*/0.5);  // disagrees by 0.5 rad
  ex.update(0, &a);
  double prev = 0.0;
  for (std::int64_t t = kMs; t < 300 * kMs; t += kMs) prev = ex.update(t, nullptr)[0];
  double max_step = 0.0;
  for (std::int64_t t = 300 * kMs; t < 500 * kMs; t += kMs) {
    const double q = ex.update(t, t == 300 * kMs ? &b : nullptr)[0];
    max_step = std::max(max_step, std::abs(q - prev));
    prev = q;
  }
  // Without blending the switch is a 0.5 rad step. Smoothstep spreads it over 100 ticks:
  // peak slope 1.5 * 0.5 / 100 plus the 1 mrad/tick of the line itself.
  EXPECT_LT(max_step, 0.01);
  EXPECT_NEAR(prev, 0.5 + 0.499, 1e-6);  // fully on chunk b after the blend
}

TEST(Executor, LatencySkipJumpsAtASwitch) {
  // The control case for the test above: proves the scenario really does contain a jump.
  ChunkExecutor ex(config(Strategy::kLatencySkip));
  ex.reset(JointVec{});
  const auto a = line_chunk(0, 1.0);
  const auto b = line_chunk(300 * kMs, 1.0, 0.5);
  ex.update(0, &a);
  const double before = ex.update(299 * kMs, nullptr)[0];
  const double after = ex.update(300 * kMs, &b)[0];
  EXPECT_NEAR(after - before, 0.501, 1e-6);
}

TEST(Executor, TemporalEnsembleAveragesOverlappingChunks) {
  auto cfg = config(Strategy::kTemporalEnsemble);
  cfg.ensemble_m = 0.0;  // equal weights: plain average
  ChunkExecutor ex(cfg);
  ex.reset(JointVec{});
  const auto a = line_chunk(0, 1.0, 0.0);
  const auto b = line_chunk(100 * kMs, 1.0, 1.0);
  ex.update(0, &a);
  const double q = ex.update(100 * kMs, &b)[0];
  EXPECT_NEAR(q, 0.1 + 0.5, 1e-9);  // mean of 0.1 and 1.1
}

TEST(Executor, TemporalEnsembleWeightsOlderChunksMore) {
  auto cfg = config(Strategy::kTemporalEnsemble);
  cfg.ensemble_m = 1.0;
  ChunkExecutor ex(cfg);
  ex.reset(JointVec{});
  const auto a = line_chunk(0, 0.0, 0.0);
  const auto b = line_chunk(0, 0.0, 1.0);
  ex.update(0, &a);
  const double q = ex.update(kMs, &b)[0];
  const double w1 = std::exp(-1.0);
  EXPECT_NEAR(q, w1 / (1.0 + w1), 1e-9);  // ACT: w_i = exp(-m i), i = 0 is the oldest
}

TEST(Executor, CountsUnderrunsWhenTheChunkRunsOut) {
  ChunkExecutor ex(config(Strategy::kLatencySkip));
  ex.reset(JointVec{});
  const auto c = line_chunk(0, 1.0);  // 50 * 33 ms = 1.65 s
  ex.update(0, &c);
  for (std::int64_t t = kMs; t <= 2000 * kMs; t += kMs) ex.update(t, nullptr);
  EXPECT_EQ(ex.stats().underrun_ticks, 351u);  // 1650 ms .. 2000 ms inclusive
}

TEST(Executor, VelocityLimitIsRespected) {
  auto cfg = config(Strategy::kLatencySkip);
  cfg.max_velocity.fill(1.0);  // rad/s -> 1 mrad per 1 ms tick
  ChunkExecutor ex(cfg);
  ex.reset(JointVec{});
  const auto c = line_chunk(0, 0.0, 1.0);  // asks for an instant 1 rad step
  double prev = 0.0;
  for (std::int64_t t = 0; t < 100 * kMs; t += kMs) {
    const double q = ex.update(t, t == 0 ? &c : nullptr)[0];
    EXPECT_LE(std::abs(q - prev), 1e-3 + 1e-12);
    prev = q;
  }
  EXPECT_GT(ex.stats().limited_ticks, 0u);
}

TEST(Executor, AccelerationLimitIsRespected) {
  auto cfg = config(Strategy::kLatencySkip);
  cfg.max_acceleration.fill(10.0);  // rad/s^2
  ChunkExecutor ex(cfg);
  ex.reset(JointVec{});
  const auto c = line_chunk(0, 0.0, 1.0);
  double prev_q = 0.0, prev_v = 0.0;
  for (std::int64_t t = 0; t < 200 * kMs; t += kMs) {
    const double q = ex.update(t, t == 0 ? &c : nullptr)[0];
    const double v = (q - prev_q) / 1e-3;
    EXPECT_LE(std::abs(v - prev_v) / 1e-3, 10.0 + 1e-6);
    prev_q = q;
    prev_v = v;
  }
}

TEST(Executor, AccelerationLimitDoesNotOvershootAStep) {
  // A new chunk 0.1 rad away from the current command: the limited command must settle on
  // it without passing it (an acceleration limit alone overshoots and rings here).
  auto cfg = config(Strategy::kSwitchOnArrival);
  cfg.max_acceleration.fill(15.0);
  ChunkExecutor ex(cfg);
  ex.reset(JointVec{});
  const auto c = line_chunk(0, 0.0, 0.1);
  double q = 0.0;
  for (std::int64_t t = 0; t < 1000 * kMs; t += kMs) {
    q = ex.update(t, t == 0 ? &c : nullptr)[0];
    EXPECT_LE(q, 0.1 + 1e-5);  // float rounding on the last tick only
  }
  EXPECT_NEAR(q, 0.1, 1e-9);
}

TEST(Executor, AccelerationLimitTracksAMovingTargetWithoutLag) {
  // A smooth ramp within the limits must be followed exactly once caught up.
  auto cfg = config(Strategy::kLatencySkip);
  cfg.max_acceleration.fill(15.0);
  ChunkExecutor ex(cfg);
  ex.reset(JointVec{});
  const auto c = line_chunk(0, 0.5);
  double q = 0.0;
  std::uint64_t limited_after_catch_up = 0;
  for (std::int64_t t = 0; t <= 1000 * kMs; t += kMs) {
    q = ex.update(t, t == 0 ? &c : nullptr)[0];
    if (t == 500 * kMs) limited_after_catch_up = ex.stats().limited_ticks;
  }
  EXPECT_NEAR(q, 0.5, 1e-6);
  EXPECT_EQ(ex.stats().limited_ticks, limited_after_catch_up);  // limited only while starting
}

TEST(Executor, IgnoresChunksWithTheWrongJointCount) {
  ChunkExecutor ex(config(Strategy::kLatencySkip));
  ex.reset(JointVec{});
  auto c = line_chunk(0, 0.0, 1.0);
  c.joints = 7;
  EXPECT_DOUBLE_EQ(ex.update(0, &c)[0], 0.0);
  EXPECT_EQ(ex.stats().chunks_received, 0u);
}

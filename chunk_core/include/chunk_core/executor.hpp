// The real-time half: called once per control tick (500 Hz - 1 kHz). Decides which chunk(s)
// to follow, interpolates them to the current time and applies velocity/acceleration limits.
#pragma once

#include <cstddef>
#include <cstdint>

#include "chunk_core/interpolation.hpp"
#include "chunk_core/types.hpp"

namespace chunk_core {

enum class Strategy {
  // Treat the chunk as starting the moment it arrives. This is what a simple deployment does,
  // and it replays actions planned for an observation that is already `latency` old.
  kSwitchOnArrival,
  // Index the chunk by its observation timestamp, skipping the part that is already in the
  // past. Removes the time lag but jumps at every switch.
  kLatencySkip,
  // Latency skip, plus a smooth cross-fade from the old chunk to the new one over blend_ns.
  kCrossFade,
  // ACT-style temporal ensembling: average every stored chunk that covers time t, with
  // weight exp(-m * i), i = 0 for the oldest chunk (as in the ACT paper).
  kTemporalEnsemble,
};

struct ExecutorConfig {
  Strategy strategy = Strategy::kCrossFade;
  Interpolation interpolation = Interpolation::kCatmullRom;
  std::size_t joints = 6;
  std::int64_t control_period_ns = 1'000'000;  // 1 kHz
  std::int64_t blend_ns = 100'000'000;         // cross-fade length
  double ensemble_m = 0.01;                    // ACT's default; per policy step
  JointVec max_velocity{};                     // rad/s, <= 0 means unlimited
  JointVec max_acceleration{};                 // rad/s^2, <= 0 means unlimited
};

struct ExecutorStats {
  std::uint64_t chunks_received = 0;
  std::uint64_t underrun_ticks = 0;  // ticks spent past the end of the newest chunk
  std::uint64_t limited_ticks = 0;   // ticks where a velocity or acceleration limit bit
  std::int64_t last_latency_ns = 0;  // arrival time - t0 of the newest chunk
};

class ChunkExecutor {
 public:
  // Number of chunks kept for temporal ensembling. A 100-step chunk at 30 Hz is 3.3 s long and
  // a new chunk comes every few hundred ms, so 16 covers every realistic overlap.
  static constexpr std::size_t kHistory = 16;

  explicit ChunkExecutor(const ExecutorConfig& config);

  // Call from the control thread before the first update(), with the measured joint positions.
  // Until the first chunk arrives the executor holds this position.
  void reset(const JointVec& q_measured) noexcept;

  // One control tick. `new_chunk` is the freshly received chunk or nullptr.
  // Real-time safe: no allocation, no locks, no exceptions, bounded time.
  const JointVec& update(std::int64_t now_ns, const ActionChunk* new_chunk) noexcept;

  const ExecutorStats& stats() const noexcept { return stats_; }
  const ExecutorConfig& config() const noexcept { return config_; }

 private:
  void accept(std::int64_t now_ns, const ActionChunk& chunk) noexcept;
  JointVec target(std::int64_t now_ns) const noexcept;
  void apply_limits(JointVec& q, const JointVec& q_prev) noexcept;

  const ActionChunk& newest() const noexcept { return history_[(head_ + kHistory - 1) % kHistory]; }

  ExecutorConfig config_;
  ExecutorStats stats_{};

  ActionChunk history_[kHistory]{};  // ring buffer, oldest at head_ once full
  std::size_t head_ = 0;
  std::size_t count_ = 0;

  // Cross-fade state: the command at the moment the new chunk arrived is blended out.
  ActionChunk previous_{};
  bool has_previous_ = false;
  std::int64_t blend_start_ns_ = 0;

  JointVec hold_{};      // position to hold before any chunk arrives
  JointVec command_{};   // last command sent
  JointVec velocity_{};  // last commanded velocity (for the acceleration limit)
};

}  // namespace chunk_core

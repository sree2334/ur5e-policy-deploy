#include "chunk_core/executor.hpp"

#include <algorithm>
#include <cmath>

namespace chunk_core {

namespace {

// Smooth 0 -> 1 with zero slope at both ends, so the cross-fade adds no velocity jump.
double smoothstep(double x) noexcept {
  x = std::clamp(x, 0.0, 1.0);
  return x * x * (3.0 - 2.0 * x);
}

}  // namespace

ChunkExecutor::ChunkExecutor(const ExecutorConfig& config) : config_(config) {
  config_.joints = std::min(config_.joints, kMaxJoints);
}

void ChunkExecutor::reset(const JointVec& q_measured) noexcept {
  stats_ = ExecutorStats{};
  head_ = 0;
  count_ = 0;
  has_previous_ = false;
  hold_ = q_measured;
  command_ = q_measured;
  velocity_ = JointVec{};
}

void ChunkExecutor::accept(std::int64_t now_ns, const ActionChunk& chunk) noexcept {
  ++stats_.chunks_received;
  stats_.last_latency_ns = now_ns - chunk.t0_ns;

  if (count_ > 0) {
    previous_ = newest();
    has_previous_ = true;
  }
  blend_start_ns_ = now_ns;

  ActionChunk& slot = history_[head_];
  slot = chunk;  // trivially copyable: a bounded memcpy, no allocation
  if (config_.strategy == Strategy::kSwitchOnArrival) {
    slot.t0_ns = now_ns;  // pretend the observation was taken just now
  }
  head_ = (head_ + 1) % kHistory;
  count_ = std::min(count_ + 1, kHistory);
}

JointVec ChunkExecutor::target(std::int64_t now_ns) const noexcept {
  const Interpolation interp = config_.interpolation;
  switch (config_.strategy) {
    case Strategy::kSwitchOnArrival:
    case Strategy::kLatencySkip:
      return sample(newest(), now_ns, interp);

    case Strategy::kCrossFade: {
      JointVec q = sample(newest(), now_ns, interp);
      if (!has_previous_ || config_.blend_ns <= 0) {
        return q;
      }
      const double w = smoothstep(static_cast<double>(now_ns - blend_start_ns_) /
                                  static_cast<double>(config_.blend_ns));
      if (w >= 1.0) {
        return q;
      }
      const JointVec q_old = sample(previous_, now_ns, interp);
      for (std::size_t j = 0; j < config_.joints; ++j) {
        q[j] = (1.0 - w) * q_old[j] + w * q[j];
      }
      return q;
    }

    case Strategy::kTemporalEnsemble: {
      JointVec sum{};
      double weight_sum = 0.0;
      std::size_t rank = 0;  // 0 = oldest chunk that still covers now_ns
      const std::size_t first = (head_ + kHistory - count_) % kHistory;
      for (std::size_t k = 0; k < count_; ++k) {
        const ActionChunk& c = history_[(first + k) % kHistory];
        if (now_ns < c.t0_ns || now_ns >= c.end_ns()) {
          continue;  // this chunk has no prediction for now_ns
        }
        const double w = std::exp(-config_.ensemble_m * static_cast<double>(rank));
        const JointVec q = sample(c, now_ns, interp);
        for (std::size_t j = 0; j < config_.joints; ++j) {
          sum[j] += w * q[j];
        }
        weight_sum += w;
        ++rank;
      }
      if (weight_sum == 0.0) {
        return sample(newest(), now_ns, interp);  // nothing covers now: hold the end
      }
      for (std::size_t j = 0; j < config_.joints; ++j) {
        sum[j] /= weight_sum;
      }
      return sum;
    }
  }
  return newest().actions[0];  // unreachable; keeps -Wreturn-type quiet
}

void ChunkExecutor::apply_limits(JointVec& q, const JointVec& q_prev) noexcept {
  const double dt = static_cast<double>(config_.control_period_ns) * 1e-9;
  bool limited = false;
  for (std::size_t j = 0; j < config_.joints; ++j) {
    const double e = q[j] - command_[j];
    double v = e / dt;
    const double amax = config_.max_acceleration[j];
    if (amax > 0.0) {
      // Close the gap no faster than allows stopping on the target: track the target's own
      // velocity plus a braking-limited correction. Without this, a step at a chunk boundary
      // is approached at full speed and overshoots, and the limit rings.
      const double v_target = (q[j] - q_prev[j]) / dt;
      const double gap = q_prev[j] - command_[j];  // how far behind the target we were
      // Discrete braking curve: the fastest speed from which steps of amax * dt still stop
      // within |e|.
      const double adt = amax * dt;
      const double v_brake = adt * (std::sqrt(0.25 + 2.0 * std::abs(gap) / (adt * dt)) - 0.5);
      const double v_close = std::min(std::abs(gap) / dt, v_brake);
      v = v_target + std::copysign(v_close, gap);
    }
    const double vmax = config_.max_velocity[j];
    if (vmax > 0.0 && std::abs(v) > vmax) {
      v = std::copysign(vmax, v);
      limited = true;
    }
    if (amax > 0.0) {
      const double a = (v - velocity_[j]) / dt;
      if (std::abs(a) > amax) {
        v = velocity_[j] + std::copysign(amax, a) * dt;
        limited = true;
      }
    }
    velocity_[j] = v;
    q[j] = command_[j] + v * dt;
  }
  if (limited) {
    ++stats_.limited_ticks;
  }
}

const JointVec& ChunkExecutor::update(std::int64_t now_ns, const ActionChunk* new_chunk) noexcept {
  if (new_chunk != nullptr && new_chunk->steps > 0 && new_chunk->joints == config_.joints) {
    accept(now_ns, *new_chunk);
  }
  JointVec q = hold_;
  JointVec q_prev = hold_;  // target one tick earlier, for the target's own velocity
  if (count_ > 0) {
    q = target(now_ns);
    q_prev = target(now_ns - config_.control_period_ns);
    if (now_ns >= newest().end_ns()) {
      ++stats_.underrun_ticks;
    }
  }
  apply_limits(q, q_prev);
  command_ = q;
  return command_;
}

}  // namespace chunk_core

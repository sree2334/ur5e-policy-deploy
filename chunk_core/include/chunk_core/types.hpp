// Fixed-capacity types shared by the producer (policy inference) and the consumer
// (the 1 kHz control loop). Everything here is trivially copyable and never allocates,
// so it is safe to copy inside a real-time loop.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <type_traits>

namespace chunk_core {

inline constexpr std::size_t kMaxJoints = 8;   // UR5e uses 6 (+1 gripper)
inline constexpr std::size_t kMaxSteps = 100;  // ACT uses 100, SmolVLA 50

using JointVec = std::array<double, kMaxJoints>;

// One action chunk as produced by a policy.
//
// t0_ns is the time (steady clock, ns) at which actions[0] is meant to be executed. For a
// policy this is the timestamp of the observation it was conditioned on, NOT the time the
// chunk arrived. The difference between the two is the inference latency, and it is what
// the latency-aware strategies use.
struct ActionChunk {
  std::uint64_t seq = 0;
  std::int64_t t0_ns = 0;
  std::int64_t step_ns = 0;  // time between consecutive actions, e.g. 33'333'333 for 30 Hz
  std::size_t steps = 0;
  std::size_t joints = 0;
  std::array<JointVec, kMaxSteps> actions{};

  // Time just after the last action, i.e. when the chunk runs out.
  std::int64_t end_ns() const noexcept {
    return t0_ns + static_cast<std::int64_t>(steps) * step_ns;
  }
};

static_assert(std::is_trivially_copyable_v<ActionChunk>,
              "ActionChunk is copied across threads with plain memcpy semantics");

}  // namespace chunk_core

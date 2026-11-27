// Turning a chunk sampled at policy rate (10-50 Hz) into a command at any time t.
#pragma once

#include <cstdint>

#include "chunk_core/types.hpp"

namespace chunk_core {

enum class Interpolation {
  kZeroOrderHold,  // step function: what a naive deployment does
  kLinear,         // C0: continuous position, velocity jumps at every knot
  kCatmullRom,     // C1 cubic through the knots: continuous velocity
};

// Position at time t_ns. Before the chunk starts: the first action. After it ends: the
// last action (the caller is expected to count that as an underrun).
// Real-time safe: no allocation, no exceptions, O(joints).
JointVec sample(const ActionChunk& chunk, std::int64_t t_ns, Interpolation interp) noexcept;

}  // namespace chunk_core

#include <gtest/gtest.h>

#include "chunk_core/interpolation.hpp"

using namespace chunk_core;

namespace {

ActionChunk ramp_chunk() {  // joint 0 = step index, joint 1 = step index squared
  ActionChunk c;
  c.t0_ns = 1'000'000'000;
  c.step_ns = 100'000'000;  // 10 Hz
  c.steps = 5;
  c.joints = 2;
  for (std::size_t s = 0; s < c.steps; ++s) {
    c.actions[s][0] = static_cast<double>(s);
    c.actions[s][1] = static_cast<double>(s * s);
  }
  return c;
}

}  // namespace

TEST(Interpolation, AllMethodsHitTheKnots) {
  const auto c = ramp_chunk();
  for (auto m :
       {Interpolation::kZeroOrderHold, Interpolation::kLinear, Interpolation::kCatmullRom}) {
    for (std::size_t s = 0; s < c.steps; ++s) {
      const auto q = sample(c, c.t0_ns + static_cast<std::int64_t>(s) * c.step_ns, m);
      EXPECT_DOUBLE_EQ(q[0], c.actions[s][0]);
      EXPECT_DOUBLE_EQ(q[1], c.actions[s][1]);
    }
  }
}

TEST(Interpolation, ZeroOrderHoldHoldsUntilNextKnot) {
  const auto c = ramp_chunk();
  EXPECT_DOUBLE_EQ(sample(c, c.t0_ns + 99'000'000, Interpolation::kZeroOrderHold)[0], 0.0);
}

TEST(Interpolation, LinearIsExactOnALine) {
  const auto c = ramp_chunk();
  EXPECT_NEAR(sample(c, c.t0_ns + 250'000'000, Interpolation::kLinear)[0], 2.5, 1e-12);
}

TEST(Interpolation, CatmullRomIsExactOnAnInteriorQuadratic) {
  // Catmull-Rom reproduces quadratics away from the clamped ends.
  const auto c = ramp_chunk();
  EXPECT_NEAR(sample(c, c.t0_ns + 150'000'000, Interpolation::kCatmullRom)[1], 1.5 * 1.5, 1e-12);
}

TEST(Interpolation, ClampsOutsideTheChunk) {
  const auto c = ramp_chunk();
  EXPECT_DOUBLE_EQ(sample(c, c.t0_ns - 1'000'000'000, Interpolation::kLinear)[0], 0.0);
  EXPECT_DOUBLE_EQ(sample(c, c.end_ns() + 1'000'000'000, Interpolation::kLinear)[0], 4.0);
}

TEST(Interpolation, CatmullRomHasNoVelocityJumpAtKnots) {
  const auto c = ramp_chunk();
  const std::int64_t knot = c.t0_ns + 2 * c.step_ns;
  const std::int64_t h = 1'000'000;
  auto vel = [&](std::int64_t a, std::int64_t b, Interpolation m) {
    return (sample(c, b, m)[1] - sample(c, a, m)[1]) / (static_cast<double>(b - a) * 1e-9);
  };
  const double cr_jump = std::abs(vel(knot, knot + h, Interpolation::kCatmullRom) -
                                  vel(knot - h, knot, Interpolation::kCatmullRom));
  const double lin_jump = std::abs(vel(knot, knot + h, Interpolation::kLinear) -
                                   vel(knot - h, knot, Interpolation::kLinear));
  EXPECT_LT(cr_jump, 0.5);    // only O(h) differences
  EXPECT_GT(lin_jump, 15.0);  // linear jumps from 30 to 50 rad/s at this knot
}

TEST(Interpolation, EmptyChunkReturnsZeros) {
  ActionChunk c;
  EXPECT_DOUBLE_EQ(sample(c, 0, Interpolation::kCatmullRom)[0], 0.0);
}

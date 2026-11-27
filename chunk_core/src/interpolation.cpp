#include "chunk_core/interpolation.hpp"

#include <algorithm>
#include <cmath>

namespace chunk_core {

JointVec sample(const ActionChunk& c, std::int64_t t_ns, Interpolation interp) noexcept {
  JointVec out{};
  if (c.steps == 0 || c.step_ns <= 0) {
    return out;
  }
  const std::size_t last = c.steps - 1;
  // Continuous index into the chunk, clamped to [0, last].
  const double s = std::clamp(static_cast<double>(t_ns - c.t0_ns) / static_cast<double>(c.step_ns),
                              0.0, static_cast<double>(last));
  const auto i = static_cast<std::size_t>(std::floor(s));
  const double u = s - static_cast<double>(i);  // fraction between knot i and i+1
  const std::size_t i1 = std::min(i + 1, last);

  for (std::size_t j = 0; j < c.joints; ++j) {
    const double p1 = c.actions[i][j];
    const double p2 = c.actions[i1][j];
    switch (interp) {
      case Interpolation::kZeroOrderHold:
        out[j] = p1;
        break;
      case Interpolation::kLinear:
        out[j] = p1 + u * (p2 - p1);
        break;
      case Interpolation::kCatmullRom: {
        // Neighbours are clamped at the ends, so the tangent there is one-sided.
        const double p0 = c.actions[i == 0 ? 0 : i - 1][j];
        const double p3 = c.actions[std::min(i + 2, last)][j];
        const double u2 = u * u;
        const double u3 = u2 * u;
        out[j] = 0.5 * ((2.0 * p1) + (-p0 + p2) * u + (2.0 * p0 - 5.0 * p1 + 4.0 * p2 - p3) * u2 +
                        (-p0 + 3.0 * p1 - 3.0 * p2 + p3) * u3);
        break;
      }
    }
  }
  return out;
}

}  // namespace chunk_core

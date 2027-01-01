#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>

// Fuse the predecessor lookup, sample costs and first argmin in one pass.
// Python supplies the lattice, including invalid transitions (+infinity),
// so the two implementations share the spline approximation and penalties.
extern "C" int lunar_route_step_v1(
    std::size_t states, std::size_t choices, std::size_t samples,
    std::size_t width, const std::int32_t *previous,
    const double *penalty, const std::int32_t *columns,
    const double *cost, const double *total, double *next, std::int32_t *argmin) {
  const auto stride = states * choices;
  for (std::size_t state = 0; state < states; ++state) {
    auto best = std::numeric_limits<double>::infinity();
    std::int32_t index = 0;
    for (std::size_t k = 0; k < choices; ++k) {
      const auto i = state * choices + k;
      if (static_cast<std::size_t>(previous[i]) >= states) return 1;
      double value = total[previous[i]] + penalty[i];
      if (std::isinf(value)) continue;
      for (std::size_t s = 0; s < samples; ++s) {
        const auto col = static_cast<std::size_t>(columns[s * stride + i]);
        if (col >= width) return 1;
        value += cost[s * width + col];
      }
      if (value < best || std::isnan(value)) {
        best = value;
        index = static_cast<std::int32_t>(k);
        if (std::isnan(value)) break;
      }
    }
    next[state] = best;
    argmin[state] = index;
  }
  return 0;
}

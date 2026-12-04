#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace sim_collab {

struct TurnClearanceObstacle {
  double x;
  double y;
  double pad;
  double extra_reserve;
};

// Match the local planner's sampled footprint sweep. Obstacle-specific pads
// allow fixed-map walls to retain their half-cell reserve while laser returns
// include both raster error and the additional cone-base reserve. The default
// 8 mm threshold matches the local planner's checked-turn stop margin.
inline bool checkedFullTurn(double x, double y, double yaw, double max_step,
                            double front, double rear, double half_width,
                            const std::vector<TurnClearanceObstacle>& obstacles,
                            double* minimum_margin = nullptr,
                            double required_clearance = 0.008) {
  const double two_pi = 6.28318530717958647692;
  if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(yaw) ||
      !std::isfinite(max_step) || max_step <= 0 || !std::isfinite(front) ||
      !std::isfinite(rear) || !std::isfinite(half_width) ||
      !std::isfinite(required_clearance) || front <= 0 || rear >= 0 ||
      half_width <= 0 || required_clearance < 0) return false;
  for (const auto& obstacle : obstacles) {
    if (!std::isfinite(obstacle.x) || !std::isfinite(obstacle.y) ||
        !std::isfinite(obstacle.pad) || !std::isfinite(obstacle.extra_reserve) ||
        obstacle.pad < 0 || obstacle.extra_reserve < 0) return false;
  }
  const double sample_count = std::ceil(two_pi / max_step);
  if (!std::isfinite(sample_count) || sample_count >= std::numeric_limits<int>::max()) return false;
  const int samples = std::max(1, static_cast<int>(sample_count));
  double nearest = 0.15;
  for (int i = 0; i <= samples; ++i) {
    const double angle = yaw + two_pi * i / samples;
    const double c = std::cos(angle), s = std::sin(angle);
    for (const auto& obstacle : obstacles) {
      const double dx = obstacle.x - x, dy = obstacle.y - y;
      const double bx = c * dx + s * dy;
      const double by = -s * dx + c * dy;
      const double edge = std::max(std::max(bx - front, rear - bx),
                                   std::abs(by) - half_width);
      const double margin = edge - obstacle.pad - obstacle.extra_reserve;
      nearest = std::min(nearest, margin);
      if (margin < required_clearance) {
        if (minimum_margin) *minimum_margin = nearest;
        return false;
      }
    }
  }
  if (minimum_margin) *minimum_margin = nearest;
  return nearest >= required_clearance;
}

}  // namespace sim_collab

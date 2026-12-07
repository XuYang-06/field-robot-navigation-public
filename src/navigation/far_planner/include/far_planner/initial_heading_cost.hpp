#pragma once

#include <algorithm>
#include <cmath>

namespace far_planner {

// A nonnegative, bounded equivalent-distance cost on the first search edge.
// Apply only after the ordinary edge/collision checks. It never grants an edge
// and must not be charged on later edges without adding heading to search state.
inline double InitialHeadingCost(double dx, double dy, double heading_x,
                                 double heading_y, double metres_per_radian,
                                 double maximum_metres) {
  if (!(metres_per_radian > 0.) || !(maximum_metres > 0.) ||
      !std::isfinite(metres_per_radian) || !std::isfinite(maximum_metres) ||
      !std::isfinite(dx) || !std::isfinite(dy) ||
      !std::isfinite(heading_x) || !std::isfinite(heading_y) ||
      std::hypot(dx, dy) <= 1.e-9 || std::hypot(heading_x, heading_y) <= 1.e-9)
    return 0.;
  const double angle = std::abs(std::atan2(
    heading_x * dy - heading_y * dx, heading_x * dx + heading_y * dy));
  return std::min(maximum_metres, metres_per_radian * angle);
}

}  // namespace far_planner

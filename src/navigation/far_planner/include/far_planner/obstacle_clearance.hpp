#pragma once

#include <algorithm>
#include <cmath>

namespace far_planner {

// Escape may preserve an already-close obstacle's own starting clearance. A
// different nearby point must never reduce this obstacle's required distance.
// Points outside the nominal band keep the full nominal threshold, matching
// the old rule's boundary and avoiding an unintended 1 mm expansion outside it.
inline double ObstacleRequiredClearance(double nominal, double initial_distance,
                                        bool first_leg, bool escape_enabled) {
  if (!first_leg || !escape_enabled || !(nominal > 0.) ||
      !std::isfinite(initial_distance) || initial_distance >= nominal)
    return nominal;
  return std::min(nominal, std::max(.001, initial_distance-.001));
}

}  // namespace far_planner

#pragma once

#include <algorithm>
#include <cmath>
#include <utility>
#include <vector>

namespace go2_ground_nav {

// Explicit contact-tolerant competition policy only. A close turning return
// may permit a straight departure, never a turn, reverse, or frontal advance
// into a confirmed brake region. A positive approach component, not a small
// heading-error threshold, permits a supported straight candidate. The caller
// must cap its speed, force zero yaw and validate its predicted motion/ground.
inline bool competitionStraightDeparture(bool competition_enabled, bool turning_blocked,
                                          bool forward_blocked, double heading,
                                          double forward_speed) {
  return competition_enabled && turning_blocked && !forward_blocked &&
      std::isfinite(heading) && std::cos(heading) > 0.10 &&
      std::isfinite(forward_speed) && forward_speed > 0.0;
}

// Coordinates are relative to the body centre, after applying sensor offsets.
struct RawNearFieldBounds {
  double forward_max_x{0.85};
  double forward_half_width{0.38};
  double turning_half_width{0.32};

  bool containsForward(double x, double y) const {
    return x > 0.25 && x < forward_max_x && std::abs(y) < forward_half_width;
  }
  bool containsTurning(double x, double y) const {
    return std::abs(x) < 0.43 && std::abs(y) < turning_half_width;
  }
  // Rear travel includes the close rear body region; front evidence must not
  // veto a collision-checked retreat in the opposite direction.
  bool containsRear(double x, double y) const {
    return x < -0.05 && x > -std::max(0.60, forward_max_x) &&
        std::abs(y) < forward_half_width;
  }
  bool contains(double x, double y) const {
    return containsForward(x, y) || containsTurning(x, y);
  }
};

inline bool supportedRawObstacle(const std::vector<std::pair<float, float>>& points,
                                 double support_radius) {
  // Require a local pair, so one isolated return does not stop the robot.
  for (std::size_t i = 0; i < points.size(); ++i) {
    for (std::size_t j = i + 1; j < points.size(); ++j) {
      if (std::hypot(points[i].first - points[j].first,
                     points[i].second - points[j].second) < support_radius) return true;
    }
  }
  return false;
}

}  // namespace go2_ground_nav

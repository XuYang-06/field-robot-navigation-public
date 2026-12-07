#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>
#include <vector>

namespace go2_ground_nav {

// Hysteresis around perpendicular avoids forward/reverse chatter at corners.
// Disabled callers always retain the historical forward-only controller.
inline bool selectReverseTracking(bool enabled, bool previous, double body_heading) {
  if (!enabled || !std::isfinite(body_heading)) return false;
  const double angle = std::abs(std::atan2(std::sin(body_heading), std::cos(body_heading)));
  const double pi = std::acos(-1.);
  return previous ? angle >= 80. * pi / 180. : angle > 100. * pi / 180.;
}

inline double directionalHeading(double body_heading, bool reverse) {
  const double value = body_heading + (reverse ? std::acos(-1.) : 0.);
  return std::atan2(std::sin(value), std::cos(value));
}

// Measure the remaining ordered route, not the cropped local carrot. Only a
// nearby prefix may be consumed: a nearby return leg of a hairpin must not make
// a long trip appear short. Equal-distance crossings retain the earlier leg.
inline double remainingRouteLength(const std::vector<std::pair<double, double>>& route,
                                  double x, double y, double prefix_slack = 1.5) {
  if (route.empty() || !std::isfinite(x) || !std::isfinite(y))
    return std::numeric_limits<double>::infinity();
  double best = std::hypot(route.front().first-x, route.front().second-y);
  const double prefix_limit = best + std::max(0., prefix_slack);
  double arc = 0., consumed = 0.;
  for (std::size_t i = 1; i < route.size(); ++i) {
    const auto& a = route[i-1];
    const auto& b = route[i];
    const double dx = b.first-a.first, dy = b.second-a.second;
    const double length = std::hypot(dx, dy);
    if (!std::isfinite(length)) return std::numeric_limits<double>::infinity();
    if (length > 1e-9 && arc <= prefix_limit) {
      const double max_t = std::min(1., (prefix_limit-arc)/length);
      const double t = std::max(0., std::min(max_t,
          ((x-a.first)*dx+(y-a.second)*dy)/(length*length)));
      const double distance = std::hypot(a.first+t*dx-x, a.second+t*dy-y);
      if (distance < best-1e-6) { best = distance; consumed = arc+t*length; }
    }
    arc += length;
  }
  return best + arc-consumed;
}

// A long rear route starts with a deliberate in-place turn. Keep that choice
// until aligned, even if route length jitters across the reverse-distance limit.
// Remember the initial turn side across +/-pi to avoid left/right chatter when
// FAR reprojects its first segment. New tasks/pose resets explicitly clear it.
class ForwardTurnLatch {
 public:
  void reset() { active_ = false; direction_ = 1.; }
  bool update(bool enabled, bool forward_required, double body_heading) {
    if (!enabled || !std::isfinite(body_heading)) { reset(); return false; }
    const double wrapped = std::atan2(std::sin(body_heading), std::cos(body_heading));
    if (active_ && std::abs(wrapped) <= .35) active_ = false;
    if (!active_ && forward_required && std::abs(wrapped) > 100.*std::acos(-1.)/180.) {
      active_ = true;
      direction_ = std::copysign(1., wrapped);
    }
    return active_;
  }
  double heading(double body_heading) const {
    const double wrapped = std::atan2(std::sin(body_heading), std::cos(body_heading));
    return active_ && std::abs(wrapped) > std::acos(-1.)/2. ?
        std::copysign(std::abs(wrapped), direction_) : wrapped;
  }
 private:
  bool active_{false};
  double direction_{1.};
};

struct TrackingCommand {
  double speed{0.};
  double yaw_rate{0.};
};

// heading is relative to the selected travel axis, not necessarily body +X.
// Reverse pure pursuit keeps the same desired travel direction but changes
// the signed body velocity. Its angular velocity must NOT be negated again.
inline TrackingCommand directionalTrackingCommand(double heading, bool reverse,
    double carrot_distance, double slow_distance, double maximum_speed, double maximum_yaw_rate,
    double translation_heading_limit = .65) {
  TrackingCommand command;
  if (!std::isfinite(heading) || !std::isfinite(carrot_distance) || carrot_distance <= 0. ||
      !std::isfinite(slow_distance) || !std::isfinite(maximum_speed) || maximum_speed <= 0. ||
      !std::isfinite(maximum_yaw_rate) || maximum_yaw_rate <= 0.) return command;
  command.yaw_rate = std::max(-maximum_yaw_rate, std::min(maximum_yaw_rate, heading));
  if (std::abs(heading) < translation_heading_limit) {
    double magnitude = std::min(maximum_speed, std::max(0., slow_distance * .4)) *
                       std::max(0., std::cos(heading));
    const double curvature = 2. * std::sin(heading) / carrot_distance;
    if (std::abs(curvature) > 1e-9)
      magnitude = std::min(magnitude, maximum_yaw_rate / std::abs(curvature));
    command.speed = reverse ? -magnitude : magnitude;
    command.yaw_rate = curvature * magnitude;
  }
  return command;
}

// The same signed-twist sweep is used by production control and pure tests.
// Each segment callback validates continuous obstacle clearance and supported
// ground, including height/slope transitions; this never just checks a carrot.
template <typename SegmentPredicate>
bool sweptMotionSafe(double x, double y, double yaw, double speed, double yaw_rate,
                     SegmentPredicate segment_safe) {
  if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(yaw) ||
      !std::isfinite(speed) || !std::isfinite(yaw_rate)) return false;
  for (int i = 0; i < 12; ++i) {
    const double next_yaw = yaw + yaw_rate * .10;
    const double nx = x + (std::abs(yaw_rate) < 1e-9 ? speed * .10 * std::cos(yaw) :
        speed / yaw_rate * (std::sin(next_yaw) - std::sin(yaw)));
    const double ny = y + (std::abs(yaw_rate) < 1e-9 ? speed * .10 * std::sin(yaw) :
        speed / yaw_rate * (std::cos(yaw) - std::cos(next_yaw)));
    if (!segment_safe(x, y, nx, ny)) return false;
    x = nx; y = ny; yaw = next_yaw;
  }
  return true;
}

}  // namespace go2_ground_nav

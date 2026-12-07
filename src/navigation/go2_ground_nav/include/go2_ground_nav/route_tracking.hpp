#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>
#include <vector>

namespace go2_ground_nav {
using RoutePoint = std::pair<double, double>;

// A collision-checked first neighbour is useful progress even when a bend
// hides all farther points. A fixed 12 cm threshold deadlocks a 10 cm grid.
inline double minimumCarrotDistance(double resolution) {
  return std::min(0.12, resolution * 0.75);
}

// The adapter periodically drops the already-travelled prefix. This is not a
// new route and must not interrupt an otherwise fresh, collision-checked path.
inline bool sameRouteOrTrimmedPrefix(const std::vector<RoutePoint>& old_route,
                                    const std::vector<RoutePoint>& next) {
  return !next.empty() && next.size() <= old_route.size() &&
      std::equal(next.begin(), next.end(), old_route.end() - next.size());
}

// FAR re-densifies its visibility polyline from the moving body on each
// heartbeat. Exact vector equality therefore changes even on the same road.
// Compare complete ordered geometry after a physically nearby prefix trim,
// not just endpoints or distance to the nearest arbitrary route segment.
inline bool resampledRouteEquivalent(const std::vector<RoutePoint>& old_route,
                                     const std::vector<RoutePoint>& next,
                                     double tolerance = .05) {
  if (old_route.size() < 2 || next.size() < 2 || !std::isfinite(tolerance) ||
      tolerance <= 0. || tolerance > .10) return false;
  const auto distance = [](const RoutePoint& a, const RoutePoint& b) {
    return std::hypot(a.first-b.first, a.second-b.second);
  };
  if (distance(old_route.back(), next.back()) > .01) return false;
  const auto cumulative = [](const std::vector<RoutePoint>& points, std::vector<double>& arc) {
    arc.assign(points.size(), 0.);
    for (std::size_t i = 0; i < points.size(); ++i) {
      if (!std::isfinite(points[i].first) || !std::isfinite(points[i].second)) return false;
      if (i) arc[i] = arc[i-1] + std::hypot(points[i].first-points[i-1].first,
                                           points[i].second-points[i-1].second);
    }
    return arc.back() > 1e-6;
  };
  std::vector<double> old_arc, next_arc;
  if (!cumulative(old_route, old_arc) || !cumulative(next, next_arc)) return false;
  // The new first point is the current body. An adjacent branch of a U or a
  // self-crossing cannot authorize dropping a long untravelled prefix.
  const double prefix_limit = std::min(1., distance(old_route.front(), next.front()) + 2.*tolerance);
  double best = distance(old_route.front(), next.front()), start_arc = 0.;
  for (std::size_t i = 1; i < old_route.size() && old_arc[i-1] <= prefix_limit; ++i) {
    const auto& a = old_route[i-1];
    const auto& b = old_route[i];
    const double length = old_arc[i]-old_arc[i-1];
    if (length < 1e-9) continue;
    const double dx = b.first-a.first, dy = b.second-a.second;
    const double maximum_t = std::min(1., (prefix_limit-old_arc[i-1])/length);
    const double t = std::max(0., std::min(maximum_t,
        ((next.front().first-a.first)*dx + (next.front().second-a.second)*dy)/(length*length)));
    const RoutePoint projected{a.first+t*dx, a.second+t*dy};
    const double error = distance(projected, next.front());
    if (error < best-1e-8) {
      best = error;
      start_arc = old_arc[i-1]+t*length;
    }
  }
  if (best > tolerance) return false;
  const double old_remaining = old_arc.back()-start_arc, next_length = next_arc.back();
  // Equal nearby endpoints are insufficient: a shortcut across a hairpin has
  // a different arc length and cannot match monotonically along both paths.
  if (old_remaining <= 1e-6 || std::abs(old_remaining-next_length) > 2.*tolerance) return false;
  const auto interpolate = [](const std::vector<RoutePoint>& points,
                              const std::vector<double>& arc, double position, std::size_t& index) {
    while (index+1 < points.size() && arc[index+1] < position) ++index;
    if (index+1 >= points.size()) return points.back();
    const double length = arc[index+1]-arc[index];
    const double t = length > 1e-9 ? std::max(0., std::min(1., (position-arc[index])/length)) : 0.;
    return RoutePoint{points[index].first+t*(points[index+1].first-points[index].first),
                      points[index].second+t*(points[index+1].second-points[index].second)};
  };
  std::size_t old_index = 0, next_index = 0;
  const int samples = std::max(2, static_cast<int>(std::ceil(
      std::max(old_remaining, next_length)/(tolerance*.5))));
  for (int i = 0; i <= samples; ++i) {
    const double ratio = static_cast<double>(i)/samples;
    const RoutePoint old_point = interpolate(old_route, old_arc, start_arc+ratio*old_remaining, old_index);
    const RoutePoint next_point = interpolate(next, next_arc, ratio*next_length, next_index);
    if (distance(old_point, next_point) > tolerance) return false;
  }
  return true;
}

enum class RouteLookaheadReason { OK, EMPTY, START_MISMATCH, TOO_SHORT, LOOKAHEAD_RETURNS_NEAR_BODY };

inline const char* routeLookaheadReasonName(RouteLookaheadReason reason) {
  switch (reason) {
    case RouteLookaheadReason::OK: return "OK";
    case RouteLookaheadReason::EMPTY: return "EMPTY";
    case RouteLookaheadReason::START_MISMATCH: return "START_MISMATCH";
    case RouteLookaheadReason::TOO_SHORT: return "TOO_SHORT";
    case RouteLookaheadReason::LOOKAHEAD_RETURNS_NEAR_BODY: return "LOOKAHEAD_RETURNS_NEAR_BODY";
  }
  return "INVALID";
}

// Project onto a bounded contiguous prefix, then walk forward from that
// projection, not from the original route start. Never jump across a missing
// segment or to an arbitrary distant part of a self-crossing route.
inline bool routeLookahead(const std::vector<RoutePoint>& route, double robot_x,
                           double robot_y, double lookahead, double max_distance,
                           double window_radius, RoutePoint& target,
                           RouteLookaheadReason* reason = nullptr) {
  const auto result = [reason](bool success, RouteLookaheadReason value) {
    if (reason) *reason = value;
    return success;
  };
  if (route.empty()) return result(false, RouteLookaheadReason::EMPTY);
  std::size_t segment_index = 0;
  double best = std::hypot(route.front().first - robot_x,
                           route.front().second - robot_y);
  RoutePoint projected = route.front();
  double prefix_arc = 0.;
  for (std::size_t i = 1; i < route.size(); ++i) {
    const auto& a = route[i - 1];
    const auto& b = route[i];
    const double dx = b.first - a.first, dy = b.second - a.second;
    const double length = std::hypot(dx, dy);
    if (!std::isfinite(length) || length > 1.0) break;
    prefix_arc += length;
    if (prefix_arc > window_radius + max_distance) break;
    const double t = length < 1e-9 ? 0. : std::max(0., std::min(1.,
        ((robot_x - a.first) * dx + (robot_y - a.second) * dy) / (length * length)));
    const RoutePoint point{a.first + t * dx, a.second + t * dy};
    const double distance = std::hypot(point.first - robot_x, point.second - robot_y);
    // Prefer the earlier segment at a crossing instead of jumping ahead.
    if (distance < best - 1e-6) {
      best = distance;
      projected = point;
      segment_index = i;
    }
  }
  if (best > max_distance) return result(false, RouteLookaheadReason::START_MISMATCH);
  target = projected;
  RoutePoint progress_target = projected;
  double progress_distance = std::hypot(projected.first-robot_x, projected.second-robot_y);
  const auto remember_progress = [&](const RoutePoint& point) {
    const double distance = std::hypot(point.first-robot_x, point.second-robot_y);
    // Preserve the earlier point if an outward and returning leg have equal
    // distance. Candidates come only from this already-validated ordered prefix.
    if (distance > progress_distance + 1e-6) {
      progress_target = point;
      progress_distance = distance;
    }
  };
  double remaining = lookahead;
  for (std::size_t i = std::max<std::size_t>(1, segment_index); i < route.size(); ++i) {
    const auto& b = route[i];
    const double dx = b.first - target.first, dy = b.second - target.second;
    const double length = std::hypot(dx, dy);
    if (length > 1.0 || std::hypot(b.first - robot_x, b.second - robot_y) > window_radius)
      break;
    if (length > remaining && length > 1e-9) {
      target.first += remaining * dx / length;
      target.second += remaining * dy / length;
      remember_progress(target);
      break;
    }
    target = b;
    remember_progress(target);
    remaining -= length;
    if (remaining <= 1e-9) break;
  }
  if (std::hypot(target.first-robot_x, target.second-robot_y) > 0.12)
    return result(true, RouteLookaheadReason::OK);
  // A hairpin can consume the full lookahead arc and arrive back beside the
  // current body. That is not a start mismatch or a completed global route.
  // Keep a useful outward point from the SAME prefix (typically its first
  // necessary corner) instead of rejecting the route or jumping to a later leg.
  // The caller still builds and validates a fresh local path to this point.
  if (progress_distance > 0.12) {
    target = progress_target;
    return result(true, RouteLookaheadReason::LOOKAHEAD_RETURNS_NEAR_BODY);
  }
  return result(false, RouteLookaheadReason::TOO_SHORT);
}
}  // namespace go2_ground_nav

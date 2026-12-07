#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <utility>
#include <vector>

namespace far_planner {

// Revalidate geometry already selected by FAR. The caller fences the goal and
// source snapshot, and edge_safe must check CURRENT polygon/footprint data.
// No NavNode pointers survive here: a contour may be removed and rebuilt while
// the previously selected geometric route remains safe.
template <typename Point, typename EdgeSafe>
bool RevalidateRemainingRoute(const std::vector<Point>& cached,
                              const Point& body, const Point& goal,
                              EdgeSafe edge_safe,
                              std::vector<Point>& remaining,
                              std::size_t& consumed,
                              const Point* first_leg_origin = nullptr) {
  auto candidate = cached;
  remaining.clear();
  consumed = 0U;
  if (candidate.size() < 2U) return false;
  const auto finite = [](const Point& p) {
    return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z);
  };
  if (!finite(body) || !finite(goal)) return false;
  Point incoming_origin = first_leg_origin ? *first_leg_origin : candidate.front();
  if (!finite(incoming_origin)) return false;
  candidate.front() = body;
  candidate.back() = goal;
  for (const auto& p : candidate) if (!finite(p)) return false;
  const auto intersects = [](const Point& a, const Point& b,
                             const Point& c, const Point& d) {
    const auto cross = [](const Point& p, const Point& q, const Point& r) {
      return static_cast<double>(q.x-p.x)*(r.y-p.y) -
             static_cast<double>(q.y-p.y)*(r.x-p.x);
    };
    const double eps = 1.0e-7;
    if (std::max(a.x,b.x)+eps < std::min(c.x,d.x) ||
        std::max(c.x,d.x)+eps < std::min(a.x,b.x) ||
        std::max(a.y,b.y)+eps < std::min(c.y,d.y) ||
        std::max(c.y,d.y)+eps < std::min(a.y,b.y)) return false;
    return cross(a,b,c)*cross(a,b,d) <= eps &&
           cross(c,d,a)*cross(c,d,b) <= eps;
  };
  const auto reached_or_passed = [&](const Point& origin, const Point& corner) {
    // Match the executor's existing 12 cm corner acceptance. A clear shortcut
    // alone is not progress: transient visibility must not undo a committed
    // turn while the robot is still approaching it.
    if (std::hypot(body.x-corner.x, body.y-corner.y) <= .12) return true;
    const double dx = corner.x-origin.x, dy = corner.y-origin.y;
    return dx*dx+dy*dy > 1.0e-12 &&
      (body.x-corner.x)*dx+(body.y-corner.y)*dy >= 0.;
  };
  // The incoming origin remains fixed across heartbeat re-densification. Once
  // the body reaches/passes a corner, consume only a CURRENTLY safe shortcut
  // that leaves a simple ordered path; all remaining edges are checked below.
  while (candidate.size() > 2U &&
         reached_or_passed(incoming_origin, candidate[1]) &&
         edge_safe(candidate.front(), candidate[2])) {
    bool simple = true;
    for (std::size_t j = 3U; j+1U < candidate.size(); ++j) {
      if (intersects(candidate.front(), candidate[2], candidate[j], candidate[j+1U])) {
        simple = false;
        break;
      }
    }
    if (!simple) break;
    incoming_origin = candidate[1];
    candidate.erase(candidate.begin()+1);
    ++consumed;
  }
  for (std::size_t i = 1U; i < candidate.size(); ++i) {
    if (!edge_safe(candidate[i-1U], candidate[i])) return false;
    for (std::size_t j = 1U; j+1U < i; ++j) {
      if (intersects(candidate[j-1U], candidate[j], candidate[i-1U], candidate[i])) return false;
    }
  }
  remaining = std::move(candidate);
  return true;
}

}  // namespace far_planner

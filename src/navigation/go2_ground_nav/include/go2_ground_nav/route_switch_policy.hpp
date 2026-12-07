#pragma once

#include "go2_ground_nav/ordered_route_executor.hpp"
#include <cmath>
#include <vector>

namespace go2_ground_nav {

enum class RouteSwitchDecision { HEARTBEAT, IMPROVED, STABLE, HOLD_COMMIT, HOLD_PENDING, HOLD_UNSAFE };
inline bool acceptRouteSwitch(RouteSwitchDecision d) {
  return d==RouteSwitchDecision::HEARTBEAT || d==RouteSwitchDecision::IMPROVED ||
         d==RouteSwitchDecision::STABLE;
}
inline const char* routeSwitchDecisionName(RouteSwitchDecision d) {
  switch (d) {
    case RouteSwitchDecision::HEARTBEAT: return "HEARTBEAT";
    case RouteSwitchDecision::IMPROVED: return "IMPROVED";
    case RouteSwitchDecision::STABLE: return "STABLE";
    case RouteSwitchDecision::HOLD_COMMIT: return "HOLD_COMMIT";
    case RouteSwitchDecision::HOLD_PENDING: return "HOLD_PENDING";
    case RouteSwitchDecision::HOLD_UNSAFE: return "HOLD_UNSAFE";
  }
  return "HOLD_UNSAFE";
}

// Route choice is independent from permission to move. An old BLOCKED route
// remains stopped while a newly checked candidate establishes stable geometry.
// A clearly shorter safe route may improve the choice without waiting for the
// commitment timer; thus commitment does not force a needless old detour.
class RouteSwitchPolicy {
 public:
  void reset() { pending_.clear(); pending_since_=last_seen_=blocked_since_=-1.; }
  RouteSwitchDecision consider(const OrderedRouteResult& current,
      const OrderedRouteResult& candidate, const std::vector<RoutePoint>& next,
      double x,double y,double now,double commit_age,double commit_seconds,
      double stable_seconds,double switch_distance) {
    if (candidate.reason==OrderedRouteReason::FINISHED && candidate.final_leg) {
      reset(); return RouteSwitchDecision::IMPROVED;
    }
    if (!candidate.ok() || !std::isfinite(now) || !std::isfinite(commit_age) ||
        !std::isfinite(stable_seconds) || stable_seconds<0.) {
      reset(); return RouteSwitchDecision::HOLD_UNSAFE;
    }
    if (current.ok()) blocked_since_=-1.;
    else if (blocked_since_<0.) blocked_since_=now;
    const auto bearing=[&](const RoutePoint& p){return std::atan2(p.second-y,p.first-x);};
    const double delta=bearing(candidate.target)-bearing(current.target);
    const double heading_change=std::abs(std::atan2(std::sin(delta),std::cos(delta)));
    const double corner_gap=std::hypot(candidate.active_corner.first-current.active_corner.first,
                                        candidate.active_corner.second-current.active_corner.second);
    if (current.ok() && current.final_leg==candidate.final_leg && corner_gap<=.10 &&
        heading_change<=.35) {
      reset(); return RouteSwitchDecision::HEARTBEAT;
    }
    const double improvement=std::max(.30,.20*current.remaining);
    if (current.ok() && candidate.remaining+improvement<current.remaining) {
      reset(); return RouteSwitchDecision::IMPROVED;
    }
    const auto key=spine(next);
    bool same=key.size()==pending_.size() && !key.empty() && last_seen_>=0. &&
              now>=last_seen_ && now-last_seen_<=.6;
    for (std::size_t i=0;i<key.size() && same;++i)
      same=std::hypot(key[i].first-pending_[i].first,key[i].second-pending_[i].second)<=.10;
    if (!same) { pending_=key; pending_since_=now; }
    last_seen_=now;
    // Small geometric adjustments can still reverse the first leg. Include
    // direction, not only distance to an arbitrary point on the new polyline.
    const bool material_switch=corner_gap>switch_distance || heading_change>.35 ||
                              current.final_leg!=candidate.final_leg;
    if (current.ok() && material_switch && commit_age<commit_seconds)
      return RouteSwitchDecision::HOLD_COMMIT;
    if (now-pending_since_+1e-9<stable_seconds ||
        (!current.ok() && now-blocked_since_+1e-9<stable_seconds))
      return RouteSwitchDecision::HOLD_PENDING;
    reset(); return RouteSwitchDecision::STABLE;
  }

 private:
  static std::vector<RoutePoint> spine(const std::vector<RoutePoint>& route) {
    std::vector<RoutePoint> key;
    if (route.size()<2) return key;
    for (std::size_t i=1;i+1<route.size();++i) {
      const double a=std::atan2(route[i].second-route[i-1].second,route[i].first-route[i-1].first);
      const double b=std::atan2(route[i+1].second-route[i].second,route[i+1].first-route[i].first);
      if (std::abs(std::atan2(std::sin(b-a),std::cos(b-a)))>.12) key.push_back(route[i]);
    }
    key.push_back(route.back()); return key;
  }
  std::vector<RoutePoint> pending_;
  double pending_since_{-1.},last_seen_{-1.},blocked_since_{-1.};
};
}  // namespace go2_ground_nav

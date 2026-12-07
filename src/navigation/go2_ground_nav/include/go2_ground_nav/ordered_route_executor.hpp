#pragma once

#include "go2_ground_nav/route_tracking.hpp"
#include "go2_ground_nav/bidirectional_tracking.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>

namespace go2_ground_nav {

inline double executableRouteRate(double value,double minimum,double maximum) {
  if (!std::isfinite(value) || !std::isfinite(minimum) || !std::isfinite(maximum) ||
      minimum<0. || maximum<minimum || std::abs(value)<=1e-4) return 0.;
  return std::copysign(std::min(maximum,std::max(minimum,std::abs(value))),value);
}

// Do not turn a few degrees of scan/pose noise into alternating gait requests.
// The final swept collision check still vetoes any unsafe straight command.
class RouteSteeringHysteresis {
 public:
  void reset() { active_=false; direction_=1.; }
  bool update(double heading) {
    if (!std::isfinite(heading)) { reset(); return false; }
    if (active_ && direction_*heading<.035) active_=false;
    else if (!active_ && std::abs(heading)>.10) {
      active_=true; direction_=std::copysign(1.,heading);
    }
    return active_;
  }
 private:
  bool active_{false};
  double direction_{1.};
};

// Retain a turn side only near the rear +/-pi seam of the same required corner.
// A changed corner or a heading away from that seam establishes a new
// shortest turn; an old sign must not turn a new +120 degree target clockwise.
class RouteAlignmentDirection {
 public:
  void reset() { have_corner_=false; direction_=1.; }
  double update(double heading,const RoutePoint& corner) {
    if (!std::isfinite(heading) || !std::isfinite(corner.first) ||
        !std::isfinite(corner.second)) { reset(); return 0.; }
    const bool changed=!have_corner_ ||
        std::hypot(corner.first-corner_.first,corner.second-corner_.second)>.10;
    const double seam_start=std::acos(-1.)-.20;
    if (changed || std::abs(heading)<=seam_start)
      direction_=std::copysign(1.,heading);
    if (changed) corner_=corner;
    have_corner_=true;
    return std::abs(heading)>seam_start ?
        std::copysign(std::abs(heading),direction_) : heading;
  }
 private:
  bool have_corner_{false};
  double direction_{1.};
  RoutePoint corner_{};
};

inline double executableRouteSpeed(double value,double minimum,double maximum) {
  return executableRouteRate(value,minimum,maximum);
}

// Immediate body-frame raw braking while the same confirmed frame waits for
// its historical map pose. Check the actual command, not a full-speed box.
inline bool rawRouteSweepClear(const std::vector<RoutePoint>& points,double speed,
                              double yaw_rate,double clearance) {
  if (!std::isfinite(clearance) || clearance<=0.) return false;
  return sweptMotionSafe(0.,0.,0.,speed,yaw_rate,
      [&](double ax,double ay,double bx,double by) {
        const double dx=bx-ax,dy=by-ay,length=dx*dx+dy*dy;
        for (const auto& p:points) {
          if (!std::isfinite(p.first) || !std::isfinite(p.second)) return false;
          const double t=length>0. ? std::max(0.,std::min(1.,
              ((p.first-ax)*dx+(p.second-ay)*dy)/length)) : 0.;
          if (std::hypot(p.first-ax-t*dx,p.second-ay-t*dy)<clearance-1e-9) return false;
        }
        return true;
      });
}

template <typename PureYawSafe>
double orderedRouteSafeAlignmentRate(double heading,double max_rate,bool turning_blocked,
                                    PureYawSafe safe,double min_rate=0.) {
  if (!std::isfinite(heading) || !std::isfinite(max_rate) || max_rate<=0. || turning_blocked) return 0.;
  const double rate=executableRouteRate(heading,min_rate,max_rate);
  return std::abs(rate)>1e-4 && safe(rate) ? rate : 0.;
}

// Empty route messages revoke motion too, so they must advance the same source
// watermark as nonempty paths. Reset rejects all pre-reset in-flight routes.
class OrderedRouteStampFence {
 public:
  bool accept(int64_t stamp,double source_age,double maximum_age) {
    if (stamp<=0 || stamp<=watermark_ || !std::isfinite(source_age) ||
        source_age<-.05 || source_age>maximum_age) return false;
    watermark_=stamp; return true;
  }
  void reset(int64_t cutoff) { watermark_=std::max(watermark_,cutoff); }
  int64_t watermark() const { return watermark_; }
 private:
  int64_t watermark_{0};
};

// Continuous collision geometry and discrete ground support are separate.
// Rechecking a safe capsule with inflated cell-centre occupancy can reject
// the same FAR path solely because the rolling grid changed raster phase.
template <typename Grid>
bool orderedRouteSupportedSegment(const Grid& grid,double ax,double ay,double bx,double by,
                                 double clearance,double max_step,double max_slope) {
  if (!grid.segmentHasClearance(ax,ay,bx,by,clearance)) return false;
  const int steps=std::max(1,static_cast<int>(std::ceil(std::hypot(bx-ax,by-ay)/(grid.resolution()*.5))));
  int previous_x=0,previous_y=0;
  for (int i=0;i<=steps;++i) {
    const double t=static_cast<double>(i)/steps;
    int x=0,y=0;
    if (!grid.worldToCell(ax+t*(bx-ax),ay+t*(by-ay),x,y) || !grid.directlySupported(x,y)) return false;
    if (i>0 && !grid.departureTransition(previous_x,previous_y,x,y,max_step,max_slope)) return false;
    previous_x=x; previous_y=y;
  }
  return true;
}

enum class OrderedRouteReason { OK, EMPTY, INVALID, START_MISMATCH, BLOCKED, FINISHED };
inline const char* orderedRouteReasonName(OrderedRouteReason reason) {
  switch (reason) {
    case OrderedRouteReason::OK: return "OK";
    case OrderedRouteReason::EMPTY: return "EMPTY";
    case OrderedRouteReason::INVALID: return "INVALID";
    case OrderedRouteReason::START_MISMATCH: return "START_MISMATCH";
    case OrderedRouteReason::BLOCKED: return "BLOCKED";
    case OrderedRouteReason::FINISHED: return "FINISHED";
  }
  return "INVALID";
}

struct OrderedRouteResult {
  OrderedRouteReason reason{OrderedRouteReason::EMPTY};
  std::vector<RoutePoint> prefix;
  RoutePoint target{};
  RoutePoint active_corner{};
  double remaining{0.};
  double remaining_to_corner{0.};
  double task_progress{0.};
  std::size_t corner_index{0};
  bool final_leg{false};
  bool target_is_connector{false};
  bool target_distance_limited{false};
  bool ok() const { return reason == OrderedRouteReason::OK; }
};

inline bool orderedRouteComplete(const OrderedRouteResult& result,double physical_distance,double tolerance) {
  return (result.ok() || result.reason==OrderedRouteReason::FINISHED) && result.final_leg &&
      std::isfinite(physical_distance) && physical_distance<=tolerance && result.remaining<=tolerance;
}

// Executes an ordered FAR polyline. It never searches for an alternative path
// and never replaces a required corner by a chord to a later waypoint.
class OrderedRouteExecutor {
 public:
  void configure(double lookahead, double horizon, double start_distance,
                 double corner_tolerance = .12, double corridor_width = .20) {
    lookahead_ = lookahead; horizon_ = horizon; start_distance_ = start_distance;
    corner_tolerance_ = corner_tolerance; corridor_width_ = corridor_width;
  }
  void reset() {
    route_.clear(); arc_.clear(); corners_.clear(); cursor_ = corner_ = 0;
    spine_.clear(); spine_active_=spine_offset_=0;
    task_progress_ = 0.; have_robot_ = false; valid_ = true;
  }
  void clearRoute() {
    route_.clear(); arc_.clear(); corners_.clear(); cursor_ = corner_ = 0;
    have_robot_ = false; valid_ = true;
  }
  bool setRoute(const std::vector<RoutePoint>& points) {
    std::vector<RoutePoint> next;
    if (points.size() > 32768) { clearRoute(); valid_ = false; return false; }
    for (const auto& p : points) {
      if (!std::isfinite(p.first) || !std::isfinite(p.second)) {
        clearRoute(); valid_ = false; return false;
      }
      if (next.empty() || distance(next.back(), p) > 1e-6) next.push_back(p);
    }
    if (next.size() < 2) { clearRoute(); valid_ = false; return false; }
    for (std::size_t i = 1; i < next.size(); ++i) {
      if (distance(next[i-1], next[i]) > 1.000001) {
        clearRoute(); valid_ = false; return false;
      }
    }
    if (next == route_) return true;
    // FAR may re-densify from the current body on every heartbeat. Preserve
    // total physically measured progress; accepting a route never earns it.
    route_ = std::move(next); cursor_ = corner_ = 0; valid_ = true;
    arc_.assign(route_.size(), 0.);
    for (std::size_t i = 1; i < route_.size(); ++i)
      arc_[i] = arc_[i-1] + distance(route_[i-1], route_[i]);
    corners_.clear();
    for (std::size_t i = 1; i + 1 < route_.size(); ++i) {
      const double a = std::atan2(route_[i].second-route_[i-1].second,
                                  route_[i].first-route_[i-1].first);
      const double b = std::atan2(route_[i+1].second-route_[i].second,
                                  route_[i+1].first-route_[i].first);
      if (std::abs(std::atan2(std::sin(b-a), std::cos(b-a))) > .12) corners_.push_back(i);
    }
    corners_.push_back(route_.size()-1);
    std::vector<RoutePoint> next_spine;
    for (const auto index:corners_) next_spine.push_back(route_[index]);
    bool same_spine=false;
    if (next_spine.size()<=spine_.size()) {
      const std::size_t offset=spine_.size()-next_spine.size();
      same_spine=offset<=spine_active_;
      for (std::size_t i=0;i<next_spine.size() && same_spine;++i)
        same_spine=distance(next_spine[i],spine_[offset+i])<=.10;
      if (same_spine) {
        spine_offset_=offset; corner_=spine_active_-offset;
        cursor_=corner_>0 ? corners_[corner_-1] : 0;
      }
    }
    if (!same_spine) { spine_=std::move(next_spine); spine_active_=spine_offset_=0; }
    return true;
  }

  template <typename SegmentSafe>
  OrderedRouteResult update(double x, double y, SegmentSafe safe) {
    OrderedRouteResult out;
    if (!valid_ || !std::isfinite(x) || !std::isfinite(y)) {
      out.reason = OrderedRouteReason::INVALID; return out;
    }
    if (route_.size() < 2) return out;
    const RoutePoint robot{x,y};
    // A required corner can be consumed only by actually approaching it.
    while (corner_ + 1 < corners_.size() &&
           distance(robot, route_[corners_[corner_]]) <= corner_tolerance_) {
      cursor_ = corners_[corner_]; ++corner_;
      spine_active_=spine_offset_+corner_;
    }
    const std::size_t end = corners_[corner_];
    std::size_t best_segment = std::min(cursor_, route_.size()-2);
    RoutePoint projected = route_[best_segment];
    double best_distance = std::numeric_limits<double>::infinity(), projected_arc = 0.;
    // Search only a contiguous nearby prefix, bounded by the first unconsumed
    // corner. A crossing or a returning hairpin leg cannot steal projection.
    const double search_start = arc_[best_segment];
    for (std::size_t i = best_segment; i < end; ++i) {
      if (arc_[i] > search_start + 1.0) break;
      const RoutePoint p = project(robot, route_[i], route_[i+1]);
      const double d = distance(robot, p);
      if (d < best_distance - 1e-6) {
        best_distance=d; projected=p; best_segment=i;
        projected_arc=arc_[i]+distance(route_[i],p);
      }
    }
    if (best_distance > start_distance_) { out.reason=OrderedRouteReason::START_MISMATCH; return out; }
    cursor_ = best_segment;
    connector_start_=robot; connector_end_=projected;
    if (have_robot_) {
      const auto& a=route_[cursor_]; const auto& b=route_[cursor_+1];
      const double length=distance(a,b), dx=x-last_robot_.first, dy=y-last_robot_.second;
      const double along=(dx*(b.first-a.first)+dy*(b.second-a.second))/length;
      const double movement=std::hypot(dx,dy);
      // Credit NET movement from the last earned anchor. Summing positive
      // per-frame increments would turn stationary +/-noise into progress.
      if (movement>.30) last_robot_=robot;
      else if (along>=.10) { task_progress_+=std::min(movement,along); last_robot_=robot; }
    } else {
      last_robot_=robot;
    }
    have_robot_=true;
    out.task_progress=task_progress_; out.corner_index=end; out.active_corner=route_[end];
    out.final_leg=corner_+1==corners_.size();
    out.remaining=distance(robot,projected)+arc_.back()-projected_arc;
    out.remaining_to_corner=distance(robot,projected)+arc_[end]-projected_arc;
    if (corner_ + 1 == corners_.size() && distance(robot,route_.back()) <= corner_tolerance_) {
      out.reason=OrderedRouteReason::FINISHED; out.prefix.push_back(robot); return out;
    }
    out.prefix.push_back(robot);
    if (!safe(x,y,projected.first,projected.second)) { out.reason=OrderedRouteReason::BLOCKED; return out; }
    if (distance(robot,projected)>1e-6) out.prefix.push_back(projected);
    // Check the ordered polyline, including every bend, to the local horizon.
    RoutePoint previous=projected;
    double remaining=horizon_;
    for (std::size_t i=cursor_+1; i<route_.size() && remaining>1e-6; ++i) {
      const double length=distance(previous,route_[i]);
      RoutePoint next=route_[i];
      if (length>remaining) next={previous.first+(next.first-previous.first)*remaining/length,
                                  previous.second+(next.second-previous.second)*remaining/length};
      if (!safe(previous.first,previous.second,next.first,next.second)) {
        out.reason=OrderedRouteReason::BLOCKED; return out;
      }
      out.prefix.push_back(next); remaining-=std::min(length,remaining); previous=next;
    }
    // Arc lookahead stops at the next required corner even when a chord to a
    // later point happens to be collision-free in the current snapshot.
    const auto at_arc=[this,end](double target_arc) {
      for (std::size_t i=cursor_; i<end; ++i) {
        if (target_arc<=arc_[i+1]) {
          const double fraction=(target_arc-arc_[i])/(arc_[i+1]-arc_[i]);
          return RoutePoint{route_[i].first+fraction*(route_[i+1].first-route_[i].first),
                            route_[i].second+fraction*(route_[i+1].second-route_[i].second)};
        }
      }
      return route_[end];
    };
    double target_advance=std::min(arc_[end]-projected_arc,lookahead_);
    out.target=at_arc(projected_arc+target_advance);
    bool target_safe=safe(x,y,out.target.first,out.target.second);
    // Shorten lookahead only along this same ordered FAR leg. This avoids
    // turning sideways for a tiny projection connector when a nearer forward
    // point already provides an independently safe chord. Never change side,
    // skip the required corner, or accept an unchecked shortened target.
    for (int i=0;i<8 && !target_safe && target_advance>1e-6;++i) {
      out.target_distance_limited=true;
      target_advance*=.5;
      out.target=at_arc(projected_arc+target_advance);
      target_safe=safe(x,y,out.target.first,out.target.second);
    }
    // Even a connector shorter than corner tolerance matters near a tight
    // obstacle: the ordered line can be safe while its farther carrot chord
    // cuts the corner. Execute the already checked connector first instead.
    const double connector_distance=distance(robot,projected);
    if (!target_safe) {
      if (connector_distance<=1e-6) { out.reason=OrderedRouteReason::BLOCKED; return out; }
      out.target=projected; out.target_is_connector=true; out.target_distance_limited=true;
    } else if (connector_distance>corner_tolerance_) {
      // A supported, collision-checked chord to the SAME active leg is a
      // forward re-entry. Do not turn 90 degrees to erase a 13 cm lateral
      // error first. The target still cannot pass an unconsumed corner.
      // Include only this checked join in the motion corridor; swept motion
      // keeps checking obstacles and ground independently on every tick.
      connector_end_=out.target;
    }
    out.reason=OrderedRouteReason::OK;
    return out;
  }

  // A predicted point may stay near the active ordered section; it cannot
  // skip ahead to a nearby later leg of a U or cross an unconsumed corner.
  bool withinActiveCorridor(double x, double y) const {
    if (route_.size()<2 || corners_.empty() || !std::isfinite(x) || !std::isfinite(y)) return false;
    const RoutePoint p{x,y};
    if (distance(connector_start_,connector_end_)>1e-6 &&
        distance(p,project(p,connector_start_,connector_end_))<=corridor_width_) return true;
    for (std::size_t i=cursor_; i<corners_[corner_] && arc_[i]<=arc_[cursor_]+horizon_+.2; ++i)
      if (distance(p,project(p,route_[i],route_[i+1]))<=corridor_width_) return true;
    return false;
  }
  double taskProgress() const { return task_progress_; }

 private:
  static double distance(const RoutePoint& a,const RoutePoint& b) {
    return std::hypot(a.first-b.first,a.second-b.second);
  }
  static RoutePoint project(const RoutePoint& p,const RoutePoint& a,const RoutePoint& b) {
    const double dx=b.first-a.first,dy=b.second-a.second;
    const double t=std::max(0.,std::min(1.,((p.first-a.first)*dx+(p.second-a.second)*dy)/(dx*dx+dy*dy)));
    return {a.first+t*dx,a.second+t*dy};
  }
  std::vector<RoutePoint> route_;
  std::vector<double> arc_;
  std::vector<std::size_t> corners_;
  std::vector<RoutePoint> spine_;
  std::size_t spine_active_{0},spine_offset_{0};
  std::size_t cursor_{0},corner_{0};
  double lookahead_{.6},horizon_{2.},start_distance_{.6},corner_tolerance_{.12},corridor_width_{.20};
  double task_progress_{0.};
  RoutePoint last_robot_{};
  RoutePoint connector_start_{},connector_end_{};
  bool have_robot_{false},valid_{true};
};

}  // namespace go2_ground_nav

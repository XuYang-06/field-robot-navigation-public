#pragma once

#include <algorithm>
#include <cmath>
#include <limits>

namespace go2_ground_nav {

struct RouteSegmentDiagnostic {
  const char* reason{"CLEAR"};
  double x{0.}, y{0.}, obstacle_x{0.}, obstacle_y{0.};
  double distance{std::numeric_limits<double>::infinity()};
  double from_height{0.}, to_height{0.};
};

// Read-only explanation of the same continuous clearance and ground checks
// used by orderedRouteSupportedSegment. Never changes a motion decision.
template <typename Grid>
RouteSegmentDiagnostic diagnoseRouteSegment(const Grid& grid,
    double ax,double ay,double bx,double by,double clearance,double max_step,double max_slope) {
  RouteSegmentDiagnostic result;
  if (!std::isfinite(ax) || !std::isfinite(ay) || !std::isfinite(bx) ||
      !std::isfinite(by) || !std::isfinite(clearance) || clearance<0.) {
    result.reason="INVALID_GEOMETRY"; return result;
  }
  const double dx=bx-ax,dy=by-ay,length=dx*dx+dy*dy;
  for (const auto& obstacle:grid.confirmedObstaclePoints()) {
    const double t=length>0. ? std::max(0.,std::min(1.,
        ((obstacle.first-ax)*dx+(obstacle.second-ay)*dy)/length)) : 0.;
    const double distance=std::hypot(obstacle.first-ax-t*dx,obstacle.second-ay-t*dy);
    if (distance<result.distance) {
      result.distance=distance; result.obstacle_x=obstacle.first; result.obstacle_y=obstacle.second;
      result.x=ax+t*dx; result.y=ay+t*dy;
    }
  }
  if (result.distance<=clearance+1e-9) { result.reason="OBSTACLE_CLEARANCE"; return result; }
  const int steps=std::max(1,static_cast<int>(std::ceil(std::hypot(dx,dy)/(grid.resolution()*.5))));
  int previous_x=0,previous_y=0;
  for (int i=0;i<=steps;++i) {
    const double t=static_cast<double>(i)/steps;
    int x=0,y=0;
    result.x=ax+t*dx; result.y=ay+t*dy;
    if (!grid.worldToCell(result.x,result.y,x,y)) { result.reason="OUTSIDE_GRID"; return result; }
    if (!grid.directlySupported(x,y)) { result.reason="NO_GROUND_SUPPORT"; return result; }
    if (i>0 && !grid.departureTransition(previous_x,previous_y,x,y,max_step,max_slope)) {
      result.reason="GROUND_TRANSITION";
      result.from_height=grid.groundZ(previous_x,previous_y); result.to_height=grid.groundZ(x,y);
      return result;
    }
    previous_x=x; previous_y=y;
  }
  return result;
}

}  // namespace go2_ground_nav

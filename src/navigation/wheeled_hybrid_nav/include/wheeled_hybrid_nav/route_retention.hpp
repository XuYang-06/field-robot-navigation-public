#pragma once
#include "wheeled_hybrid_nav/planner_core.hpp"
#include <algorithm>
#include <cmath>
#include <limits>

namespace wheeled_hybrid_nav {
inline std::vector<Pose> canonicalPath(const std::vector<Pose>& path) {
  std::vector<Pose> clean;
  for(const auto& point:path) {
    if(clean.empty()||std::hypot(point.x-clean.back().x,point.y-clean.back().y)>1e-6||
       std::abs(normalizeYaw(point.yaw-clean.back().yaw))>1e-6)clean.push_back(point);
  }
  return clean;
}
struct RetentionResult {
  bool valid;
  size_t new_progress;
  const char* reason;
};

// begin/end are inclusive path-point indices supplied by the active follower.
// That feedback, not XY projection, decides when a cusp or spin is complete.
inline RetentionResult evaluateRetainedPath(
    const CollisionCostmap& map,const std::vector<Pose>& path,const Pose& body,
    size_t progress,double max_deviation,bool protect_maneuver=false,
    size_t maneuver_begin=0,size_t maneuver_end=0) {
  if(path.size()<2||progress>=path.size()||
      !std::isfinite(body.x)||!std::isfinite(body.y)||!std::isfinite(body.yaw)||
      !std::isfinite(max_deviation)||max_deviation<0)
    return {false,progress,"INVALID_ROUTE"};
  if(protect_maneuver&&(maneuver_begin>=maneuver_end||maneuver_end>=path.size()))
    return {false,progress,"INVALID_MANEUVER"};
  if(!protect_maneuver&&progress>=path.size()-1)
    return {false,progress,"ROUTE_FINISHED"};

  const size_t end=protect_maneuver?maneuver_end:path.size()-1;
  const size_t begin=protect_maneuver?
    (progress>=end?maneuver_begin:std::max(progress,maneuver_begin)):progress;
  double best=std::numeric_limits<double>::infinity(),searched_arc=0;
  Pose projection;
  size_t segment=begin;
  // Never project across a protected cusp into a geometrically nearby later leg.
  for(size_t i=begin;i<end;++i) {
    const auto& a=path[i];const auto& b=path[i+1];
    const double dx=b.x-a.x,dy=b.y-a.y,den=dx*dx+dy*dy;
    const double t=den>1e-12?
      std::max(0.,std::min(1.,((body.x-a.x)*dx+(body.y-a.y)*dy)/den)):0;
    Pose candidate{a.x+t*dx,a.y+t*dy,a.yaw};
    const double distance=std::hypot(body.x-candidate.x,body.y-candidate.y);
    if(distance<best){best=distance;projection=candidate;segment=i;}
    searched_arc+=std::hypot(dx,dy);
    if(searched_arc>1.5)break;
  }
  if(best>max_deviation)return {false,segment,"PATH_DEVIATION"};
  if(!segmentFree(map,body,projection)||!segmentFree(map,projection,path[segment+1]))
    return {false,segment,"CURRENT_SEGMENT_BLOCKED"};
  if(protect_maneuver) {
    for(size_t i=segment+1;i<end;++i)
      if(!segmentFree(map,path[i],path[i+1]))
        return {false,segment,"MANEUVER_BLOCKED"};
    return {true,segment,"MANEUVER_RETAINED"};
  }
  if(!pathFree(map,path,segment+1))return {false,segment,"REMAINING_PATH_BLOCKED"};
  return {true,segment,"PATH_RETAINED"};
}
}  // namespace wheeled_hybrid_nav

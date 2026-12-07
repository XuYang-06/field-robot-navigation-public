// Pure closed-loop geometry/controller regression; no ROS or motor interfaces.
#include "go2_ground_nav/control_continuity.hpp"
#include "go2_ground_nav/ordered_route_executor.hpp"

#include <cmath>
#include <iostream>
#include <stdexcept>
#include <vector>

namespace {
void require(bool condition, const char* message) {
  if (!condition) throw std::runtime_error(message);
}
std::vector<go2_ground_nav::RoutePoint> straightRoute() {
  std::vector<go2_ground_nav::RoutePoint> route;
  for (int i=0;i<=160;++i) route.emplace_back(i*.05,0.);
  return route;
}
bool corridorSweep(const go2_ground_nav::OrderedRouteExecutor& route,double x,double speed) {
  return go2_ground_nav::sweptMotionSafe(x,0.,0.,speed,0.,
      [&route](double,double,double bx,double by) { return route.withinActiveCorridor(bx,by); });
}
}

int main() {
  go2_ground_nav::OrderedRouteExecutor short_route;
  short_route.configure(1.,1.2,1.5);
  require(short_route.setRoute(straightRoute()),"short route rejected valid polyline");
  const auto clear=[](double,double,double,double) { return true; };
  require(short_route.update(0.,0.,clear).ok(),"short route did not initialize");
  require(!corridorSweep(short_route,0.,1.4),"old short horizon did not reproduce high-speed veto");

  go2_ground_nav::OrderedRouteExecutor route;
  route.configure(1.,3.,1.5);
  require(route.setRoute(straightRoute()),"high-speed route rejected valid polyline");
  go2_ground_nav::ControlContinuity continuity(1.,2.);
  double x=0.,maximum_speed=0.;
  for (int tick=0;tick<400 && 8.-x>.25;++tick) {
    const auto result=route.update(x,0.,clear);
    require(result.ok(),"valid straight high-speed route became blocked");
    const double distance=std::hypot(result.target.first-x,result.target.second);
    const auto desired=go2_ground_nav::directionalTrackingCommand(0.,false,distance,
        std::min(result.remaining,result.remaining_to_corner),1.4,1.,.75);
    const auto output=continuity.update(desired.speed,desired.yaw_rate,.1);
    require(output.speed>=0. && output.speed<=1.4+1e-9,"speed left wheel navigation bounds");
    require(std::abs(output.yaw_rate)<1e-9,"straight route unexpectedly turned");
    require(corridorSweep(route,x,output.speed),"3 m checked horizon vetoed valid high-speed sweep");
    continuity.acceptCollisionChecked(output);
    maximum_speed=std::max(maximum_speed,output.speed);
    x+=output.speed*.1;
  }
  require(maximum_speed>=1.399,"controller failed to reach requested 5 km/h ceiling");
  require(8.-x<=.25,"high-speed route did not approach final goal");
  // A point beyond the old 1.25 m admission range must still stop the faster
  // command. The same capsule predicate is used by production control.
  require(!go2_ground_nav::rawRouteSweepClear({{1.90,0.}},1.4,0.,.30),
          "obstacle in high-speed braking sweep was missed");
  require(go2_ground_nav::rawRouteSweepClear({{2.05,0.}},1.4,0.,.30),
          "obstacle outside the actual sweep falsely blocked it");
  continuity.update(1.4,0.,.1,true);
  require(continuity.command().speed==0. && continuity.command().yaw_rate==0.,
          "emergency stop was delayed by acceleration filtering");
  std::cout<<"PASS: 1.4 m/s reached; 3 m route horizon remains safe; distant obstacle and emergency vetoes retained\n";
}

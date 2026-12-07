#include "go2_ground_nav/ground_grid.hpp"
#include "go2_ground_nav/ordered_route_executor.hpp"
#include "go2_ground_nav/route_segment_diagnostics.hpp"
#include <cassert>
#include <cstring>
#include <iostream>

using namespace go2_ground_nav;
GroundGrid floorGrid(bool gap=false,bool step=false,bool obstacle=false) {
  GroundGrid grid(41,41,.1,-2.05,-2.05);
  for (int y=0;y<41;++y) for (int x=0;x<41;++x) {
    double wx,wy; grid.cellToWorld(x,y,wx,wy);
    if (gap && x==24) continue;
    grid.addPoint(wx,wy,step && x>=24 ? .15 : 0.,0.,.04,.1);
  }
  if (obstacle) {
    grid.addPoint(.57,.12,.5,.5,.04,.1);
    grid.addPoint(.56,.11,.5,.5,.04,.1);
  }
  grid.finalize(1,2,.3,true,2,.05); return grid;
}
int main() {
  auto floor=floorGrid(),wall=floorGrid(false,false,true),gap=floorGrid(true),step=floorGrid(false,true);
  assert(std::strcmp(diagnoseRouteSegment(floor,0.,0.,1.,0.,.26,.04,.35).reason,"CLEAR")==0);
  auto collision=diagnoseRouteSegment(wall,0.,0.,1.,0.,.26,.04,.35);
  assert(std::strcmp(collision.reason,"OBSTACLE_CLEARANCE")==0);
  assert(std::abs(collision.obstacle_x-.56)<1e-9 && std::abs(collision.distance-.11)<1e-9);
  assert(std::strcmp(diagnoseRouteSegment(gap,0.,0.,1.,0.,.26,.04,.35).reason,"NO_GROUND_SUPPORT")==0);
  assert(std::strcmp(diagnoseRouteSegment(step,0.,0.,1.,0.,.26,.04,.35).reason,"GROUND_TRANSITION")==0);
  assert(std::strcmp(diagnoseRouteSegment(floor,0.,0.,3.,0.,.26,.04,.35).reason,"OUTSIDE_GRID")==0);
  for (const auto* grid:{&floor,&wall,&gap,&step}) for (int x=-15;x<=15;++x) for(int y=-15;y<=15;++y) {
    bool safe=orderedRouteSupportedSegment(*grid,0.,0.,x*.1,y*.1,.26,.04,.35);
    auto detail=diagnoseRouteSegment(*grid,0.,0.,x*.1,y*.1,.26,.04,.35);
    assert(safe==(std::strcmp(detail.reason,"CLEAR")==0));
  }
  std::cout<<"route segment diagnostics: 3844 decision parity cases passed\n";
}

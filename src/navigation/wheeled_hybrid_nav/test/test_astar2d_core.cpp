#include "wheeled_hybrid_nav/planner_core.hpp"
#include <algorithm>
#include <cassert>
#include <cmath>
#include <iostream>
#include <limits>

namespace wh=wheeled_hybrid_nav;
constexpr double pi=3.14159265358979323846;

wh::CollisionCostmap floorMap(unsigned int width=160,unsigned int height=100,
                             double resolution=.05,double ox=-1.,double oy=-1.) {
  wh::CollisionCostmap map(width,height,resolution,ox,oy,0);
  map.freezeSupport();return map;
}
void requirePath(const wh::CollisionCostmap& map,const wh::PlanResult& result) {
  std::cerr<<result.reason<<" iterations="<<result.iterations<<" ms="<<result.milliseconds<<'\n';
  assert(!result.path.empty());assert(wh::pathFree(map,result.path));
  for(size_t i=1;i<result.path.size();++i){
    const auto& a=result.path[i-1];const auto& b=result.path[i];
    const double dx=b.x-a.x,dy=b.y-a.y;
    if(std::hypot(dx,dy)>1e-8){
      assert(dx*std::cos(a.yaw)+dy*std::sin(a.yaw)>0.);
      assert(std::abs(wh::normalizeYaw(std::atan2(dy,dx)-a.yaw))<1e-8);
      assert(std::abs(wh::normalizeYaw(a.yaw-b.yaw))<1e-8);
    }
  }
}
size_t translationSegments(const std::vector<wh::Pose>& path) {
  size_t count=0;
  for(size_t i=1;i<path.size();++i)
    count+=std::hypot(path[i].x-path[i-1].x,path[i].y-path[i-1].y)>1e-8;
  return count;
}

int main() {
  wh::SearchOptions options;
  {
    auto map=floorMap(120,100,.05,-5.,-4.);
    const wh::Pose start{-4.813,-3.717,-.7},goal{-1.127,-1.332,2.2};
    const auto result=wh::planAStar2D(map,start,goal,options);requirePath(map,result);
    assert(result.path.front().x==start.x&&result.path.front().y==start.y&&result.path.front().yaw==start.yaw);
    assert(result.path.back().x==goal.x&&result.path.back().y==goal.y);
    assert(translationSegments(result.path)==1);
    assert(std::abs(wh::pathLength(result.path)-std::hypot(goal.x-start.x,goal.y-start.y))<1e-9);
    assert(std::abs(wh::normalizeYaw(result.path.back().yaw-std::atan2(goal.y-start.y,goal.x-start.x)))<1e-9);
    // The position-only goal does not add a final rotation or a car-like loop.
    auto same=wh::planAStar2D(map,start,{start.x,start.y,start.yaw+pi},options);
    requirePath(map,same);assert(wh::pathLength(same.path)==0.);
    for(const auto& p:same.path)assert(p.yaw==start.yaw);
    auto budget=options;budget.max_iterations=1;
    auto direct=wh::planAStar2D(map,start,goal,budget);requirePath(map,direct);
    assert(direct.reason=="PATH_OK_ASTAR2D_BUDGET");
  }
  {
    auto map=floorMap();wh::GridOptions grid;grid.resolution=.05;grid.radius=.26;
    std::vector<wh::TerrainPoint> wall;
    for(int i=0;i<=140;++i)wall.push_back({-1.+i*.05,0.,.5,.5});
    wh::addObstacles(map,wall,grid);
    const wh::Pose start{0.,.30,0.},goal{4.,.30,0.};
    const auto result=wh::planAStar2D(map,start,goal,options);requirePath(map,result);
    double highest=0.;for(const auto& p:result.path)highest=std::max(highest,p.y);
    assert(highest>.44);assert(translationSegments(result.path)<10);
    // Compare the translational objective used by the 2D search, isolating
    // clearance preference from the separate execution cost of in-place turns.
    auto travel=options;travel.spin_penalty=travel.change_penalty=0.;travel.non_straight_penalty=1.;
    assert(wh::pathCost(map,result.path,travel)<wh::pathCost(map,{start,goal},travel));
    // With no soft preference the visible straight line remains admissible.
    auto shortest=options;shortest.cost_penalty=0.;
    auto straight=wh::planAStar2D(map,start,goal,shortest);requirePath(map,straight);
    assert(translationSegments(straight.path)==1);
  }
  {
    // A barely costly stripe should not create three stop/turn legs: the
    // shortcut adds under 5% travel cost and removes unnecessary rotations.
    auto map=floorMap(100,60);
    for(unsigned int x=35;x<=65;++x)map.setCost(x,20,10);
    const wh::Pose start{.025,.025,0.},goal{3.025,.025,0.};
    const auto result=wh::planAStar2D(map,start,goal,options);requirePath(map,result);
    assert(translationSegments(result.path)==1);
    assert(wh::pathCost(map,result.path,options)<3.*1.05);
  }
  {
    // A one-cell soft-cost detour must not demand extra stop/turn legs when
    // the straight connection remains in that same narrow route corridor.
    auto map=floorMap(100,60);
    for(unsigned int x=35;x<=65;++x)map.setCost(x,20,30);
    const wh::Pose start{.025,.025,0.},goal{3.025,.025,0.};
    const auto result=wh::planAStar2D(map,start,goal,options);requirePath(map,result);
    assert(translationSegments(result.path)==1);
    assert(std::abs(wh::pathLength(result.path)-3.)<1e-9);
  }
  {
    // A right-angle corridor has no diagonal exit through its unknown corner.
    wh::CollisionCostmap map(90,90,.05,-1.,-1.,255);
    for(unsigned int x=20;x<=70;++x)map.setCost(x,20,0);
    for(unsigned int y=20;y<=70;++y)map.setCost(70,y,0);
    map.freezeSupport();
    const wh::Pose start{.025,.025,0.},goal{2.525,2.525,-pi};
    auto result=wh::planAStar2D(map,start,goal,options);requirePath(map,result);
    assert(translationSegments(result.path)==2);
    assert(std::abs(wh::normalizeYaw(result.path.back().yaw-pi/2))<1e-8);
    bool spin=false;
    for(size_t i=1;i<result.path.size();++i){
      const auto& a=result.path[i-1];const auto& b=result.path[i];
      if(std::hypot(a.x-b.x,a.y-b.y)<1e-8&&std::abs(wh::normalizeYaw(b.yaw-a.yaw))>1e-8)spin=true;
    }
    assert(spin);
  }
  {
    // Opposite corners and row endpoints are disconnected, even though their
    // flattened indices are adjacent. Neither search nor simplification may jump.
    wh::CollisionCostmap corners(2,2,.1,0.,0.,255);
    corners.setCost(0,0,0);corners.setCost(1,1,0);corners.freezeSupport();
    assert(wh::planAStar2D(corners,{.05,.05,0.},{.15,.15,0.},options).path.empty());
    wh::CollisionCostmap rows(4,2,.1,0.,0.,255);
    rows.setCost(3,0,0);rows.setCost(0,1,0);rows.freezeSupport();
    assert(wh::planAStar2D(rows,{.35,.05,0.},{.05,.15,0.},options).path.empty());
    auto wall=floorMap(80,60);
    for(unsigned int y=0;y<60;++y)wall.setCost(40,y,255);
    wall.freezeSupport();
    assert(wh::planAStar2D(wall,{0.,0.,0.},{2.,0.,0.},options).path.empty());
    // Raw circle swept-segment checks also block a sub-cell hole in a wall.
    auto raw=floorMap(80,60);wh::GridOptions grid;grid.radius=.26;
    std::vector<wh::TerrainPoint> points;
    for(int y=0;y<=60;++y)points.push_back({1.,-1.+y*.05,.5,.5});
    wh::addObstacles(raw,points,grid);
    assert(wh::planAStar2D(raw,{0.,0.,0.},{2.,0.,0.},options).path.empty());
  }
  {
    // Real 0.634 m wall separation; no larger radius and no hard soft-cost veto.
    auto map=floorMap(130,90,.05,0.,0.);wh::GridOptions grid;grid.resolution=.05;grid.radius=.30;
    std::vector<wh::TerrainPoint> walls;
    for(int i=0;i<=125;++i){
      walls.push_back({.025+i*.05,2.008,.5,.5});
      walls.push_back({.025+i*.05,2.642,.5,.5});
    }
    wh::addObstacles(map,walls,grid);
    auto result=wh::planAStar2D(map,{.525,2.325,0.},{5.525,2.325,0.},options);
    requirePath(map,result);assert(wh::pathLength(result.path)<5.15);
    // Actual sub-cell start can clear an obstacle although its cell centre cannot.
    auto subcell=floorMap(100,100,.05,0.,0.);grid.radius=.26;
    wh::addObstacles(subcell,{{2.425,2.025,.5,.5}},grid);
    const wh::Pose start{2.162,2.025,pi},goal{1.25,2.025,0.};
    unsigned int x,y;assert(subcell.worldToMap(start.x,start.y,x,y));
    assert(subcell.getCost(x,y)>=253);assert(wh::isFree(subcell,start.x,start.y));
    result=wh::planAStar2D(subcell,start,goal,options);requirePath(subcell,result);
    assert(result.path.front().x==start.x&&result.path.front().y==start.y);
    // An actually occupied start and an out-of-map goal remain rejected.
    auto occupied=wh::planAStar2D(subcell,{2.425,2.025,0.},goal,options);
    assert(occupied.path.empty()&&occupied.reason=="START_OCCUPIED_OR_OUTSIDE_SUPPORT");
    assert(wh::planAStar2D(subcell,start,{100.,2.,0.},options).path.empty());
    auto invalid=options;invalid.cost_penalty=-1.;
    assert(wh::planAStar2D(subcell,start,goal,invalid).reason=="INVALID_SEARCH_PARAMETERS");
    for(double value:{-1.,std::numeric_limits<double>::quiet_NaN(),std::numeric_limits<double>::infinity()}){
      invalid=options;invalid.spin_penalty=value;
      assert(wh::planAStar2D(subcell,start,goal,invalid).reason=="INVALID_SEARCH_PARAMETERS");
      invalid=options;invalid.turning_radius=value;
      assert(wh::planAStar2D(subcell,start,goal,invalid).reason=="INVALID_SEARCH_PARAMETERS");
    }
  }
  std::cout<<"A* 2D: soft-cost centring, exact endpoints, forward spins, support/corners, "
    "narrow clearance and occupied-start rejection passed\n";
}

#include "wheeled_hybrid_nav/planner_core.hpp"
#include "smac_planner/collision_checker.hpp"
#include <algorithm>
#include <cassert>
#include <cmath>
#include <iostream>
#include <limits>
namespace wh=wheeled_hybrid_nav;
nav2_costmap_2d::Costmap2D freeMap(unsigned int width,unsigned int height){return nav2_costmap_2d::Costmap2D(width,height,.1,0,0,0);}
double originalPointClearance(const std::vector<wh::Pose>& path,
  const std::vector<wh::TerrainPoint>& points) {
  double minimum=std::numeric_limits<double>::infinity();
  for(size_t i=1;i<path.size();++i) {
    const auto& a=path[i-1];const auto& b=path[i];
    const double dx=b.x-a.x,dy=b.y-a.y,length2=dx*dx+dy*dy;
    for(const auto& p:points) {
      const double t=length2>0?std::max(0.0,std::min(1.0,((p.x-a.x)*dx+(p.y-a.y)*dy)/length2)):0;
      minimum=std::min(minimum,std::hypot(a.x+t*dx-p.x,a.y+t*dy-p.y));
    }
  }
  return minimum;
}
void requirePath(const char* name,const wh::PlanResult& result) {
  std::cerr<<name<<" reason="<<result.reason<<" iterations="<<result.iterations
    <<" ms="<<result.milliseconds<<'\n';
  assert(!result.path.empty());
}
int main() {
  {
    wh::GridOptions grid;grid.resolution=.05;grid.radius=.26;
    std::vector<wh::TerrainPoint> terrain;
    for(int y=-30;y<=30;++y)for(int x=0;x<=70;++x)terrain.push_back({x*.1,y*.1,0,0});
    terrain.push_back({3,0,-.3,wh::negative_obstacle});
    terrain.push_back({5,0,0,-1}); // unknown is not free or a negative-obstacle label
    auto map=wh::buildCostmap(terrain,{},grid);
    assert(!wh::isFree(*map,3,0));
    assert(!wh::isFree(*map,3,.35)); // outside old 26 cm radius but inside wheel support
    assert(wh::isFree(*map,5,0));
    assert(map->rawObstacleCount()==1);
    auto copy=map->clone();assert(!wh::isFree(*copy,3,.35));
    wh::SearchOptions search;search.allow_spin=true;
    auto path=wh::planAStar2D(*map,{1,0,0},{6,0,0},search);
    requirePath("negative terrain detour",path);
    assert(wh::pathFree(*map,path.path));
    assert(!wh::segmentFree(*map,{1,0,0},{6,0,0}));
    auto unsupported=wh::buildCostmap({{3,0,-.3,wh::negative_obstacle}},{},grid);
    assert(!wh::isFree(*unsupported,3,0)); // no fallback to an older free map
    assert(unsupported->rawObstacleCount()==1);
  }
  wh::SearchOptions options;options.max_iterations=100000;
  options.allow_reverse=false;options.allow_spin=false; // retain the original Dubins regressions
  {
    auto map=freeMap(80,60);auto p=wh::planHybrid(map,{1,1,0},{1,1,0},options);
    assert(!p.path.empty());assert(wh::pathLength(p.path)==0);
    p=wh::planHybrid(map,{1,1,0},{1.02,1,0},options);assert(!p.path.empty());
    p=wh::planHybrid(map,{1,1,0},{5,1,0},options);assert(!p.path.empty());assert(wh::pathFree(map,p.path));
    assert(wh::pathLength(p.path)<4.4);
  }
  {
    wh::GridOptions grid;grid.resolution=.05;
    wh::CollisionCostmap map(100,100,.05,0,0,0);
    const std::vector<wh::TerrainPoint> obstacles{{1.45,2.025,.2,1}};
    wh::addObstacles(map,obstacles,grid);
    const wh::Pose start{1.05,2.025,0},goal{.35,2.025,0};
    auto blocked=wh::planHybrid(map,start,goal,options);
    assert(blocked.path.empty()); // every forward primitive hits, while centre is valid
    auto reverse=options;reverse.allow_reverse=true;
    auto p=wh::planHybrid(map,start,goal,reverse);
    requirePath("reverse escape from forward-blocked pose",p);
    assert(wh::pathFree(map,p.path));
    assert(originalPointClearance(p.path,obstacles)>=grid.radius-1e-8);
    assert(p.path.size()>1);
    assert((p.path[1].x-start.x)*std::cos(start.yaw)+
      (p.path[1].y-start.y)*std::sin(start.yaw)<0);
    assert(wh::pathLength(p.path)<.9);
    assert(wh::pathCost(p.path,reverse)>wh::pathLength(p.path));
  }
  {
    wh::GridOptions grid;grid.resolution=.05;
    wh::CollisionCostmap map(100,100,.05,0,0,0);
    const std::vector<wh::TerrainPoint> obstacles{{2.425,2.025,.2,1}};
    wh::addObstacles(map,obstacles,grid);
    const wh::Pose start{2.025,2.025,0},goal{2.025,3.525,1.5707963267948966};
    auto blocked=wh::planHybrid(map,start,goal,options);
    assert(blocked.path.empty());
    auto spin=options;spin.allow_spin=true;
    auto p=wh::planHybrid(map,start,goal,spin);
    requirePath("spin then leave forward-blocked pose",p);
    assert(wh::pathFree(map,p.path));
    assert(originalPointClearance(p.path,obstacles)>=grid.radius-1e-8);
    size_t spins=0;
    for(size_t i=1;i<p.path.size();++i) {
      const double distance=std::hypot(p.path[i].x-p.path[i-1].x,p.path[i].y-p.path[i-1].y);
      const double yaw=std::abs(wh::normalizeYaw(p.path[i].yaw-p.path[i-1].yaw));
      if(distance<1e-5&&yaw>1e-5){++spins;assert(yaw<.09);}
    }
    assert(spins>0);
    assert(wh::pathCost(p.path,spin)>wh::pathLength(p.path));
    auto in_place=wh::planHybrid(map,start,{start.x,start.y,1.5707963267948966},spin);
    requirePath("same-position in-place turn",in_place);
    assert(in_place.reason=="PATH_OK_SPIN");
    assert(in_place.path.size()>10&&wh::pathLength(in_place.path)==0);
    assert(std::abs(wh::normalizeYaw(in_place.path.back().yaw-1.5707963267948966))<1e-5);
    assert(wh::pathCost(in_place.path,spin)>1);
  }
  {
    // A differential-drive robot facing across a narrow corridor can rotate
    // once and leave along it. A car-like analytic connector previously chose
    // several short forward/reverse fragments despite their greater cost.
    wh::GridOptions grid;grid.resolution=.05;
    wh::CollisionCostmap map(140,140,.05,-3.5,-3.5,0);
    std::vector<wh::TerrainPoint> walls;
    for(int i=0;i<=28;++i)for(double x:{-.38,.38})
      walls.push_back({x,-.70+i*.05,.3,1});
    wh::addObstacles(map,walls,grid);
    wh::SearchOptions differential;differential.max_iterations=100000;
    const wh::Pose start{0,0,0},goal{0,1.8,1.5707963267948966};
    auto p=wh::planHybrid(map,start,goal,differential);
    requirePath("direct spin and straight corridor exit",p);
    assert(p.reason=="PATH_OK_DIRECT_SPIN");
    assert(wh::pathFree(map,p.path));
    assert(originalPointClearance(p.path,walls)>=grid.radius-1e-8);
    assert(std::abs(wh::pathLength(p.path)-1.8)<1e-8);
    assert(std::abs(wh::pathCost(p.path,differential)-(1.8+1.5707963267948966*.6*2))<1e-8);
    size_t spins=0;
    for(size_t i=1;i<p.path.size();++i) {
      const auto& a=p.path[i-1];const auto& b=p.path[i];
      assert(std::abs(b.x)<1e-8);
      if(std::hypot(b.x-a.x,b.y-a.y)<1e-6) {
        ++spins;assert(std::abs(wh::normalizeYaw(b.yaw-a.yaw))<.09);
      }else {
        assert(b.y>a.y);assert(std::abs(wh::normalizeYaw(b.yaw-goal.yaw))<1e-8);
      }
    }
    assert(spins>=18);
    // A valid direct candidate also survives exhaustion of the lattice search.
    differential.max_iterations=1;
    p=wh::planHybrid(map,start,goal,differential);
    assert(p.reason=="PATH_OK_DIRECT_SPIN"&&wh::pathFree(map,p.path));
    auto open=freeMap(80,60);
    p=wh::planHybrid(open,{3,3,0},{2,3,0},differential);
    requirePath("direct reverse candidate",p);
    // Smac may find a lower-cost reverse route ending at its permitted goal
    // cell/tolerance. Test the selected motion, not which candidate supplied it.
    assert(wh::pathFree(open,p.path));
    assert(wh::pathCost(p.path,differential)<=differential.reverse_penalty+1e-8);
    const double position_tolerance=differential.tolerance+open.getResolution();
    const double angle_tolerance=2*3.141592653589793/differential.angle_bins+1e-8;
    assert(std::hypot(p.path.back().x-2,p.path.back().y-3)<=position_tolerance);
    assert(std::abs(wh::normalizeYaw(p.path.back().yaw))<=angle_tolerance);
    double reverse_distance=0;
    for(size_t i=1;i<p.path.size();++i) {
      const auto& a=p.path[i-1];const auto& b=p.path[i];
      const double dx=b.x-a.x,dy=b.y-a.y;
      const double heading=a.yaw+.5*wh::normalizeYaw(b.yaw-a.yaw);
      if(std::hypot(dx,dy)>1e-6) {
        assert(dx*std::cos(heading)+dy*std::sin(heading)<0);
        reverse_distance+=std::hypot(dx,dy);
      }
    }
    assert(reverse_distance>1-position_tolerance);
    p=wh::planHybrid(open,{3,3,0},{4,3,1.5707963267948966},differential);
    requirePath("direct or cheaper endpoint-heading connection",p);
    assert(wh::pathFree(open,p.path));
    assert(wh::pathCost(p.path,differential)<=1+1.5707963267948966*.6*2+1e-8);
    assert(std::abs(wh::normalizeYaw(p.path.back().yaw-1.5707963267948966))<=angle_tolerance);
    assert(std::hypot(p.path.back().x-4,p.path.back().y-3)<=position_tolerance);
    p=wh::planHybrid(open,{3,3,3.141592653589793-.01},
      {2,3,-3.141592653589793+.01},differential);
    requirePath("direct or cheaper wrapped-heading connection",p);
    assert(wh::pathFree(open,p.path));
    assert(wh::pathCost(p.path,differential)<=1+.02*.6*2+1e-8);
    assert(std::hypot(p.path.back().x-2,p.path.back().y-3)<=position_tolerance);
    assert(std::abs(wh::normalizeYaw(p.path.back().yaw-(-3.141592653589793+.01)))<=angle_tolerance);
    double rotation=0;
    for(size_t i=1;i<p.path.size();++i)
      rotation+=std::abs(wh::normalizeYaw(p.path[i].yaw-p.path[i-1].yaw));
    assert(rotation<=.02+angle_tolerance); // cross +/-pi without a gratuitous full turn
  }
  {
    // Direct connections must never bypass either unknown/blocked raster
    // cells or a raw obstacle circle whose centre-cell representation is free.
    wh::SearchOptions differential;differential.max_iterations=1000;
    auto wall=freeMap(80,60);
    for(unsigned int y=0;y<60;++y)wall.setCost(40,y,254);
    auto p=wh::planHybrid(wall,{1,3,0},{6,3,0},differential);
    assert(p.path.empty());
    wall.setCost(40,30,255); // unknown is not a direct-connection opening
    p=wh::planHybrid(wall,{1,3.05,0},{6,3.05,0},differential);
    assert(p.path.empty());
    wh::CollisionCostmap raw_only(100,80,.05,0,0,0);
    raw_only.rememberObstacle({2,2.351,.2,1},.30);
    const wh::Pose start{.525,2.351,0},goal{4.525,2.351,0};
    assert(wh::segmentFree(static_cast<const nav2_costmap_2d::Costmap2D&>(raw_only),start,goal));
    assert(!wh::segmentFree(raw_only,start,goal));
    differential.max_iterations=1;
    p=wh::planHybrid(raw_only,start,goal,differential);
    assert(p.reason!="PATH_OK_DIRECT_SPIN");
    assert(p.path.empty()||wh::pathFree(raw_only,p.path));
  }
  // Search tables are reused by upstream static storage: both shrinking and new widths matter.
  for(const auto& size:std::vector<std::pair<unsigned int,unsigned int>>{{120,100},{60,40},{90,55},{40,40}}) {
    auto map=freeMap(size.first,size.second);auto p=wh::planHybrid(map,{.6,.6,0},{2.5,.6,0},options);
    assert(!p.path.empty());assert(wh::pathFree(map,p.path));
  }
  {
    auto map=freeMap(80,60);for(unsigned int y=0;y<60;++y)map.setCost(40,y,254);
    auto p=wh::planHybrid(map,{1,3,0},{6,3,0},options);assert(p.path.empty());
  }
  {
    auto map=freeMap(100,80);
    for(unsigned int x=40;x<=50;++x)for(unsigned int y=25;y<=45;++y)map.setCost(x,y,253);
    auto p=wh::planHybrid(map,{1,3.5,0},{8,3.5,0},options);
    std::cerr<<"detour reason="<<p.reason<<" iterations="<<p.iterations<<" ms="<<p.milliseconds<<'\n';
    assert(!p.path.empty());assert(wh::pathFree(map,p.path));assert(wh::pathLength(p.path)>7);
  }
  {
    auto map=freeMap(80,60);
    for(double yaw:{3.141592653589793-1e-6,-3.141592653589793+1e-6}) {
      auto p=wh::planHybrid(map,{6,3,yaw},{2,3,yaw},options);
      assert(!p.path.empty());assert(wh::pathLength(p.path)<4.5);
      for(const auto& q:p.path)assert(std::isfinite(q.yaw));
    }
  }
  {
    auto map=freeMap(100,100);
    const wh::Pose start{1.127,1.194,.324};
    wh::Pose goal{start.x+4*std::cos(start.yaw),start.y+4*std::sin(start.yaw),start.yaw};
    auto p=wh::planHybrid(map,start,goal,options);assert(p.path.size()>2);
    const double first=std::atan2(p.path[1].y-start.y,p.path[1].x-start.x);
    assert(std::abs(wh::normalizeYaw(first-start.yaw))<.15);
  }
  {
    std::vector<wh::TerrainPoint> terrain;
    for(int y=0;y<=50;++y)for(int x=0;x<=50;++x)terrain.push_back({.05+x*.1,.05+y*.1,0,0});
    std::vector<wh::TerrainPoint> obstacles{{2.05,2.05,.2,1}};
    wh::GridOptions grid;auto map=wh::buildCostmap(terrain,obstacles,grid);
    assert(!wh::isFree(*map,2.05,2.05));assert(!wh::isFree(*map,2.25,2.05));
    assert(wh::isFree(*map,2.45,2.05)); // single 30cm inflation, not doubled
    assert(!wh::isFree(*map,-1,-1));
    terrain.push_back({3.05,3.05,.11,.11});map=wh::buildCostmap(terrain,{},grid);
    assert(!wh::isFree(*map,3.05,3.05)); // preserve low-obstacle classification
  }
  {
    // Moving an observation within one cell must change the inflation distances.
    // The old cell-centre kernel overblocked the left cell and missed the upper
    // right diagonal cell for this near-corner observation.
    wh::CollisionCostmap map(80,60,.1,0,0,0);wh::GridOptions grid;
    const std::vector<wh::TerrainPoint> points{{2.099,2.099,.2,1}};
    wh::addObstacles(map,points,grid);
    assert(map.rawObstacleCount()==1);
    auto copy=map.clone();
    assert(copy->rawObstacleCount()==1);
    assert(!copy->rawPointFree(2.099,2.099));
    assert(wh::isFree(map,1.75,2.05));  // actual point distance 0.3524 m
    assert(!wh::isFree(map,2.35,2.25)); // actual point distance 0.2929 m
    auto opposite=freeMap(80,60);
    wh::addObstacles(opposite,{{2.001,2.001,.2,1}},grid);
    assert(!wh::isFree(opposite,1.75,2.05));
    assert(wh::isFree(opposite,2.35,2.25));
    auto p=wh::planHybrid(map,{.55,1.75,0},{4.55,1.75,0},options);
    requirePath("offset-obstacle search",p);
    assert(wh::pathFree(map,p.path));
    assert(originalPointClearance(p.path,points)>=grid.radius-1e-8);
    assert(wh::pathLength(p.path)<4.15);
    for(double radius:{0.0,.001}) {
      auto tiny=freeMap(80,60);grid.radius=radius;grid.soft_distance=0;
      wh::addObstacles(tiny,points,grid);
      assert(tiny.getCost(20,20)==254);
      auto blocked=wh::planHybrid(tiny,{2.099,2.099,0},{4.55,1.75,0},options);
      assert(blocked.reason=="START_OCCUPIED_OR_OUTSIDE_SUPPORT");
      assert(blocked.path.empty());
    }
  }
  {
    // A crossing shorter than the old 0.4-cell sample interval must not skip a
    // blocked cell. Both endpoint cells are free in this diagonal sliver.
    auto map=freeMap(10,10);map.setCost(1,1,253);
    const wh::Pose a{.099,.102,0},b{.102,.099,0};
    assert(wh::isFree(map,a.x,a.y)&&wh::isFree(map,b.x,b.y));
    assert(!wh::segmentFree(map,a,b));
    assert(!wh::segmentFree(map,b,a));
    assert(!wh::segmentFree(map,{.1,.11,0},{.1,.19,0}));
    // Leaving a grid corner in the positive direction still touches its lower
    // left closed cell at the start; the reverse direction must agree.
    auto corner=freeMap(40,40);corner.setCost(19,19,253);
    const wh::Pose corner_a{2,2,0},corner_b{2.5,2.5,0};
    assert(wh::isFree(corner,corner_a.x,corner_a.y));
    assert(!wh::segmentFree(corner,corner_a,corner_b));
    assert(!wh::segmentFree(corner,corner_b,corner_a));
    assert(!wh::segmentFree(corner,corner_a,corner_a));
  }
  {
    // Cell centres clear the obstacle, while the actual segment cuts its 30 cm
    // circle. Reject during search, allowing the search to find a wider curve.
    wh::CollisionCostmap map(120,100,.05,0,0,0);wh::GridOptions grid;grid.resolution=.05;
    const std::vector<wh::TerrainPoint> points{{2.025,2.074,.2,1}};
    wh::addObstacles(map,points,grid);
    const wh::Pose a{1.8,2.351,0},b{2.25,2.351,0};
    assert(wh::isFree(map,a.x,a.y)&&wh::isFree(map,b.x,b.y));
    assert(wh::segmentFree(static_cast<const nav2_costmap_2d::Costmap2D&>(map),a,b));
    assert(!wh::segmentFree(map,a,b));
    auto p=wh::planHybrid(map,{.525,2.351,0},{4.525,2.351,0},options);
    requirePath("continuous circle alternative",p);
    assert(wh::pathFree(map,p.path));
    assert(originalPointClearance(p.path,points)>=grid.radius-1e-8);
  }
  {
    wh::CollisionCostmap map(80,80,.05,0,0,0);map.freezeSupport();
    wh::GridOptions grid;grid.resolution=.05;grid.radius=.26;
    const std::vector<wh::TerrainPoint> points{{2.,2.,.3,1}};
    wh::addObstacles(map,points,grid);
    const wh::Pose a{1.7,2.2,0},b{2.3,2.2,0};
    assert(wh::isFree(map,a.x,a.y)&&wh::isFree(map,b.x,b.y));
    assert(!wh::segmentFree(map,a,b)&&!wh::segmentFree(map,b,a));
    assert(!wh::pathFree(map,{a,b}));
    // Frozen support still visits a tiny unsupported sliver and both cells of a boundary.
    wh::CollisionCostmap hole(40,40,.1,0,0,0);hole.setCost(1,1,255);hole.freezeSupport();
    hole.setCost(1,1,253); // Inflation is not evidence that ground was observed.
    assert(!hole.supportedCell(1,1));
    assert(!wh::segmentFree(hole,{.099,.102,0},{.102,.099,0}));
    assert(!wh::segmentFree(hole,{.1,.11,0},{.1,.19,0}));
  }
  {
    // The production build freezes ground before static/shared inflation. Its
    // unknown holes remain unknown even where that inflation paints a lethal cell.
    wh::GridOptions grid;grid.resolution=.05;grid.radius=.26;grid.support_fill=0.;
    auto map=wh::buildCostmap({{0.,0.,0.,0.},{2.,2.,0.,0.}},{{1.,1.,.3,1.}},grid);
    unsigned int x,y;assert(map->worldToMap(1.,1.,x,y));
    assert(map->hasFrozenSupport()&&map->getCost(x,y)>=253&&!map->supportedCell(x,y));
    // A sub-cell location outside the circle still needs independent floor support.
    bool checked=false;
    for(unsigned int yy=0;yy<map->getSizeInCellsY();++yy)for(unsigned int xx=0;xx<map->getSizeInCellsX();++xx) {
      if(map->getCost(xx,yy)<253||map->getCost(xx,yy)==255||map->supportedCell(xx,yy))continue;
      const double px=map->getOriginX()+(xx+.999)*grid.resolution;
      const double py=map->getOriginY()+(yy+.999)*grid.resolution;
      if(map->rawPointFree(px,py)) {
        assert(!wh::isFree(*map,px,py));assert(!wh::segmentFree(*map,{px,py,0},{px,py,0}));checked=true;
      }
    }
    assert(checked);
    auto copy=map->clone();assert(copy->hasFrozenSupport()&&!copy->supportedCell(x,y));
    // Hand-built/legacy maps with no support snapshot retain their strict raster contract.
    wh::CollisionCostmap legacy(40,40,.1,0,0,0);legacy.setCost(10,10,253);
    assert(!legacy.hasFrozenSupport()&&legacy.rawPointFree(1.05,1.05));
    assert(!wh::isFree(legacy,1.05,1.05));
    assert(!wh::segmentFree(legacy,{.95,1.05,0},{1.15,1.05,0}));
    assert(!wh::isFree(static_cast<const nav2_costmap_2d::Costmap2D&>(legacy),1.05,1.05));
  }
  {
    // Raw wall separation is 0.634 m. At 5 cm resolution the old snapped wall
    // centres were only 0.600 m apart and their closed 0.30 m disks sealed it.
    // Exercise the real forward Dubins search, not merely grid connectivity.
    wh::GridOptions grid;grid.resolution=.05;
    std::vector<wh::TerrainPoint> ground,lower,upper,all_obstacles;
    for(int y=0;y<=80;++y)for(int x=0;x<=120;++x)
      ground.push_back({.025+x*.05,.025+y*.05,0,0});
    for(int x=0;x<=120;++x) {
      lower.push_back({.025+x*.05,2.008,.2,.2});
      upper.push_back({.025+x*.05,2.642,.2,.2});
    }
    all_obstacles=lower;all_obstacles.insert(all_obstacles.end(),upper.begin(),upper.end());
    auto mixed_terrain=ground;mixed_terrain.insert(mixed_terrain.end(),lower.begin(),lower.end());
    auto mixed=wh::buildCostmap(mixed_terrain,upper,grid);
    auto incremental=wh::buildCostmap(mixed_terrain,{},grid);
    wh::addObstacles(*incremental,upper,grid);
    auto all_static_terrain=mixed_terrain;
    all_static_terrain.insert(all_static_terrain.end(),upper.begin(),upper.end());
    auto all_static=wh::buildCostmap(all_static_terrain,{},grid);
    const size_t cells=static_cast<size_t>(mixed->getSizeInCellsX())*mixed->getSizeInCellsY();
    assert(incremental->getSizeInCellsX()==mixed->getSizeInCellsX());
    assert(incremental->getSizeInCellsY()==mixed->getSizeInCellsY());
    assert(all_static->getSizeInCellsX()==mixed->getSizeInCellsX());
    assert(all_static->getSizeInCellsY()==mixed->getSizeInCellsY());
    for(size_t i=0;i<cells;++i) {
      assert(mixed->getCharMap()[i]==incremental->getCharMap()[i]);
      assert(mixed->getCharMap()[i]==all_static->getCharMap()[i]);
    }
    const wh::Pose start{.525,2.325,0},goal{5.525,2.325,0};
    auto p=wh::planHybrid(*mixed,start,goal,options);
    requirePath("continuous-wall narrow Dubins search",p);
    assert(wh::pathFree(*mixed,p.path));
    assert(wh::pathLength(p.path)<5.15);
    assert(originalPointClearance(p.path,all_obstacles)>=grid.radius-1e-8);
    wh::addObstacles(*mixed,{{3.025,2.325,.2,1}},grid);
    p=wh::planHybrid(*mixed,start,goal,options);
    std::cerr<<"blocked narrow corridor reason="<<p.reason<<" iterations="<<p.iterations
      <<" ms="<<p.milliseconds<<'\n';
    assert(p.path.empty());
  }
  std::cout<<"Hybrid core: same-pose, resize, blocked, detour, yaw wrap, continuous inflation, "
    "offset obstacles, exact grid traversal, raw-circle alternatives, narrow Dubins corridor, reverse escape, "
    "in-place turns, independent support, precise continuous clearance and collision-checked direct differential connections passed\n";
}

#include "wheeled_hybrid_nav/planner_core.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <stdexcept>
#include "smac_planner/a_star.hpp"

namespace wheeled_hybrid_nav {
constexpr double pi = 3.14159265358979323846;
double normalizeYaw(double yaw) { return std::atan2(std::sin(yaw), std::cos(yaw)); }

void CollisionCostmap::freezeSupport() {
  const size_t size=static_cast<size_t>(getSizeInCellsX())*getSizeInCellsY();
  support_.resize(size);
  for(size_t i=0;i<size;++i)support_[i]=getCharMap()[i]<253;
}
bool CollisionCostmap::supportedCell(unsigned int x,unsigned int y) const {
  if(x>=getSizeInCellsX()||y>=getSizeInCellsY())return false;
  if(!hasFrozenSupport())return getCost(x,y)<253;
  const size_t index=static_cast<size_t>(y)*getSizeInCellsX()+x;
  return index<support_.size()&&support_[index];
}
void CollisionCostmap::rememberObstacle(const TerrainPoint& point,double radius) {
  unsigned int x,y;
  if(!std::isfinite(point.x)||!std::isfinite(point.y)||!std::isfinite(radius)||radius<0||
      !worldToMap(point.x,point.y,x,y))return;
  constexpr double bucket_size=.5;
  const int bx=static_cast<int>(std::floor(point.x/bucket_size));
  const int by=static_cast<int>(std::floor(point.y/bucket_size));
  raw_obstacles_[bucketKey(bx,by)].push_back({point.x,point.y,radius});
  maximum_radius_=std::max(maximum_radius_,radius);
  ++raw_obstacle_count_;
}
bool CollisionCostmap::rawPointFree(double x,double y) const {
  return rawSegmentFree(x,y,x,y);
}
bool CollisionCostmap::rawSegmentFree(double ax,double ay,double bx,double by) const {
  if(!std::isfinite(ax)||!std::isfinite(ay)||!std::isfinite(bx)||!std::isfinite(by))return false;
  constexpr double bucket_size=.5;
  const int x0=static_cast<int>(std::floor((std::min(ax,bx)-maximum_radius_)/bucket_size));
  const int y0=static_cast<int>(std::floor((std::min(ay,by)-maximum_radius_)/bucket_size));
  const int x1=static_cast<int>(std::floor((std::max(ax,bx)+maximum_radius_)/bucket_size));
  const int y1=static_cast<int>(std::floor((std::max(ay,by)+maximum_radius_)/bucket_size));
  const double dx=bx-ax,dy=by-ay,length2=dx*dx+dy*dy;
  for(int y=y0;y<=y1;++y)for(int x=x0;x<=x1;++x) {
    const auto found=raw_obstacles_.find(bucketKey(x,y));
    if(found==raw_obstacles_.end())continue;
    for(const auto& p:found->second) {
      const double t=length2>0?std::max(0.0,std::min(1.0,((p.x-ax)*dx+(p.y-ay)*dy)/length2)):0;
      const double ex=ax+t*dx-p.x,ey=ay+t*dy-p.y;
      if(ex*ex+ey*ey<=p.radius*p.radius+1e-12)return false;
    }
  }
  return true;
}

namespace {
// Preserve the observed point's sub-cell position. Snapping it to its containing
// cell centre before inflation can close a valid passage, or miss a near point.
// Both the full static build and incremental shared layer use this exact kernel.
void inflateObstacle(nav2_costmap_2d::Costmap2D& map,
  const TerrainPoint& point, const GridOptions& options) {
  unsigned int point_x,point_y;
  if(!std::isfinite(point.x)||!std::isfinite(point.y)||
      !map.worldToMap(point.x,point.y,point_x,point_y))return;
  // A point occupies its own cell even when radius is smaller than its distance
  // to that cell's centre (including radius == 0).
  map.setCost(point_x,point_y,254);
  const double resolution=map.getResolution();
  const double reach=options.radius+options.soft_distance;
  const int width=map.getSizeInCellsX(),height=map.getSizeInCellsY();
  const int x0=std::max(0,static_cast<int>(std::floor((point.x-reach-map.getOriginX())/resolution)));
  const int y0=std::max(0,static_cast<int>(std::floor((point.y-reach-map.getOriginY())/resolution)));
  const int x1=std::min(width-1,static_cast<int>(std::floor((point.x+reach-map.getOriginX())/resolution)));
  const int y1=std::min(height-1,static_cast<int>(std::floor((point.y+reach-map.getOriginY())/resolution)));
  for(int y=y0;y<=y1;++y)for(int x=x0;x<=x1;++x) {
    const double wx=map.getOriginX()+(x+.5)*resolution;
    const double wy=map.getOriginY()+(y+.5)*resolution;
    const double distance=std::hypot(wx-point.x,wy-point.y);
    if(distance>reach+1e-8)continue;
    const unsigned char cost=distance<=options.radius+1e-8?253:
      static_cast<unsigned char>(std::max(1.0,200.0*(1.0-(distance-options.radius)/options.soft_distance)));
    const auto old=map.getCost(x,y);
    // A soft cost never creates ground support in an unknown cell.
    if(cost>=253||old!=255)map.setCost(x,y,old==255?cost:std::max(old,cost));
  }
}
void inflateObstacle(CollisionCostmap& map,const TerrainPoint& point,const GridOptions& options) {
  map.rememberObstacle(point,options.radius);
  inflateObstacle(static_cast<nav2_costmap_2d::Costmap2D&>(map),point,options);
}
}  // namespace

std::unique_ptr<CollisionCostmap> buildCostmap(
  const std::vector<TerrainPoint>& terrain, const std::vector<TerrainPoint>& obstacles,
  const GridOptions& o) {
  if (!(o.resolution > 0) || o.radius < 0 || o.support_fill < 0 || o.soft_distance < 0 ||
      !std::isfinite(o.negative_support_radius) || o.negative_support_radius < 0 ||
      o.obstacle_height <= o.free_height) throw std::invalid_argument("invalid grid parameters");
  double min_x=std::numeric_limits<double>::infinity(), min_y=min_x;
  double max_x=-min_x, max_y=-min_x;
  for (const auto& p:terrain) {
    if (!std::isfinite(p.x)||!std::isfinite(p.y)||!std::isfinite(p.height)||
        (p.height<0&&p.height!=negative_obstacle)) continue;
    min_x=std::min(min_x,p.x); min_y=std::min(min_y,p.y);
    max_x=std::max(max_x,p.x); max_y=std::max(max_y,p.y);
  }
  if (!std::isfinite(min_x)) throw std::invalid_argument("empty supported terrain");
  const double pad=o.radius+o.support_fill+2*o.resolution;
  min_x=std::floor((min_x-pad)/o.resolution)*o.resolution;
  min_y=std::floor((min_y-pad)/o.resolution)*o.resolution;
  const auto w=static_cast<unsigned int>(std::ceil((max_x+pad-min_x)/o.resolution)+1);
  const auto h=static_cast<unsigned int>(std::ceil((max_y+pad-min_y)/o.resolution)+1);
  if (static_cast<size_t>(w)*h>o.max_cells) throw std::runtime_error("terrain map exceeds configured cell budget");
  auto map=std::make_unique<CollisionCostmap>(w,h,o.resolution,min_x,min_y,255);
  auto around=[&](unsigned int mx,unsigned int my,double radius,auto action) {
    const int r=static_cast<int>(std::ceil(radius/o.resolution));
    for(int dy=-r;dy<=r;++dy) for(int dx=-r;dx<=r;++dx) {
      const int x=static_cast<int>(mx)+dx,y=static_cast<int>(my)+dy;
      const double d=std::hypot(dx,dy)*o.resolution;
      if(x>=0&&y>=0&&x<static_cast<int>(w)&&y<static_cast<int>(h)&&d<=radius+1e-8)
        action(static_cast<unsigned int>(x),static_cast<unsigned int>(y),d);
    }
  };
  for(const auto& p:terrain) {
    if(!std::isfinite(p.x)||!std::isfinite(p.y)||!std::isfinite(p.height)||p.height<0) continue;
    unsigned int x,y;if(!map->worldToMap(p.x,p.y,x,y))continue;
    if(p.height<=o.free_height) around(x,y,o.support_fill,[&](auto xx,auto yy,double){map->setCost(xx,yy,0);});
  }
  // Negative terrain removes chassis support AFTER any ground-hole filling.
  // This frozen mask is also exported to the follower in the paired snapshot.
  for(const auto& p:terrain)if(p.height==negative_obstacle) {
    unsigned int x,y;
    if(!std::isfinite(p.x)||!std::isfinite(p.y)||!map->worldToMap(p.x,p.y,x,y))continue;
    around(x,y,std::max(o.radius,o.negative_support_radius)+o.resolution*std::sqrt(2)/2,
      [&](auto xx,auto yy,double){map->setCost(xx,yy,255);});
  }
  map->freezeSupport();
  for(const auto& p:terrain) {
    if(std::isfinite(p.height)&&terrainObstacle(p,o.obstacle_height))inflateObstacle(*map,p,o);
  }
  for(const auto& p:obstacles)inflateObstacle(*map,p,o);
  return map;
}
bool isFree(const nav2_costmap_2d::Costmap2D& map,double x,double y) {
  unsigned int mx,my;
  return std::isfinite(x)&&std::isfinite(y)&&map.worldToMap(x,y,mx,my)&&map.getCost(mx,my)<253;
}
bool isFree(const CollisionCostmap& map,double x,double y) {
  unsigned int mx,my;
  return std::isfinite(x)&&std::isfinite(y)&&map.worldToMap(x,y,mx,my)&&
    map.supportedCell(mx,my)&&map.rawPointFree(x,y);
}
void addObstacles(nav2_costmap_2d::Costmap2D& map,const std::vector<TerrainPoint>& obstacles,const GridOptions& o) {
  for(const auto& p:obstacles)inflateObstacle(map,p,o);
}
void addObstacles(CollisionCostmap& map,const std::vector<TerrainPoint>& obstacles,const GridOptions& o) {
  for(const auto& p:obstacles)inflateObstacle(map,p,o);
}
namespace {
template<class CellValid>
bool segmentCellsFree(const nav2_costmap_2d::Costmap2D& map,const Pose& a,const Pose& b,
    CellValid cell_valid) {
  const double resolution=map.getResolution();
  const double ax=(a.x-map.getOriginX())/resolution,ay=(a.y-map.getOriginY())/resolution;
  const double bx=(b.x-map.getOriginX())/resolution,by=(b.y-map.getOriginY())/resolution;
  int x=static_cast<int>(std::floor(ax)),y=static_cast<int>(std::floor(ay));
  const int end_x=static_cast<int>(std::floor(bx)),end_y=static_cast<int>(std::floor(by));
  const double dx=bx-ax,dy=by-ay;
  const int sx=(dx>0)-(dx<0),sy=(dy>0)-(dy<0);
  const bool vertical_boundary=sx==0&&std::abs(ax-std::round(ax))<1e-10;
  const bool horizontal_boundary=sy==0&&std::abs(ay-std::round(ay))<1e-10;
  auto cellFree=[&](int xx,int yy) {
    return xx>=0&&yy>=0&&xx<static_cast<int>(map.getSizeInCellsX())&&
      yy<static_cast<int>(map.getSizeInCellsY())&&cell_valid(xx,yy);
  };
  auto endpointFree=[&](double px,double py) {
    const bool on_x=std::abs(px-std::round(px))<1e-10;
    const bool on_y=std::abs(py-std::round(py))<1e-10;
    const int ix=static_cast<int>(on_x?std::round(px):std::floor(px));
    const int iy=static_cast<int>(on_y?std::round(py):std::floor(py));
    return cellFree(ix,iy)&&(!on_x||cellFree(ix-1,iy))&&
      (!on_y||cellFree(ix,iy-1))&&(!(on_x&&on_y)||cellFree(ix-1,iy-1));
  };
  if(!endpointFree(ax,ay)||!endpointFree(bx,by))return false;
  auto coveredFree=[&](int xx,int yy) {
    // When numerical roundoff puts an axis-aligned grid-line segment just
    // below the line, still visit the two correct touching columns/rows.
    if(vertical_boundary)xx=static_cast<int>(std::round(ax));
    if(horizontal_boundary)yy=static_cast<int>(std::round(ay));
    return cellFree(xx,yy)&&(!vertical_boundary||cellFree(xx-1,yy))&&
      (!horizontal_boundary||cellFree(xx,yy-1))&&
      (!(vertical_boundary&&horizontal_boundary)||cellFree(xx-1,yy-1));
  };
  if(!coveredFree(x,y))return false;
  const double infinity=std::numeric_limits<double>::infinity();
  const double step_x=sx?1.0/std::abs(dx):infinity,step_y=sy?1.0/std::abs(dy):infinity;
  double tx=sx?((sx>0?x+1:x)-ax)/dx:infinity;
  double ty=sy?((sy>0?y+1:y)-ay)/dy:infinity;
  // Supercover traversal: even a tiny crossing of a cell, or a corner touch,
  // is checked. Fixed-spaced sampling can miss arbitrarily short crossings.
  int remaining=std::abs(end_x-x)+std::abs(end_y-y)+2;
  while(x!=end_x||y!=end_y) {
    if(--remaining<0)return false;
    if(std::abs(tx-ty)<=1e-12) {
      if(!coveredFree(x+sx,y)||!coveredFree(x,y+sy))return false;
      x+=sx;y+=sy;tx+=step_x;ty+=step_y;
    }else if(tx<ty) {x+=sx;tx+=step_x;}
    else {y+=sy;ty+=step_y;}
    if(!coveredFree(x,y))return false;
  }
  return true;
}
}  // namespace
bool segmentFree(const nav2_costmap_2d::Costmap2D& map,const Pose& a,const Pose& b) {
  return isFree(map,a.x,a.y)&&isFree(map,b.x,b.y)&&
    segmentCellsFree(map,a,b,[&](unsigned int x,unsigned int y){return map.getCost(x,y)<253;});
}
bool segmentFree(const CollisionCostmap& map,const Pose& a,const Pose& b) {
  auto supported=[&](const Pose& p) {
    unsigned int x,y;
    return std::isfinite(p.x)&&std::isfinite(p.y)&&map.worldToMap(p.x,p.y,x,y)&&map.supportedCell(x,y);
  };
  return supported(a)&&supported(b)&&
    segmentCellsFree(map,a,b,[&](unsigned int x,unsigned int y){return map.supportedCell(x,y);})&&
    map.rawSegmentFree(a.x,a.y,b.x,b.y);
}
bool pathFree(const nav2_costmap_2d::Costmap2D& map,const std::vector<Pose>& path,size_t begin) {
  if(begin>=path.size())return false;
  if(!isFree(map,path[begin].x,path[begin].y))return false;
  for(size_t i=begin+1;i<path.size();++i)if(!segmentFree(map,path[i-1],path[i]))return false;
  return true;
}
bool pathFree(const CollisionCostmap& map,const std::vector<Pose>& path,size_t begin) {
  if(begin>=path.size()||!isFree(map,path[begin].x,path[begin].y))return false;
  for(size_t i=begin+1;i<path.size();++i)if(!segmentFree(map,path[i-1],path[i]))return false;
  return true;
}
double pathLength(const std::vector<Pose>& path) {
  double sum=0;for(size_t i=1;i<path.size();++i)sum+=std::hypot(path[i].x-path[i-1].x,path[i].y-path[i-1].y);return sum;
}
double pathCost(const std::vector<Pose>& path,const SearchOptions& options) {
  double cost=0;int previous_direction=0,previous_spin=0;
  for(size_t i=1;i<path.size();++i) {
    const auto& a=path[i-1];const auto& b=path[i];
    const double dx=b.x-a.x,dy=b.y-a.y,distance=std::hypot(dx,dy);
    const double angle=normalizeYaw(b.yaw-a.yaw);
    if(distance<=1e-5) {
      const int spin=(angle>0)-(angle<0);
      cost+=std::abs(angle)*options.turning_radius*options.spin_penalty;
      if(previous_spin&&spin&&spin!=previous_spin)cost+=options.change_penalty*options.turning_radius;
      previous_spin=spin;
    }else {
      const double heading=a.yaw+.5*angle;
      const int direction=dx*std::cos(heading)+dy*std::sin(heading)>=0?1:-1;
      cost+=distance*(direction<0?options.reverse_penalty:1.0)*
        (std::abs(angle)>1e-3?options.non_straight_penalty:1.0);
      if(previous_direction&&direction!=previous_direction)cost+=options.change_penalty*options.turning_radius;
      previous_direction=direction;previous_spin=0;
    }
  }
  return cost;
}
static PlanResult planHybridImpl(nav2_costmap_2d::Costmap2D& map,const CollisionCostmap* precise,
  const Pose& start,const Pose& goal,const SearchOptions& o) {
  PlanResult out; const auto begin=std::chrono::steady_clock::now();
  std::vector<Pose> direct_path;
  auto finish=[&](const std::string& reason){
    out.reason=reason;
    if(!direct_path.empty()&&(out.path.empty()||pathCost(direct_path,o)<pathCost(out.path,o))) {
      out.path=direct_path;out.reason="PATH_OK_DIRECT_SPIN";
    }
    out.milliseconds=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-begin).count();
    return out;
  };
  auto pointFree=[&](double x,double y){return precise?isFree(*precise,x,y):isFree(map,x,y);};
  auto edgeFree=[&](const Pose& a,const Pose& b){return precise?segmentFree(*precise,a,b):segmentFree(map,a,b);};
  if(!std::isfinite(start.yaw)||!std::isfinite(goal.yaw)||!pointFree(start.x,start.y))return finish("START_OCCUPIED_OR_OUTSIDE_SUPPORT");
  if(!pointFree(goal.x,goal.y))return finish("GOAL_OCCUPIED_OR_OUTSIDE_SUPPORT");
  if(o.angle_bins<8||o.max_iterations<1||o.turning_radius/map.getResolution()<std::sqrt(0.5)||
      !(o.reverse_penalty>0)||!(o.spin_penalty>0))return finish("INVALID_SEARCH_PARAMETERS");
  const double distance=std::hypot(goal.x-start.x,goal.y-start.y);
  if(distance<map.getResolution()*0.5&&std::abs(normalizeYaw(goal.yaw-start.yaw))<2*pi/o.angle_bins&&edgeFree(start,goal)) {
    out.path={start,goal};return finish("PATH_OK_SAME_POSE");
  }
  if(o.allow_spin&&distance<1e-6&&edgeFree(start,goal)) {
    // A requested pure rotation has an exact shortest solution for our circular
    // body model; do not replace it with an analytic car-like loop.
    const double angle=normalizeYaw(goal.yaw-start.yaw);
    const int steps=std::max(1,static_cast<int>(std::ceil(std::abs(angle)*o.angle_bins/(2*pi))));
    for(int i=0;i<=steps;++i)out.path.push_back({start.x,start.y,
      normalizeYaw(start.yaw+angle*static_cast<double>(i)/steps)});
    return finish("PATH_OK_SPIN");
  }
  if(o.allow_spin&&edgeFree(start,goal)) {
    // Differential drive can join a visible point by rotating, translating and
    // rotating again. Keep this exact, simple candidate alongside Smac: an early
    // car-like analytic connection can otherwise introduce short gear changes.
    // The complete straight segment uses the same raster and raw-circle checks
    // as every search edge; in-place turns preserve the circular footprint.
    auto make_direct=[&](bool reverse) {
      std::vector<Pose> candidate{start};
      auto append_spin=[&](double yaw) {
        const Pose from=candidate.back();
        const double angle=normalizeYaw(yaw-from.yaw);
        const int steps=static_cast<int>(std::ceil(std::abs(angle)*o.angle_bins/(2*pi)));
        for(int i=1;i<=steps;++i)candidate.push_back({from.x,from.y,
          normalizeYaw(from.yaw+angle*static_cast<double>(i)/steps)});
      };
      const double heading=normalizeYaw(std::atan2(goal.y-start.y,goal.x-start.x)+(reverse?pi:0));
      append_spin(heading);
      const int steps=std::max(1,static_cast<int>(std::ceil(distance/map.getResolution())));
      for(int i=1;i<=steps;++i) {
        const double t=static_cast<double>(i)/steps;
        candidate.push_back({start.x+t*(goal.x-start.x),start.y+t*(goal.y-start.y),heading});
      }
      append_spin(goal.yaw);
      return candidate;
    };
    auto consider_direct=[&](std::vector<Pose> candidate) {
      // Recheck the emitted polyline too, including endpoint/grid-boundary
      // roundoff. No alternative has a less strict collision contract.
      if((precise?pathFree(*precise,candidate):pathFree(map,candidate))&&
          (direct_path.empty()||pathCost(candidate,o)<pathCost(direct_path,o)))
        direct_path=std::move(candidate);
    };
    consider_direct(make_direct(false));
    if(o.allow_reverse)consider_direct(make_direct(true));
  }
  try {
    smac_planner::SearchInfo info;
    info.minimum_turning_radius=o.turning_radius/map.getResolution();
    info.non_straight_penalty=o.non_straight_penalty;info.change_penalty=o.change_penalty;
    info.reverse_penalty=o.reverse_penalty;info.cost_penalty=o.cost_penalty;info.analytic_expansion_ratio=2.0;
    info.allow_spin=o.allow_spin;info.spin_penalty=o.spin_penalty;
    smac_planner::AStarAlgorithm<smac_planner::NodeSE2> search(
      o.allow_reverse?smac_planner::MotionModel::REEDS_SHEPP:smac_planner::MotionModel::DUBIN,info);
    int max_iterations=o.max_iterations;
    search.initialize(false,max_iterations,o.approach_iterations);
    search.setFootprint({},true);
    auto* ptr=&map;
    search.createGraph(map.getSizeInCellsX(),map.getSizeInCellsY(),static_cast<unsigned int>(o.angle_bins),ptr);
    search.setWorldCollisionCallbacks(
      [&](double x,double y){return !pointFree(x,y);},
      [&](double ax,double ay,double bx,double by){return !edgeFree({ax,ay,0},{bx,by,0});});
    auto bin=[&](double yaw){double a=std::fmod(yaw,2*pi);if(a<0)a+=2*pi;return std::min(static_cast<unsigned int>(o.angle_bins-1),static_cast<unsigned int>(std::floor(a*o.angle_bins/(2*pi))));};
    unsigned int sx,sy,gx,gy;map.worldToMap(start.x,start.y,sx,sy);map.worldToMap(goal.x,goal.y,gx,gy);
    search.setStart(sx,sy,bin(start.yaw));
    // Upstream integer coordinates denote cell centres. Preserve the actual continuous
    // starting pose so a sub-cell offset or a 5-degree bin boundary cannot make a kink.
    double continuous_yaw=std::fmod(start.yaw,2*pi);if(continuous_yaw<0)continuous_yaw+=2*pi;
    search.getStart()->setPose(smac_planner::NodeSE2::Coordinates(
      (start.x-map.getOriginX())/map.getResolution()-.5,
      (start.y-map.getOriginY())/map.getResolution()-.5,
      continuous_yaw*o.angle_bins/(2*pi)));
    search.setGoal(gx,gy,bin(goal.yaw));
    smac_planner::NodeSE2::CoordinateVector raw;
    if(!search.createPath(raw,out.iterations,o.tolerance/map.getResolution()))return finish("NO_PATH");
    out.path.push_back(start);
    for(auto i=raw.rbegin();i!=raw.rend();++i) {
      Pose p{map.getOriginX()+(i->x+0.5)*map.getResolution(),map.getOriginY()+(i->y+0.5)*map.getResolution(),normalizeYaw(i->theta*2*pi/o.angle_bins)};
      // Body heading is retained for reverse motion. Equal XY with a changed
      // heading is a real in-place rotation, not a duplicate path point.
      if(std::hypot(p.x-out.path.back().x,p.y-out.path.back().y)>1e-5||
          std::abs(normalizeYaw(p.yaw-out.path.back().yaw))>1e-5)out.path.push_back(p);
    }
    if(!(precise?pathFree(*precise,out.path):pathFree(map,out.path))){out.path.clear();return finish("SEARCH_SEGMENT_COLLISION");}
    return finish("PATH_OK");
  }catch(const std::exception& e){out.path.clear();return finish(std::string("SEARCH_ERROR: ")+e.what());}
}
PlanResult planHybrid(nav2_costmap_2d::Costmap2D& map,const Pose& start,const Pose& goal,const SearchOptions& o) {
  return planHybridImpl(map,nullptr,start,goal,o);
}
PlanResult planHybrid(CollisionCostmap& map,const Pose& start,const Pose& goal,const SearchOptions& o) {
  return planHybridImpl(map,&map,start,goal,o);
}
}  // namespace wheeled_hybrid_nav

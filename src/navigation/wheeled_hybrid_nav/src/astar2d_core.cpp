#include "wheeled_hybrid_nav/planner_core.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <queue>

namespace wheeled_hybrid_nav {
namespace {
constexpr double pi=3.14159265358979323846;
constexpr double infinity=std::numeric_limits<double>::infinity();

double softIntegral(const CollisionCostmap& map,const Pose& a,const Pose& b) {
  const double distance=std::hypot(b.x-a.x,b.y-a.y);
  if(distance<1e-12)return 0.;
  const size_t steps=std::max<size_t>(1,static_cast<size_t>(
    std::ceil(distance/(map.getResolution()*.5))));
  double sum=0.;
  for(size_t i=0;i<steps;++i){
    const double t=(i+.5)/steps;
    unsigned int x,y;
    if(!map.worldToMap(a.x+t*(b.x-a.x),a.y+t*(b.y-a.y),x,y)||
       !map.supportedCell(x,y))return infinity;
    // Exact circles decide collision. An inflated cell centre may be lethal
    // while the actual continuous pose in that cell is still valid.
    sum+=std::min<unsigned int>(map.getCost(x,y),252)/252.;
  }
  return distance*sum/steps;
}

double travelCost(const CollisionCostmap& map,const Pose& a,const Pose& b,
                  const SearchOptions& options) {
  return std::hypot(b.x-a.x,b.y-a.y)+options.cost_penalty*softIntegral(map,a,b);
}

std::vector<Pose> simplify(const CollisionCostmap& map,const std::vector<Pose>& raw,
                           const SearchOptions& options) {
  std::vector<Pose> line;
  for(const auto& p:raw){
    if(!line.empty()&&std::hypot(p.x-line.back().x,p.y-line.back().y)<1e-10)continue;
    if(line.size()>1){
      const auto& a=line[line.size()-2];const auto& b=line.back();
      const double ax=b.x-a.x,ay=b.y-a.y,bx=p.x-b.x,by=p.y-b.y;
      if(std::abs(ax*by-ay*bx)<1e-10&&ax*bx+ay*by>0.&&segmentFree(map,a,p))line.pop_back();
    }
    line.push_back(p);
  }
  std::vector<double> prefix(line.size(),0.),turns(line.size(),0.),headings;
  for(size_t i=1;i<line.size();++i){
    headings.push_back(std::atan2(line[i].y-line[i-1].y,line[i].x-line[i-1].x));
    prefix[i]=prefix[i-1]+travelCost(map,line[i-1],line[i],options);
  }
  for(size_t i=1;i+1<line.size();++i)
    turns[i]=turns[i-1]+std::abs(normalizeYaw(headings[i]-headings[i-1]));
  if(line.size()>1)turns.back()=turns[line.size()-2];
  const double spin_cost=options.turning_radius*options.spin_penalty;
  std::vector<Pose> result;
  for(size_t i=0;i<line.size();){
    result.push_back(line[i]);
    if(i+1==line.size())break;
    const double incoming=result.size()==1?raw.front().yaw:
      std::atan2(line[i].y-result[result.size()-2].y,line[i].x-result[result.size()-2].x);
    size_t next=i+1;
    for(size_t j=line.size()-1;j>i+1;--j){
      if(!segmentFree(map,line[i],line[j]))continue;
      const double heading=std::atan2(line[j].y-line[i].y,line[j].x-line[i].x);
      // Account for both joins: removing a corner changes the outgoing turn
      // too. Soft clearance remains part of the same total execution cost.
      const double old_travel=prefix[j]-prefix[i];
      const double new_travel=travelCost(map,line[i],line[j],options);
      // Preserve roomier routes, but let turn cost remove grid-scale wiggles.
      if(new_travel>old_travel*1.05+1e-8){
        const double dx=line[j].x-line[i].x,dy=line[j].y-line[i].y;
        const double length2=dx*dx+dy*dy;
        const double corridor2=2.*map.getResolution()*map.getResolution();
        bool same_corridor=true;
        for(size_t k=i+1;k<j;++k){
          const double t=std::max(0.,std::min(1.,
            ((line[k].x-line[i].x)*dx+(line[k].y-line[i].y)*dy)/length2));
          const double ex=line[k].x-line[i].x-t*dx,ey=line[k].y-line[i].y-t*dy;
          if(ex*ex+ey*ey>corridor2+1e-12){same_corridor=false;break;}
        }
        if(!same_corridor)continue;
      }
      const double original=old_travel+spin_cost*(
        std::abs(normalizeYaw(headings[i]-incoming))+turns[j]-turns[i]);
      const double replacement=new_travel+spin_cost*(
        std::abs(normalizeYaw(heading-incoming))+
        (j+1<line.size()?std::abs(normalizeYaw(headings[j]-heading)):0.));
      if(replacement<=original+1e-8*std::max(1.,original)){
        next=j;break;
      }
    }
    i=next;
  }
  return result;
}

std::vector<Pose> forwardPath(const std::vector<Pose>& points,const Pose& start,
                              const SearchOptions& options) {
  std::vector<Pose> result{start};
  for(size_t i=1;i<points.size();++i){
    const auto from=result.back();const auto& to=points[i];
    if(std::hypot(to.x-from.x,to.y-from.y)<1e-10)continue;
    const double heading=std::atan2(to.y-from.y,to.x-from.x);
    const double rotation=normalizeYaw(heading-from.yaw);
    const int steps=static_cast<int>(std::ceil(std::abs(rotation)*options.angle_bins/(2*pi)));
    for(int k=1;k<=steps;++k)result.push_back({from.x,from.y,
      normalizeYaw(from.yaw+rotation*static_cast<double>(k)/steps)});
    result.push_back({to.x,to.y,heading});
  }
  return result;
}
}  // namespace

double pathCost(const CollisionCostmap& map,const std::vector<Pose>& path,
                const SearchOptions& options) {
  if(!std::isfinite(options.cost_penalty)||options.cost_penalty<0.||!pathFree(map,path))return infinity;
  double result=pathCost(path,options);
  for(size_t i=1;i<path.size();++i)result+=options.cost_penalty*softIntegral(map,path[i-1],path[i]);
  return result;
}

PlanResult planAStar2D(CollisionCostmap& map,const Pose& start,const Pose& goal,
                      const SearchOptions& options) {
  PlanResult result;const auto began=std::chrono::steady_clock::now();
  auto finish=[&](const std::string& reason){
    result.reason=reason;
    result.milliseconds=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-began).count();
    return result;
  };
  if(!std::isfinite(options.cost_penalty)||options.cost_penalty<0.||options.max_iterations<1||
     !std::isfinite(options.turning_radius)||options.turning_radius<=0.||
     !std::isfinite(options.spin_penalty)||options.spin_penalty<0.||
     options.angle_bins<8||!options.allow_spin||!std::isfinite(start.yaw)||
     map.getSizeInCellsX()==0||map.getSizeInCellsY()==0||!(map.getResolution()>0.))
    return finish("INVALID_SEARCH_PARAMETERS");
  if(!isFree(map,start.x,start.y))return finish("START_OCCUPIED_OR_OUTSIDE_SUPPORT");
  if(!isFree(map,goal.x,goal.y))return finish("GOAL_OCCUPIED_OR_OUTSIDE_SUPPORT");
  if(std::hypot(goal.x-start.x,goal.y-start.y)<1e-10){
    result.path={start,start};return finish("PATH_OK_SAME_POSE");
  }
  const size_t width=map.getSizeInCellsX(),height=map.getSizeInCellsY();
  const size_t cells=width*height,start_id=cells,goal_id=cells+1;
  const size_t none=std::numeric_limits<size_t>::max();
  std::vector<double> costs(cells+2,infinity);
  std::vector<size_t> parents(cells+2,none);
  std::vector<unsigned char> closed(cells+2,0),valid(cells,0);
  auto pose=[&](size_t id){
    if(id==start_id)return start;
    if(id==goal_id)return goal;
    return Pose{map.getOriginX()+(id%width+.5)*map.getResolution(),
                map.getOriginY()+(id/width+.5)*map.getResolution(),0.};
  };
  auto freeCell=[&](size_t id){
    if(!valid[id]){const auto p=pose(id);valid[id]=isFree(map,p.x,p.y)?1:2;}
    return valid[id]==1;
  };
  struct Item { double f,g;size_t id; };
  struct Later { bool operator()(const Item& a,const Item& b) const {
    if(a.f!=b.f)return a.f>b.f;
    if(a.g!=b.g)return a.g<b.g;
    return a.id>b.id;
  }};
  std::priority_queue<Item,std::vector<Item>,Later> open;
  auto heuristic=[&](const Pose& p){return std::hypot(goal.x-p.x,goal.y-p.y);};
  auto connect=[&](size_t from,size_t to){
    if(closed[to]||(to<cells&&!freeCell(to)))return;
    const auto a=pose(from),b=pose(to);
    if(!segmentFree(map,a,b))return;
    const double next=costs[from]+travelCost(map,a,b,options);
    if(next<costs[to]){
      costs[to]=next;parents[to]=from;open.push({next+heuristic(b),next,to});
    }
  };
  unsigned int sx,sy,gx,gy;map.worldToMap(start.x,start.y,sx,sy);map.worldToMap(goal.x,goal.y,gx,gy);
  costs[start_id]=0.;open.push({heuristic(start),0.,start_id});
  bool reached=false;
  while(!open.empty()&&result.iterations<options.max_iterations){
    const auto item=open.top();open.pop();
    if(closed[item.id]||item.g>costs[item.id])continue;
    closed[item.id]=1;++result.iterations;
    if(item.id==goal_id){reached=true;break;}
    if(item.id==start_id){
      // The direct line competes by cost; it never overrides a roomier route.
      connect(start_id,goal_id);
      for(int dy=-1;dy<=1;++dy)for(int dx=-1;dx<=1;++dx){
        const int x=static_cast<int>(sx)+dx,y=static_cast<int>(sy)+dy;
        if(x>=0&&y>=0&&x<static_cast<int>(width)&&y<static_cast<int>(height))
          connect(start_id,static_cast<size_t>(y)*width+x);
      }
      continue;
    }
    const int x=static_cast<int>(item.id%width),y=static_cast<int>(item.id/width);
    if(std::abs(x-static_cast<int>(gx))<=1&&std::abs(y-static_cast<int>(gy))<=1)
      connect(item.id,goal_id);
    for(int dy=-1;dy<=1;++dy)for(int dx=-1;dx<=1;++dx){
      if(!dx&&!dy)continue;
      const int nx=x+dx,ny=y+dy;
      if(nx>=0&&ny>=0&&nx<static_cast<int>(width)&&ny<static_cast<int>(height))
        connect(item.id,static_cast<size_t>(ny)*width+nx);
    }
  }
  if(parents[goal_id]==none)return finish(open.empty()?"NO_PATH":"SEARCH_ITERATION_LIMIT");
  std::vector<Pose> raw;
  for(size_t id=goal_id;id!=none;id=parents[id])raw.push_back(pose(id));
  std::reverse(raw.begin(),raw.end());
  // The reduced route can admit a shortcut that raw grid steps rejected on cost.
  const auto line=simplify(map,raw,options);
  result.path=forwardPath(simplify(map,line,options),start,options);
  if(!pathFree(map,result.path)){result.path.clear();return finish("SEARCH_SEGMENT_COLLISION");}
  return finish(reached?"PATH_OK_ASTAR2D":"PATH_OK_ASTAR2D_BUDGET");
}
}  // namespace wheeled_hybrid_nav

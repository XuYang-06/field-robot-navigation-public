#include "wheeled_hybrid_nav/planner_core.hpp"
#include <fstream>
#include <sstream>
#include <iostream>
#include <iomanip>
#include <algorithm>
#include <cmath>
namespace wh=wheeled_hybrid_nav;
std::vector<wh::TerrainPoint> readCsv(const std::string& path) {
  std::ifstream f(path);if(!f)throw std::runtime_error("cannot open "+path);
  std::vector<wh::TerrainPoint> points;std::string line;
  while(std::getline(f,line)){std::replace(line.begin(),line.end(),',',' ');std::istringstream row(line);wh::TerrainPoint p;if(row>>p.x>>p.y>>p.z>>p.height)points.push_back(p);}
  return points;
}
int main(int argc,char** argv) {
  if(argc<10||(argc-10)%2){std::cerr<<"usage: hybrid_plan_csv TERRAIN.csv OBSTACLES.csv sx sy syaw gx gy gyaw OUTPUT.json [--algorithm hybrid|astar2d] [--resolution m] [--support-fill m] [--radius m] [--turning-radius m] [--obstacle-max-height m] [--max-iterations n] [--allow-reverse 0|1] [--allow-spin 0|1]\n";return 1;}
  try {
    auto terrain=readCsv(argv[1]);const auto obstacles=readCsv(argv[2]);
    wh::GridOptions grid;wh::SearchOptions search;
    double obstacle_max_height=1.2;
    std::string algorithm="hybrid";
    for(int i=10;i<argc;i+=2){
      const std::string key=argv[i];
      if(key=="--algorithm"){
        algorithm=argv[i+1];
        if(algorithm!="hybrid"&&algorithm!="astar2d")throw std::invalid_argument("algorithm must be hybrid or astar2d");
        continue;
      }
      const double value=std::stod(argv[i+1]);
      if(key=="--allow-reverse"||key=="--allow-spin"){
        if(value!=0&&value!=1)throw std::invalid_argument("boolean option must be 0 or 1: "+key);
        if(key=="--allow-reverse")search.allow_reverse=value!=0;else search.allow_spin=value!=0;
        continue;
      }
      if(key=="--support-fill"){
        if(!std::isfinite(value)||value<0)throw std::invalid_argument("support fill must be finite and nonnegative");
        grid.support_fill=value;continue;
      }
      if(!std::isfinite(value)||value<=0)throw std::invalid_argument("option must be finite and positive: "+key);
      if(key=="--resolution")grid.resolution=value;
      else if(key=="--radius")grid.radius=value;
      else if(key=="--turning-radius")search.turning_radius=value;
      else if(key=="--obstacle-max-height")obstacle_max_height=value;
      else if(key=="--max-iterations")search.max_iterations=std::stoi(argv[i+1]);
      else throw std::invalid_argument("unknown option: "+key);
    }
    terrain.erase(std::remove_if(terrain.begin(),terrain.end(),[&](const wh::TerrainPoint& p){return p.height>obstacle_max_height;}),terrain.end());
    auto map=wh::buildCostmap(terrain,obstacles,grid);
    wh::Pose start{std::stod(argv[3]),std::stod(argv[4]),std::stod(argv[5])};
    wh::Pose goal{std::stod(argv[6]),std::stod(argv[7]),std::stod(argv[8])};
    if(algorithm=="astar2d")search.allow_reverse=false;
    const auto result=algorithm=="astar2d"?wh::planAStar2D(*map,start,goal,search):wh::planHybrid(*map,start,goal,search);
    std::ofstream out(argv[9]);if(!out)throw std::runtime_error("cannot write output");out<<std::setprecision(10);
    size_t spin_segments=0,reverse_segments=0;
    for(size_t i=1;i<result.path.size();++i){const auto& a=result.path[i-1];const auto& b=result.path[i];
      const double dx=b.x-a.x,dy=b.y-a.y;
      if(std::hypot(dx,dy)<1e-6){if(std::abs(wh::normalizeYaw(b.yaw-a.yaw))>1e-6)++spin_segments;}
      else if(dx*std::cos(a.yaw)+dy*std::sin(a.yaw)<0)++reverse_segments;
    }
    out<<"{\"algorithm\":\""<<algorithm<<"\",\"parameters\":{\"resolution\":"<<grid.resolution<<",\"radius\":"<<grid.radius<<",\"turning_radius\":"<<search.turning_radius
      <<",\"allow_reverse\":"<<(search.allow_reverse?"true":"false")<<",\"allow_spin\":"<<(search.allow_spin?"true":"false")
      <<",\"obstacle_max_height\":"<<obstacle_max_height<<"},\"status\":\""<<result.reason<<"\",\"iterations\":"<<result.iterations<<",\"planning_ms\":"<<result.milliseconds
      <<",\"path_length\":"<<wh::pathLength(result.path)<<",\"spin_segments\":"<<spin_segments<<",\"reverse_segments\":"<<reverse_segments<<",\"path\":[";
    for(size_t i=0;i<result.path.size();++i){if(i)out<<',';const auto& p=result.path[i];out<<"{\"x\":"<<p.x<<",\"y\":"<<p.y<<",\"yaw\":"<<p.yaw<<'}';}
    out<<"],\"collision_contract\":\"observed_ground_and_exact_circles_v1\",\"obstacle_points\":[";
    bool first_obstacle=true;
    auto append_obstacle=[&](const wh::TerrainPoint& p){
      if(!std::isfinite(p.x)||!std::isfinite(p.y))return;
      if(!first_obstacle)out<<',';first_obstacle=false;out<<'['<<p.x<<','<<p.y<<']';
    };
    for(const auto& p:terrain)if(std::isfinite(p.height)&&wh::terrainObstacle(p,grid.obstacle_height))append_obstacle(p);
    for(const auto& p:obstacles)append_obstacle(p);
    out<<"],\"costmap\":{\"width\":"<<map->getSizeInCellsX()<<",\"height\":"<<map->getSizeInCellsY()
      <<",\"resolution\":"<<map->getResolution()<<",\"origin_x\":"<<map->getOriginX()<<",\"origin_y\":"<<map->getOriginY()<<",\"data\":[";
    const size_t n=static_cast<size_t>(map->getSizeInCellsX())*map->getSizeInCellsY();
    for(size_t i=0;i<n;++i){
      if(i)out<<',';
      const auto c=map->getCharMap()[i];
      const bool supported=map->supportedCell(i%map->getSizeInCellsX(),i/map->getSizeInCellsX());
      out<<(!supported||c==255?-1:c>=253?100:c*99/252);
    }
    out<<"]}}\n";std::cout<<result.reason<<" iterations="<<result.iterations<<" plan_ms="<<result.milliseconds<<'\n';
    return result.path.empty()?2:0;
  }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}

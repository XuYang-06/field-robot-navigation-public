#include "wheeled_hybrid_nav/route_retention.hpp"
#include <cassert>
#include <cstring>
#include <iostream>
#include <limits>

namespace wh=wheeled_hybrid_nav;
wh::CollisionCostmap freeMap(){return wh::CollisionCostmap(160,160,.05,-2,-2,0);}
void block(wh::CollisionCostmap& map,double x,double y) {
  wh::GridOptions options;options.resolution=.05;options.radius=.02;
  wh::addObstacles(map,{{x,y,.2,1}},options);
}
bool reason(const wh::RetentionResult& result,const char* expected) {
  return std::strcmp(result.reason,expected)==0;
}

int main() {
  const double half_pi=1.5707963267948966;
  const std::vector<wh::Pose> path{{2.025,2.025,0},{1.825,2.025,0},
    {1.625,2.025,0},{1.625,2.025,half_pi},{1.625,4.025,half_pi}};
  const wh::Pose reversing{1.925,2.025,0};
  {
    auto map=freeMap();block(map,1.625,3.525);
    const auto ordinary=wh::evaluateRetainedPath(map,path,reversing,0,.65);
    assert(!ordinary.valid&&reason(ordinary,"REMAINING_PATH_BLOCKED"));
    const auto committed=wh::evaluateRetainedPath(map,path,reversing,0,.65,true,0,2);
    assert(committed.valid&&committed.new_progress==0&&reason(committed,"MANEUVER_RETAINED"));
    // Only the active maneuver is committed, not the blocked next direction.
    block(map,1.625,2.525);
    assert(wh::evaluateRetainedPath(map,path,reversing,0,.65,true,0,2).valid);
  }
  {
    auto map=freeMap();block(map,1.725,2.025);
    const auto result=wh::evaluateRetainedPath(map,path,reversing,0,.65,true,0,2);
    assert(!result.valid&&reason(result,"MANEUVER_BLOCKED"));
  }
  {
    auto map=freeMap();block(map,1.925,2.125);
    const auto result=wh::evaluateRetainedPath(map,path,{1.925,2.225,0},0,.65,true,0,2);
    assert(!result.valid&&reason(result,"CURRENT_SEGMENT_BLOCKED"));
    auto occupied=freeMap();block(occupied,reversing.x,reversing.y);
    assert(!wh::evaluateRetainedPath(occupied,path,reversing,0,.65,true,0,2).valid);
  }
  {
    auto map=freeMap();block(map,1.625,3.525);
    for(double heading:{0.0,half_pi*.5,half_pi}) {
      const auto result=wh::evaluateRetainedPath(map,path,{1.625,2.025,heading},2,.65,true,2,3);
      assert(result.valid&&result.new_progress==2);
    }
    // Completion is explicit follower feedback, even at the planned end yaw.
    assert(!wh::evaluateRetainedPath(map,path,{1.625,2.025,half_pi},2,.65).valid);
    block(map,1.625,2.025);
    assert(!wh::evaluateRetainedPath(map,path,{1.625,2.025,.5},2,.65,true,2,3).valid);
  }
  {
    auto map=freeMap();
    const std::vector<wh::Pose> fold{{2.025,2.025,0},{1.725,2.025,0},
      {1.725,2.125,half_pi},{2.025,2.125,0}};
    const wh::Pose body{1.825,2.115,0};
    const auto ordinary=wh::evaluateRetainedPath(map,fold,body,0,.65);
    const auto committed=wh::evaluateRetainedPath(map,fold,body,0,.65,true,0,1);
    assert(ordinary.valid&&ordinary.new_progress==2);
    assert(committed.valid&&committed.new_progress==0);
    // A prior broad projection cannot override an active follower segment.
    assert(wh::evaluateRetainedPath(map,fold,body,2,.65,true,0,1).new_progress==0);
  }
  {
    auto map=freeMap();block(map,4.025,2.025);
    const std::vector<wh::Pose> forward{{.525,2.025,0},{1.525,2.025,0},
      {2.525,2.025,0},{3.525,2.025,0},{4.525,2.025,0}};
    const auto result=wh::evaluateRetainedPath(map,forward,{1.025,2.025,0},0,.65);
    assert(!result.valid&&reason(result,"REMAINING_PATH_BLOCKED"));
  }
  {
    auto map=freeMap();
    assert(!wh::evaluateRetainedPath(map,path,{3.025,3.025,0},0,.65,true,0,2).valid);
    const auto result=wh::evaluateRetainedPath(map,path,{1.725,2.025,0},0,.65,true,0,2);
    assert(result.valid&&result.new_progress==1);
    assert(wh::evaluateRetainedPath(map,path,{1.775,2.025,0},result.new_progress,.65,true,0,2).new_progress==1);
  }
  {
    auto map=freeMap();
    assert(reason(wh::evaluateRetainedPath(map,path,reversing,0,.65,true,2,2),"INVALID_MANEUVER"));
    assert(reason(wh::evaluateRetainedPath(map,path,reversing,0,.65,true,0,path.size()),"INVALID_MANEUVER"));
    assert(!wh::evaluateRetainedPath(map,{},reversing,0,.65).valid);
    assert(!wh::evaluateRetainedPath(map,path,reversing,path.size(),.65).valid);
    assert(!wh::evaluateRetainedPath(map,path,reversing,0,-1).valid);
    assert(!wh::evaluateRetainedPath(map,path,{std::numeric_limits<double>::quiet_NaN(),0,0},0,.65).valid);
    assert(reason(wh::evaluateRetainedPath(map,path,path.back(),path.size()-1,.65),"ROUTE_FINISHED"));
  }
  {
    const std::vector<wh::Pose> raw{{1,1,0},{1,1,5e-7},{1,1,.1},{.8,1,.1}};
    const auto clean=wh::canonicalPath(raw);
    assert(clean.size()==3&&clean[1].yaw==.1&&clean[2].x==.8);
    auto map=freeMap();
    const auto result=wh::evaluateRetainedPath(map,path,reversing,4,.65,true,0,2);
    assert(result.valid&&result.new_progress==0);
  }
  std::cout<<"route retention: 9 cases passed\n";
}

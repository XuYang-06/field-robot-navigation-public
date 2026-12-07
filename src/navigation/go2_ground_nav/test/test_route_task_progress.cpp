#include "go2_ground_nav/route_task_progress.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>

namespace {void require(bool ok,const char* why) {if(!ok)throw std::runtime_error(why);}}
int main() {
  using go2_ground_nav::RouteTaskProgressGuard;
  try {
    RouteTaskProgressGuard guard;
    for(int i=0;i<300;++i) {
      const double t=i*.02;
      guard.request(t,1.,true);
      guard.observeApplied(t,1000.+t,0.,0.,0.,0.,0.);
    }
    require(!guard.failed() && guard.commandedAngleWithoutProgress()==0.,"stopped gate spent turn budget");
    guard.reset();
    for(int i=0;i<170;++i) {
      const double t=i*.02;
      guard.request(t,1.,true);guard.observeApplied(t,1000.+t,0.,1.,0.,0.,0.);
    }
    require(!guard.failed(),"one pi turnaround exhausted no-task-progress budget");
    guard.pause(); guard.request(10.,0.,false);
    guard.observeApplied(10.,1010.,0.,0.,0.,0.,0.);
    for(int i=0;i<40;++i) {
      const double t=11.+i*.02;
      guard.request(t,-1.,true);guard.observeApplied(t,1000.+t,0.,-1.,0.,0.,0.);
    }
    require(guard.failed(),"stops or opposite direction renewed task budget");
    guard.request(20.,0.,false);guard.pause();
    require(guard.failed(),"pause released task failure latch");
    guard.reset();
    for(int i=0;i<300;++i) {
      const double t=i*.02;
      guard.request(t,1.,true);guard.observeApplied(t,1000.+t,0.,1.,t*.15,0.,t*.15);
    }
    require(!guard.failed(),"actual body/route progress did not renew turn budget");
    guard.reset();guard.request(0.,1.,true);guard.observeApplied(0.,1000.,0.,1.,0.,0.,0.);
    guard.request(.19,1.,true);guard.observeApplied(.19,1000.02,.17,0.,0.,0.,0.);
    require(guard.commandedAngleWithoutProgress()<.020001,"delivery delay inflated command angle");
    std::cout<<"PASS: applied turn budget, pauses, direction reversal, real task progress and latched stop\n";
    return 0;
  } catch(const std::exception& e) {std::cerr<<e.what()<<'\n';return 1;}
}

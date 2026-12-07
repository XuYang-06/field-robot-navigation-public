#include "go2_ground_nav/ground_grid.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>

void require(bool value, const char* message) { if (!value) throw std::runtime_error(message); }
int main() {
  using go2_ground_nav::GroundGrid;
  GroundGrid base(81,81,.1,-4.05,-4.05);
  for(int y=0;y<81;++y) for(int x=0;x<81;++x) {
    double wx,wy; base.cellToWorld(x,y,wx,wy); base.addPoint(wx,wy,0.,0.,.1,.3);
  }
  base.finalize(1,2,.25,true);
  GroundGrid dynamic=base;
  dynamic.overlayConfirmedObstacles({{.9,0.},{.92,.01}},.25);
  require(base.segmentHasClearance(0.,0.,2.,0.,.25),"base terrain changed");
  require(!dynamic.segmentHasClearance(0.,0.,2.,0.,.25),"dynamic collision absent");
  const auto ids=dynamic.plan(40,40,60,40,false,.1,.3);
  require(ids.size()>2,"front raw obstacle has no detour on supported open floor");
  double deviation=0.;
  for(int id:ids) { double x,y;dynamic.cellToWorld(id%81,id/81,x,y);deviation=std::max(deviation,std::abs(y)); }
  require(deviation>=.25,"path still goes straight through raw obstacle");
  dynamic=base;
  require(dynamic.segmentHasClearance(0.,0.,2.,0.,.25),"expired dynamic overlay left a ghost");
  GroundGrid unknown(81,81,.1,-4.05,-4.05);
  unknown.finalize(1,2,.25,true);
  unknown.overlayConfirmedObstacles({{.9,0.}},.25);
  require(!unknown.traversable(40,40),"dynamic obstacle invented free ground");
  std::cout<<"PASS: dynamic overlay changes local path and collision checks, preserves terrain/unknown\n";
}

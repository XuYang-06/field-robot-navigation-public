#pragma once
#include "wheeled_hybrid_nav/planner_core.hpp"
#include "wheeled_hybrid_nav/visibility_fusion.hpp"
#include "go2_ground_nav/timed_pose_buffer.hpp"
#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <chrono>
#include <cstring>
#include <deque>
#include <sstream>

namespace wheeled_hybrid_nav {
// Reuse the raw producer's source-time pose convention; accumulated terrain is not ray evidence.
class VisibilityInput {
 public:
  explicit VisibilityInput(rclcpp::Node& node):node_(node),fusion_(sessionOptions()) {
    enabled_=node.declare_parameter<bool>("visibility.enabled",true);
    const auto rotation=node.declare_parameter<std::vector<double>>(
        "visibility.lidar_rotation",{1.,0.,0.,0.,1.,0.,0.,0.,1.});
    const auto translation=node.declare_parameter<std::vector<double>>(
        "visibility.lidar_translation",{0.,0.,0.});
    const auto origin=node.declare_parameter<std::vector<double>>(
        "visibility.adapter_translation",{0.,0.,0.});
    if(rotation.size()!=9||translation.size()!=3||origin.size()!=3)
      throw std::invalid_argument("invalid visibility extrinsic dimensions");
    for(const auto& values:{rotation,translation,origin})for(double v:values)
      if(!std::isfinite(v))throw std::invalid_argument("nonfinite visibility extrinsics");
    for(int i=0;i<3;++i)for(int j=0;j<3;++j){
      double dot=0.;for(int k=0;k<3;++k)dot+=rotation[k*3+i]*rotation[k*3+j];
      if(std::abs(dot-(i==j?1.:0.))>.001)throw std::invalid_argument("invalid visibility rotation");
    }
    std::copy(rotation.begin(),rotation.end(),imu_from_raw_.rotation.begin());
    imu_from_raw_.translation={translation[0],translation[1],translation[2]};
    raw_origin_={origin[0],origin[1],origin[2]};
  }
  void setTerrain(const std::vector<TerrainPoint>& terrain,double obstacle_height) {
    indices_.clear();std::vector<Point3> points;
    for(size_t i=0;i<terrain.size();++i)if(terrain[i].height>=obstacle_height){
      indices_.push_back(i);points.push_back({terrain[i].x,terrain[i].y,terrain[i].z});
    }
    changed_=fusion_.setObstacles(points)||changed_;
  }
  std::vector<TerrainPoint> terrain(const std::vector<TerrainPoint>& source,const GridOptions& options) const {
    auto result=source;
    // Keep map extent and existing floor support; clearing an obstacle does not invent floor.
    for(size_t i=0;i<indices_.size();++i)if(enabled_&&fusion_.suppressed(i))
      result[indices_[i]].height=(options.free_height+options.obstacle_height)*.5;
    return result;
  }
  void reset() {
    changed_=changed_||fusion_.suppressedCount()>0;fusion_.reset();poses_.clear();pending_.clear();
    ready_=false;source_fence_=node_.now().seconds();last_raw_stamp_=0.;last_odom_stamp_=0.;note_="RESET";
  }
  void ready(bool value) {
    if(have_ready_&&value!=ready_)reset();
    have_ready_=true;ready_=value;ready_time_=std::chrono::steady_clock::now();
  }
  void odometry(const nav_msgs::msg::Odometry& msg) {
    if(!enabled_||normalizedFrame(msg.header.frame_id)!="map")return;
    const auto& p=msg.pose.pose.position;const auto& q=msg.pose.pose.orientation;
    const double stamp=seconds(msg.header.stamp);
    if(stamp<=source_fence_||stamp<=last_odom_stamp_||!std::isfinite(stamp))return;
    go2_ground_nav::DynamicObstaclePose pose{p.x,p.y,p.z,q.x,q.y,q.z,q.w};
    if(last_odom_stamp_>0){
      const double dt=stamp-last_odom_stamp_;
      const double distance=std::hypot(std::hypot(p.x-last_pose_.x,p.y-last_pose_.y),p.z-last_pose_.z);
      const double dot=std::abs(q.x*last_pose_.qx+q.y*last_pose_.qy+q.z*last_pose_.qz+q.w*last_pose_.qw);
      const double angle=2*std::acos(std::min(1.,dot));
      const double comparison_dt=std::min(dt,.5);
      if(distance>.5+4*comparison_dt||angle>1.+4*comparison_dt)reset();
      else if(dt>.5)discardSourceHistory(std::nextafter(stamp,0.));
    }
    if(!poses_.add(stamp,pose))return;
    last_odom_stamp_=stamp;last_pose_=pose;process();
  }
  void raw(const sensor_msgs::msg::PointCloud2& msg) {
    if(!enabled_)return;
    const double stamp=seconds(msg.header.stamp),age=node_.now().seconds()-stamp;
    auto reject=[this](const char* why){++rejected_;note_=why;};
    if(!readyFresh()){reject("WAIT_LOCALIZATION");return;}
    if(stamp<=source_fence_||stamp<=last_raw_stamp_||age<-.05||age>.5){reject("REJECTED_TIME");return;}
    if(normalizedFrame(msg.header.frame_id)!="body"||msg.height!=1||msg.is_bigendian||
       msg.width>65536||msg.point_step==0||
       static_cast<uint64_t>(msg.row_step)!=static_cast<uint64_t>(msg.width)*msg.point_step||
       msg.data.size()<msg.row_step){reject("REJECTED_SCHEMA");return;}
    std::array<uint32_t,4> offsets{};
    const std::array<std::string,4> names{{"x","y","z","time"}};
    for(size_t i=0;i<names.size();++i){
      const auto field=std::find_if(msg.fields.begin(),msg.fields.end(),[&](const auto& f){return f.name==names[i];});
      if(field==msg.fields.end()||field->datatype!=sensor_msgs::msg::PointField::FLOAT32||
         field->count!=1||static_cast<uint64_t>(field->offset)+4>msg.point_step){reject("REJECTED_SCHEMA");return;}
      offsets[i]=field->offset;
    }
    Pending scan;scan.stamp=stamp;scan.points.reserve(msg.width);
    for(size_t i=0;i<msg.width;++i){
      float values[4];for(size_t j=0;j<4;++j)std::memcpy(&values[j],msg.data.data()+i*msg.point_step+offsets[j],4);
      if(!std::isfinite(values[3])||values[3]<0||values[3]>200){reject("REJECTED_POINT_TIME");return;}
      if(!std::isfinite(values[0])||!std::isfinite(values[1])||!std::isfinite(values[2]))continue;
      scan.points.push_back({{values[0],values[1],values[2]},values[3]*.001});
      scan.end_offset=std::max(scan.end_offset,values[3]*.001);
    }
    last_raw_stamp_=stamp;
    if(pending_.size()==4)pending_.pop_front();
    pending_.push_back(std::move(scan));process();
  }
  void tick() {
    // Missed callbacks pause ray processing; only explicit localization loss resets the map.
    if(ready_&&!readyFresh()){discardSourceHistory(node_.now().seconds());note_="WAIT_LOCALIZATION";}
    process();changed_=fusion_.expire(node_.now().seconds())||changed_;
  }
  bool takeChanged(){const bool result=changed_;changed_=false;return result;}
  size_t cleared()const{return fusion_.suppressedCount();}
  std::string diagnostics()const {
    std::ostringstream out;out<<" visibility="<<(enabled_?note_:"DISABLED")<<" cleared_static="<<cleared()
      <<" ray_scans="<<accepted_<<" ray_rejected="<<rejected_<<" ray_pending="<<pending_.size()<<" ray_ms="<<last_ms_;
    return out.str();
  }
 private:
  static VisibilityFusionOptions sessionOptions() {
    VisibilityFusionOptions options;options.clear_ttl=0.;return options;
  }
  void discardSourceHistory(double fence) {
    poses_.clear();pending_.clear();source_fence_=std::max(source_fence_,fence);
  }
  struct Sample{go2_ground_nav::DynamicObstaclePoint point;double offset;};
  struct Pending{double stamp{0},end_offset{0};std::vector<Sample> points;};
  static double seconds(const builtin_interfaces::msg::Time& t){
    return t.sec>0&&t.nanosec<1000000000u?t.sec+t.nanosec*1e-9:0.;
  }
  static std::string normalizedFrame(std::string f){while(!f.empty()&&f.front()=='/')f.erase(f.begin());return f;}
  bool readyFresh()const{return ready_&&std::chrono::duration<double>(std::chrono::steady_clock::now()-ready_time_).count()<=.75;}
  void process() {
    if(!enabled_||!readyFresh())return;
    namespace detail=go2_ground_nav::dynamic_obstacle_detail;
    while(!pending_.empty()){
      const auto& scan=pending_.front();
      const double age=node_.now().seconds()-scan.stamp;
      if(age>.5||age<-.05||scan.stamp<=source_fence_){pending_.pop_front();++rejected_;note_="EXPIRED_SCAN";continue;}
      go2_ground_nav::DynamicObstaclePose pose;
      if(!poses_.lookup(scan.stamp,pose)||!poses_.lookup(scan.stamp+scan.end_offset,pose)){note_="WAIT_SOURCE_POSE";break;}
      const auto started=std::chrono::steady_clock::now();
      std::vector<Ray> rays;rays.reserve(scan.points.size());bool aligned=true;
      for(const auto& sample:scan.points){
        detail::Transform map_from_imu;
        if(!poses_.lookup(scan.stamp+sample.offset,pose)||!detail::makeTransform(pose,map_from_imu)){aligned=false;break;}
        const auto transform=detail::compose(map_from_imu,imu_from_raw_);
        const auto origin=detail::apply(transform,raw_origin_),endpoint=detail::apply(transform,sample.point);
        rays.push_back({{origin.x,origin.y,origin.z},{endpoint.x,endpoint.y,endpoint.z}});
      }
      if(!aligned){note_="WAIT_SOURCE_POSE";break;}
      changed_=fusion_.observe(rays,scan.stamp)||changed_;
      last_ms_=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-started).count();
      ++accepted_;note_="SOURCE_RAYS_OK";pending_.pop_front();
    }
  }
  rclcpp::Node& node_;VisibilityFusion fusion_;go2_ground_nav::TimedPoseBuffer poses_;
  go2_ground_nav::dynamic_obstacle_detail::Transform imu_from_raw_;
  go2_ground_nav::DynamicObstaclePoint raw_origin_;
  go2_ground_nav::DynamicObstaclePose last_pose_;
  std::vector<size_t> indices_;std::deque<Pending> pending_;
  bool enabled_{true},changed_{false},ready_{false},have_ready_{false};
  double source_fence_{0},last_raw_stamp_{0},last_odom_stamp_{0},last_ms_{0};
  size_t accepted_{0},rejected_{0};std::string note_{"NO_SOURCE_RAYS"};
  std::chrono::steady_clock::time_point ready_time_{};
};
}  // namespace wheeled_hybrid_nav

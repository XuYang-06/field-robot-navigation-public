#include "wheeled_hybrid_nav/planner_core.hpp"
#include "wheeled_hybrid_nav/visibility_input.hpp"
#include "wheeled_hybrid_nav/route_retention.hpp"
#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/path.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/grid_cells.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/u_int64_multi_array.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <algorithm>
#include <cmath>
#include <sstream>
#include <limits>
#include <cstring>

namespace wh=wheeled_hybrid_nav;
namespace {
double yawOf(const geometry_msgs::msg::Quaternion& q) {
  return std::atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z));
}
geometry_msgs::msg::Quaternion quaternion(double yaw) {
  geometry_msgs::msg::Quaternion q;q.z=std::sin(yaw*.5);q.w=std::cos(yaw*.5);return q;
}
std::string frame(std::string f){while(!f.empty()&&f.front()=='/')f.erase(f.begin());return f;}
uint64_t pointHash(const std::vector<wh::TerrainPoint>& points) {
  uint64_t hash=1469598103934665603ULL;
  for(const auto& p:points)for(double value:{p.x,p.y,p.z,p.height}){uint64_t bits;std::memcpy(&bits,&value,sizeof(bits));hash=(hash^bits)*1099511628211ULL;}
  return hash^points.size();
}
bool cloudPoints(const sensor_msgs::msg::PointCloud2& msg,std::vector<wh::TerrainPoint>& out,bool shared) {
  if(frame(msg.header.frame_id)!="map"||msg.height!=1||msg.is_bigendian||
      msg.point_step==0||msg.row_step<msg.point_step*msg.width||msg.data.size()<msg.row_step)return false;
  for(const std::string name:{"x","y","z","intensity"}) {
    const auto f=std::find_if(msg.fields.begin(),msg.fields.end(),[&](const sensor_msgs::msg::PointField& f){return f.name==name;});
    if(f==msg.fields.end()||f->datatype!=sensor_msgs::msg::PointField::FLOAT32||f->count!=1||f->offset+4>msg.point_step)return false;
  }
  if(msg.width==0){out.clear();return true;}
  try {
    sensor_msgs::PointCloud2ConstIterator<float> x(msg,"x"),y(msg,"y"),z(msg,"z"),h(msg,"intensity");
    std::vector<wh::TerrainPoint> points;points.reserve(msg.width);
    for(size_t i=0;i<msg.width;++i,++x,++y,++z,++h) {
      if(!std::isfinite(*x)||!std::isfinite(*y)||!std::isfinite(*z)||!std::isfinite(*h))continue;
      if(shared&&std::abs(*h-1.f)>1e-6)return false;
      points.push_back({*x,*y,*z,*h});
    }
    out.swap(points);return true;
  }catch(const std::exception&){return false;}
}
}  // namespace

class HybridPlanner final: public rclcpp::Node {
 public:
  HybridPlanner():Node("hybrid_planner") {
    rcl_interfaces::msg::ParameterDescriptor mode_descriptor;
    mode_descriptor.read_only=true;
    static_map_only_=declare_parameter<bool>("static_map_only",false,mode_descriptor);
    planning_algorithm_=declare_parameter<std::string>("planning_algorithm","hybrid",mode_descriptor);
    if(planning_algorithm_!="hybrid"&&planning_algorithm_!="astar2d")
      throw std::invalid_argument("planning_algorithm must be hybrid or astar2d");
    grid_options_.resolution=declare_parameter<double>("resolution",.1);
    grid_options_.radius=declare_parameter<double>("planning_radius",.30);
    grid_options_.support_fill=declare_parameter<double>("support_fill_radius",.15);
    grid_options_.free_height=declare_parameter<double>("free_height",.04);
    grid_options_.obstacle_height=declare_parameter<double>("obstacle_height",.10);
    grid_options_.negative_support_radius=declare_parameter<double>("negative_support_radius",.42);
    obstacle_max_height_=declare_parameter<double>("obstacle_max_height",1.2);
    grid_options_.soft_distance=declare_parameter<double>("soft_cost_distance",.20);
    search_options_.turning_radius=declare_parameter<double>("minimum_turning_radius",.6);
    search_options_.allow_reverse=declare_parameter<bool>("allow_reverse",true);
    search_options_.allow_spin=declare_parameter<bool>("allow_spin_in_place",true);
    search_options_.reverse_penalty=declare_parameter<double>("reverse_penalty",2.0);
    search_options_.spin_penalty=declare_parameter<double>("spin_penalty",2.0);
    search_options_.angle_bins=declare_parameter<int>("angle_quantization_bins",72);
    search_options_.max_iterations=declare_parameter<int>("max_iterations",250000);
    search_options_.approach_iterations=declare_parameter<int>("max_on_approach_iterations",1000);
    search_options_.tolerance=declare_parameter<double>("goal_tolerance",.15);
    search_options_.non_straight_penalty=declare_parameter<double>("non_straight_penalty",1.15);
    search_options_.change_penalty=declare_parameter<double>("change_penalty",.20);
    search_options_.cost_penalty=declare_parameter<double>("cost_penalty",1.5);
    offset_x_=declare_parameter<double>("sensor_offset_x",.30);
    offset_y_=declare_parameter<double>("sensor_offset_y",.20);
    deviation_=declare_parameter<double>("replan_deviation",.65);
    arrival_tolerance_=declare_parameter<double>("arrival_tolerance",.18);
    if(!static_map_only_)visibility_.reset(new wh::VisibilityInput(*this));
    else obstacle_note_="DISABLED";
    const auto latched=rclcpp::QoS(1).reliable().transient_local();
    path_pub_=create_publisher<nav_msgs::msg::Path>("/hybrid_astar/path",latched);
    costmap_pub_=create_publisher<nav_msgs::msg::OccupancyGrid>("/hybrid_astar/costmap",latched);
    collision_pub_=create_publisher<nav_msgs::msg::GridCells>("/hybrid_astar/collision_obstacles",latched);
    status_pub_=create_publisher<std_msgs::msg::String>("/hybrid_astar/status",rclcpp::QoS(10).reliable());
    marker_pub_=create_publisher<visualization_msgs::msg::MarkerArray>("/hybrid_astar/goal_markers",latched);
    terrain_sub_=create_subscription<sensor_msgs::msg::PointCloud2>(
      "/far_pcd_terrain_adapter/terrain_cloud",latched,[this](sensor_msgs::msg::PointCloud2::SharedPtr m) {
        std::vector<wh::TerrainPoint> points;
        if(!cloudPoints(*m,points,false)||points.empty()){terrain_note_="RETAINED_STATIC_INPUT";return;}
        points.erase(std::remove_if(points.begin(),points.end(),[this](const wh::TerrainPoint& p){return p.height>obstacle_max_height_;}),points.end());
        const auto hash=pointHash(points);
        if(hash!=terrain_hash_||terrain_.empty()){
          terrain_.swap(points);terrain_hash_=hash;static_dirty_=true;map_dirty_=true;
          if(visibility_)visibility_->setTerrain(terrain_,grid_options_.obstacle_height);
        }
        terrain_note_="STATIC_OK";
      });
    if(!static_map_only_)obstacles_sub_=create_subscription<sensor_msgs::msg::PointCloud2>(
      "/go2_ground_nav/shared_obstacles",rclcpp::QoS(1).reliable(),[this](sensor_msgs::msg::PointCloud2::SharedPtr m) {
        // Producer owns confirmation and lifetime. Invalid envelopes never erase its last snapshot.
        std::vector<wh::TerrainPoint> points;
        if(!cloudPoints(*m,points,true)){obstacle_note_="RETAINED_SHARED_INPUT";return;}
        const auto hash=pointHash(points);
        if(hash!=obstacles_hash_){obstacles_.swap(points);obstacles_hash_=hash;map_dirty_=true;}
        obstacle_note_="SHARED_OK";
      });
    odom_sub_=create_subscription<nav_msgs::msg::Odometry>("/state_estimation",rclcpp::SensorDataQoS(),
      [this](nav_msgs::msg::Odometry::SharedPtr m) {
        if(visibility_)visibility_->odometry(*m);
        if(frame(m->header.frame_id)!="map")return;
        const auto& p=m->pose.pose.position;const double yaw=yawOf(m->pose.pose.orientation);
        if(!std::isfinite(p.x)||!std::isfinite(p.y)||!std::isfinite(yaw))return;
        body_={p.x-std::cos(yaw)*offset_x_+std::sin(yaw)*offset_y_,
          p.y-std::sin(yaw)*offset_x_-std::cos(yaw)*offset_y_,yaw};have_odom_=true;
      });
    if(!static_map_only_){
      raw_sub_=create_subscription<sensor_msgs::msg::PointCloud2>(
        "/utlidar/transformed_cloud",rclcpp::SensorDataQoS().keep_last(1),
        [this](sensor_msgs::msg::PointCloud2::SharedPtr m){visibility_->raw(*m);});
      ready_sub_=create_subscription<std_msgs::msg::Bool>("/localization_ready",10,
        [this](std_msgs::msg::Bool::SharedPtr m){visibility_->ready(m->data);});
    }
    point_sub_=create_subscription<geometry_msgs::msg::PointStamped>("/go2_ground_nav/clicked_goal",10,
      [this](geometry_msgs::msg::PointStamped::SharedPtr m){
        if(frame(m->header.frame_id)!="map"||!std::isfinite(m->point.x)||!std::isfinite(m->point.y))return;
        auto stamp=rclcpp::Time(m->header.stamp).nanoseconds();
        if(stamp<=0)stamp=now().nanoseconds();
        if(static_cast<uint64_t>(stamp)<integration_goal_stamp_ns_)return;
        integration_goal_stamp_ns_=static_cast<uint64_t>(stamp);
        goal_={m->point.x,m->point.y,0};newGoal();
      });
    initial_sub_=create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>("/initialpose",10,
      [this](geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr){if(visibility_)visibility_->reset();reset();});
    reset_sub_=create_subscription<std_msgs::msg::Empty>("/go2_ground_nav/reset_navigation",10,
      [this](std_msgs::msg::Empty::SharedPtr){reset();});
    replan_sub_=create_subscription<std_msgs::msg::Empty>("/hybrid_astar/replan",10,
      [this](std_msgs::msg::Empty::SharedPtr){if(have_goal_)force_replan_=true;});
    maneuver_sub_=create_subscription<std_msgs::msg::UInt64MultiArray>("/hybrid_astar/active_maneuver",2,
      [this](std_msgs::msg::UInt64MultiArray::SharedPtr m) {
        maneuver_active_=false;
        // Match the executing path, not merely a nearby point on a later leg.
        if(m->data.size()!=3||m->data[0]!=static_cast<uint64_t>(rclcpp::Time(path_msg_.header.stamp).nanoseconds())||
           m->data[1]>=m->data[2]||m->data[2]>=path_.size())return;
        double length=0;
        for(size_t i=m->data[1];i<m->data[2];++i) {
          const auto& a=path_[i];const auto& b=path_[i+1];
          const double dx=b.x-a.x,dy=b.y-a.y,step=std::hypot(dx,dy);
          const double heading=a.yaw+.5*wh::normalizeYaw(b.yaw-a.yaw);
          if(step>1e-6&&dx*std::cos(heading)+dy*std::sin(heading)>0)return;
          length+=step;
        }
        if(length>.8)return;
        maneuver_begin_=m->data[1];maneuver_end_=m->data[2];
        maneuver_received_=std::chrono::steady_clock::now();maneuver_active_=true;
      });
    timer_=create_wall_timer(std::chrono::milliseconds(200),[this]{
      const auto started=std::chrono::steady_clock::now();tick();
      // Let queued feedback run before a missed timer is immediately replayed.
      if(std::chrono::steady_clock::now()-started>=std::chrono::milliseconds(200))timer_->reset();
    });
    clearPath();publishStatus("IDLE");
    RCLCPP_INFO(get_logger(),"Planner algorithm=%s mode=%s resolution %.2f radius %.2f turning_radius %.2f bins %d reverse=%d spin=%d",
      planning_algorithm_.c_str(),
      static_map_only_?"STATIC_MAP_ONLY":"DYNAMIC_FUSION",
      grid_options_.resolution,grid_options_.radius,search_options_.turning_radius,search_options_.angle_bins,
      search_options_.allow_reverse,search_options_.allow_spin);
  }
 private:
  void clearPath(){shortcut_pending_=false;shortcut_retry_after_={};maneuver_active_=false;path_.clear();progress_=0;path_msg_=nav_msgs::msg::Path();path_msg_.header.frame_id="map";path_msg_.header.stamp=now();path_pub_->publish(path_msg_);}
  void newGoal(){have_goal_=true;force_replan_=true;clearPath();publishMarker(1);publishStatus("NEW_GOAL");}
  void reset(){integration_goal_stamp_ns_=0;have_goal_=false;force_replan_=false;clearPath();publishMarker(-1);publishStatus("IDLE_RESET");}
  void publishStatus(const std::string& state) {
    std_msgs::msg::String s;std::ostringstream out;
    out<<state<<" algorithm="<<planning_algorithm_
      <<" mode="<<(static_map_only_?"STATIC_MAP_ONLY":"DYNAMIC_FUSION")
      <<" static="<<terrain_note_<<" shared="<<obstacle_note_<<" goal="<<(have_goal_?1:0)
      <<" path_points="<<path_.size()<<" progress_index="<<progress_<<" plan_ms="<<last_plan_ms_
      <<" iterations="<<last_iterations_<<" retain_reason="<<retention_note_
      <<(visibility_?visibility_->diagnostics():" visibility=DISABLED")
      <<" integration_goal_stamp_ns="<<integration_goal_stamp_ns_
      <<" integration_map_stamp_ns="<<integration_map_stamp_ns_<<" integration_map_dirty="<<(map_dirty_?1:0);
    s.data=out.str();status_pub_->publish(s);
    if(state!=last_state_){RCLCPP_INFO(get_logger(),"%s",s.data.c_str());last_state_=state;}
  }
  void publishMarker(int state) {
    visualization_msgs::msg::MarkerArray array;
    for(int i=0;i<2;++i){visualization_msgs::msg::Marker m;m.header.frame_id="map";m.header.stamp=now();
      m.ns="hybrid_goal";m.id=i;m.action=state<0?visualization_msgs::msg::Marker::DELETE:visualization_msgs::msg::Marker::ADD;
      m.type=i==0?visualization_msgs::msg::Marker::SPHERE:visualization_msgs::msg::Marker::ARROW;
      m.pose.position.x=goal_.x;m.pose.position.y=goal_.y;m.pose.position.z=.15;
      m.pose.orientation=quaternion(goal_.yaw);m.scale.x=i==0?.20:.50;m.scale.y=i==0?.20:.07;m.scale.z=i==0?.20:.07;
      m.color.a=.95;m.color.r=state==0?.15:1.;m.color.g=state==0?.9:state==1?.55:.1;m.color.b=.10;
      array.markers.push_back(m);
    }marker_pub_->publish(array);
  }
  void publishGrid() {
    nav_msgs::msg::OccupancyGrid message;message.header.frame_id="map";message.header.stamp=now();
    integration_map_stamp_ns_=static_cast<uint64_t>(rclcpp::Time(message.header.stamp).nanoseconds());
    message.info.resolution=map_->getResolution();message.info.width=map_->getSizeInCellsX();message.info.height=map_->getSizeInCellsY();
    message.info.origin.position.x=map_->getOriginX();message.info.origin.position.y=map_->getOriginY();message.info.origin.orientation.w=1;
    const size_t n=static_cast<size_t>(message.info.width)*message.info.height;message.data.resize(n);
    for(size_t i=0;i<n;++i){
      const auto c=map_->getCharMap()[i];
      const bool unsupported=map_->hasFrozenSupport()&&
        !map_->supportedCell(i%message.info.width,i/message.info.width);
      message.data[i]=unsupported||c==255?-1:c>=253?100:static_cast<int8_t>(c*99/252);
    }
    // The grid is useful for costs and display, but a free cell centre does not
    // prove every continuous pose in that cell has the requested clearance.
    // Send the original obstacle circles with the identical snapshot stamp.
    nav_msgs::msg::GridCells circles;circles.header=message.header;
    circles.cell_width=2*grid_options_.radius;circles.cell_height=circles.cell_width;
    auto append=[&](const wh::TerrainPoint& p) {
      if(!std::isfinite(p.x)||!std::isfinite(p.y))return;
      geometry_msgs::msg::Point point;point.x=p.x;point.y=p.y;point.z=p.z;circles.cells.push_back(point);
    };
    for(const auto& p:effective_terrain_)if(std::isfinite(p.height)&&wh::terrainObstacle(p,grid_options_.obstacle_height))append(p);
    if(!static_map_only_)for(const auto& p:obstacles_)append(p);
    collision_pub_->publish(circles);
    costmap_pub_->publish(message);
  }
  bool retainedPathValid(std::chrono::steady_clock::time_point decision_time) {
    const bool active=maneuver_active_&&
      std::chrono::duration<double>(decision_time-maneuver_received_).count()<=.35;
    const auto result=wh::evaluateRetainedPath(*map_,path_,body_,progress_,deviation_,
      active,maneuver_begin_,maneuver_end_);
    progress_=result.new_progress;retention_note_=result.reason;return result.valid;
  }
  void installPath(const wh::PlanResult& result) {
    shortcut_pending_=false;shortcut_retry_after_={};maneuver_active_=false;
    // Use the follower's SE(2) de-duplication so its maneuver indices match ours.
    path_=wh::canonicalPath(result.path);progress_=0;path_msg_=nav_msgs::msg::Path();path_msg_.header.frame_id="map";path_msg_.header.stamp=now();
    for(const auto& p:path_){geometry_msgs::msg::PoseStamped pose;pose.header=path_msg_.header;pose.pose.position.x=p.x;pose.pose.position.y=p.y;pose.pose.position.z=.06;pose.pose.orientation=quaternion(p.yaw);path_msg_.poses.push_back(pose);}
    path_pub_->publish(path_msg_);publishMarker(0);
  }
  void tick() {
    // This executor cannot receive feedback while building the next costmap.
    const auto decision_time=std::chrono::steady_clock::now();
    if(visibility_){
      visibility_->tick();
      if(visibility_->takeChanged()){static_dirty_=true;map_dirty_=true;}
    }
    double remaining=0;
    for(size_t i=progress_+1;i<path_.size();++i)remaining+=std::hypot(path_[i].x-path_[i-1].x,path_[i].y-path_[i-1].y);
    const bool at_resolved_end=!path_.empty()&&remaining<.5&&
      std::hypot(path_.back().x-body_.x,path_.back().y-body_.y)<=arrival_tolerance_;
    if(have_goal_&&have_odom_&&(at_resolved_end||std::hypot(goal_.x-body_.x,goal_.y-body_.y)<=arrival_tolerance_)) {
      have_goal_=false;force_replan_=false;clearPath();publishMarker(0);publishStatus("GOAL_REACHED");return;
    }
    if(map_dirty_&&!terrain_.empty()) {
      try {
        if(static_dirty_||!static_map_){
          effective_terrain_=visibility_?visibility_->terrain(terrain_,grid_options_):terrain_;
          static_map_=wh::buildCostmap(effective_terrain_,{},grid_options_);static_dirty_=false;
        }
        map_=static_map_->clone();
        if(!static_map_only_)wh::addObstacles(*map_,obstacles_,grid_options_);
        map_dirty_=false;++map_revision_;publishGrid();
      }
      catch(const std::exception& e){publishStatus(std::string("MAP_ERROR: ")+e.what());return;}
    }
    if(!have_goal_){publishStatus("IDLE");return;}
    if(!have_odom_||!map_){publishStatus("INPUT_NOT_AVAILABLE");return;}
    bool shortcut_only=false;
    double shortcut_remaining=0;
    if(!force_replan_&&retainedPathValid(decision_time)) {
      for(size_t i=progress_+1;i<path_.size();++i)
        shortcut_remaining+=std::hypot(path_[i].x-path_[i-1].x,path_[i].y-path_[i-1].y);
      const double direct=std::hypot(goal_.x-body_.x,goal_.y-body_.y);
      // A fixed-map 2D route may deliberately be longer to leave room by walls.
      const bool detour=!(static_map_only_&&planning_algorithm_=="astar2d")&&
        search_options_.allow_spin&&retention_note_!="MANEUVER_RETAINED"&&
        decision_time>=shortcut_retry_after_&&shortcut_remaining>direct+1.5;
      if(!detour)shortcut_pending_=false;
      else if(!shortcut_pending_){shortcut_pending_=true;shortcut_since_=decision_time;}
      else if(std::chrono::duration<double>(decision_time-shortcut_since_).count()>=1.0)
        shortcut_only=true;
      // A temporary obstacle may disappear without invalidating the old detour.
      // Reuse the full search; the shorter route can still need multiple bends.
      if(!shortcut_only){path_pub_->publish(path_msg_);publishStatus("PATH_RETAINED");return;}
    } else shortcut_pending_=false;
    if(!force_replan_&&path_.empty()&&attempt_revision_==map_revision_&&
       std::hypot(body_.x-last_attempt_body_.x,body_.y-last_attempt_body_.y)<.1&&
       std::abs(wh::normalizeYaw(body_.yaw-last_attempt_body_.yaw))<.15) {
      publishStatus(last_plan_reason_);return;
    }
    // Publish the changed costmap first. The follower checks its current swept arc
    // against that same map while a replacement is computed. A distant obstruction
    // must not force an empty-path stop before a successful atomic route replacement.
    publishMarker(1);
    wh::Pose target=goal_;
    target.yaw=std::atan2(goal_.y-body_.y,goal_.x-body_.x);
    auto result=planning_algorithm_=="astar2d"?
      wh::planAStar2D(*map_,body_,target,search_options_):
      wh::planHybrid(*map_,body_,target,search_options_);
    double total_ms=result.milliseconds;int total_iterations=result.iterations;
    auto considerHeading=[&](double heading) {
      wh::Pose alternative=target;alternative.yaw=wh::normalizeYaw(heading);
      auto candidate=wh::planHybrid(*map_,body_,alternative,search_options_);
      total_ms+=candidate.milliseconds;total_iterations+=candidate.iterations;
      if(!candidate.path.empty()&&(result.path.empty()||
         wh::pathCost(candidate.path,search_options_)<wh::pathCost(result.path,search_options_)))result=std::move(candidate);
    };
    // A clicked point has no required arrival orientation. Keeping the current
    // body yaw admits a short reverse approach to a goal behind the vehicle,
    // without imposing a gratuitous half-turn solely to match its bearing.
    if(planning_algorithm_=="hybrid"&&std::abs(wh::normalizeYaw(body_.yaw-target.yaw))>.1)considerHeading(body_.yaw);
    // A clicked point has no required final heading. Try alternate arrival headings only
    // when the direct-bearing result is absent or makes a substantial endpoint detour.
    const double direct=std::hypot(target.x-body_.x,target.y-body_.y);
    if(planning_algorithm_=="hybrid"&&(result.path.empty()||wh::pathLength(result.path)>direct+1.5)) {
      for(double delta:{1.5707963267948966,-1.5707963267948966,3.141592653589793}) {
        considerHeading(target.yaw+delta);
      }
    }
    last_plan_ms_=total_ms;last_iterations_=total_iterations;force_replan_=false;
    attempt_revision_=map_revision_;last_attempt_body_=body_;last_plan_reason_=result.reason;
    if(shortcut_only&&(result.path.empty()||wh::pathLength(result.path)>=shortcut_remaining-1.5)) {
      shortcut_pending_=false;shortcut_retry_after_=std::chrono::steady_clock::now()+std::chrono::seconds(3);
      path_pub_->publish(path_msg_);publishStatus("PATH_RETAINED");return;
    }
    if(result.path.empty()){clearPath();publishMarker(2);publishStatus(result.reason);return;}
    if(shortcut_only)retention_note_="ROUTE_SHORTENED";
    goal_.yaw=result.path.back().yaw;
    installPath(result);publishStatus("PATH_OK");
  }
  wh::GridOptions grid_options_;wh::SearchOptions search_options_;
  std::vector<wh::TerrainPoint> terrain_,effective_terrain_,obstacles_;std::vector<wh::Pose> path_;
  std::unique_ptr<wh::VisibilityInput> visibility_;
  std::unique_ptr<wh::CollisionCostmap> map_,static_map_;wh::Pose body_,goal_;
  bool maneuver_active_{false};size_t maneuver_begin_{0},maneuver_end_{0};
  std::chrono::steady_clock::time_point maneuver_received_;
  bool shortcut_pending_{false};
  std::chrono::steady_clock::time_point shortcut_since_,shortcut_retry_after_{};
  std::string retention_note_{"NO_PATH"};
  bool static_map_only_{false};
  std::string planning_algorithm_;
  bool have_odom_{false},have_goal_{false},map_dirty_{false},static_dirty_{false},force_replan_{false};
  double offset_x_,offset_y_,deviation_,obstacle_max_height_,arrival_tolerance_,last_plan_ms_{0};int last_iterations_{0};size_t progress_{0};
  uint64_t terrain_hash_{0},obstacles_hash_{0};
  uint64_t map_revision_{0},attempt_revision_{std::numeric_limits<uint64_t>::max()};
  uint64_t integration_goal_stamp_ns_{0},integration_map_stamp_ns_{0};
  wh::Pose last_attempt_body_;std::string last_plan_reason_{"NO_PATH"};
  std::string terrain_note_{"NO_STATIC_INPUT"},obstacle_note_{"NO_SHARED_INPUT"},last_state_;
  nav_msgs::msg::Path path_msg_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr costmap_pub_;
  rclcpp::Publisher<nav_msgs::msg::GridCells>::SharedPtr collision_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr terrain_sub_,obstacles_sub_,raw_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr ready_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr point_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initial_sub_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr reset_sub_,replan_sub_;
  rclcpp::Subscription<std_msgs::msg::UInt64MultiArray>::SharedPtr maneuver_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};
int main(int argc,char** argv){rclcpp::init(argc,argv);rclcpp::spin(std::make_shared<HybridPlanner>());rclcpp::shutdown();return 0;}

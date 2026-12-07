/*
 * FAR Planner
 * Copyright (C) 2021 Fan Yang - All rights reserved
 * fanyang2@andrew.cmu.edu,   
 */



#include "far_planner/far_planner.h"
#include "far_planner/verified_route.hpp"
#include "far_planner/snapshot_obstacles.hpp"
#include "far_planner/initial_heading_cost.hpp"
#include "far_planner/obstacle_clearance.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>
#include <chrono>
#include <cstring>
#include <unordered_map>
#include <unordered_set>

namespace {
double SteadySeconds() {
  return std::chrono::duration<double>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

// This opt-in input is a complete classified map snapshot, not an arbitrary
// sensor cloud. Reject malformed or partial envelopes before PCL reads them.
bool CompleteSnapshotSchema(const sensor_msgs::msg::PointCloud2& cloud,
                            const std::string& world_frame) {
  if (!FARUtil::IsSameFrameID(cloud.header.frame_id, world_frame) ||
      cloud.is_bigendian || cloud.point_step != 16U || cloud.fields.size() != 4U ||
      cloud.height != 1U || cloud.width == 0U ||
      static_cast<std::uint64_t>(cloud.width) * 16U != cloud.row_step ||
      cloud.data.size() != cloud.row_step) return false;
  const char* names[] = {"x", "y", "z", "intensity"};
  for (std::size_t component = 0; component < 4U; ++component) {
    std::size_t matches = 0;
    for (const auto& field : cloud.fields) {
      if (field.name == names[component] && field.offset == component * 4U &&
          field.datatype == sensor_msgs::msg::PointField::FLOAT32 && field.count == 1U)
        ++matches;
    }
    if (matches != 1U) return false;
  }
  for (std::size_t offset = 0; offset < cloud.data.size(); offset += sizeof(float)) {
    float value;
    std::memcpy(&value, cloud.data.data() + offset, sizeof(value));
    if (!std::isfinite(value)) return false;
  }
  return true;
}
}  // namespace

/***************************************************************************************/
FARMaster::FARMaster()
{
   /* initialize node */
  nh_ = rclcpp::Node::make_shared("far_planner_node");
  
  /* initialize transform buffer and listener */
  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(nh_->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  RCLCPP_INFO(nh_->get_logger(), "FAR Planner Node Initiated");
}

void FARMaster::Init() {
  /* initialize subscriber and publisher */
  reset_graph_sub_    = nh_->create_subscription<std_msgs::msg::Empty>("/reset_visibility_graph", 5, std::bind(&FARMaster::ResetGraphCallBack, this, std::placeholders::_1));
  odom_sub_           = nh_->create_subscription<nav_msgs::msg::Odometry>("/odom_world", rclcpp::SensorDataQoS(), std::bind(&FARMaster::OdomCallBack, this, std::placeholders::_1));
  scan_sub_           = nh_->create_subscription<sensor_msgs::msg::PointCloud2>("/scan_cloud", rclcpp::SensorDataQoS(), std::bind(&FARMaster::ScanCallBack, this, std::placeholders::_1));
  waypoint_sub_       = nh_->create_subscription<geometry_msgs::msg::PointStamped>("/goal_point", 1, std::bind(&FARMaster::WaypointCallBack, this, std::placeholders::_1));
  terrain_local_sub_  = nh_->create_subscription<sensor_msgs::msg::PointCloud2>("/terrain_local_cloud", rclcpp::SensorDataQoS().keep_last(1), std::bind(&FARMaster::TerrainLocalCallBack, this, std::placeholders::_1));
  joy_command_sub_    = nh_->create_subscription<sensor_msgs::msg::Joy>("/joy", 5, std::bind(&FARMaster::JoyCommandCallBack, this, std::placeholders::_1));
  update_command_sub_ = nh_->create_subscription<std_msgs::msg::Bool>("/update_visibility_graph", 5, std::bind(&FARMaster::UpdateCommandCallBack, this, std::placeholders::_1));
  goal_pub_           = nh_->create_publisher<geometry_msgs::msg::PointStamped>("/way_point",5);
  global_path_pub_    = nh_->create_publisher<nav_msgs::msg::Path>(
    "/far_planner/global_path", rclcpp::QoS(1).reliable().transient_local());
  boundary_pub_       = nh_->create_publisher<geometry_msgs::msg::PolygonStamped>("/navigation_boundary",5);

  // Timers
  runtime_pub_        = nh_->create_publisher<std_msgs::msg::Float32>("/runtime",1);
  planning_time_pub_  = nh_->create_publisher<std_msgs::msg::Float32>("/planning_time",1);
  traverse_time_pub_  = nh_->create_publisher<std_msgs::msg::Float32>("/far_traverse_time", 5);

  // planning status publisher
  reach_goal_pub_     = nh_->create_publisher<std_msgs::msg::Bool>("/far_reach_goal_status", 5);
  planner_status_pub_ = nh_->create_publisher<std_msgs::msg::String>(
    "/far_planner/status",
    rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local());

  // Terminal formatting subscriber
  read_command_sub_   = nh_->create_subscription<std_msgs::msg::String>("/read_file_dir", 1, std::bind(&FARMaster::ReadFileCommand, this, std::placeholders::_1));
  save_command_sub_   = nh_->create_subscription<std_msgs::msg::String>("/save_file_dir", 1, std::bind(&FARMaster::SaveFileCommand, this, std::placeholders::_1));

  // DEBUG Publisher
  dynamic_obs_pub_     = nh_->create_publisher<sensor_msgs::msg::PointCloud2>("/FAR_dynamic_obs_debug",1);
  surround_free_debug_ = nh_->create_publisher<sensor_msgs::msg::PointCloud2>("/FAR_free_debug",1);
  surround_obs_debug_  = nh_->create_publisher<sensor_msgs::msg::PointCloud2>("/FAR_obs_debug",1);
  scan_grid_debug_     = nh_->create_publisher<sensor_msgs::msg::PointCloud2>("/FAR_scanGrid_debug",1);
  new_PCL_pub_         = nh_->create_publisher<sensor_msgs::msg::PointCloud2>("/FAR_new_debug",1);
  terrain_height_pub_  = nh_->create_publisher<sensor_msgs::msg::PointCloud2>("/FAR_terrain_height_debug",1);

  //print publisher and subscriber init complete
  // RCLCPP_INFO(nh_->get_logger(), "FAR Planner Subscriber and Publisher Initiated");

  this->LoadROSParams();

  // Complete classified snapshots are published reliably by the real bridge.
  // A dropped fragment of one large best-effort sample loses the whole scene;
  // request reliable delivery only for this opt-in health contract. Keep the
  // ordinary sensor-cloud QoS unchanged and never retain old snapshots in DDS.
  auto terrain_qos = rclcpp::SensorDataQoS();
  terrain_qos.keep_last(1);
  if (master_params_.terrain_snapshot_health_contract)
    terrain_qos.reliable().durability_volatile();
  terrain_sub_ = nh_->create_subscription<sensor_msgs::msg::PointCloud2>(
    "/terrain_cloud", terrain_qos, std::bind(&FARMaster::TerrainCallBack, this, std::placeholders::_1));
  RCLCPP_INFO(nh_->get_logger(), "FAR terrain input QoS: %s volatile depth=1",
    master_params_.terrain_snapshot_health_contract ? "reliable snapshot" : "best_effort sensor");

  //print ROS params load complete
  RCLCPP_INFO(nh_->get_logger(), "FAR Planner ROS Params Initiated");

  /*init path generation thred callback*/
  const float duration_time = 1.0f / master_params_.main_run_freq;
  main_event_     = nh_->create_wall_timer(std::chrono::milliseconds(int(duration_time * 1000)), std::bind(&FARMaster::MainLoopCallBack, this));
  planning_event_ = nh_->create_wall_timer(std::chrono::milliseconds(int(duration_time * 1000)), std::bind(&FARMaster::PlanningCallBack, this));

  //print callback init complete
  RCLCPP_INFO(nh_->get_logger(), "FAR Planner Callback Initiated");

  /* init Dynamic Planner Processing Objects */
  contour_detector_.Init(cdetect_params_);
  graph_manager_.Init(nh_, graph_params_);
  graph_planner_.Init(nh_, gp_params_);
  contour_graph_.Init(nh_, cg_params_);
  planner_viz_.Init(nh_);
  map_handler_.Init(map_params_);
  // Complete snapshots do not ray-trace scans; avoid allocating a large
  // unused 3-D scan grid when the known-map observation range is wide.
  if (!master_params_.terrain_snapshot_mode) scan_handler_.Init(scan_params_);
  graph_msger_.Init(nh_, msger_parmas_);

  //print processing objects init complete
  RCLCPP_INFO(nh_->get_logger(), "FAR Planner Processing Objects Initiated");

  /* init internal params */
  odom_node_ptr_      = NULL;
  is_cloud_init_      = false;
  is_odom_init_       = false;
  is_scan_init_       = false;
  is_planner_running_ = false;
  is_graph_init_      = false;
  has_pending_goal_   = false;
  no_path_retry_count_ = 0U;
  is_reset_env_       = false;
  is_stop_update_     = false;
  is_init_completed_  = false;

  // allocate memory to pointers
  new_vertices_ptr_     = PointCloudPtr(new pcl::PointCloud<PCLPoint>());
  temp_obs_ptr_         = PointCloudPtr(new pcl::PointCloud<PCLPoint>());
  temp_free_ptr_        = PointCloudPtr(new pcl::PointCloud<PCLPoint>());
  temp_cloud_ptr_       = PointCloudPtr(new pcl::PointCloud<PCLPoint>());
  scan_grid_ptr_        = PointCloudPtr(new pcl::PointCloud<PCLPoint>());
  local_terrain_ptr_    = PointCloudPtr(new pcl::PointCloud<PCLPoint>());
  terrain_height_ptr_   = PointCloudPtr(new pcl::PointCloud<PCLPoint>());
  viewpoint_around_ptr_ = PointCloudPtr(new pcl::PointCloud<PCLPoint>());
  kdtree_viewpoint_obs_cloud_ = PointKdTreePtr(new pcl::KdTreeFLANN<PCLPoint>());
  native_path_obstacles_ = PointCloudPtr(new pcl::PointCloud<PCLPoint>());
  native_path_obstacle_tree_ = PointKdTreePtr(new pcl::KdTreeFLANN<PCLPoint>());
  native_path_obstacle_tree_->setSortedResults(false);

  // set kdtree sorted value
  FARUtil::kdtree_new_cloud_->setSortedResults(false);
  FARUtil::kdtree_filter_cloud_->setSortedResults(false);
  kdtree_viewpoint_obs_cloud_->setSortedResults(false);

  // init global utility cloud
  FARUtil::stack_new_cloud_->clear();
  FARUtil::stack_dyobs_cloud_->clear();

  // clear temp vectors and memory
  this->ClearTempMemory();
  FARUtil::robot_pos = Point3D(0,0,0);
  FARUtil::free_odom_p = Point3D(0,0,0);

  robot_pos_   = Point3D(0,0,0);
  nav_heading_ = Point3D(0,0,0);
  goal_waypoint_stamped_.header.frame_id = master_params_.world_frame;

  // waiting for one second
  std::this_thread::sleep_for(std::chrono::seconds(1));

  printf("\033[2J"), printf("\033[0;0H"); // cleanup screen
  std::cout<<std::endl;
  if (master_params_.is_static_env) {
    std::cout<<"\033[1;33m **************** STATIC ENV PLANNING **************** \033[0m\n"<<std::endl;
  } else {
    std::cout<< "\033[1;33m **************** DYNAMIC ENV PLANNING **************** \033[0m\n" << std::endl;
  }
  std::cout<<"\n"<<std::endl;

  // init complete
  is_init_completed_ = true;
  RCLCPP_INFO(nh_->get_logger(), "FAR Planner Initiated Complete");
}

void FARMaster::ResetEnvironmentAndGraph() {
  this->ClearGlobalPath();
  this->ClearNativePathCache();
  has_pending_goal_ = false;
  no_path_retry_count_ = 0U;
  nav_node_ptr_ = NULL;
  nav_heading_ = Point3D(0,0,0);
  this->ResetInternalValues();
  is_cloud_init_ = false;
  native_path_obstacle_tree_ready_ = false;
  native_path_obstacle_snapshot_ready_ = false;
  native_path_obstacles_->clear();
  if (!FARUtil::IsDebug) { // Terminal Output
    printf("\033[A"), printf("\033[A"), printf("\033[2K");
    std::cout<< "\033[1;31m V-Graph Resetting...\033[0m\n" << std::endl;
  }
  graph_manager_.ResetCurrentGraph();
  map_handler_.ResetGripMapCloud();
  graph_planner_.ResetPlannerInternalValues();
  contour_graph_.ResetCurrentContour();
  /* Reset clouds */
  FARUtil::surround_obs_cloud_->clear();
  FARUtil::surround_free_cloud_->clear();
  FARUtil::stack_new_cloud_->clear();
  FARUtil::stack_dyobs_cloud_->clear();
  FARUtil::cur_new_cloud_->clear();
  FARUtil::cur_dyobs_cloud_->clear();
  /* Stop the robot if it is moving */
  goal_waypoint_stamped_.header.stamp = nh_->now();
  goal_waypoint_stamped_.point = FARUtil::Point3DToGeoMsgPoint(robot_pos_);
  goal_pub_->publish(goal_waypoint_stamped_);
  NodePtrStack empty_path;
  planner_viz_.VizPath(empty_path);
}

void FARMaster::MainLoopCallBack() {
  if (!is_init_completed_) {
    return;
  }
  if (is_reset_env_) {
      this->ResetEnvironmentAndGraph();
      is_reset_env_ = false;
      if (FARUtil::IsDebug) RCLCPP_WARN(nh_->get_logger(), "****************** Graph and Env Reset ******************");
      return;
  }

  if (!this->PreconditionCheck()) {
      return;
  }

  /* add main process after this line */
  graph_manager_.UpdateRobotPosition(robot_pos_);
  odom_node_ptr_ = graph_manager_.GetOdomNode();
  if (odom_node_ptr_ == NULL) {
    RCLCPP_WARN(nh_->get_logger(),"FAR: Waiting for Odometry...");
    return;
  }
  /* Extract Vertices and new nodes */
  FARUtil::Timer.start_time("Total V-Graph Update");
  contour_detector_.BuildTerrainImgAndExtractContour(odom_node_ptr_, FARUtil::surround_obs_cloud_, realworld_contour_);
  contour_graph_.UpdateContourGraph(odom_node_ptr_, realworld_contour_);
  if (is_graph_init_) {
    if (!FARUtil::IsDebug) printf("\033[2K");
    std::cout<<"    "<<"Local V-Graph Updated. Number of local vertices: "<<ContourGraph::contour_graph_.size()<<std::endl;
  }
  /* Adjust heights with terrain */
  map_handler_.AdjustCTNodeHeight(ContourGraph::contour_graph_);
  map_handler_.AdjustNodesHeight(nav_graph_);
  // Truncate for local range nodes
  graph_manager_.UpdateGlobalNearNodes();
  near_nav_graph_ = graph_manager_.GetExtendLocalNode();
  // Match near nav nodes with contour
  contour_graph_.MatchContourWithNavGraph(nav_graph_, near_nav_graph_, new_ctnodes_);
  if (master_params_.is_visual_opencv) {
    FARUtil::ConvertCTNodeStackToPCL(new_ctnodes_, new_vertices_ptr_);
    cv::Mat cloud_img = contour_detector_.GetCloudImgMat();
    contour_detector_.ShowCornerImage(cloud_img, new_vertices_ptr_);
  }
  /* update planner graph */
  new_nodes_.clear();
  if (!is_stop_update_ && graph_manager_.ExtractGraphNodes(new_ctnodes_)) {
    new_nodes_ = graph_manager_.GetNewNodes();
  }
  if (is_graph_init_) {
    if (!FARUtil::IsDebug) printf("\033[2K");
    std::cout<<"    "<< "Number of new vertices adding to global V-Graph: "<< new_nodes_.size()<<std::endl;
  }
  /* Graph Updating */
  graph_manager_.UpdateNavGraph(new_nodes_, is_stop_update_, clear_nodes_);

  runtimer_.data = FARUtil::Timer.end_time("Total V-Graph Update", is_graph_init_) / 1000.f; // Unit: second
  // runtimer_.data = FARUtil::Timer.end_time("Total V-Graph Update", is_graph_init_); // Unit: ms
  runtime_pub_->publish(runtimer_);

  /* Update v-graph in other modules */
  nav_graph_ = graph_manager_.GetNavGraph();
  if (is_graph_init_) {
    if (!FARUtil::IsDebug) printf("\033[2K");
    std::cout<<"    "<<"Global V-Graph Updated. Number of global vertices: "<<nav_graph_.size()<<std::endl;
  }
  contour_graph_.ExtractGlobalContours();      // Global Polygon Update
  graph_planner_.UpdaetVGraph(nav_graph_);     // Graph Planner Update
  graph_msger_.UpdateGlobalGraph(nav_graph_);  // Graph Messager Update

  /* Publish local boundary to lower level local planner */
  this->LocalBoundaryHandler(ContourGraph::local_boundary_);

  /* Viz Navigation Graph */
  const NavNodePtr last_internav_ptr = graph_manager_.GetLastInterNavNode();
  if (last_internav_ptr != NULL) {
    planner_viz_.VizPoint3D(last_internav_ptr->position, "last_nav_node", VizColor::MAGNA, 1.0);
  }
  planner_viz_.VizNodes(clear_nodes_, "clear_nodes", VizColor::ORANGE);
  planner_viz_.VizNodes(graph_manager_.GetOutContourNodes(), "out_contour", VizColor::YELLOW);
  planner_viz_.VizPoint3D(FARUtil::free_odom_p, "free_odom_position", VizColor::ORANGE, 1.0);
  planner_viz_.VizGraph(nav_graph_);
  planner_viz_.VizContourGraph(ContourGraph::contour_graph_);
  planner_viz_.VizGlobalPolygons(ContourGraph::global_contour_, ContourGraph::unmatched_contour_);

  // publish nodes visualization
  planner_viz_.PubNodesVisualization();

  if (is_graph_init_) { 
    if (FARUtil::IsDebug) {
      std::cout<<" ========================================================== "<<std::endl;
    } else { // cleanup outputs in terminal
      for (int i = 0; i < 6; i++) {
        printf("\033[A");
      }
    }
  }

  if (!is_graph_init_ && !nav_graph_.empty()) {
    is_graph_init_ = true;
    printf("\033[A"), printf("\033[A"), printf("\033[2K");
    std::cout<< "\033[1;32m V-Graph Initialized \033[0m\n" << std::endl;
    if (has_pending_goal_) {
      const auto pending = std::make_shared<geometry_msgs::msg::PointStamped>(pending_goal_);
      has_pending_goal_ = false;
      this->WaypointCallBack(pending);
    }
  }

}

void FARMaster::ClearGlobalPath() {
  if (!global_path_pub_) return;
  nav_msgs::msg::Path message;
  message.header.frame_id = master_params_.world_frame;
  message.header.stamp = nh_->now();
  global_path_pub_->publish(message);
}

void FARMaster::ClearNativePathCache() {
  native_verified_vertices_.clear();
  native_verified_first_leg_origin_ = Point3D(0, 0, 0);
  native_verified_graph_.clear();
  native_verified_goal_.reset();
  native_verified_goal_stamp_ns_ = 0;
  native_path_retained_corner_ = false;
}

void FARMaster::UpdateNativePathObstacles(const sensor_msgs::msg::PointCloud2::SharedPtr& snapshot) {
  if (master_params_.native_path_clearance <= 0.0) return;
  native_path_obstacle_tree_ready_ = false;
  native_path_obstacle_snapshot_ready_ = false;
  native_path_obstacles_->clear();
  const auto append = [&](float x, float y, float) {
    PCLPoint projected;
    projected.x = x;
    projected.y = y;
    projected.z = projected.intensity = 0.0f;
    native_path_obstacles_->push_back(projected);
  };
  if (master_params_.terrain_snapshot_health_contract) {
    // TerrainCallBack already checked the complete map-frame xyzi envelope.
    // Keep the existing layer/range and class rules, but do not use centroids
    // from ProcessCloud/map grids for an exact physical clearance decision.
    if (!snapshot || !far_planner::VisitSnapshotObstacles(
        snapshot->data.data(), snapshot->data.size(), robot_pos_.x, robot_pos_.y, robot_pos_.z,
        static_cast<float>(master_params_.terrain_range), FARUtil::kTolerZ, FARUtil::kFreeZ,
        append)) {
      native_path_obstacles_->clear();
      return;
    }
    // A valid snapshot with zero classified obstacles is clear. Missing or
    // invalid snapshots are distinct and NativeSegmentHasClearance fails shut.
    native_path_obstacle_snapshot_ready_ = true;
  } else {
    native_path_obstacles_->reserve(FARUtil::surround_obs_cloud_->size());
    for (const auto& point : FARUtil::surround_obs_cloud_->points) {
      if (!std::isfinite(point.x) || !std::isfinite(point.y)) continue;
      append(point.x, point.y, point.z);
    }
  }
  if (!native_path_obstacles_->empty()) {
    native_path_obstacle_tree_->setInputCloud(native_path_obstacles_);
    native_path_obstacle_tree_ready_ = true;
  }
}

bool FARMaster::NativeSegmentHasClearance(const Point3D& from, const Point3D& to,
                                        double& minimum_clearance, std::string* failure) {
  if (failure) failure->clear();
  double clearance = native_clearance_override_ > 0.0 ?
    native_clearance_override_ : master_params_.native_path_clearance;
  const bool first_leg = (from-robot_pos_).norm_flat() < 1.0e-3f;
  if (first_leg && master_params_.native_path_first_leg_clearance > 0.0)
    clearance = std::min(clearance, master_params_.native_path_first_leg_clearance);
  // Keep the KD-tree query at the nominal band. Escape is evaluated per
  // obstacle below; one close return cannot relax clearance to other points.
  const bool per_obstacle_escape = first_leg && master_params_.native_path_escape;
  if (master_params_.terrain_snapshot_health_contract &&
      !native_path_obstacle_snapshot_ready_) {
    if (failure) *failure = "SNAPSHOT_UNAVAILABLE";
    return false;
  }
  if (clearance <= 0.0 || !native_path_obstacle_tree_ready_) return true;
  const double dx = static_cast<double>(to.x)-from.x;
  const double dy = static_cast<double>(to.y)-from.y;
  const double length = std::hypot(dx, dy);
  if (!std::isfinite(length) || length > 15000.0) {
    if (failure) *failure = "NONFINITE_OR_UNBOUNDED_SEGMENT";
    return false;
  }
  // Each capsule is contained in a midpoint-centered search circle. Split
  // long segments only to bound KD-tree queries; collision distances below
  // are exact continuous point-to-segment distances, not vertex samples.
  const int pieces = std::max(1, static_cast<int>(std::ceil(length)));
  std::vector<int> indices;
  std::vector<float> distances;
  for (int piece = 0; piece < pieces; ++piece) {
    const double t0 = static_cast<double>(piece)/pieces;
    const double t1 = static_cast<double>(piece+1)/pieces;
    const double ax = from.x+t0*dx, ay = from.y+t0*dy;
    const double bx = from.x+t1*dx, by = from.y+t1*dy;
    PCLPoint middle;
    middle.x = static_cast<float>((ax+bx)*0.5);
    middle.y = static_cast<float>((ay+by)*0.5);
    middle.z = middle.intensity = 0.0f;
    indices.clear();
    distances.clear();
    const double radius = length/(2.0*pieces)+clearance+1.0e-4;
    native_path_obstacle_tree_->radiusSearch(middle, radius, indices, distances);
    const double sx = bx-ax, sy = by-ay, squared_length = sx*sx+sy*sy;
    for (const auto index : indices) {
      const auto& obstacle = native_path_obstacles_->points[index];
      const double projection = squared_length > 1.0e-12 ?
        std::max(0.0, std::min(1.0, ((obstacle.x-ax)*sx+(obstacle.y-ay)*sy)/squared_length)) : 0.0;
      const double distance = std::hypot(obstacle.x-ax-projection*sx,
                                        obstacle.y-ay-projection*sy);
      minimum_clearance = std::min(minimum_clearance, distance);
      const double initial_distance = std::hypot(obstacle.x-from.x, obstacle.y-from.y);
      const double required = far_planner::ObstacleRequiredClearance(
        clearance, initial_distance, first_leg, per_obstacle_escape);
      if (distance+1.0e-6 < required) {
        if (failure) {
          *failure = "CLEARANCE measured=" + std::to_string(distance) +
            " required=" + std::to_string(required) +
            " nominal=" + std::to_string(clearance) +
            " initial=" + std::to_string(initial_distance) + " obstacle=" +
            std::to_string(obstacle.x) + "," + std::to_string(obstacle.y) +
            " from=" + std::to_string(from.x) + "," + std::to_string(from.y) +
            " to=" + std::to_string(to.x) + "," + std::to_string(to.y) +
            " source=" + (master_params_.terrain_snapshot_health_contract ?
              std::string("complete_snapshot") : std::string("surround_obstacles"));
        }
        return false;
      }
    }
  }
  return true;
}

bool FARMaster::FindClearanceGraphRoute(NodePtrStack& graph_path, PointStack& vertices,
                                      const NavNodePtr& goal_ptr) {
  // Search the EXISTING FAR visibility graph, with outward contour offsets as
  // alternative states. Post-rejecting the same shortest graph path forever
  // cannot find a longer, executable branch. Every transition below must be an
  // original FAR edge AND pass current polygon + continuous clearance checks.
  const auto started = std::chrono::steady_clock::now();
  native_graph_edge_checks_ = 0;
  native_graph_rejection_ = "SEARCH_EXHAUSTED";
  native_graph_initial_turn_cost_ = 0.;
  struct State { NavNodePtr node; Point3D point; double cost; int parent; };
  std::vector<State> states;
  std::unordered_map<std::size_t, std::vector<int>> candidates;
  const double infinity = std::numeric_limits<double>::infinity();
  const auto add_candidates = [&](const NavNodePtr& node) -> const std::vector<int>& {
    auto inserted = candidates.emplace(node->id, std::vector<int>{});
    if (!inserted.second) return inserted.first->second;
    auto& indices = inserted.first->second;
    const bool movable = node != goal_ptr && !node->is_odom && !node->is_navpoint &&
      node->free_direct == NodeFreeDirect::CONVEX;
    const double base = FARUtil::kProjectDist;
    const double limit = std::max(base, master_params_.native_path_projection_max);
    const int count = movable ? static_cast<int>(std::ceil((limit-base)/0.05))+1 : 1;
    for (int i = 0; i < count; ++i) {
      const auto point = node->is_odom ? robot_pos_ : movable ?
        ContourGraph::ProjectRouteVertex(node, std::min(limit, base+0.05*i)) : node->position;
      if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) continue;
      if (!indices.empty() && (point-states[indices.back()].point).norm_flat() < 1.0e-4f) continue;
      double clearance = infinity;
      if (!this->NativeSegmentHasClearance(point, point, clearance)) continue;
      indices.push_back(static_cast<int>(states.size()));
      states.push_back({node, point, infinity, -1});
    }
    return indices;
  };
  const auto start_candidates = add_candidates(odom_node_ptr_);
  const auto finish_candidates = add_candidates(goal_ptr);
  if (start_candidates.empty() || finish_candidates.empty()) {
    native_graph_rejection_ = start_candidates.empty() ? "START_HAS_NO_CLEAR_CANDIDATE" :
                                                       "GOAL_HAS_NO_CLEAR_CANDIDATE";
    return false;
  }
  using QueueEntry = std::pair<double, int>;
  std::priority_queue<QueueEntry, std::vector<QueueEntry>, std::greater<QueueEntry>> queue;
  const int start = start_candidates.front(), finish = finish_candidates.front();
  states[start].cost = 0.0;
  queue.emplace((states[start].point-goal_ptr->position).norm_flat(), start);
  std::unordered_map<std::uint64_t, bool> checked_edges;
  std::unordered_set<int> closed;
  bool reached = false;
  while (!queue.empty()) {
    native_graph_search_ms_ = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now()-started).count();
    if (native_graph_search_ms_ > 35.0 || native_graph_edge_checks_ >= 10000U || states.size() > 20000U) {
      native_graph_rejection_ = "SEARCH_BUDGET_EXHAUSTED";
      break;
    }
    const int current = queue.top().second;
    queue.pop();
    if (!closed.insert(current).second) continue;
    if (current == finish) { reached = true; break; }
    // Creating neighbour states may reallocate states; retain copies here.
    const auto from_node = states[current].node;
    const auto from = states[current].point;
    const double g = states[current].cost;
    for (const auto& neighbour : from_node->connect_nodes) {
      if (!neighbour || neighbour->is_odom ||
          (neighbour != goal_ptr && neighbour->free_direct == NodeFreeDirect::CONCAVE)) continue;
      if (from_node->is_boundary && neighbour->is_boundary &&
          from_node->invalid_boundary.count(neighbour->id)) continue;
      bool repeated_node = false;
      for (int ancestor = current; ancestor >= 0; ancestor = states[ancestor].parent) {
        if (states[ancestor].node->id == neighbour->id) { repeated_node = true; break; }
      }
      if (repeated_node) continue;
      const auto next_candidates = add_candidates(neighbour);
      for (const int next : next_candidates) {
        if (closed.count(next)) continue;
        const auto to = states[next].point;
        const double distance = (to-from).norm_flat();
        // Heading is fixed for this search and is charged only when leaving
        // its start state. Euclidean remaining distance stays admissible.
        const double turn_cost = current == start ? far_planner::InitialHeadingCost(
          to.x-from.x, to.y-from.y, robot_heading_.x, robot_heading_.y,
          master_params_.native_path_initial_turn_cost,
          master_params_.native_path_initial_turn_cost_cap) : 0.;
        const double candidate_cost = g+distance+turn_cost;
        if (candidate_cost >= states[next].cost) continue;
        // A projected short edge may not reverse its original graph order.
        const auto original = neighbour->position-from_node->position;
        const auto projected = to-from;
        if (!from_node->is_odom && neighbour != goal_ptr &&
            original.x*projected.x+original.y*projected.y <= 0.0f) continue;
        const std::uint64_t key = (static_cast<std::uint64_t>(std::min(current,next)) << 32U) |
                                  static_cast<std::uint32_t>(std::max(current,next));
        auto cached = checked_edges.find(key);
        if (cached == checked_edges.end()) {
          // Check inside a high-degree vertex as well as between queue pops;
          // one vertex must not consume an entire control heartbeat budget.
          if (native_graph_edge_checks_ >= 10000U) {
            native_graph_rejection_ = "EDGE_BUDGET_EXHAUSTED";
            return false;
          }
          if (native_graph_edge_checks_ % 32U == 0U) {
            native_graph_search_ms_ = std::chrono::duration<double, std::milli>(
              std::chrono::steady_clock::now()-started).count();
            if (native_graph_search_ms_ > 35.0) {
              native_graph_rejection_ = "TIME_BUDGET_EXHAUSTED";
              return false;
            }
          }
          ++native_graph_edge_checks_;
          double clearance = infinity;
          const bool clear = this->NativeSegmentHasClearance(from, to, clearance) &&
            ContourGraph::IsPoint3DConnectFreePolygon(from, to);
          cached = checked_edges.emplace(key, clear).first;
        }
        if (!cached->second) continue;
        states[next].cost = candidate_cost;
        states[next].parent = current;
        queue.emplace(candidate_cost+(to-goal_ptr->position).norm_flat(), next);
      }
    }
  }
  native_graph_search_ms_ = std::chrono::duration<double, std::milli>(
    std::chrono::steady_clock::now()-started).count();
  if (!reached) return false;
  PointStack result_vertices;
  NodePtrStack result_graph;
  std::unordered_set<std::size_t> route_ids;
  for (int at = finish; at >= 0; at = states[at].parent) {
    // Multiple offsets of one vertex must not make a looping graph route.
    if (!route_ids.insert(states[at].node->id).second) {
      native_graph_rejection_ = "REPEATED_GRAPH_NODE";
      return false;
    }
    result_vertices.push_back(states[at].point);
    result_graph.push_back(states[at].node);
  }
  std::reverse(result_vertices.begin(), result_vertices.end());
  std::reverse(result_graph.begin(), result_graph.end());
  vertices.swap(result_vertices);
  graph_path.swap(result_graph);
  native_path_minimum_clearance_ = infinity;
  for (std::size_t i = 1; i < vertices.size(); ++i) {
    std::string failure;
    if (!this->NativeSegmentHasClearance(vertices[i-1], vertices[i], native_path_minimum_clearance_, &failure)) {
      native_graph_rejection_ = "FINAL_CHECK segment=" + std::to_string(i-1U) + " " + failure;
      return false;
    }
  }
  if (vertices.size() > 1U) {
    native_graph_initial_turn_cost_ = far_planner::InitialHeadingCost(
      vertices[1].x-vertices[0].x, vertices[1].y-vertices[0].y,
      robot_heading_.x, robot_heading_.y, master_params_.native_path_initial_turn_cost,
      master_params_.native_path_initial_turn_cost_cap);
  }
  native_graph_rejection_.clear();
  return true;
}

void FARMaster::ReportNativeRouteDecision(bool accepted) {
  // Class changes log immediately; coordinates/distances changing within the
  // same class are refreshed at most every five seconds. This prevents moving
  // contours from producing a log line every planning tick.
  const auto category = far_planner::NativeDecisionCategory;
  const std::string key = std::string(accepted ? "ACCEPTED" : "REJECTED") +
    " goal_stamp_ns=" + std::to_string(active_goal_stamp_ns_) +
    " retained=" + std::to_string(native_path_retained_corner_) +
    " repaired=" + std::to_string(native_path_graph_repaired_) +
    " retention=" + category(native_path_retention_rejection_) +
    " candidate=" + category(native_path_candidate_rejection_) +
    " rejection=" + category(accepted ? std::string() : native_path_rejection_) +
    " repair=" + category(native_graph_rejection_);
  const double now = SteadySeconds();
  const bool noteworthy = !accepted || !native_path_retention_rejection_.empty() ||
                         !native_path_candidate_rejection_.empty();
  if (!native_decision_log_limiter_.shouldLog(key, noteworthy, now)) return;
  const std::string detail = "Native route decision " + key +
    " retention_detail={" + native_path_retention_rejection_ + "}" +
    " candidate_detail={" + native_path_candidate_rejection_ + "}" +
    " rejection_detail={" + (accepted ? std::string() : native_path_rejection_) + "}" +
    " repair_detail={" + native_graph_rejection_ + "}" +
    " repair_ms=" + std::to_string(native_graph_search_ms_) +
    " edge_checks=" + std::to_string(native_graph_edge_checks_) +
    " first_turn_cost_m=" + std::to_string(native_graph_initial_turn_cost_);
  if (noteworthy) RCLCPP_WARN(nh_->get_logger(), "%s", detail.c_str());
  else RCLCPP_INFO(nh_->get_logger(), "%s", detail.c_str());
}

bool FARMaster::PublishGlobalPath(NodePtrStack& global_path, const NavNodePtr& goal_ptr) {
  native_path_rejection_ = "INVALID_GRAPH_PATH";
  native_path_retention_rejection_.clear();
  native_path_candidate_rejection_.clear();
  native_graph_rejection_.clear();
  native_graph_initial_turn_cost_ = 0.;
  native_path_retained_corner_ = false;
  native_path_consumed_corners_ = 0;
  native_path_graph_repaired_ = false;
  native_graph_edge_checks_ = 0;
  native_graph_search_ms_ = 0.0;
  native_path_minimum_clearance_ = std::numeric_limits<double>::infinity();
  // ReconstructPath() returns odom -> ... -> goal; reject partial, reversed,
  // stale-goal or non-finite results rather than turning them into commands.
  const auto finite = [](const Point3D& p) {
    return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z);
  };
  if (global_path.size() < 2U || !goal_ptr || !global_path.front() ||
      !global_path.front()->is_odom || global_path.back() != goal_ptr || !finite(robot_pos_)) {
    this->ClearGlobalPath();
    return false;
  }
  for (std::size_t node_index = 0U; node_index < global_path.size(); ++node_index) {
    const auto& node = global_path[node_index];
    if (!node || !finite(node->position)) {
      native_path_rejection_ = "INVALID_GRAPH_NODE node_index=" + std::to_string(node_index);
      this->ClearGlobalPath();
      return false;
    }
  }
  PointStack vertices;
  vertices.reserve(global_path.size());
  // Raster contours move by fractions of a voxel as odometry changes. A
  // single 10 cm projection can therefore alternate between a valid route
  // and a permanently rejected 24 cm route. Refine only the existing FAR
  // topology, using bounded outward projections and validating EVERY edge.
  // Never shrink a corner's offset just because the moving odom approaches
  // it; only adjacent intermediate graph edges bound the corner displacement.
  const double base_projection = FARUtil::kProjectDist;
  const double maximum_projection = master_params_.native_path_project_contours ?
    std::max(base_projection, master_params_.native_path_projection_max) : base_projection;
  const double projection_step = std::max(0.01, base_projection * 0.5);
  const int attempts = static_cast<int>(std::ceil((maximum_projection-base_projection)/projection_step)) + 1;
  const auto intersects = [](const Point3D& a, const Point3D& b,
                             const Point3D& c, const Point3D& d) {
    const auto cross = [](const Point3D& p, const Point3D& q, const Point3D& r) {
      return static_cast<double>(q.x-p.x)*(r.y-p.y) -
             static_cast<double>(q.y-p.y)*(r.x-p.x);
    };
    const double eps = 1.0e-7;
    if (std::max(a.x,b.x)+eps < std::min(c.x,d.x) ||
        std::max(c.x,d.x)+eps < std::min(a.x,b.x) ||
        std::max(a.y,b.y)+eps < std::min(c.y,d.y) ||
        std::max(c.y,d.y)+eps < std::min(a.y,b.y)) return false;
    return cross(a,b,c)*cross(a,b,d) <= eps && cross(c,d,a)*cross(c,d,b) <= eps;
  };
  bool candidate_valid = false;
  if (master_params_.terrain_snapshot_health_contract &&
      master_params_.terrain_snapshot_mode && master_params_.native_path_project_contours &&
      master_params_.native_path_clearance > 0.0 && this->SnapshotInputFresh() &&
      native_verified_goal_ == goal_ptr &&
      native_verified_goal_stamp_ns_ == active_goal_stamp_ns_ &&
      !native_verified_vertices_.empty() &&
      (native_verified_vertices_.back()-goal_ptr->position).norm_flat() < 1.0e-3f) {
    // Stable geometry has priority over a newly shorter/shifted contour route.
    // Every edge, including the new body connector, is checked against this
    // fresh complete snapshot. A new obstacle revokes retention immediately.
    std::string retention_edge_failure;
    const auto current_edge_safe = [&](const Point3D& from, const Point3D& to) {
      double clearance = std::numeric_limits<double>::infinity();
      std::size_t target_corner = 0U;
      for (std::size_t i = 1U; i < native_verified_vertices_.size(); ++i)
        if ((native_verified_vertices_[i]-to).norm_flat() < 1.e-4f) { target_corner = i; break; }
      const std::string segment = " segment=" + std::to_string(target_corner > 0U ? target_corner-1U : 0U) +
        " from=" + std::to_string(from.x) + "," + std::to_string(from.y) +
        " to=" + std::to_string(to.x) + "," + std::to_string(to.y);
      const bool polygon_clear = ContourGraph::IsPoint3DConnectFreePolygon(from, to);
      std::string clearance_failure;
      const bool clearance_ok = this->NativeSegmentHasClearance(from, to, clearance, &clearance_failure);
      retention_edge_failure.clear();
      if (!polygon_clear || !clearance_ok) {
        retention_edge_failure = (polygon_clear ? std::string("RETENTION_CLEARANCE") :
          std::string("RETENTION_POLYGON_COLLISION")) + segment +
          " observed_clearance=" + std::to_string(clearance) + " " + clearance_failure;
      }
      return polygon_clear && clearance_ok;
    };
    // Hysteresis: a NEW route needs native_path_clearance, the route already
    // being followed is kept down to clearance - retain_margin. Otherwise an
    // obstacle hovering at the threshold drops the route every few frames and
    // the clearance repair picks a different side each time.
    if (master_params_.native_path_retain_margin > 0.0)
      native_clearance_override_ = master_params_.native_path_clearance -
                                   master_params_.native_path_retain_margin;
    candidate_valid = far_planner::RevalidateRemainingRoute(
      native_verified_vertices_, robot_pos_, goal_ptr->position, current_edge_safe,
      vertices, native_path_consumed_corners_, &native_verified_first_leg_origin_);
    native_clearance_override_ = -1.0;
    native_path_retained_corner_ = candidate_valid;
    if (!candidate_valid) {
      native_path_retention_rejection_ = retention_edge_failure.empty() ?
        "RETENTION_GEOMETRY_INVALID" : retention_edge_failure;
      native_path_consumed_corners_ = 0U;
      // Do not retry rejected geometry later merely because a different
      // contour topology happens to become unavailable.
      this->ClearNativePathCache();
    }
  }
  for (int attempt = 0; attempt < attempts && !candidate_valid; ++attempt) {
    const float requested_projection = static_cast<float>(std::min(
      maximum_projection, base_projection+attempt*projection_step));
    vertices.clear();
    vertices.push_back(robot_pos_);
    native_path_minimum_clearance_ = std::numeric_limits<double>::infinity();
    candidate_valid = true;
    for (std::size_t i = 1U; i < global_path.size(); ++i) {
      Point3D point = global_path[i]->position;
      if (master_params_.native_path_project_contours && i+1U < global_path.size()) {
        float projection = requested_projection;
        // Both ends of a short intermediate edge may move; keep their
        // displacements below half its length so they cannot swap order.
        if (i > 1U) projection = std::min(projection,
          (global_path[i]->position-global_path[i-1U]->position).norm_flat()*0.4f);
        if (i+2U < global_path.size()) projection = std::min(projection,
          (global_path[i+1U]->position-global_path[i]->position).norm_flat()*0.4f);
        point = ContourGraph::ProjectRouteVertex(global_path[i], projection);
      }
      if (!finite(point)) {
        native_path_rejection_ = "NATIVE_PATH_NONFINITE_VERTEX segment=" + std::to_string(i-1U);
        candidate_valid = false;
        break;
      }
      if (master_params_.native_path_project_contours && i > 1U && i+1U < global_path.size()) {
        const auto original_edge = global_path[i]->position-global_path[i-1U]->position;
        const auto refined_edge = point-vertices.back();
        if (original_edge.x*refined_edge.x + original_edge.y*refined_edge.y <= 0.0f) {
          native_path_rejection_ = "NATIVE_PATH_REVERSED_SHORT_EDGE segment=" + std::to_string(i-1U);
          candidate_valid = false;
          break;
        }
      }
      const bool polygon_clear = master_params_.native_path_project_contours ?
        ContourGraph::IsPoint3DConnectFreePolygon(vertices.back(), point) :
        ContourGraph::IsNavNodesConnectFreePolygon(global_path[i-1U], global_path[i]);
      if (!polygon_clear) {
        double observed = std::numeric_limits<double>::infinity();
        std::string failure;
        this->NativeSegmentHasClearance(vertices.back(), point, observed, &failure);
        native_path_rejection_ = "NATIVE_PATH_POLYGON_COLLISION segment=" + std::to_string(i-1U) +
          " from=" + std::to_string(vertices.back().x) + "," + std::to_string(vertices.back().y) +
          " to=" + std::to_string(point.x) + "," + std::to_string(point.y) +
          " projection=" + std::to_string(requested_projection) +
          " observed_clearance=" + std::to_string(observed) + " " + failure;
        candidate_valid = false;
        break;
      }
      std::string clearance_failure;
      if (!this->NativeSegmentHasClearance(vertices.back(), point, native_path_minimum_clearance_, &clearance_failure)) {
        native_path_rejection_ = "NATIVE_PATH_CLEARANCE segment=" + std::to_string(i-1U) +
          " projection=" + std::to_string(requested_projection) + " " + clearance_failure;
        candidate_valid = false;
        break;
      }
      // No projected edge may cross a previous non-adjacent edge, even if
      // both happen to lie in free space. Preserve a simple ordered route.
      for (std::size_t j = 1U; j+1U < vertices.size(); ++j) {
        if (intersects(vertices[j-1U], vertices[j], vertices.back(), point)) {
          native_path_rejection_ = "NATIVE_PATH_SELF_INTERSECTION segment=" + std::to_string(i-1U) +
            " other_segment=" + std::to_string(j-1U);
          candidate_valid = false;
          break;
        }
      }
      if (!candidate_valid) break;
      vertices.push_back(point);
    }
  }
  // FAR can prematurely drop the first corner through its trajectory/tight-
  // area graph connections. Only repair that exact topology transition: the
  // newly selected nodes must be an ordered suffix of the SAME goal's last
  // verified FAR route. Retain its necessary corner(s), reconnect the current
  // body, and revalidate the ENTIRE remaining route against CURRENT data.
  // This is neither blind path hold nor another planner/nearest-point shortcut.
  if (!candidate_valid && !master_params_.terrain_snapshot_health_contract &&
      master_params_.terrain_snapshot_mode &&
      master_params_.native_path_project_contours && native_verified_goal_ == goal_ptr &&
      native_verified_goal_stamp_ns_ == active_goal_stamp_ns_ &&
      native_verified_vertices_.size() == native_verified_graph_.size() &&
      native_verified_graph_.size() > global_path.size() &&
      (native_verified_vertices_.back()-goal_ptr->position).norm_flat() < 1.0e-3f) {
    const std::size_t skipped = native_verified_graph_.size()-global_path.size();
    bool same_suffix = true;
    for (std::size_t i = 1U; i < global_path.size(); ++i) {
      if (global_path[i] != native_verified_graph_[i+skipped]) same_suffix = false;
    }
    if (same_suffix) {
      vertices = native_verified_vertices_;
      NodePtrStack retained_graph = native_verified_graph_;
      vertices.front() = robot_pos_;
      // The same clicked XY can acquire a refined terrain height while FAR
      // updates its graph. Refresh that height instead of invalidating the
      // verified XY corner sequence solely because the floor estimate moved.
      vertices.back() = goal_ptr->position;
      // A once-necessary corner can become obsolete after moving past it.
      // Keeping that prefix forever creates a hairpin back through the body:
      // an arc-length lookahead may then land at the current position. Consume
      // a prefix corner only when the CURRENT body-to-next-corner connection
      // passes both current polygon and continuous footprint checks. The
      // remaining route is validated in full below; no old clearance is reused.
      while (vertices.size() > 2U) {
        double clearance = std::numeric_limits<double>::infinity();
        if (!ContourGraph::IsPoint3DConnectFreePolygon(vertices.front(), vertices[2]) ||
            !this->NativeSegmentHasClearance(vertices.front(), vertices[2], clearance)) break;
        bool simple = true;
        for (std::size_t j = 3U; j+1U < vertices.size(); ++j) {
          if (intersects(vertices.front(), vertices[2], vertices[j], vertices[j+1U])) {
            simple = false;
            break;
          }
        }
        if (!simple) break;
        vertices.erase(vertices.begin()+1);
        retained_graph.erase(retained_graph.begin()+1);
        ++native_path_consumed_corners_;
      }
      native_path_minimum_clearance_ = std::numeric_limits<double>::infinity();
      candidate_valid = true;
      for (std::size_t i = 1U; i < vertices.size() && candidate_valid; ++i) {
        candidate_valid = finite(vertices[i]) &&
          ContourGraph::IsPoint3DConnectFreePolygon(vertices[i-1U], vertices[i]) &&
          this->NativeSegmentHasClearance(vertices[i-1U], vertices[i], native_path_minimum_clearance_);
        for (std::size_t j = 1U; j+1U < i && candidate_valid; ++j) {
          if (intersects(vertices[j-1U], vertices[j], vertices[i-1U], vertices[i])) candidate_valid = false;
        }
      }
      native_path_retained_corner_ = candidate_valid;
      if (candidate_valid) {
        global_path = std::move(retained_graph);
        if (global_path.size() > 1U) nav_node_ptr_ = global_path[1];
      }
    }
  }
  if (!candidate_valid) native_path_candidate_rejection_ = native_path_rejection_;
  if (!candidate_valid && master_params_.terrain_snapshot_mode &&
      master_params_.native_path_project_contours && master_params_.native_path_clearance > 0.0) {
    candidate_valid = this->FindClearanceGraphRoute(global_path, vertices, goal_ptr);
    if (candidate_valid) {
      for (std::size_t i = 1; i < vertices.size() && candidate_valid; ++i) {
        for (std::size_t j = 1; j+1 < i; ++j) {
          if (intersects(vertices[j-1], vertices[j], vertices[i-1], vertices[i])) {
            candidate_valid = false;
            native_graph_rejection_ = "FINAL_SELF_INTERSECTION segment=" + std::to_string(i-1U);
          }
        }
      }
      native_path_graph_repaired_ = candidate_valid;
      if (candidate_valid && global_path.size() > 1U) nav_node_ptr_ = global_path[1];
    }
  }
  if (!candidate_valid) {
    if (FARUtil::IsDebug && no_path_retry_count_ % 25U == 0U) {
      std::ostringstream detail;
      detail << "Native rejected route: " << native_path_rejection_ << " nodes=";
      for (const auto& node : global_path) {
        detail << " [" << node->id << ":" << node->position.x << "," << node->position.y
               << " type=" << static_cast<int>(node->free_direct)
               << " odom=" << node->is_odom << " nav=" << node->is_navpoint << " goal=" << node->is_goal;
        if (node->is_contour_match && node->ctnode) detail << " ct=" << node->ctnode->position.x << "," << node->ctnode->position.y;
        detail << "]";
      }
      detail << " local_contours=";
      for (const auto& node : ContourGraph::contour_graph_) {
        detail << " (" << node->position.x << "," << node->position.y << ")";
      }
      detail << " free_odom=" << FARUtil::free_odom_p.x << "," << FARUtil::free_odom_p.y;
      RCLCPP_WARN(nh_->get_logger(), "%s", detail.str().c_str());
    }
    this->ClearGlobalPath();
    return false;
  }
  nav_msgs::msg::Path message;
  message.header.frame_id = master_params_.world_frame;
  message.header.stamp = nh_->now();
  geometry_msgs::msg::PoseStamped pose;
  pose.header = message.header;
  pose.pose.position = FARUtil::Point3DToGeoMsgPoint(robot_pos_);
  pose.pose.orientation.w = 1.0;
  message.poses.push_back(pose);
  // Preserve FAR's selected graph topology. Optional convex-vertex projection
  // above uses FAR's own checked outward direction, never waypoint extension.
  for (std::size_t i = 1U; i < vertices.size(); ++i) {
    const auto from = message.poses.back().pose.position;
    const auto to = FARUtil::Point3DToGeoMsgPoint(vertices[i]);
    const double dx = to.x - from.x, dy = to.y - from.y, dz = to.z - from.z;
    const double distance = std::sqrt(dx*dx + dy*dy + dz*dz);
    if (distance < 1.0e-6) continue;
    const double count = std::ceil(distance / 0.15);
    // A malformed graph must not allocate an unbounded control message.
    if (!std::isfinite(count) || count + message.poses.size() > 100000.0) {
      this->ClearGlobalPath();
      return false;
    }
    const std::size_t steps = static_cast<std::size_t>(count);
    const double yaw = std::atan2(dy, dx);
    pose.pose.orientation.z = std::sin(yaw / 2.0);
    pose.pose.orientation.w = std::cos(yaw / 2.0);
    message.poses.back().pose.orientation = pose.pose.orientation;
    for (std::size_t step = 1U; step <= steps; ++step) {
      const double t = static_cast<double>(step) / steps;
      pose.pose.position.x = from.x + t*dx;
      pose.pose.position.y = from.y + t*dy;
      pose.pose.position.z = from.z + t*dz;
      message.poses.push_back(pose);
    }
  }
  if (message.poses.size() < 2U) {
    this->ClearGlobalPath();
    return false;
  }
  global_path_pub_->publish(message);
  if (!native_path_retained_corner_) {
    native_verified_first_leg_origin_ = vertices.front();
  } else if (native_path_consumed_corners_ > 0U) {
    native_verified_first_leg_origin_ = native_verified_vertices_[native_path_consumed_corners_];
  }
  native_verified_vertices_ = vertices;
  // Unified retention is geometric, not an assertion that old/deleted graph
  // nodes are current edges. Keep the fresh graph's nav_node_ptr_ untouched.
  if (master_params_.terrain_snapshot_health_contract) native_verified_graph_.clear();
  else native_verified_graph_ = global_path;
  native_verified_goal_ = goal_ptr;
  native_verified_goal_stamp_ns_ = active_goal_stamp_ns_;
  native_path_rejection_.clear();
  return true;
}

void FARMaster::PlanningCallBack() {
  if (!is_init_completed_ || !is_graph_init_ || is_reset_env_ || !this->PreconditionCheck()) {
    this->ClearGlobalPath();
    const bool snapshot_fresh = this->SnapshotInputFresh();
    // Keep only the unadvertised geometric preference during a sensor pause.
    // PublishNativeGlobalPath must revalidate every remaining edge against a
    // new complete snapshot before this preference can authorize motion.
    std_msgs::msg::String status;
    status.data = std::string(snapshot_fresh ? "WAITING_FOR_GRAPH" : "WAITING_FOR_FRESH_SNAPSHOT") +
      " init_completed=" +
      std::to_string(is_init_completed_) + " graph_initialized=" +
      std::to_string(is_graph_init_) + " pending_goal=" +
      std::to_string(has_pending_goal_);
    if (master_params_.terrain_snapshot_health_contract) {
      // These describe this reader, including rejected envelopes. An external
      // topic-rate probe cannot tell whether FAR itself is receiving data.
      const double receipt_age = snapshot_callback_count_ > 0U ?
        SteadySeconds()-snapshot_callback_time_ : std::numeric_limits<double>::infinity();
      const double source_age = snapshot_incoming_stamp_ns_ > 0 ?
        (nh_->now().nanoseconds()-snapshot_incoming_stamp_ns_)*1.e-9 :
        std::numeric_limits<double>::infinity();
      status.data += " snapshot_callback_count=" + std::to_string(snapshot_callback_count_) +
        " snapshot_accepted_count=" + std::to_string(snapshot_accepted_count_) +
        " snapshot_recv_age=" + std::to_string(receipt_age) +
        " snapshot_source_age=" + std::to_string(source_age) +
        " snapshot_healthy=" + std::to_string(snapshot_fresh) +
        " snapshot_last_accepted=" + std::to_string(snapshot_last_accepted_) +
        " snapshot_height=" + std::to_string(snapshot_incoming_height_) +
        " snapshot_points=" + std::to_string(snapshot_incoming_points_);
    }
    planner_status_pub_->publish(status);
    return;
  }
  const NavNodePtr goal_ptr = graph_planner_.GetGoalNodePtr();
  if (goal_ptr == NULL) {
    this->ClearGlobalPath();
    this->ClearNativePathCache();
    /* Graph Traversablity Update */
    if (!FARUtil::IsDebug) printf("\033[2K");
    std::cout<<"    "<<"Adding Goal to V-Graph "<<"Time: "<<0.f<<"ms"<<std::endl;
    graph_planner_.UpdateGraphTraverability(odom_node_ptr_, NULL);
    std_msgs::msg::String status;
    status.data = "IDLE graph_nodes=" +
      std::to_string(graph_manager_.GetNavGraph().size());
    planner_status_pub_->publish(status);
    if (!FARUtil::IsDebug) printf("\033[2K");
    std::cout<<"    "<<"Path Search "<<"Time: "<<0.f<<"ms"<<std::endl;
  } else { 
    // Update goal postion with nearby terrain cloud
    const Point3D ori_p = graph_planner_.GetOriginNodePos(true);
    PointCloudPtr goal_obs(new pcl::PointCloud<PCLPoint>());
    PointCloudPtr goal_free(new pcl::PointCloud<PCLPoint>());
    map_handler_.GetCloudOfPoint(ori_p, goal_obs, CloudType::OBS_CLOUD, true);
    map_handler_.GetCloudOfPoint(ori_p, goal_free, CloudType::FREE_CLOUD, true);
    graph_planner_.UpdateFreeTerrainGrid(ori_p, goal_obs, goal_free);
    if (!graph_planner_.ReEvaluateGoalPosition(goal_ptr, odom_node_ptr_,
                                              !master_params_.is_multi_layer)) {
      this->ClearGlobalPath();
      std_msgs::msg::String status;
      status.data = "WAITING_FOR_GOAL_EVALUATION_INPUT goal_stamp_ns=" +
        std::to_string(active_goal_stamp_ns_);
      planner_status_pub_->publish(status);
      return;
    }

    // Adding goal into v-graph
    FARUtil::Timer.start_time("Adding Goal to V-Graph");
    graph_planner_.UpdateGoalNavNodeConnects(goal_ptr); 
    graph_planner_.UpdaetVGraph(graph_manager_.GetNavGraph());
    if (!FARUtil::IsDebug) printf("\033[2K");
    FARUtil::Timer.end_time("Adding Goal to V-Graph");

    // Update v-graph traversibility 
    FARUtil::Timer.start_time("Path Search");
    graph_planner_.UpdateGraphTraverability(odom_node_ptr_, goal_ptr);

    // Construct path to gaol and publish waypoint
    NodePtrStack global_path;
    Point3D current_free_goal;
    NavNodePtr last_nav_ptr = nav_node_ptr_;
    bool is_planning_fails = false;
    goal_waypoint_stamped_.header.stamp = nh_->now();
    bool is_current_free_nav = false;
    bool is_reach_goal = false;
    bool invalid_graph_path = false;
    bool path_available = graph_planner_.PathToGoal(
      goal_ptr, global_path, nav_node_ptr_, current_free_goal,
      is_planning_fails, is_reach_goal, is_current_free_nav) && nav_node_ptr_ != NULL;
    if (path_available && !is_reach_goal) {
      const bool native_path_valid = this->PublishGlobalPath(global_path, goal_ptr);
      this->ReportNativeRouteDecision(native_path_valid);
      // Native-route consumers opt in to strict geometric validation. The
      // old waypoint interface also supports recorded trajectory edges that
      // are not straight polygon-visible; preserve that default behaviour.
      if (master_params_.native_path_project_contours || master_params_.native_path_clearance > 0.0) {
        path_available = native_path_valid;
        invalid_graph_path = !native_path_valid;
      }
    } else {
      this->ClearGlobalPath();
      if (is_reach_goal) this->ClearNativePathCache();
    }
    if (path_available) {
      Point3D waypoint = nav_node_ptr_->position;
      if (master_params_.terrain_snapshot_health_contract && !is_reach_goal &&
          native_verified_vertices_.size() > 1U) {
        // Publish the same checked route geometry on the legacy waypoint
        // interface without resurrecting a retired NavNode from the cache.
        waypoint = native_verified_vertices_[1U];
      } else if (nav_node_ptr_ != goal_ptr) {
        waypoint = this->ProjectNavWaypoint(nav_node_ptr_, last_nav_ptr);
      } else if (master_params_.is_viewpoint_extend) {
        planner_viz_.VizViewpointExtend(goal_ptr, goal_ptr->position);
      }
      goal_waypoint_stamped_.point = FARUtil::Point3DToGeoMsgPoint(waypoint);
      goal_pub_->publish(goal_waypoint_stamped_);
      is_planner_running_ = !is_reach_goal;
      planner_viz_.VizPoint3D(waypoint, "waypoint", VizColor::MAGNA, 1.5);
      planner_viz_.VizPoint3D(current_free_goal, "free_goal", VizColor::GREEN, 1.5);
      planner_viz_.VizPath(global_path, is_current_free_nav);
      no_path_retry_count_ = 0U;
      std_msgs::msg::String status;
      if (is_reach_goal) {
        status.data = "GOAL_REACHED original_goal=" +
          std::to_string(ori_p.x) + "," + std::to_string(ori_p.y) + "," +
          std::to_string(ori_p.z) + " goal_stamp_ns=" +
          std::to_string(active_goal_stamp_ns_);
      } else {
        status.data = "PATH_OK original_goal=" +
          std::to_string(ori_p.x) + "," + std::to_string(ori_p.y) + "," +
          std::to_string(ori_p.z) + " goal_stamp_ns=" +
          std::to_string(active_goal_stamp_ns_) + " adjusted_goal=" +
          std::to_string(current_free_goal.x) + "," +
          std::to_string(current_free_goal.y) + "," +
          std::to_string(current_free_goal.z) + " waypoint=" +
          std::to_string(waypoint.x) + "," + std::to_string(waypoint.y) + "," +
          std::to_string(waypoint.z) + " graph_nodes=" +
          std::to_string(graph_planner_.GetCurrentGraphSize()) + " goal_edges=" +
          std::to_string(graph_planner_.GetGoalConnectCount()) + " path_nodes=" +
          std::to_string(global_path.size()) + " retained_verified_corner=" +
          std::to_string(native_path_retained_corner_) + " consumed_verified_corners=" +
          std::to_string(native_path_consumed_corners_) + " clearance_graph_repair=" +
          std::to_string(native_path_graph_repaired_) + " clearance_graph_ms=" +
          std::to_string(native_graph_search_ms_) + " clearance_edge_checks=" +
          std::to_string(native_graph_edge_checks_) + " retention_rejected=" +
          std::to_string(!native_path_retention_rejection_.empty()) + " first_turn_cost_m=" +
          std::to_string(native_graph_initial_turn_cost_);
      }
      planner_status_pub_->publish(status);
    } else { // A failed/partial search revokes every previous route immediately.
      this->ClearGlobalPath();
      global_path.clear();
      planner_viz_.VizPath(global_path);
      const bool was_running = is_planner_running_;
      is_planner_running_ = false;
      nav_heading_ = Point3D(0,0,0);
      is_planning_fails = true;
      if (was_running) { // Preserve the legacy waypoint stop interface.
        goal_waypoint_stamped_.point = FARUtil::Point3DToGeoMsgPoint(robot_pos_);
        goal_pub_->publish(goal_waypoint_stamped_);
      }
    }
    if (is_planning_fails) {
      ++no_path_retry_count_;
      const Point3D adjusted_goal = graph_planner_.GetAdjustedGoalPos();
      std_msgs::msg::String status;
      status.data = std::string("NO_PATH_RETRYING reason=") +
        (invalid_graph_path ? native_path_rejection_ : "MAP_DISCONNECTED_OR_BLOCKED") +
        " original_goal=" +
        std::to_string(ori_p.x) + "," + std::to_string(ori_p.y) + "," +
        std::to_string(ori_p.z) + " goal_stamp_ns=" +
        std::to_string(active_goal_stamp_ns_) + " adjusted_goal=" +
        std::to_string(adjusted_goal.x) + "," +
        std::to_string(adjusted_goal.y) + "," +
        std::to_string(adjusted_goal.z) + " graph_nodes=" +
        std::to_string(graph_planner_.GetCurrentGraphSize()) + " goal_edges=" +
        std::to_string(graph_planner_.GetGoalConnectCount()) + " parent=" +
        std::to_string(graph_planner_.HasGoalParent()) + " free_parent=" +
        std::to_string(graph_planner_.HasGoalFreeParent()) + " goal_in_freespace=" +
        std::to_string(graph_planner_.IsGoalInFreespace()) + " retry=" +
        std::to_string(no_path_retry_count_);
      planner_status_pub_->publish(status);
      RCLCPP_WARN_THROTTLE(
        nh_->get_logger(), *nh_->get_clock(), 5000,
        "FARMaster: no path to goal; keeping it active and retrying: %s repair_reason=%s repair_ms=%.3f edge_checks=%zu",
        status.data.c_str(), invalid_graph_path ? native_graph_rejection_.c_str() : "NOT_RUN",
        invalid_graph_path ? native_graph_search_ms_ : 0.,
        invalid_graph_path ? native_graph_edge_checks_ : 0U);
    }
    if (!FARUtil::IsDebug) printf("\033[2K");

    // publish planner status and timers
    auto reach_goal_msg = std_msgs::msg::Bool();
    reach_goal_msg.data = is_reach_goal;
    reach_goal_pub_->publish(reach_goal_msg);
    auto traverse_timer = std_msgs::msg::Float32();
    traverse_timer.data = FARUtil::Timer.record_time("Overall_executing");
    traverse_time_pub_->publish(traverse_timer);
    if (is_reach_goal) {
      FARUtil::Timer.end_time("Overall_executing", false);
    }

    plan_timer_.data = FARUtil::Timer.end_time("Path Search");
    planning_time_pub_->publish(plan_timer_);
  }
}

void FARMaster::LocalBoundaryHandler(const std::vector<PointPair>& local_boundary) {
  if (!master_params_.is_pub_boundary || local_boundary.empty()) return;

  geometry_msgs::msg::PolygonStamped boundary_poly;
  boundary_poly.header.frame_id = master_params_.world_frame;
  boundary_poly.header.stamp = nh_->now(); // Using the ROS2 method to get the current time

  float index_z = robot_pos_.z;
  std::vector<PointPair> sorted_boundary;
  for (const auto& edge : local_boundary) {
    if (FARUtil::DistanceToLineSeg2D(robot_pos_, edge) > master_params_.local_planner_range) continue;
    sorted_boundary.push_back(edge);
  }
  FARUtil::SortEdgesClockWise(robot_pos_, sorted_boundary); /* For better rviz visualization purpose only! */
  for (const auto& edge : sorted_boundary) {
    geometry_msgs::msg::Point32 geo_p1, geo_p2;
    geo_p1.x = edge.first.x,  geo_p1.y = edge.first.y,  geo_p1.z = index_z;
    geo_p2.x = edge.second.x, geo_p2.y = edge.second.y, geo_p2.z = index_z;
    boundary_poly.polygon.points.push_back(geo_p1), boundary_poly.polygon.points.push_back(geo_p2);
    index_z += 0.001f; // separate polygon lines
  }
  boundary_pub_->publish(boundary_poly);
}


Point3D FARMaster::ProjectNavWaypoint(const NavNodePtr& nav_node_ptr, const NavNodePtr& last_point_ptr) {
  bool is_momentum = false;
  if (last_point_ptr == nav_node_ptr || (last_point_ptr != NULL && (last_point_ptr->position - nav_node_ptr_->position).norm() < FARUtil::kNearDist)) {
    is_momentum = true;
  }
  Point3D waypoint = nav_node_ptr->position;
  float free_dist = master_params_.local_planner_range;
  const Point3D extend_p = this->ExtendViewpointOnObsCloud(nav_node_ptr_, FARUtil::surround_obs_cloud_, free_dist);
  free_dist = std::max(free_dist, master_params_.robot_dim * 2.5f);
  if (master_params_.is_viewpoint_extend) {
    waypoint = extend_p;
    planner_viz_.VizViewpointExtend(nav_node_ptr_, waypoint);
  }
  const Point3D diff_p = waypoint - robot_pos_;
  Point3D new_heading;
  if (is_momentum && nav_heading_.norm() > FARUtil::kEpsilon) {
    const float hdist = free_dist / 2.0f;
    const float ratio = std::min(hdist, diff_p.norm()) / hdist;
    new_heading = diff_p.normalize() * ratio + nav_heading_ * (1.0f - ratio);
  } else {
    new_heading = diff_p.normalize();
  }
  if (nav_heading_.norm() > FARUtil::kEpsilon && new_heading.norm_dot(nav_heading_) < 0.0f) { // negative direction reproject
    Point3D temp_heading(nav_heading_.y, -nav_heading_.x, nav_heading_.z);
    if (temp_heading.norm_dot(new_heading) < 0.0f) {
      temp_heading.x = -temp_heading.x, temp_heading.y = -temp_heading.y;
    }
    new_heading = temp_heading;
  }
  nav_heading_ = new_heading.normalize();
  if (diff_p.norm() < free_dist) {
    waypoint = waypoint + nav_heading_ * (free_dist - diff_p.norm());
  }
  return waypoint;
}

Point3D FARMaster::ExtendViewpointOnObsCloud(const NavNodePtr& nav_node_ptr, const PointCloudPtr& obsCloudIn, float& free_dist) {
  if (nav_node_ptr->free_direct != NodeFreeDirect::CONVEX || obsCloudIn->empty()) return nav_node_ptr->position;
  FARUtil::CropPCLCloud(obsCloudIn, viewpoint_around_ptr_, nav_node_ptr->position, free_dist + FARUtil::kNearDist);
  float maxR = std::min((nav_node_ptr->position - robot_pos_).norm(), free_dist) - FARUtil::kNearDist;
  maxR = std::max(maxR, 0.0f);
  bool is_wall = false;
  const Point3D direct = -FARUtil::SurfTopoDirect(nav_node_ptr->surf_dirs, is_wall);
  if (!is_wall) {
    Point3D waypoint = nav_node_ptr->position;
    if (viewpoint_around_ptr_->empty()) {
      waypoint = waypoint + direct * maxR;
    } else {
      kdtree_viewpoint_obs_cloud_->setInputCloud(viewpoint_around_ptr_);
      const int N_Thred = (int)std::floor(FARUtil::kNearDist / FARUtil::kLeafSize);
      const float R = FARUtil::kNearDist / 2.0f + FARUtil::kLeafSize;
      // ray tracing
      Point3D start_p = waypoint + direct * FARUtil::kNearDist;
      float ray_dist  = FARUtil::kNearDist; 
      bool is_occupied = int(FARUtil::PointInXCounter(start_p, R, kdtree_viewpoint_obs_cloud_)) > N_Thred;
      waypoint = start_p;
      while (!is_occupied && ray_dist < free_dist) {
        start_p = start_p + direct * FARUtil::kNearDist;
        ray_dist += FARUtil::kNearDist;
        is_occupied = int(FARUtil::PointInXCounter(start_p, R, kdtree_viewpoint_obs_cloud_)) > N_Thred;
        if (ray_dist < maxR) {
          waypoint = start_p;
        }
      }
      if (is_occupied) {
        waypoint = (nav_node_ptr->position + waypoint - direct * FARUtil::kNearDist) / 2.0f;
        waypoint.z = nav_node_ptr->position.z;
        free_dist = ray_dist - FARUtil::kNearDist;
      }
      return waypoint;
    }
  }
  return nav_node_ptr->position;
}


void FARMaster::LoadROSParams() {
  const std::string map_prefix      = "map_handler";
  const std::string scan_prefix     = "scan_handler";
  const std::string cdetect_prefix  = "c_detector";
  const std::string graph_prefix    = "graph";
  const std::string viz_prefix      = "viz";
  const std::string utility_prefix  = "util";
  const std::string planner_prefix  = "g_planner";
  const std::string contour_prefix  = "contour_graph";
  const std::string msger_prefix    = "graph_msger";

   // master params
  nh_->declare_parameter<float>("main_run_freq", 5.0);
  nh_->declare_parameter<float>("voxel_dim", 0.2);
  nh_->declare_parameter<float>("robot_dim", 0.8);
  nh_->declare_parameter<float>("vehicle_height", 0.75);
  nh_->declare_parameter<float>("sensor_range", 30.0);
  nh_->declare_parameter<float>("terrain_range", 15.0);
  nh_->declare_parameter<float>("local_planner_range", 5.0);
  nh_->declare_parameter<float>("visualize_ratio", 1.0);
  nh_->declare_parameter<bool>("is_viewpoint_extend", true);
  nh_->declare_parameter<bool>("is_multi_layer", false);
  nh_->declare_parameter<bool>("is_opencv_visual", true);
  nh_->declare_parameter<bool>("is_static_env", true);
  nh_->declare_parameter<bool>("is_pub_boundary", true);
  nh_->declare_parameter<bool>("is_debug_output", false);
  nh_->declare_parameter<bool>("is_attempt_autoswitch", true);
  nh_->declare_parameter<bool>("input_voxel_filter_enabled", true);
  nh_->declare_parameter<bool>("terrain_snapshot_mode", false);
  nh_->declare_parameter<bool>("terrain_snapshot_health_contract", false);
  nh_->declare_parameter<double>("terrain_snapshot_max_age", 0.5);
  nh_->declare_parameter<bool>("terrain_snapshot_tolerate_unhealthy", false);
  nh_->declare_parameter<double>("native_path_retain_margin", 0.0);
  nh_->declare_parameter<double>("native_path_first_leg_clearance", 0.0);
  nh_->declare_parameter<bool>("native_path_escape", false);
  nh_->declare_parameter<bool>("native_path_project_contours", false);
  nh_->declare_parameter<double>("native_path_clearance", 0.0);
  nh_->declare_parameter<double>("native_path_projection_max", 0.0);
  nh_->declare_parameter<double>("native_path_initial_turn_cost", 0.0);
  nh_->declare_parameter<double>("native_path_initial_turn_cost_cap", 1.0);
  nh_->declare_parameter<double>("odom_sensor_offset_x", 0.0);
  nh_->declare_parameter<double>("odom_sensor_offset_y", 0.0);
  nh_->declare_parameter<std::string>("world_frame", "map");
  
  // Get parameters
  nh_->get_parameter("main_run_freq", master_params_.main_run_freq);
  nh_->get_parameter("voxel_dim", master_params_.voxel_dim);
  nh_->get_parameter("robot_dim", master_params_.robot_dim);
  nh_->get_parameter("vehicle_height", master_params_.vehicle_height);
  nh_->get_parameter("sensor_range", master_params_.sensor_range);
  nh_->get_parameter("terrain_range", master_params_.terrain_range);
  nh_->get_parameter("local_planner_range", master_params_.local_planner_range);
  nh_->get_parameter("visualize_ratio", master_params_.viz_ratio);
  nh_->get_parameter("is_viewpoint_extend", master_params_.is_viewpoint_extend);
  nh_->get_parameter("is_multi_layer", master_params_.is_multi_layer);
  nh_->get_parameter("is_opencv_visual", master_params_.is_visual_opencv);
  nh_->get_parameter("is_static_env", master_params_.is_static_env);
  nh_->get_parameter("is_pub_boundary", master_params_.is_pub_boundary);
  nh_->get_parameter("is_debug_output", master_params_.is_debug_output);
  nh_->get_parameter("is_attempt_autoswitch", master_params_.is_attempt_autoswitch);
  nh_->get_parameter("input_voxel_filter_enabled", master_params_.input_voxel_filter_enabled);
  nh_->get_parameter("terrain_snapshot_mode", master_params_.terrain_snapshot_mode);
  nh_->get_parameter("terrain_snapshot_health_contract", master_params_.terrain_snapshot_health_contract);
  nh_->get_parameter("terrain_snapshot_max_age", master_params_.terrain_snapshot_max_age);
  nh_->get_parameter("terrain_snapshot_tolerate_unhealthy", master_params_.terrain_snapshot_tolerate_unhealthy);
  nh_->get_parameter("native_path_retain_margin", master_params_.native_path_retain_margin);
  nh_->get_parameter("native_path_first_leg_clearance", master_params_.native_path_first_leg_clearance);
  nh_->get_parameter("native_path_escape", master_params_.native_path_escape);
  snapshot_freshness_ = far_planner::SnapshotFreshness(master_params_.terrain_snapshot_max_age,
                                                       master_params_.terrain_snapshot_tolerate_unhealthy);
  if (master_params_.terrain_snapshot_health_contract && !master_params_.terrain_snapshot_mode) {
    throw std::invalid_argument("FAR terrain snapshot health contract requires terrain_snapshot_mode");
  }
  nh_->get_parameter("native_path_project_contours", master_params_.native_path_project_contours);
  nh_->get_parameter("native_path_clearance", master_params_.native_path_clearance);
  if (!std::isfinite(master_params_.native_path_retain_margin) ||
      master_params_.native_path_retain_margin < 0.0 ||
      master_params_.native_path_retain_margin >= master_params_.native_path_clearance) {
    master_params_.native_path_retain_margin = 0.0;
    RCLCPP_WARN(nh_->get_logger(), "native_path_retain_margin must be in [0, native_path_clearance); disabled");
  }
  nh_->get_parameter("native_path_projection_max", master_params_.native_path_projection_max);
  nh_->get_parameter("native_path_initial_turn_cost", master_params_.native_path_initial_turn_cost);
  nh_->get_parameter("native_path_initial_turn_cost_cap", master_params_.native_path_initial_turn_cost_cap);
  if (!std::isfinite(master_params_.native_path_initial_turn_cost) ||
      master_params_.native_path_initial_turn_cost < 0. || master_params_.native_path_initial_turn_cost > 10. ||
      !std::isfinite(master_params_.native_path_initial_turn_cost_cap) ||
      master_params_.native_path_initial_turn_cost_cap < 0. || master_params_.native_path_initial_turn_cost_cap > 10.) {
    throw std::invalid_argument("FAR initial turn cost and cap must be finite within [0,10]");
  }
  if (!std::isfinite(master_params_.native_path_projection_max) ||
      master_params_.native_path_projection_max < 0.0 || master_params_.native_path_projection_max > 2.0) {
    throw std::invalid_argument("FAR native_path_projection_max must be finite and within [0,2] m");
  }
  if (!std::isfinite(master_params_.native_path_clearance) ||
      master_params_.native_path_clearance < 0.0 || master_params_.native_path_clearance > 2.0) {
    throw std::invalid_argument("FAR native_path_clearance must be finite and within [0,2] m");
  }
  nh_->get_parameter("odom_sensor_offset_x", master_params_.odom_sensor_offset_x);
  nh_->get_parameter("odom_sensor_offset_y", master_params_.odom_sensor_offset_y);
  if (!std::isfinite(master_params_.odom_sensor_offset_x) ||
      !std::isfinite(master_params_.odom_sensor_offset_y)) {
    throw std::invalid_argument("FAR odom sensor offsets must be finite");
  }
  nh_->get_parameter<std::string>("world_frame", master_params_.world_frame);
  master_params_.terrain_range = std::min(master_params_.terrain_range, master_params_.sensor_range);

  // print voxel_dim paramter in ROS2
  RCLCPP_INFO(nh_->get_logger(), "voxel_dim: %f", master_params_.voxel_dim);
  RCLCPP_WARN(
    nh_->get_logger(), "FAR input point-cloud voxel filter: %s (contour resolution remains %.3f m)",
    master_params_.input_voxel_filter_enabled ? "enabled" : "disabled",
    master_params_.voxel_dim);
  if (master_params_.terrain_snapshot_mode) {
    RCLCPP_WARN(nh_->get_logger(),
      "terrain_snapshot_mode: input must be a COMPLETE known classified terrain "
      "snapshot, not a partial sensor scan; cloud occupancy is replaced on every update");
  }

  // Declare map parameters
  nh_->declare_parameter<float>(map_prefix + "/floor_height", 2.0);
  nh_->declare_parameter<float>(map_prefix + "/cell_length", 5.0);
  nh_->declare_parameter<float>(map_prefix + "/map_grid_max_length", 1000.0);
  nh_->declare_parameter<float>(map_prefix + "/map_grad_max_height", 100.0);

  // Get map parameters
  nh_->get_parameter(map_prefix + "/floor_height", map_params_.floor_height);
  nh_->get_parameter(map_prefix + "/cell_length", map_params_.cell_length);
  nh_->get_parameter(map_prefix + "/map_grid_max_length", map_params_.grid_max_length);
  nh_->get_parameter(map_prefix + "/map_grad_max_height", map_params_.grid_max_height);

  // Compute dependent parameters
  map_params_.height_voxel_dim = master_params_.voxel_dim * 2.0f;
  map_params_.cell_height = map_params_.floor_height / 2.5f;
  map_params_.sensor_range = master_params_.sensor_range;

  // Declare utility parameters
  nh_->declare_parameter<float>(utility_prefix + "/angle_noise", 15.0);
  nh_->declare_parameter<float>(utility_prefix + "/accept_max_align_angle", 15.0);
  nh_->declare_parameter<float>(utility_prefix + "/new_intensity_thred", 2.0);
  // <= 0 keeps the upstream-derived clearance (robot radius + one contour voxel).
  // A positive value is an explicit override.  Previously this parameter was read
  // and then silently overwritten below, so YAML tuning had no effect.
  nh_->declare_parameter<float>(utility_prefix + "/nav_clear_dist", -1.0);
  nh_->declare_parameter<float>(utility_prefix + "/terrain_free_Z", 0.1);
  nh_->declare_parameter<int>(utility_prefix   + "/dyosb_update_thred", 4);
  nh_->declare_parameter<int>(utility_prefix   + "/new_point_counter", 10);
  nh_->declare_parameter<float>(utility_prefix + "/dynamic_obs_dacay_time", 10.0);
  nh_->declare_parameter<float>(utility_prefix + "/new_points_decay_time", 2.0);
  nh_->declare_parameter<int>(utility_prefix   + "/obs_inflate_size", 2);

  // Get utility parameters
  nh_->get_parameter(utility_prefix + "/angle_noise", FARUtil::kAngleNoise);
  nh_->get_parameter(utility_prefix + "/accept_max_align_angle", FARUtil::kAcceptAlign);
  nh_->get_parameter(utility_prefix + "/new_intensity_thred", FARUtil::kNewPIThred);
  float configured_nav_clear_dist = -1.0f;
  nh_->get_parameter(utility_prefix + "/nav_clear_dist", configured_nav_clear_dist);
  nh_->get_parameter(utility_prefix + "/terrain_free_Z", FARUtil::kFreeZ);
  nh_->get_parameter(utility_prefix + "/dyosb_update_thred", FARUtil::kDyObsThred);
  nh_->get_parameter(utility_prefix + "/new_point_counter", FARUtil::KNewPointC);
  nh_->get_parameter(utility_prefix + "/dynamic_obs_dacay_time", FARUtil::kObsDecayTime);
  nh_->get_parameter(utility_prefix + "/new_points_decay_time", FARUtil::kNewDecayTime);
  nh_->get_parameter(utility_prefix + "/obs_inflate_size", FARUtil::kObsInflate);
  FARUtil::kLeafSize       = master_params_.voxel_dim;
  FARUtil::kNearDist       = master_params_.robot_dim;
  FARUtil::kHeightVoxel    = map_params_.height_voxel_dim;
  FARUtil::kMatchDist      = master_params_.robot_dim * 2.0f + FARUtil::kLeafSize;
  const float derived_nav_clear_dist =
    master_params_.robot_dim / 2.0f + FARUtil::kLeafSize;
  FARUtil::kNavClearDist = configured_nav_clear_dist > 0.0f ?
    configured_nav_clear_dist : derived_nav_clear_dist;
  FARUtil::kProjectDist    = master_params_.voxel_dim;
  FARUtil::worldFrameId    = master_params_.world_frame;
  FARUtil::kVizRatio       = master_params_.viz_ratio;
  FARUtil::kTolerZ         = map_params_.floor_height - FARUtil::kHeightVoxel;
  FARUtil::kCellLength     = map_params_.cell_length;
  FARUtil::kCellHeight     = map_params_.cell_height;
  FARUtil::kAcceptAlign    = FARUtil::kAcceptAlign / 180.0f * M_PI;
  FARUtil::kAngleNoise     = FARUtil::kAngleNoise  / 180.0f * M_PI; 
  FARUtil::robot_dim       = master_params_.robot_dim;
  FARUtil::IsStaticEnv     = master_params_.is_static_env;
  FARUtil::IsDebug         = master_params_.is_debug_output;
  FARUtil::IsMultiLayer    = master_params_.is_multi_layer;
  FARUtil::vehicle_height  = master_params_.vehicle_height;
  FARUtil::kSensorRange    = master_params_.sensor_range;
  FARUtil::kMarginDist     = master_params_.sensor_range - FARUtil::kMatchDist;
  FARUtil::kMarginHeight   = FARUtil::kTolerZ - FARUtil::kCellHeight / 2.0f;
  FARUtil::kTerrainRange   = master_params_.terrain_range;
  FARUtil::kLocalPlanRange = master_params_.local_planner_range;
  RCLCPP_INFO(
    nh_->get_logger(),
    "FAR navigation clearance: %.3f m (%s; derived default %.3f m)",
    FARUtil::kNavClearDist,
    configured_nav_clear_dist > 0.0f ? "explicit util/nav_clear_dist" : "derived",
    derived_nav_clear_dist);

  // graph planner params
  nh_->declare_parameter<float>(planner_prefix + "/converge_distance", 1.0);
  nh_->declare_parameter<float>(planner_prefix + "/goal_adjust_radius", 10.0);
  nh_->declare_parameter<int>(planner_prefix   + "/free_counter_thred", 5);
  nh_->declare_parameter<int>(planner_prefix   + "/reach_goal_vote_size", 5);
  nh_->declare_parameter<int>(planner_prefix   + "/path_momentum_thred", 5);
  
  nh_->get_parameter(planner_prefix + "/converge_distance", gp_params_.converge_dist);
  nh_->get_parameter(planner_prefix + "/goal_adjust_radius", gp_params_.adjust_radius);
  nh_->get_parameter(planner_prefix + "/free_counter_thred", gp_params_.free_thred);
  nh_->get_parameter(planner_prefix + "/reach_goal_vote_size", gp_params_.votes_size);
  nh_->get_parameter(planner_prefix + "/path_momentum_thred", gp_params_.momentum_thred);

  gp_params_.momentum_dist = master_params_.robot_dim / 2.0f;
  gp_params_.is_autoswitch = master_params_.is_attempt_autoswitch;

  // contour graph params
  nh_->declare_parameter<double>("c_graph/pillar_perimeter", master_params_.robot_dim * 4.0);
  double pillar_perimeter;
  nh_->get_parameter("c_graph/pillar_perimeter", pillar_perimeter);
  if (!std::isfinite(pillar_perimeter) || pillar_perimeter < 0.0 || pillar_perimeter > 20.0) {
    throw std::invalid_argument("FAR c_graph/pillar_perimeter must be finite and within [0,20] m");
  }
  cg_params_.kPillarPerimeter = static_cast<float>(pillar_perimeter);

  // dynamic graph params
  nh_->declare_parameter<int>(graph_prefix   + "/connect_votes_size", 10);
  nh_->declare_parameter<int>(graph_prefix   + "/clear_dumper_thred", 3);
  nh_->declare_parameter<int>(graph_prefix   + "/node_finalize_thred", 3);
  nh_->declare_parameter<int>(graph_prefix   + "/filter_pool_size", 12);
  nh_->declare_parameter<float>(graph_prefix + "/connect_angle_thred", 10.0);
  nh_->declare_parameter<float>(graph_prefix + "/dirs_filter_margin", 10.0);

  nh_->get_parameter(graph_prefix + "/connect_votes_size", graph_params_.votes_size);
  nh_->get_parameter(graph_prefix + "/clear_dumper_thred", graph_params_.dumper_thred);
  nh_->get_parameter(graph_prefix + "/node_finalize_thred", graph_params_.finalize_thred);
  nh_->get_parameter(graph_prefix + "/filter_pool_size", graph_params_.pool_size);
  nh_->get_parameter(graph_prefix + "/connect_angle_thred", graph_params_.kConnectAngleThred);
  nh_->get_parameter(graph_prefix + "/dirs_filter_margin", graph_params_.filter_dirs_margin);

  graph_params_.filter_pos_margin        = FARUtil::kNavClearDist;
  graph_params_.filter_dirs_margin       = FARUtil::kAngleNoise;
  graph_params_.kConnectAngleThred       = FARUtil::kAcceptAlign;
  graph_params_.frontier_perimeter_thred = FARUtil::kMatchDist * 4.0f;

  // graph messager params
  nh_->declare_parameter<int>(msger_prefix + "/robot_id", 0);
  nh_->get_parameter(msger_prefix + "/robot_id", msger_parmas_.robot_id);

  msger_parmas_.frame_id    = master_params_.world_frame;
  msger_parmas_.votes_size  = graph_params_.votes_size;
  msger_parmas_.pool_size   = graph_params_.pool_size;
  msger_parmas_.dist_margin = graph_params_.filter_pos_margin;

  // scan handler params
  scan_params_.terrain_range = master_params_.terrain_range;
  scan_params_.voxel_size    = master_params_.voxel_dim;
  scan_params_.ceil_height   = map_params_.floor_height;

  // contour detector params
  nh_->declare_parameter<float>(cdetect_prefix + "/resize_ratio", 5.0);
  nh_->declare_parameter<int>(cdetect_prefix   + "/filter_count_value", 5);
  nh_->declare_parameter<int>(cdetect_prefix + "/inflate_cells", 1);
  nh_->declare_parameter<bool>(cdetect_prefix + "/inflate_circular", false);
  nh_->declare_parameter<float>(cdetect_prefix + "/contour_simplify_voxels", 1.5);
  nh_->declare_parameter<int>(cdetect_prefix + "/blur_size", 0);
  nh_->declare_parameter<bool>(cdetect_prefix  + "/is_save_img", false);
  nh_->declare_parameter<std::string>(cdetect_prefix + "/img_folder_path", "");

  nh_->get_parameter(cdetect_prefix + "/resize_ratio", cdetect_params_.kRatio);
  nh_->get_parameter(cdetect_prefix + "/filter_count_value", cdetect_params_.kThredValue);
  nh_->get_parameter(cdetect_prefix + "/inflate_cells", cdetect_params_.inflate_cells);
  nh_->get_parameter(cdetect_prefix + "/inflate_circular", cdetect_params_.inflate_circular);
  nh_->get_parameter(cdetect_prefix + "/contour_simplify_voxels", cdetect_params_.contour_simplify_voxels);
  int configured_blur_size = 0;
  nh_->get_parameter(cdetect_prefix + "/blur_size", configured_blur_size);
  if (cdetect_params_.inflate_cells < 0 || cdetect_params_.inflate_cells > 10 ||
      !std::isfinite(cdetect_params_.contour_simplify_voxels) ||
      cdetect_params_.contour_simplify_voxels <= 0.0f ||
      cdetect_params_.contour_simplify_voxels > 10.0f ||
      configured_blur_size < 0 || configured_blur_size > 31) {
    throw std::invalid_argument("Invalid FAR contour inflation/simplification/blur configuration");
  }
  nh_->get_parameter(cdetect_prefix + "/is_save_img", cdetect_params_.is_save_img);
  nh_->get_parameter(cdetect_prefix + "/img_folder_path", cdetect_params_.img_path);

  // Zero preserves the upstream auto-derived blur. Explicit size 1 disables
  // its extra expansion and avoids the directional shift of an even kernel.
  cdetect_params_.kBlurSize = configured_blur_size > 0 ? configured_blur_size :
    std::max(1, static_cast<int>(std::round(FARUtil::kNavClearDist / master_params_.voxel_dim)));
  cdetect_params_.sensor_range = master_params_.sensor_range;
  cdetect_params_.voxel_dim    = master_params_.voxel_dim;
}

void FARMaster::OdomCallBack(const nav_msgs::msg::Odometry::SharedPtr msg) {
  // transform from odom frame to mapping frame
  std::string odom_frame = msg->header.frame_id;
  tf2::Transform tf_odom_pose;
  tf2::fromMsg(msg->pose.pose, tf_odom_pose);
  
  if (!FARUtil::IsSameFrameID(odom_frame, master_params_.world_frame)) {
    if (FARUtil::IsDebug) RCLCPP_WARN_ONCE(nh_->get_logger(), "FARMaster: odom frame does NOT match with world frame!");
    tf2::Transform odom_to_world_tf_stamp;
    try
    {
      tf_buffer_->canTransform(master_params_.world_frame, odom_frame, tf2::TimePointZero, std::chrono::seconds(1));
      auto transform_stamped = tf_buffer_->lookupTransform(master_params_.world_frame, odom_frame, tf2::TimePointZero);
      tf2::fromMsg(transform_stamped.transform, odom_to_world_tf_stamp);
      tf_odom_pose = odom_to_world_tf_stamp * tf_odom_pose;
    }
    catch (tf2::TransformException& ex) {
      RCLCPP_ERROR(nh_->get_logger(), "Tracking odom TF lookup: %s",ex.what());
      return;
    }
  }
  
  robot_pos_.x = tf_odom_pose.getOrigin().x(); 
  robot_pos_.y = tf_odom_pose.getOrigin().y();
  robot_pos_.z = tf_odom_pose.getOrigin().z();

  // The input odometry may use the LiDAR reference point. Subtract its
  // planar body-frame offset after transforming to the world frame. Preserve
  // the reference height expected by vehicle_height / terrain projection.
  double roll, pitch, yaw;
  tf_odom_pose.getBasis().getRPY(roll, pitch, yaw);
  robot_pos_.x -= std::cos(yaw) * master_params_.odom_sensor_offset_x -
    std::sin(yaw) * master_params_.odom_sensor_offset_y;
  robot_pos_.y -= std::sin(yaw) * master_params_.odom_sensor_offset_x +
    std::cos(yaw) * master_params_.odom_sensor_offset_y;
  FARUtil::robot_pos = robot_pos_;
  robot_heading_ = Point3D(cos(yaw), sin(yaw), 0);

  if (!is_odom_init_) {
    // system start time
    FARUtil::systemStartTime = nh_->now().seconds();
    FARUtil::map_origin = robot_pos_;
    map_handler_.UpdateRobotPosition(robot_pos_);
  }

  is_odom_init_ = true;
}


void FARMaster::ProcessCloud(const sensor_msgs::msg::PointCloud2::SharedPtr pc, const PointCloudPtr cloudOut) 
{
  pcl::PointCloud<PCLPoint> temp_cloud;
  pcl::fromROSMsg(*pc, temp_cloud);
  cloudOut->clear(), *cloudOut = temp_cloud;
  if (cloudOut->empty()) return;
  if (master_params_.input_voxel_filter_enabled) {
    FARUtil::FilterCloud(cloudOut, master_params_.voxel_dim);
  }
  // transform cloud frame
  std::string cloud_frame = pc->header.frame_id;
  FARUtil::RemoveNanInfPoints(cloudOut);
  if (!FARUtil::IsSameFrameID(cloud_frame, master_params_.world_frame)) {
    if (FARUtil::IsDebug) RCLCPP_WARN_ONCE(nh_->get_logger(),"FARMaster: cloud frame does NOT match with world frame!");
    try
    {
      FARUtil::TransformPCLFrame(cloud_frame, 
                                 master_params_.world_frame, 
                                 tf_buffer_,
                                 cloudOut);
    }
    catch(const tf2::TransformException& ex)
    {
      RCLCPP_ERROR_STREAM(nh_->get_logger(), "Tracking cloud TF lookup: " << ex.what());
      return;
    }
  }
}


void FARMaster::ScanCallBack(const sensor_msgs::msg::PointCloud2::SharedPtr scan_pc) {
  if (master_params_.is_static_env || master_params_.terrain_snapshot_mode || !is_odom_init_) return;
  this->ProcessCloud(scan_pc, FARUtil::cur_scan_cloud_);
  scan_handler_.UpdateRobotPosition(robot_pos_);
}

void FARMaster::TerrainLocalCallBack(const sensor_msgs::msg::PointCloud2::SharedPtr pc) {
  if (master_params_.is_static_env) return;
  this->ProcessCloud(pc, local_terrain_ptr_);
  FARUtil::ExtractFreeAndObsCloud(local_terrain_ptr_, FARUtil::local_terrain_free_, FARUtil::local_terrain_obs_);
}

bool FARMaster::SnapshotInputFresh() {
  if (!master_params_.terrain_snapshot_health_contract) return true;
  const bool fresh = snapshot_freshness_.fresh(nh_->now().nanoseconds(), SteadySeconds());
  if (!fresh) {
    native_path_obstacle_snapshot_ready_ = false;
    native_path_obstacle_tree_ready_ = false;
    native_path_obstacles_->clear();
  }
  return fresh;
}

void FARMaster::InvalidateTerrainSnapshot() {
  snapshot_freshness_.reset();
  native_path_obstacle_snapshot_ready_ = false;
  native_path_obstacle_tree_ready_ = false;
  native_path_obstacles_->clear();
  is_cloud_init_ = false;
  this->ClearGlobalPath();
  native_path_retained_corner_ = false;
  // Keep the goal and graph topology. Fresh complete terrain must revalidate
  // connectivity before the existing goal can produce an executable route.
}

void FARMaster::TerrainCallBack(const sensor_msgs::msg::PointCloud2::SharedPtr pc) {
  if (master_params_.terrain_snapshot_health_contract) {
    ++snapshot_callback_count_;
    snapshot_callback_time_ = SteadySeconds();
    snapshot_incoming_height_ = pc->height;
    snapshot_incoming_points_ = pc->width;
    const bool stamp_valid = pc->header.stamp.sec > 0 && pc->header.stamp.nanosec < 1000000000U;
    const std::int64_t stamp_ns = stamp_valid ?
      static_cast<std::int64_t>(pc->header.stamp.sec) * 1000000000LL + pc->header.stamp.nanosec : 0;
    snapshot_incoming_stamp_ns_ = stamp_ns;
    const bool usable = !is_stop_update_ && CompleteSnapshotSchema(*pc, master_params_.world_frame);
    // Height zero is an explicit unhealthy heartbeat. It never clears the
    // obstacle map into free space, and its stamp fences older in-flight data.
    snapshot_last_accepted_ = snapshot_freshness_.observe(
      stamp_ns, nh_->now().nanoseconds(), SteadySeconds(), usable);
    if (!snapshot_last_accepted_) {
      // Tolerant mode: a brief unhealthy/late event keeps the last accepted
      // snapshot until terrain_snapshot_max_age instead of revoking the route
      // at once; PreconditionCheck still expires it on that age limit.
      if (!snapshot_freshness_.holding()) this->InvalidateTerrainSnapshot();
      return;
    }
    ++snapshot_accepted_count_;
  }
  if (!is_odom_init_) return;
  // update map grid robot center
  map_handler_.UpdateRobotPosition(FARUtil::robot_pos);
  if (!is_stop_update_) {
    this->ProcessCloud(pc, temp_cloud_ptr_);
    FARUtil::CropBoxCloud(temp_cloud_ptr_, robot_pos_, Point3D(master_params_.terrain_range,
                                                               master_params_.terrain_range,
                                                               FARUtil::kTolerZ));
    FARUtil::ExtractFreeAndObsCloud(temp_cloud_ptr_, temp_free_ptr_, temp_obs_ptr_);
    if (master_params_.terrain_snapshot_mode) {
      // This opt-in path receives a complete classified known-map snapshot.
      // Replace occupancy only; keep the visibility graph and let its normal
      // contour/trajectory checks update connectivity against the new snapshot.
      // In particular, removed boxes must not remain in the accumulated map.
      map_handler_.ResetGripMapCloud();
      FARUtil::cur_dyobs_cloud_->clear();
      FARUtil::stack_dyobs_cloud_->clear();
    } else if (!master_params_.is_static_env) {
      FARUtil::RemoveOverlapCloud(temp_obs_ptr_, FARUtil::stack_dyobs_cloud_, true);
    }
    map_handler_.UpdateObsCloudGrid(temp_obs_ptr_);
    map_handler_.UpdateFreeCloudGrid(temp_free_ptr_);
    // extract new points
    FARUtil::ExtractNewObsPointCloud(temp_obs_ptr_,
                                     FARUtil::surround_obs_cloud_,
                                     FARUtil::cur_new_cloud_);
  } else { // stop env update
    temp_cloud_ptr_->clear();
    FARUtil::cur_new_cloud_->clear();
  }
  // extract surround free cloud & update terrain height
  map_handler_.GetSurroundFreeCloud(FARUtil::surround_free_cloud_);
  map_handler_.UpdateTerrainHeightGrid(FARUtil::surround_free_cloud_, terrain_height_ptr_);
  // update surround obs cloud
  map_handler_.GetSurroundObsCloud(FARUtil::surround_obs_cloud_);
  // extract dynamic obstacles
  FARUtil::cur_dyobs_cloud_->clear();
  if (!master_params_.is_static_env && !master_params_.terrain_snapshot_mode && !is_stop_update_) {
    this->ExtractDynamicObsFromScan(FARUtil::cur_scan_cloud_, 
                                    FARUtil::surround_obs_cloud_, 
                                    FARUtil::surround_free_cloud_, 
                                    FARUtil::cur_dyobs_cloud_);
    if (int(FARUtil::cur_dyobs_cloud_->size()) > FARUtil::kDyObsThred) {
      if (FARUtil::IsDebug) RCLCPP_WARN(nh_->get_logger(), "FARMaster: dynamic obstacle detected, size: %ld", FARUtil::cur_dyobs_cloud_->size());
      FARUtil::InflateCloud(FARUtil::cur_dyobs_cloud_, master_params_.voxel_dim, 1, true);
      map_handler_.RemoveObsCloudFromGrid(FARUtil::cur_dyobs_cloud_);
      FARUtil::RemoveOverlapCloud(FARUtil::surround_obs_cloud_, FARUtil::cur_dyobs_cloud_);
      FARUtil::FilterCloud(FARUtil::cur_dyobs_cloud_, master_params_.voxel_dim);
      // update new cloud
      *FARUtil::cur_new_cloud_ += *FARUtil::cur_dyobs_cloud_;
      FARUtil::FilterCloud(FARUtil::cur_new_cloud_, master_params_.voxel_dim);
    }
    // update world dynamic obstacles
    FARUtil::StackCloudByTime(FARUtil::cur_dyobs_cloud_, FARUtil::stack_dyobs_cloud_, FARUtil::kObsDecayTime, nh_);
  }
  
  // create and update kdtrees
  this->UpdateNativePathObstacles(pc);
  FARUtil::StackCloudByTime(FARUtil::cur_new_cloud_, FARUtil::stack_new_cloud_, FARUtil::kNewDecayTime, nh_);
  FARUtil::UpdateKdTrees(FARUtil::stack_new_cloud_);

  const bool terrain_available = !FARUtil::surround_obs_cloud_->empty() ||
    !FARUtil::surround_free_cloud_->empty();
  if (master_params_.terrain_snapshot_mode) is_cloud_init_ = terrain_available;
  else if (terrain_available) is_cloud_init_ = true;
  if (master_params_.terrain_snapshot_health_contract && !terrain_available) {
    this->InvalidateTerrainSnapshot();
  }

  /* visualize clouds */
  planner_viz_.VizPointCloud(new_PCL_pub_, FARUtil::stack_new_cloud_);
  planner_viz_.VizPointCloud(dynamic_obs_pub_, FARUtil::cur_dyobs_cloud_);
  planner_viz_.VizPointCloud(surround_free_debug_, FARUtil::surround_free_cloud_);
  planner_viz_.VizPointCloud(surround_obs_debug_,  FARUtil::surround_obs_cloud_);
  planner_viz_.VizPointCloud(terrain_height_pub_, terrain_height_ptr_);
  // visualize map grid
  PointStack neighbor_centers, occupancy_centers;
  map_handler_.GetNeighborCeilsCenters(neighbor_centers);
  map_handler_.GetOccupancyCeilsCenters(occupancy_centers);
  planner_viz_.VizMapGrids(neighbor_centers, occupancy_centers, map_params_.cell_length, map_params_.cell_height);
  // DBBUG visual raycast grids
  if (!master_params_.is_static_env && !master_params_.terrain_snapshot_mode) {
    scan_handler_.GridVisualCloud(scan_grid_ptr_, GridStatus::RAY);
    planner_viz_.VizPointCloud(scan_grid_debug_, scan_grid_ptr_);
  }
}

void FARMaster::ExtractDynamicObsFromScan(const PointCloudPtr scanCloudIn, 
                                          const PointCloudPtr obsCloudIn,
                                          const PointCloudPtr freeCloudIn,
                                          const PointCloudPtr dyObsCloudOut)
{
  scan_handler_.ReInitGrids();
  scan_handler_.SetCurrentScanCloud(scanCloudIn, freeCloudIn);
  scan_handler_.ExtractDyObsCloud(obsCloudIn, dyObsCloudOut);
}

void FARMaster::WaypointCallBack(const geometry_msgs::msg::PointStamped::SharedPtr route_goal) {
  this->ClearGlobalPath();
  this->ClearNativePathCache();
  graph_planner_.CancelGoal();
  is_planner_running_ = false;
  nav_node_ptr_ = NULL;
  nav_heading_ = Point3D(0,0,0);
  has_pending_goal_ = false;
  if (!std::isfinite(route_goal->point.x) || !std::isfinite(route_goal->point.y) ||
      !std::isfinite(route_goal->point.z) || route_goal->header.frame_id.empty()) {
    std_msgs::msg::String status;
    status.data = "REJECTED_INVALID_GOAL";
    planner_status_pub_->publish(status);
    return;
  }
  if (!is_graph_init_) {
    pending_goal_ = *route_goal;
    has_pending_goal_ = true;
    std_msgs::msg::String status;
    status.data = "GOAL_QUEUED_WAITING_FOR_GRAPH goal=" +
      std::to_string(route_goal->point.x) + "," +
      std::to_string(route_goal->point.y) + "," +
      std::to_string(route_goal->point.z);
    planner_status_pub_->publish(status);
    RCLCPP_WARN(nh_->get_logger(), "FARMaster: graph is not ready; caching the newest goal");
    return;
  }
  has_pending_goal_ = false;
  active_goal_stamp_ns_ =
    static_cast<std::int64_t>(route_goal->header.stamp.sec) * 1000000000LL +
    static_cast<std::int64_t>(route_goal->header.stamp.nanosec);
  Point3D goal_p(route_goal->point.x, route_goal->point.y, route_goal->point.z);
  const std::string goal_frame = route_goal->header.frame_id;
  if (!FARUtil::IsSameFrameID(goal_frame, master_params_.world_frame)) {
    // TransformPoint3DFrame() silently keeps the original coordinate on TF
    // failure; a controller route must never accept that as world-frame data.
    try {
      geometry_msgs::msg::PointStamped transformed;
      tf_buffer_->transform(*route_goal, transformed, master_params_.world_frame);
      goal_p = Point3D(transformed.point.x, transformed.point.y, transformed.point.z);
    } catch (const tf2::TransformException& error) {
      std_msgs::msg::String status;
      status.data = std::string("REJECTED_GOAL_TRANSFORM: ") + error.what();
      planner_status_pub_->publish(status);
      return;
    }
  }
  graph_planner_.UpdateGoal(goal_p);
  no_path_retry_count_ = 0U;
  FARUtil::Timer.start_time("Overall_executing", true);
  RCLCPP_INFO(
    nh_->get_logger(), "FARMaster: accepted goal (%.3f, %.3f, %.3f), stamp=%ld",
    goal_p.x, goal_p.y, goal_p.z, static_cast<long>(active_goal_stamp_ns_));
  // visualize original goal
  planner_viz_.VizPoint3D(goal_p, "original_goal", VizColor::RED, 1.5);
}

/* allocate static utility PointCloud pointer memory */
PointCloudPtr  FARUtil::surround_obs_cloud_  = PointCloudPtr(new pcl::PointCloud<PCLPoint>());
PointCloudPtr  FARUtil::surround_free_cloud_ = PointCloudPtr(new pcl::PointCloud<PCLPoint>());
PointCloudPtr  FARUtil::stack_new_cloud_     = PointCloudPtr(new pcl::PointCloud<PCLPoint>());
PointCloudPtr  FARUtil::cur_new_cloud_       = PointCloudPtr(new pcl::PointCloud<PCLPoint>());
PointCloudPtr  FARUtil::cur_dyobs_cloud_     = PointCloudPtr(new pcl::PointCloud<PCLPoint>());
PointCloudPtr  FARUtil::stack_dyobs_cloud_   = PointCloudPtr(new pcl::PointCloud<PCLPoint>());
PointCloudPtr  FARUtil::cur_scan_cloud_      = PointCloudPtr(new pcl::PointCloud<PCLPoint>());
PointCloudPtr  FARUtil::local_terrain_obs_   = PointCloudPtr(new pcl::PointCloud<PCLPoint>());
PointCloudPtr  FARUtil::local_terrain_free_  = PointCloudPtr(new pcl::PointCloud<PCLPoint>());
PointKdTreePtr FARUtil::kdtree_new_cloud_    = PointKdTreePtr(new pcl::KdTreeFLANN<PCLPoint>());
PointKdTreePtr FARUtil::kdtree_filter_cloud_ = PointKdTreePtr(new pcl::KdTreeFLANN<PCLPoint>());
/* init static utility values */
const float FARUtil::kEpsilon = 1e-7;
const float FARUtil::kINF     = std::numeric_limits<float>::max();
std::string FARUtil::worldFrameId;
float   FARUtil::kAngleNoise; 
Point3D FARUtil::robot_pos;
Point3D FARUtil::odom_pos;
Point3D FARUtil::map_origin;
Point3D FARUtil::free_odom_p;
float   FARUtil::robot_dim;
float   FARUtil::vehicle_height;
float   FARUtil::kLeafSize;
float   FARUtil::kHeightVoxel;
float   FARUtil::kNavClearDist;
float   FARUtil::kCellLength;
float   FARUtil::kCellHeight;
float   FARUtil::kNewPIThred;
float   FARUtil::kSensorRange;
float   FARUtil::kMarginDist;
float   FARUtil::kMarginHeight;
float   FARUtil::kTerrainRange;
float   FARUtil::kLocalPlanRange;
float   FARUtil::kFreeZ;
float   FARUtil::kVizRatio;
double  FARUtil::systemStartTime;
float   FARUtil::kObsDecayTime;
float   FARUtil::kNewDecayTime;
float   FARUtil::kNearDist;
float   FARUtil::kMatchDist;
float   FARUtil::kProjectDist;
int     FARUtil::kDyObsThred;
int     FARUtil::KNewPointC;
int     FARUtil::kObsInflate;
float   FARUtil::kTolerZ;
float   FARUtil::kAcceptAlign;
bool    FARUtil::IsStaticEnv;
bool    FARUtil::IsDebug;
bool    FARUtil::IsMultiLayer;
TimeMeasure FARUtil::Timer;

/* Global Graph */
DynamicGraphParams DynamicGraph::dg_params_;
NodePtrStack DynamicGraph::globalGraphNodes_;
std::size_t  DynamicGraph::id_tracker_;
std::unordered_map<std::size_t, NavNodePtr> DynamicGraph::idx_node_map_;
std::unordered_map<NavNodePtr, std::pair<int, std::unordered_set<NavNodePtr>>> DynamicGraph::out_contour_nodes_map_;

/* init static contour graph values */
CTNodeStack ContourGraph::polys_ctnodes_;
CTNodeStack ContourGraph::contour_graph_;
PolygonStack ContourGraph::contour_polygons_;
std::vector<PointPair> ContourGraph::global_contour_;
std::vector<PointPair> ContourGraph::unmatched_contour_;
std::vector<PointPair> ContourGraph::inactive_contour_;
std::vector<PointPair> ContourGraph::boundary_contour_;
std::vector<PointPair> ContourGraph::local_boundary_;
std::unordered_set<NavEdge, navedge_hash> ContourGraph::global_contour_set_;
std::unordered_set<NavEdge, navedge_hash> ContourGraph::boundary_contour_set_;

/* init terrain map values */
PointKdTreePtr MapHandler::kdtree_terrain_clould_;
std::vector<int> MapHandler::terrain_grid_occupy_list_;
std::vector<int> MapHandler::terrain_grid_traverse_list_;
std::unordered_set<int> MapHandler::neighbor_obs_indices_;
std::unordered_set<int> MapHandler::extend_obs_indices_;
std::unique_ptr<grid_ns::Grid<PointCloudPtr>> MapHandler::world_free_cloud_grid_;
std::unique_ptr<grid_ns::Grid<PointCloudPtr>> MapHandler::world_obs_cloud_grid_;
std::unique_ptr<grid_ns::Grid<std::vector<float>>> MapHandler::terrain_height_grid_;


int main(int argc, char** argv){
  rclcpp::init(argc, argv);
  
  auto far_planner_node = std::make_shared<FARMaster>();
  far_planner_node->Init();
  rclcpp::spin(far_planner_node->GetNodeHandle());

  rclcpp::shutdown();

  return 0;
}

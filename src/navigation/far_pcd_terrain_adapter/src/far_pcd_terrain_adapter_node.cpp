#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdint>
#include <limits>
#include <memory>
#include <queue>
#include <sstream>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <pcl/common/point_tests.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/bool.hpp>

#include "far_pcd_terrain_adapter/surface_height.hpp"

namespace far_pcd_terrain_adapter
{

using PointT = pcl::PointXYZI;
using CloudT = pcl::PointCloud<PointT>;

constexpr double kPi = 3.14159265358979323846;

struct XYKey
{
  int x{0};
  int y{0};

  bool operator==(const XYKey & other) const
  {
    return x == other.x && y == other.y;
  }
};

struct XYKeyHash
{
  std::size_t operator()(const XYKey & key) const noexcept
  {
    const std::size_t hx = std::hash<int>{}(key.x);
    const std::size_t hy = std::hash<int>{}(key.y);
    return hx ^ (hy + 0x9e3779b9U + (hx << 6U) + (hx >> 2U));
  }
};

struct DynamicVoxelKey
{
  int x{0};
  int y{0};
  int z{0};

  bool operator==(const DynamicVoxelKey & other) const
  {
    return x == other.x && y == other.y && z == other.z;
  }
};

struct DynamicVoxelKeyHash
{
  std::size_t operator()(const DynamicVoxelKey & key) const noexcept
  {
    const std::size_t hx = std::hash<int>{}(key.x);
    const std::size_t hy = std::hash<int>{}(key.y);
    const std::size_t hz = std::hash<int>{}(key.z);
    const std::size_t xy = hx ^ (hy + 0x9e3779b9U + (hx << 6U) + (hx >> 2U));
    return xy ^ (hz + 0x9e3779b9U + (xy << 6U) + (xy >> 2U));
  }
};

struct DynamicObstacleVoxel
{
  PointT point;
  int consecutive_hits{0};
  std::chrono::steady_clock::time_point last_seen{};
};

struct Column
{
  std::vector<std::uint32_t> point_indices;
  std::vector<float> z_values;
  std::vector<int> z_bins;
  std::vector<int> candidate_ids;
};

struct SurfaceCandidate
{
  XYKey key;
  float x{0.0F};
  float y{0.0F};
  float z{0.0F};
  int support_cells{0};
  int support_sectors{0};
};

struct NeighborOffset
{
  int dx{0};
  int dy{0};
  int sector{0};
  double distance{0.0};
};

struct OpenNode
{
  double score{0.0};
  double path_cost{0.0};
  int candidate_id{-1};

  bool operator>(const OpenNode & other) const
  {
    return score > other.score;
  }
};

class FarPcdTerrainAdapter : public rclcpp::Node
{
public:
  FarPcdTerrainAdapter()
  : Node("far_pcd_terrain_adapter")
  {
    readParameters();
    normalizeParameters();
    createInterfaces();
    buildNeighborOffsets();

    map_loaded_ = loadMapAndBuildSurfaces();
    if (map_loaded_) {
      publishStaticClouds();
      RCLCPP_INFO(
        get_logger(),
        "Layered PCD adapter ready: source=%zu columns=%zu surface_candidates=%zu",
        source_cloud_->size(), columns_.size(), candidates_.size());
    }

    const auto period = std::chrono::duration<double>(1.0 / publish_rate_hz_);
    timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(period),
      std::bind(&FarPcdTerrainAdapter::onTimer, this));
  }

private:
  using ColumnMap = std::unordered_map<XYKey, Column, XYKeyHash>;
  using GroundMap = std::unordered_map<XYKey, float, XYKeyHash>;

  void readParameters()
  {
    pcd_path_ = declare_parameter<std::string>("map.pcd_path", "");
    frame_id_ = declare_parameter<std::string>("map.frame_id", "map");
    source_voxel_size_ = declare_parameter<double>("map.source_voxel_size", 0.05);
    publish_full_map_ = declare_parameter<bool>("map.publish_full_map", true);
    display_voxel_size_ = declare_parameter<double>("map.display_voxel_size", 0.20);

    xy_resolution_ = declare_parameter<double>("surface.xy_resolution", 0.10);
    z_resolution_ = declare_parameter<double>("surface.z_resolution", 0.05);
    support_radius_ =
      declare_parameter<double>("surface.horizontal_support_radius", 0.30);
    support_z_tolerance_ =
      declare_parameter<double>("surface.support_z_tolerance", 0.10);
    min_support_cells_ = declare_parameter<int>("surface.min_support_cells", 8);
    min_support_sectors_ = declare_parameter<int>("surface.min_support_sectors", 3);
    candidate_min_separation_ =
      declare_parameter<double>("surface.candidate_min_separation", 0.35);
    neighbor_distance_ = declare_parameter<double>("surface.neighbor_distance", 0.22);
    max_height_delta_ = declare_parameter<double>("surface.max_height_delta", 0.12);
    max_slope_deg_ = declare_parameter<double>("surface.max_slope_deg", 30.0);
    slope_height_slack_ = declare_parameter<double>("surface.slope_height_slack", 0.04);
    stair_enabled_ = declare_parameter<bool>("surface.stair_enabled", false);
    stair_max_step_height_ =
      declare_parameter<double>("surface.stair_max_step_height", 0.22);
    stair_max_horizontal_gap_ =
      declare_parameter<double>("surface.stair_max_horizontal_gap", 0.18);

    robot_ground_offset_ =
      declare_parameter<double>("layer_tracking.robot_ground_offset", 0.62);
    sensor_offset_x_ =
      declare_parameter<double>("layer_tracking.sensor_offset_x", 0.0);
    sensor_offset_y_ =
      declare_parameter<double>("layer_tracking.sensor_offset_y", 0.0);
    seed_xy_radius_ = declare_parameter<double>("layer_tracking.seed_xy_radius", 0.40);
    seed_z_tolerance_ =
      declare_parameter<double>("layer_tracking.seed_z_tolerance", 0.30);
    search_below_min_ =
      declare_parameter<double>("layer_tracking.search_below_min", 0.35);
    search_below_max_ =
      declare_parameter<double>("layer_tracking.search_below_max", 0.90);
    layer_switch_hysteresis_ =
      declare_parameter<double>("layer_tracking.layer_switch_hysteresis", 0.25);
    max_height_from_seed_when_stairs_disabled_ = declare_parameter<double>(
      "layer_tracking.max_height_from_seed_when_stairs_disabled", 0.20);
    local_radius_ = declare_parameter<double>("layer_tracking.local_radius", 8.0);
    stable_global_terrain_ =
      declare_parameter<bool>("layer_tracking.stable_global_terrain", false);
    ground_fill_radius_ =
      declare_parameter<double>("layer_tracking.ground_fill_radius", 0.25);

    obstacle_min_height_ =
      declare_parameter<double>("obstacle.min_height_above_ground", 0.25);
    obstacle_max_height_ =
      declare_parameter<double>("obstacle.max_height_above_ground", 1.20);
    ground_below_tolerance_ =
      declare_parameter<double>("obstacle.ground_below_tolerance", 0.12);
    min_points_per_column_ =
      declare_parameter<int>("obstacle.min_points_per_column", 3);
    min_obstacle_points_ =
      declare_parameter<int>("obstacle.min_obstacle_points", 4);
    min_obstacle_ratio_ =
      declare_parameter<double>("obstacle.min_obstacle_ratio", 0.15);
    obstacle_column_max_samples_ =
      declare_parameter<int>("obstacle.column_max_samples", 2);
    unknown_is_obstacle_ =
      declare_parameter<bool>("obstacle.unknown_is_obstacle", false);

    publish_rate_hz_ = declare_parameter<double>("runtime.publish_rate_hz", 2.5);
    recompute_distance_ = declare_parameter<double>("runtime.recompute_distance", 0.05);
    recompute_height_ = declare_parameter<double>("runtime.recompute_height", 0.03);

    goal_snap_enabled_ = declare_parameter<bool>("goal.enable_surface_snap", true);
    raw_goal_topic_ = declare_parameter<std::string>(
      "goal.raw_topic", "/far_pcd_terrain_adapter/raw_goal");
    output_goal_topic_ = declare_parameter<std::string>("goal.output_topic", "/goal_point");
    goal_snap_radius_ = declare_parameter<double>("goal.snap_radius", 0.60);
    goal_max_vertical_error_ =
      declare_parameter<double>("goal.max_vertical_error", 0.45);
    final_goal_topic_ = declare_parameter<std::string>(
      "goal.final_topic", "/far_offline/final_goal");

    global_route_enabled_ = declare_parameter<bool>("global_route.enabled", true);
    planar_tracking_ = declare_parameter<bool>("global_route.planar_tracking", false);
    stage_distance_ = declare_parameter<double>("global_route.stage_distance", 2.0);
    stage_retry_timeout_sec_ =
      declare_parameter<double>("global_route.stage_retry_timeout_sec", 2.0);
    stage_trial_distances_ = declare_parameter<std::vector<double>>(
      "global_route.stage_trial_distances", {stage_distance_, 1.0, 3.0, 4.0, 5.0});
    stage_reached_tolerance_ =
      declare_parameter<double>("global_route.stage_reached_tolerance", 0.55);
    final_reached_tolerance_ =
      declare_parameter<double>("global_route.final_reached_tolerance", 0.30);
    body_clearance_radius_ =
      declare_parameter<double>("global_route.body_clearance_radius", 0.10);
    preferred_clearance_radius_ =
      declare_parameter<double>("global_route.preferred_clearance_radius", 0.325);
    proximity_cost_weight_ =
      declare_parameter<double>("global_route.proximity_cost_weight", 3.0);
    goal_snap_cost_weight_ =
      declare_parameter<double>("global_route.goal_snap_cost_weight", 5.0);
    start_snap_radius_ =
      declare_parameter<double>("global_route.start_snap_radius", 0.60);
    global_unknown_is_blocked_ =
      declare_parameter<bool>("global_route.unknown_is_blocked", false);
    vertical_cost_weight_ =
      declare_parameter<double>("global_route.vertical_cost_weight", 2.0);
    route_visualization_height_ =
      declare_parameter<double>("global_route.visualization_height", 0.08);
    publish_guide_waypoint_ =
      declare_parameter<bool>("global_route.publish_guide_waypoint", false);

    // 实时点云不直接改写静态 PCD。只有无法在静态 PCD 中找到对应三维回波的
    // 局部障碍，才进入带寿命的分层动态覆盖层并触发全局 A* 重规划。
    dynamic_obstacles_enabled_ =
      declare_parameter<bool>("dynamic_obstacles.enabled", true);
    dynamic_obstacle_topic_ = declare_parameter<std::string>(
      "dynamic_obstacles.input_topic", "/terrain_map");
    dynamic_obstacle_height_threshold_ = declare_parameter<double>(
      "dynamic_obstacles.obstacle_height_threshold", 0.30);
    dynamic_min_height_above_surface_ = declare_parameter<double>(
      "dynamic_obstacles.minimum_height_above_surface", 0.25);
    dynamic_max_height_above_surface_ = declare_parameter<double>(
      "dynamic_obstacles.maximum_height_above_surface", 1.20);
    dynamic_observation_radius_ = declare_parameter<double>(
      "dynamic_obstacles.observation_radius", 6.0);
    dynamic_self_filter_radius_ = declare_parameter<double>(
      "dynamic_obstacles.self_filter_radius", 0.25);
    dynamic_voxel_size_ = declare_parameter<double>(
      "dynamic_obstacles.voxel_size", 0.10);
    dynamic_confirmation_frames_ = declare_parameter<int>(
      "dynamic_obstacles.confirmation_frames", 2);
    dynamic_confirmation_max_gap_sec_ = declare_parameter<double>(
      "dynamic_obstacles.confirmation_max_gap_sec", 0.60);
    dynamic_persistence_sec_ = declare_parameter<double>(
      "dynamic_obstacles.persistence_sec", 6.0);
    dynamic_static_match_radius_ = declare_parameter<double>(
      "dynamic_obstacles.static_match_radius", 0.18);
    dynamic_static_match_z_tolerance_ = declare_parameter<double>(
      "dynamic_obstacles.static_match_z_tolerance", 0.15);
    dynamic_clearance_radius_ = declare_parameter<double>(
      "dynamic_obstacles.clearance_radius", 0.25);
    dynamic_replan_min_interval_sec_ = declare_parameter<double>(
      "dynamic_obstacles.replan_min_interval_sec", 0.50);
    dynamic_replan_retry_sec_ = declare_parameter<double>(
      "dynamic_obstacles.replan_retry_sec", 1.0);

    odom_topic_ = declare_parameter<std::string>("topics.odometry", "/state_estimation");
    terrain_topic_ = declare_parameter<std::string>(
      "topics.terrain_cloud", "/far_pcd_terrain_adapter/terrain_cloud");
    terrain_local_topic_ = declare_parameter<std::string>(
      "topics.terrain_local_cloud", "/far_pcd_terrain_adapter/terrain_local_cloud");
    full_map_topic_ = declare_parameter<std::string>(
      "topics.full_map", "/far_pcd_terrain_adapter/full_map");
    candidates_debug_topic_ = declare_parameter<std::string>(
      "topics.surface_candidates_debug",
      "/far_pcd_terrain_adapter/surface_candidates_debug");
    selected_ground_topic_ = declare_parameter<std::string>(
      "topics.selected_ground_debug", "/far_pcd_terrain_adapter/selected_ground_debug");
    free_debug_topic_ = declare_parameter<std::string>(
      "topics.free_debug", "/far_pcd_terrain_adapter/free_debug");
    obstacle_debug_topic_ = declare_parameter<std::string>(
      "topics.obstacle_debug", "/far_pcd_terrain_adapter/obstacle_debug");
    unknown_debug_topic_ = declare_parameter<std::string>(
      "topics.unknown_debug", "/far_pcd_terrain_adapter/unknown_debug");
    snapped_goal_debug_topic_ = declare_parameter<std::string>(
      "topics.snapped_goal_debug", "/far_pcd_terrain_adapter/goal_on_surface");
    global_guide_path_topic_ = declare_parameter<std::string>(
      "topics.global_guide_path", "/far_pcd_terrain_adapter/global_guide_path");
    blocked_candidates_topic_ = declare_parameter<std::string>(
      "topics.blocked_candidates_debug",
      "/far_pcd_terrain_adapter/blocked_candidates_debug");
    status_topic_ = declare_parameter<std::string>(
      "topics.status", "/far_pcd_terrain_adapter/status");
    far_status_topic_ = declare_parameter<std::string>(
      "topics.far_status", "/far_planner/status");
    guide_waypoint_topic_ = declare_parameter<std::string>(
      "topics.guide_waypoint", "/way_point");
    dynamic_obstacles_debug_topic_ = declare_parameter<std::string>(
      "topics.dynamic_obstacles_debug",
      "/far_pcd_terrain_adapter/dynamic_obstacles_debug");
    dynamic_blocked_candidates_topic_ = declare_parameter<std::string>(
      "topics.dynamic_blocked_candidates_debug",
      "/far_pcd_terrain_adapter/dynamic_blocked_candidates_debug");
  }

  void normalizeParameters()
  {
    // 0 表示保留全部有限点；只拒绝没有意义的负体素尺寸。
    source_voxel_size_ = std::max(0.0, source_voxel_size_);
    display_voxel_size_ = std::max(0.0, display_voxel_size_);
    xy_resolution_ = std::max(0.03, xy_resolution_);
    z_resolution_ = std::max(0.02, z_resolution_);
    support_radius_ = std::max(xy_resolution_, support_radius_);
    support_z_tolerance_ = std::max(z_resolution_, support_z_tolerance_);
    min_support_cells_ = std::max(1, min_support_cells_);
    min_support_sectors_ = std::clamp(min_support_sectors_, 1, 8);
    candidate_min_separation_ = std::max(z_resolution_, candidate_min_separation_);
    neighbor_distance_ = std::max(xy_resolution_, neighbor_distance_);
    max_height_delta_ = std::max(0.0, max_height_delta_);
    max_slope_deg_ = std::clamp(max_slope_deg_, 0.0, 80.0);
    slope_height_slack_ = std::max(0.0, slope_height_slack_);
    stair_max_step_height_ = std::max(max_height_delta_, stair_max_step_height_);
    stair_max_horizontal_gap_ = std::max(xy_resolution_, stair_max_horizontal_gap_);
    seed_xy_radius_ = std::max(xy_resolution_, seed_xy_radius_);
    seed_z_tolerance_ = std::max(z_resolution_, seed_z_tolerance_);
    search_below_min_ = std::max(0.0, search_below_min_);
    search_below_max_ = std::max(search_below_min_ + z_resolution_, search_below_max_);
    max_height_from_seed_when_stairs_disabled_ = std::max(
      z_resolution_, max_height_from_seed_when_stairs_disabled_);
    local_radius_ = std::max(1.0, local_radius_);
    ground_fill_radius_ = std::max(0.0, ground_fill_radius_);
    obstacle_min_height_ = std::max(z_resolution_, obstacle_min_height_);
    obstacle_max_height_ = std::max(obstacle_min_height_, obstacle_max_height_);
    ground_below_tolerance_ = std::max(0.0, ground_below_tolerance_);
    min_points_per_column_ = std::max(1, min_points_per_column_);
    min_obstacle_points_ = std::max(1, min_obstacle_points_);
    min_obstacle_ratio_ = std::clamp(min_obstacle_ratio_, 0.0, 1.0);
    obstacle_column_max_samples_ = std::max(0, obstacle_column_max_samples_);
    publish_rate_hz_ = std::max(0.2, publish_rate_hz_);
    recompute_distance_ = std::max(0.0, recompute_distance_);
    recompute_height_ = std::max(0.0, recompute_height_);
    goal_snap_radius_ = std::max(xy_resolution_, goal_snap_radius_);
    goal_max_vertical_error_ = std::max(z_resolution_, goal_max_vertical_error_);
    stage_distance_ = std::clamp(stage_distance_, 0.5, std::max(0.5, local_radius_ - 1.0));
    stage_retry_timeout_sec_ = std::max(0.5, stage_retry_timeout_sec_);
    stage_reached_tolerance_ = std::max(0.10, stage_reached_tolerance_);
    if (stage_trial_distances_.empty()) {
      stage_trial_distances_.push_back(stage_distance_);
    } else {
      stage_trial_distances_.front() = stage_distance_;
    }
    const double maximum_stage_distance = std::max(0.30, local_radius_ - 1.0);
    const double minimum_stage_distance = std::min(
      maximum_stage_distance, stage_reached_tolerance_ + xy_resolution_);
    for (double & distance : stage_trial_distances_) {
      distance = std::clamp(distance, minimum_stage_distance, maximum_stage_distance);
    }
    final_reached_tolerance_ = std::max(0.05, final_reached_tolerance_);
    body_clearance_radius_ = std::max(0.0, body_clearance_radius_);
    preferred_clearance_radius_ = std::max(body_clearance_radius_, preferred_clearance_radius_);
    proximity_cost_weight_ = std::max(0.0, proximity_cost_weight_);
    goal_snap_cost_weight_ = std::max(0.0, goal_snap_cost_weight_);
    start_snap_radius_ = std::max(seed_xy_radius_, start_snap_radius_);
    vertical_cost_weight_ = std::max(0.0, vertical_cost_weight_);
    route_visualization_height_ = std::max(0.0, route_visualization_height_);
    dynamic_obstacle_height_threshold_ = std::max(0.0, dynamic_obstacle_height_threshold_);
    dynamic_min_height_above_surface_ = std::max(0.0, dynamic_min_height_above_surface_);
    dynamic_max_height_above_surface_ = std::max(
      dynamic_min_height_above_surface_ + z_resolution_, dynamic_max_height_above_surface_);
    dynamic_observation_radius_ = std::max(1.0, dynamic_observation_radius_);
    dynamic_self_filter_radius_ = std::max(0.0, dynamic_self_filter_radius_);
    dynamic_voxel_size_ = std::max(0.05, dynamic_voxel_size_);
    dynamic_confirmation_frames_ = std::max(1, dynamic_confirmation_frames_);
    dynamic_confirmation_max_gap_sec_ = std::max(0.10, dynamic_confirmation_max_gap_sec_);
    dynamic_persistence_sec_ = std::max(
      dynamic_confirmation_max_gap_sec_, dynamic_persistence_sec_);
    dynamic_static_match_radius_ = std::max(0.0, dynamic_static_match_radius_);
    dynamic_static_match_z_tolerance_ = std::max(
      z_resolution_, dynamic_static_match_z_tolerance_);
    dynamic_clearance_radius_ = std::max(xy_resolution_, dynamic_clearance_radius_);
    dynamic_replan_min_interval_sec_ = std::max(0.10, dynamic_replan_min_interval_sec_);
    dynamic_replan_retry_sec_ = std::max(
      dynamic_replan_min_interval_sec_, dynamic_replan_retry_sec_);

    if (raw_goal_topic_ == output_goal_topic_) {
      goal_snap_enabled_ = false;
      RCLCPP_ERROR(
        get_logger(),
        "goal.raw_topic and goal.output_topic are identical; goal snap is disabled to avoid a loop");
    }
  }

  void createInterfaces()
  {
    const auto cloud_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    terrain_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(terrain_topic_, cloud_qos);
    terrain_local_pub_ =
      create_publisher<sensor_msgs::msg::PointCloud2>(terrain_local_topic_, cloud_qos);
    full_map_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(full_map_topic_, cloud_qos);
    candidates_debug_pub_ =
      create_publisher<sensor_msgs::msg::PointCloud2>(candidates_debug_topic_, cloud_qos);
    selected_ground_pub_ =
      create_publisher<sensor_msgs::msg::PointCloud2>(selected_ground_topic_, cloud_qos);
    free_debug_pub_ =
      create_publisher<sensor_msgs::msg::PointCloud2>(free_debug_topic_, cloud_qos);
    obstacle_debug_pub_ =
      create_publisher<sensor_msgs::msg::PointCloud2>(obstacle_debug_topic_, cloud_qos);
    unknown_debug_pub_ =
      create_publisher<sensor_msgs::msg::PointCloud2>(unknown_debug_topic_, cloud_qos);
    blocked_candidates_pub_ =
      create_publisher<sensor_msgs::msg::PointCloud2>(blocked_candidates_topic_, cloud_qos);
    dynamic_obstacles_debug_pub_ =
      create_publisher<sensor_msgs::msg::PointCloud2>(dynamic_obstacles_debug_topic_, cloud_qos);
    dynamic_blocked_candidates_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      dynamic_blocked_candidates_topic_, cloud_qos);
    global_guide_path_pub_ =
      create_publisher<nav_msgs::msg::Path>(global_guide_path_topic_, cloud_qos);
    status_pub_ = create_publisher<std_msgs::msg::String>(status_topic_, cloud_qos);

    const auto goal_qos = rclcpp::QoS(rclcpp::KeepLast(10)).reliable().transient_local();
    const auto goal_input_qos =
      rclcpp::QoS(rclcpp::KeepLast(10)).reliable().durability_volatile();
    goal_pub_ = create_publisher<geometry_msgs::msg::PointStamped>(output_goal_topic_, goal_qos);
    final_goal_pub_ =
      create_publisher<geometry_msgs::msg::PointStamped>(final_goal_topic_, goal_qos);
    snapped_goal_debug_pub_ =
      create_publisher<geometry_msgs::msg::PointStamped>(snapped_goal_debug_topic_, goal_qos);
    if (publish_guide_waypoint_) {
      guide_waypoint_pub_ =
        create_publisher<geometry_msgs::msg::PointStamped>(guide_waypoint_topic_, goal_qos);
    }

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      odom_topic_, rclcpp::SensorDataQoS(),
      std::bind(&FarPcdTerrainAdapter::onOdometry, this, std::placeholders::_1));
    if (stable_global_terrain_) {
      ready_sub_ = create_subscription<std_msgs::msg::Bool>(
        "/localization_ready", rclcpp::QoS(10).reliable(),
        [this](const std_msgs::msg::Bool::SharedPtr message) {
          if (!message->data) {
            if (localization_ready_ || local_cache_ready_) {
              invalidateStableTerrain();
            }
            localization_ready_ = false;
            wait_for_unready_ = false;
          } else if (!localization_ready_ && !wait_for_unready_) {
            invalidateStableTerrain();
            localization_ready_ = true;
            odom_stamp_fence_ = now().seconds();
          }
        });
      initial_pose_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
        "/initialpose", rclcpp::QoS(10).reliable(),
        [this](const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr message) {
          const auto & frame = message->header.frame_id;
          if (!frame.empty() && frame != frame_id_ && frame != "/" + frame_id_) {
            return;
          }
          invalidateStableTerrain();
          localization_ready_ = false;
          // A queued old true heartbeat cannot freeze the previous transform's layer.
          wait_for_unready_ = true;
        });
      // /go2_ground_nav/reset_navigation clears goals, not the localized map epoch.
    }
    raw_goal_sub_ = create_subscription<geometry_msgs::msg::PointStamped>(
      raw_goal_topic_, goal_input_qos,
      std::bind(&FarPcdTerrainAdapter::onRawGoal, this, std::placeholders::_1));
    far_status_sub_ = create_subscription<std_msgs::msg::String>(
      far_status_topic_, cloud_qos,
      std::bind(&FarPcdTerrainAdapter::onFarStatus, this, std::placeholders::_1));
    if (dynamic_obstacles_enabled_) {
      dynamic_obstacle_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        dynamic_obstacle_topic_, rclcpp::SensorDataQoS(),
        std::bind(&FarPcdTerrainAdapter::onDynamicObstacleCloud, this, std::placeholders::_1));
    }
  }

  static int countBits(std::uint8_t value)
  {
    int count = 0;
    while (value != 0U) {
      count += static_cast<int>(value & 1U);
      value >>= 1U;
    }
    return count;
  }

  int angularSector(int dx, int dy) const
  {
    double angle = std::atan2(static_cast<double>(dy), static_cast<double>(dx));
    if (angle < 0.0) {
      angle += 2.0 * kPi;
    }
    return std::min(7, static_cast<int>(std::floor(angle * 8.0 / (2.0 * kPi))));
  }

  std::vector<NeighborOffset> makeOffsets(double radius, bool include_center) const
  {
    std::vector<NeighborOffset> offsets;
    const int cells = std::max(0, static_cast<int>(std::ceil(radius / xy_resolution_)));
    for (int dx = -cells; dx <= cells; ++dx) {
      for (int dy = -cells; dy <= cells; ++dy) {
        if (!include_center && dx == 0 && dy == 0) {
          continue;
        }
        const double distance = std::hypot(
          static_cast<double>(dx) * xy_resolution_,
          static_cast<double>(dy) * xy_resolution_);
        if (distance > radius + 1e-6) {
          continue;
        }
        NeighborOffset offset;
        offset.dx = dx;
        offset.dy = dy;
        offset.distance = distance;
        offset.sector = dx == 0 && dy == 0 ? 0 : angularSector(dx, dy);
        offsets.push_back(offset);
      }
    }
    return offsets;
  }

  void buildNeighborOffsets()
  {
    support_offsets_ = makeOffsets(support_radius_, false);
    connectivity_offsets_ = makeOffsets(neighbor_distance_, false);
    fill_offsets_ = makeOffsets(ground_fill_radius_, true);
    collision_offsets_ = makeOffsets(preferred_clearance_radius_, true);
    dynamic_collision_offsets_ = makeOffsets(dynamic_clearance_radius_, true);
    std::sort(
      fill_offsets_.begin(), fill_offsets_.end(),
      [](const NeighborOffset & first, const NeighborOffset & second) {
        return first.distance < second.distance;
      });
    std::sort(
      collision_offsets_.begin(), collision_offsets_.end(),
      [](const NeighborOffset & first, const NeighborOffset & second) {
        return first.distance < second.distance;
      });
    std::sort(
      dynamic_collision_offsets_.begin(), dynamic_collision_offsets_.end(),
      [](const NeighborOffset & first, const NeighborOffset & second) {
        return first.distance < second.distance;
      });
  }

  CloudT::Ptr downsample(const CloudT::ConstPtr & input, double leaf) const
  {
    CloudT::Ptr output(new CloudT());
    if (!input || input->empty()) {
      return output;
    }

    if (leaf > 1e-6) {
      pcl::VoxelGrid<PointT> voxel;
      voxel.setInputCloud(input);
      voxel.setLeafSize(
        static_cast<float>(leaf), static_cast<float>(leaf), static_cast<float>(leaf));
      voxel.filter(*output);
    } else {
      *output = *input;
    }

    CloudT::Ptr finite(new CloudT());
    finite->points.reserve(output->size());
    for (const auto & point : output->points) {
      if (pcl::isFinite(point)) {
        finite->points.push_back(point);
      }
    }
    finite->width = static_cast<std::uint32_t>(finite->size());
    finite->height = 1U;
    finite->is_dense = true;
    return finite;
  }

  bool loadMapAndBuildSurfaces()
  {
    if (pcd_path_.empty()) {
      current_status_ = "MAP_LOAD_FAILED reason=empty_pcd_path";
      RCLCPP_ERROR(get_logger(), "map.pcd_path is empty");
      publishStatus();
      return false;
    }

    CloudT::Ptr raw(new CloudT());
    RCLCPP_INFO(get_logger(), "Loading layered PCD: %s", pcd_path_.c_str());
    if (pcl::io::loadPCDFile<PointT>(pcd_path_, *raw) != 0 || raw->empty()) {
      current_status_ = "MAP_LOAD_FAILED reason=pcd_read_failed path=" + pcd_path_;
      RCLCPP_ERROR(get_logger(), "Failed to load PCD: %s", pcd_path_.c_str());
      publishStatus();
      return false;
    }

    if (source_voxel_size_ > 1e-6) {
      RCLCPP_INFO(
        get_logger(), "PCD loaded: raw_points=%zu; applying %.3f m XYZ voxel filter",
        raw->size(), source_voxel_size_);
    } else {
      RCLCPP_INFO(
        get_logger(), "PCD loaded: raw_points=%zu; XYZ voxel downsampling is disabled",
        raw->size());
    }
    source_cloud_ = downsample(raw, source_voxel_size_);
    raw.reset();
    if (source_cloud_->empty()) {
      current_status_ = "MAP_LOAD_FAILED reason=empty_after_xyz_preprocessing";
      RCLCPP_ERROR(get_logger(), "PCD is empty after XYZ preprocessing");
      publishStatus();
      return false;
    }

    if (publish_full_map_) {
      const CloudT::Ptr display = downsample(source_cloud_, display_voxel_size_);
      full_map_msg_ = cloudToMessage(*display);
    }

    RCLCPP_INFO(
      get_logger(), "Building multi-height columns from %zu filtered points", source_cloud_->size());
    buildColumns();
    buildSurfaceCandidates();
    if (candidates_.empty()) {
      current_status_ = "MAP_LOAD_FAILED reason=no_supported_surface_candidates";
      RCLCPP_ERROR(get_logger(), "No horizontally supported surface candidates were found");
      publishStatus();
      return false;
    }

    CloudT candidate_cloud;
    candidate_cloud.points.reserve(candidates_.size());
    for (const auto & candidate : candidates_) {
      PointT point;
      point.x = candidate.x;
      point.y = candidate.y;
      point.z = candidate.z;
      point.intensity = 0.0F;
      candidate_cloud.points.push_back(point);
    }
    finalizeCloud(candidate_cloud);
    candidates_debug_msg_ = cloudToMessage(candidate_cloud);

    std::ostringstream status;
    status << "MAP_READY source_points=" << source_cloud_->size()
           << " xy_columns=" << columns_.size()
           << " surface_candidates=" << candidates_.size();
    current_status_ = status.str();
    publishStatus();
    return true;
  }

  XYKey keyOf(float x, float y) const
  {
    return XYKey{
      static_cast<int>(std::floor(static_cast<double>(x) / xy_resolution_)),
      static_cast<int>(std::floor(static_cast<double>(y) / xy_resolution_))};
  }

  int zBinOf(float z) const
  {
    return static_cast<int>(std::floor(static_cast<double>(z) / z_resolution_));
  }

  float centerX(const XYKey & key) const
  {
    return static_cast<float>((static_cast<double>(key.x) + 0.5) * xy_resolution_);
  }

  float centerY(const XYKey & key) const
  {
    return static_cast<float>((static_cast<double>(key.y) + 0.5) * xy_resolution_);
  }

  void buildColumns()
  {
    columns_.clear();
    columns_.reserve(source_cloud_->size() / 3U + 1U);
    for (std::uint32_t index = 0; index < source_cloud_->size(); ++index) {
      const auto & point = source_cloud_->points[index];
      columns_[keyOf(point.x, point.y)].point_indices.push_back(index);
    }

    for (auto & entry : columns_) {
      auto & values = entry.second.z_values;
      auto & bins = entry.second.z_bins;
      values.reserve(entry.second.point_indices.size());
      bins.reserve(entry.second.point_indices.size());
      for (const auto index : entry.second.point_indices) {
        const float z = source_cloud_->points[index].z;
        values.push_back(z);
        bins.push_back(zBinOf(z));
      }
      std::sort(values.begin(), values.end());
      std::sort(bins.begin(), bins.end());
      bins.erase(std::unique(bins.begin(), bins.end()), bins.end());
    }
  }

  bool hasBinNear(const Column & column, int target_bin, int tolerance_bins) const
  {
    const int lower = target_bin - tolerance_bins;
    const auto iterator = std::lower_bound(column.z_bins.begin(), column.z_bins.end(), lower);
    return iterator != column.z_bins.end() && *iterator <= target_bin + tolerance_bins;
  }

  void buildSurfaceCandidates()
  {
    struct SupportedBin
    {
      int z_bin{0};
      int support_cells{0};
      int support_sectors{0};
    };

    candidates_.clear();
    candidates_.reserve(columns_.size());
    const int tolerance_bins = std::max(
      1, static_cast<int>(std::ceil(support_z_tolerance_ / z_resolution_)));

    for (auto & entry : columns_) {
      const XYKey key = entry.first;
      Column & column = entry.second;
      std::vector<SupportedBin> supported;
      supported.reserve(column.z_bins.size());

      for (const int z_bin : column.z_bins) {
        int support_cells = 0;
        std::uint8_t sector_mask = 0U;
        for (const auto & offset : support_offsets_) {
          const auto neighbor = columns_.find(XYKey{key.x + offset.dx, key.y + offset.dy});
          if (neighbor == columns_.end() ||
            !hasBinNear(neighbor->second, z_bin, tolerance_bins))
          {
            continue;
          }
          ++support_cells;
          sector_mask = static_cast<std::uint8_t>(
            sector_mask | static_cast<std::uint8_t>(1U << offset.sector));
        }
        const int support_sectors = countBits(sector_mask);
        if (support_cells >= min_support_cells_ && support_sectors >= min_support_sectors_) {
          supported.push_back(SupportedBin{z_bin, support_cells, support_sectors});
        }
      }

      if (supported.empty()) {
        continue;
      }

      auto add_best_candidate = [this, &key, &column, &supported](std::size_t first, std::size_t last) {
          std::size_t best = first;
          for (std::size_t index = first + 1U; index < last; ++index) {
            const int score = supported[index].support_cells * 16 + supported[index].support_sectors;
            const int best_score =
              supported[best].support_cells * 16 + supported[best].support_sectors;
            if (score > best_score) {
              best = index;
            }
          }
          SurfaceCandidate candidate;
          candidate.key = key;
          candidate.x = centerX(key);
          candidate.y = centerY(key);
          candidate.z = measuredHeightInBin(
            column.z_values, supported[best].z_bin, z_resolution_);
          candidate.support_cells = supported[best].support_cells;
          candidate.support_sectors = supported[best].support_sectors;
          const int candidate_id = static_cast<int>(candidates_.size());
          candidates_.push_back(candidate);
          column.candidate_ids.push_back(candidate_id);
        };

      std::size_t cluster_first = 0U;
      for (std::size_t index = 1U; index < supported.size(); ++index) {
        const double gap = static_cast<double>(
          supported[index].z_bin - supported[index - 1U].z_bin) * z_resolution_;
        if (gap >= candidate_min_separation_) {
          add_best_candidate(cluster_first, index);
          cluster_first = index;
        }
      }
      add_best_candidate(cluster_first, supported.size());
    }
  }

  static void finalizeCloud(CloudT & cloud)
  {
    cloud.width = static_cast<std::uint32_t>(cloud.size());
    cloud.height = 1U;
    cloud.is_dense = false;
  }

  sensor_msgs::msg::PointCloud2 cloudToMessage(const CloudT & cloud) const
  {
    sensor_msgs::msg::PointCloud2 message;
    pcl::toROSMsg(cloud, message);
    message.header.frame_id = frame_id_;
    message.header.stamp = now();
    return message;
  }

  void publishStaticClouds()
  {
    const auto stamp = now();
    if (publish_full_map_ && !full_map_msg_.data.empty()) {
      full_map_msg_.header.stamp = stamp;
      full_map_pub_->publish(full_map_msg_);
    }
    candidates_debug_msg_.header.stamp = stamp;
    candidates_debug_pub_->publish(candidates_debug_msg_);
  }

  void invalidateStableTerrain()
  {
    local_cache_ready_ = false;
    odom_ready_ = false;
    has_last_seed_ = false;
    CloudT empty;
    finalizeCloud(empty);
    terrain_msg_ = cloudToMessage(empty);
    selected_ground_msg_ = terrain_msg_;
    free_debug_msg_ = terrain_msg_;
    obstacle_debug_msg_ = terrain_msg_;
    unknown_debug_msg_ = terrain_msg_;
    publishLocalClouds();
  }

  void onOdometry(const nav_msgs::msg::Odometry::SharedPtr message)
  {
    if (stable_global_terrain_) {
      const auto & frame = message->header.frame_id;
      const auto & position = message->pose.pose.position;
      const auto & q = message->pose.pose.orientation;
      if (!localization_ready_ || wait_for_unready_ ||
        (frame != frame_id_ && frame != "/" + frame_id_) ||
        rclcpp::Time(message->header.stamp).seconds() <= odom_stamp_fence_ ||
        !std::isfinite(position.x) || !std::isfinite(position.y) ||
        !std::isfinite(position.z) || !std::isfinite(q.x) || !std::isfinite(q.y) ||
        !std::isfinite(q.z) || !std::isfinite(q.w) ||
        q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w < 1e-6)
      {
        return;
      }
    }
    // /state_estimation 表示雷达参考点，而 localPlanner/pathFollower 均以机器狗
    // 机身中心计算目标距离。这里使用完全相同的外参换算，否则全局规划器会在
    // 雷达到达目标时提前约 sensor_offset_x 宣布 GOAL_REACHED。
    const auto & orientation = message->pose.pose.orientation;
    const double sin_yaw = 2.0 * (
      orientation.w * orientation.z + orientation.x * orientation.y);
    const double cos_yaw = 1.0 - 2.0 * (
      orientation.y * orientation.y + orientation.z * orientation.z);
    const double yaw = std::atan2(sin_yaw, cos_yaw);
    odom_x_ = message->pose.pose.position.x - std::cos(yaw) * sensor_offset_x_ +
      std::sin(yaw) * sensor_offset_y_;
    odom_y_ = message->pose.pose.position.y - std::sin(yaw) * sensor_offset_x_ -
      std::cos(yaw) * sensor_offset_y_;
    odom_z_ = message->pose.pose.position.z;
    odom_ready_ = true;
  }

  DynamicVoxelKey dynamicVoxelKeyOf(const PointT & point) const
  {
    return DynamicVoxelKey{
      static_cast<int>(std::floor(static_cast<double>(point.x) / dynamic_voxel_size_)),
      static_cast<int>(std::floor(static_cast<double>(point.y) / dynamic_voxel_size_)),
      static_cast<int>(std::floor(static_cast<double>(point.z) / dynamic_voxel_size_))};
  }

  bool matchesStaticGeometry(const PointT & point) const
  {
    if (dynamic_static_match_radius_ <= 1.0e-6) {
      return false;
    }
    const XYKey center = keyOf(point.x, point.y);
    const int cells = static_cast<int>(
      std::ceil(dynamic_static_match_radius_ / xy_resolution_));
    for (int dx = -cells; dx <= cells; ++dx) {
      for (int dy = -cells; dy <= cells; ++dy) {
        const XYKey key{center.x + dx, center.y + dy};
        const double xy_distance = std::hypot(
          static_cast<double>(centerX(key)) - point.x,
          static_cast<double>(centerY(key)) - point.y);
        if (xy_distance > dynamic_static_match_radius_) {
          continue;
        }
        const auto column = columns_.find(key);
        if (column == columns_.end()) {
          continue;
        }
        const auto lower = std::lower_bound(
          column->second.z_values.begin(), column->second.z_values.end(),
          point.z - static_cast<float>(dynamic_static_match_z_tolerance_));
        if (lower != column->second.z_values.end() &&
          std::abs(static_cast<double>(*lower) - point.z) <=
          dynamic_static_match_z_tolerance_)
        {
          return true;
        }
      }
    }
    return false;
  }

  void onDynamicObstacleCloud(const sensor_msgs::msg::PointCloud2::SharedPtr message)
  {
    if (!dynamic_obstacles_enabled_ || !map_loaded_ || !odom_ready_) {
      return;
    }
    const std::string cloud_frame = message->header.frame_id.empty() ?
      frame_id_ : message->header.frame_id;
    if (cloud_frame != frame_id_) {
      dynamic_frame_error_ = "expected=" + frame_id_ + " received=" + cloud_frame;
      return;
    }
    dynamic_frame_error_.clear();

    CloudT cloud;
    pcl::fromROSMsg(*message, cloud);
    const auto observation_time = std::chrono::steady_clock::now();
    std::unordered_set<DynamicVoxelKey, DynamicVoxelKeyHash> observed_voxels;
    observed_voxels.reserve(cloud.size() + 1U);
    std::size_t obstacle_points = 0U;
    std::size_t static_matches = 0U;

    for (const auto & point : cloud.points) {
      if (!pcl::isFinite(point) ||
        static_cast<double>(point.intensity) <= dynamic_obstacle_height_threshold_)
      {
        continue;
      }
      const double distance = std::hypot(
        static_cast<double>(point.x) - odom_x_,
        static_cast<double>(point.y) - odom_y_);
      if (distance < dynamic_self_filter_radius_ || distance > dynamic_observation_radius_) {
        continue;
      }
      ++obstacle_points;

      // 这是“静态底图 + 局部增量”最关键的去重：墙、柱等已存在于 PCD 的三维
      // 回波只由静态层负责；只有静态 PCD 附近找不到对应回波的点才是新增障碍。
      if (matchesStaticGeometry(point)) {
        ++static_matches;
        continue;
      }

      const DynamicVoxelKey key = dynamicVoxelKeyOf(point);
      if (!observed_voxels.insert(key).second) {
        continue;
      }
      auto & voxel = dynamic_obstacle_voxels_[key];
      const bool consecutive = voxel.last_seen.time_since_epoch().count() != 0 &&
        std::chrono::duration<double>(observation_time - voxel.last_seen).count() <=
        dynamic_confirmation_max_gap_sec_;
      voxel.consecutive_hits = consecutive ?
        std::min(dynamic_confirmation_frames_, voxel.consecutive_hits + 1) : 1;
      voxel.point = point;
      voxel.last_seen = observation_time;
    }

    dynamic_last_input_points_ = obstacle_points;
    dynamic_last_static_matches_ = static_matches;
    dynamic_last_novel_observations_ = observed_voxels.size();
    dynamic_observation_dirty_ = true;
  }

  bool rebuildDynamicCandidateMask(float seed_height)
  {
    if (!dynamic_obstacles_enabled_) {
      const bool changed = std::any_of(
        dynamic_candidate_blocked_.begin(), dynamic_candidate_blocked_.end(),
        [](std::uint8_t value) {return value != 0U;});
      dynamic_candidate_blocked_.assign(candidates_.size(), 0U);
      active_dynamic_voxel_count_ = 0U;
      dynamic_blocked_candidate_count_ = 0U;
      return changed;
    }
    if (!dynamic_observation_dirty_ && dynamic_obstacle_voxels_.empty() &&
      dynamic_candidate_blocked_.size() == candidates_.size() &&
      active_dynamic_voxel_count_ == 0U)
    {
      return false;
    }

    const auto current_time = std::chrono::steady_clock::now();
    for (auto iterator = dynamic_obstacle_voxels_.begin();
      iterator != dynamic_obstacle_voxels_.end();)
    {
      const double age = std::chrono::duration<double>(
        current_time - iterator->second.last_seen).count();
      if (age > dynamic_persistence_sec_) {
        iterator = dynamic_obstacle_voxels_.erase(iterator);
        dynamic_observation_dirty_ = true;
      } else {
        ++iterator;
      }
    }

    std::vector<std::uint8_t> next_mask(candidates_.size(), 0U);
    CloudT active_obstacles;
    active_obstacles.reserve(dynamic_obstacle_voxels_.size());
    for (const auto & entry : dynamic_obstacle_voxels_) {
      const DynamicObstacleVoxel & voxel = entry.second;
      if (voxel.consecutive_hits < dynamic_confirmation_frames_) {
        continue;
      }
      active_obstacles.push_back(voxel.point);
      const XYKey obstacle_key = keyOf(voxel.point.x, voxel.point.y);
      for (const auto & offset : dynamic_collision_offsets_) {
        const auto column = columns_.find(
          XYKey{obstacle_key.x + offset.dx, obstacle_key.y + offset.dy});
        if (column == columns_.end()) {
          continue;
        }
        for (const int candidate_id : column->second.candidate_ids) {
          if (!candidateIsOnRouteLayer(candidate_id, seed_height)) {
            continue;
          }
          const double height_above_surface =
            static_cast<double>(voxel.point.z) - candidates_[candidate_id].z;
          if (height_above_surface >= dynamic_min_height_above_surface_ &&
            height_above_surface <= dynamic_max_height_above_surface_)
          {
            next_mask[candidate_id] = 1U;
          }
        }
      }
    }

    CloudT blocked_candidates;
    for (std::size_t candidate_id = 0U; candidate_id < next_mask.size(); ++candidate_id) {
      if (next_mask[candidate_id] == 0U) {
        continue;
      }
      PointT point;
      point.x = candidates_[candidate_id].x;
      point.y = candidates_[candidate_id].y;
      point.z = candidates_[candidate_id].z + 0.05F;
      point.intensity = 1.0F;
      blocked_candidates.push_back(point);
    }

    finalizeCloud(active_obstacles);
    finalizeCloud(blocked_candidates);
    dynamic_obstacles_debug_pub_->publish(cloudToMessage(active_obstacles));
    dynamic_blocked_candidates_pub_->publish(cloudToMessage(blocked_candidates));

    const bool changed = next_mask != dynamic_candidate_blocked_;
    dynamic_candidate_blocked_ = std::move(next_mask);
    active_dynamic_voxel_count_ = active_obstacles.size();
    dynamic_blocked_candidate_count_ = blocked_candidates.size();
    dynamic_observation_dirty_ = false;
    return changed;
  }

  int findSeedCandidate() const
  {
    const double expected_ground_z = odom_z_ - robot_ground_offset_;
    const XYKey center_key = keyOf(static_cast<float>(odom_x_), static_cast<float>(odom_y_));
    const int cell_radius =
      static_cast<int>(std::ceil(seed_xy_radius_ / xy_resolution_));
    int best_id = -1;
    double best_score = std::numeric_limits<double>::infinity();

    for (int dx = -cell_radius; dx <= cell_radius; ++dx) {
      for (int dy = -cell_radius; dy <= cell_radius; ++dy) {
        const auto column = columns_.find(XYKey{center_key.x + dx, center_key.y + dy});
        if (column == columns_.end()) {
          continue;
        }
        for (const int candidate_id : column->second.candidate_ids) {
          const auto & candidate = candidates_[candidate_id];
          const double xy_distance = std::hypot(
            static_cast<double>(candidate.x) - odom_x_,
            static_cast<double>(candidate.y) - odom_y_);
          if (xy_distance > seed_xy_radius_) {
            continue;
          }
          const double below = odom_z_ - static_cast<double>(candidate.z);
          const double z_error = std::abs(static_cast<double>(candidate.z) - expected_ground_z);
          if (below < search_below_min_ || below > search_below_max_ ||
            z_error > seed_z_tolerance_)
          {
            continue;
          }

          double score = xy_distance / seed_xy_radius_ + z_error / seed_z_tolerance_;
          if (has_last_seed_ &&
            std::abs(static_cast<double>(candidate.z) - last_seed_ground_z_) >
            layer_switch_hysteresis_)
          {
            score += 1.5;
          }
          if (score < best_score) {
            best_score = score;
            best_id = candidate_id;
          }
        }
      }
    }
    return best_id;
  }

  bool surfacesConnect(
    const SurfaceCandidate & from, const SurfaceCandidate & to, double horizontal_distance) const
  {
    const double slope_limit =
      std::tan(max_slope_deg_ * kPi / 180.0) * horizontal_distance + slope_height_slack_;
    const bool ordinary_surface =
      heightDifferenceWithin(from.z, to.z, max_height_delta_) &&
      heightDifferenceWithin(from.z, to.z, slope_limit);
    const bool supported_step =
      stair_enabled_ && horizontal_distance <= stair_max_horizontal_gap_ &&
      heightDifferenceWithin(from.z, to.z, stair_max_step_height_);
    return ordinary_surface || supported_step;
  }

  std::vector<int> selectConnectedSurfaces(int seed_id) const
  {
    std::vector<int> selected;
    const float seed_height = candidates_[seed_id].z;
    std::vector<std::uint8_t> visited(candidates_.size(), 0U);
    std::queue<int> pending;
    visited[seed_id] = 1U;
    pending.push(seed_id);

    while (!pending.empty()) {
      const int current_id = pending.front();
      pending.pop();
      const auto & current = candidates_[current_id];
      if (!stable_global_terrain_ && std::hypot(
          static_cast<double>(current.x) - odom_x_,
          static_cast<double>(current.y) - odom_y_) > local_radius_)
      {
        continue;
      }
      selected.push_back(current_id);

      for (const auto & offset : connectivity_offsets_) {
        const auto neighbor_column =
          columns_.find(XYKey{current.key.x + offset.dx, current.key.y + offset.dy});
        if (neighbor_column == columns_.end()) {
          continue;
        }
        for (const int neighbor_id : neighbor_column->second.candidate_ids) {
          if (visited[neighbor_id] != 0U) {
            continue;
          }
          const auto & neighbor = candidates_[neighbor_id];
          if (!stair_enabled_ &&
            !heightDifferenceWithin(
              seed_height, neighbor.z, max_height_from_seed_when_stairs_disabled_))
          {
            continue;
          }
          if (!stable_global_terrain_ && std::hypot(
              static_cast<double>(neighbor.x) - odom_x_,
              static_cast<double>(neighbor.y) - odom_y_) > local_radius_)
          {
            continue;
          }
          if (!surfacesConnect(current, neighbor, offset.distance)) {
            continue;
          }
          visited[neighbor_id] = 1U;
          pending.push(neighbor_id);
        }
      }
    }
    if (stable_global_terrain_) {
      std::sort(selected.begin(), selected.end(), [this](int first, int second) {
          const auto & a = candidates_[first];
          const auto & b = candidates_[second];
          if (a.key.x != b.key.x) {return a.key.x < b.key.x;}
          if (a.key.y != b.key.y) {return a.key.y < b.key.y;}
          return a.z < b.z;
        });
    }
    return selected;
  }

  GroundMap buildGroundMap(const std::vector<int> & selected, float seed_height) const
  {
    GroundMap ground_map;
    ground_map.reserve(selected.size() * 2U + 1U);

    // 一个 XY 列只能使用一个地面基准。先放入本列真实候选面；同列偶然出现
    // 多个候选时，选择与当前种子层最接近的一个，禁止障碍点按自身高度反选地面。
    for (const int candidate_id : selected) {
      const auto & candidate = candidates_[candidate_id];
      const auto existing = ground_map.find(candidate.key);
      if (existing == ground_map.end() ||
        std::abs(static_cast<double>(candidate.z) - seed_height) <
        std::abs(static_cast<double>(existing->second) - seed_height))
      {
        ground_map[candidate.key] = candidate.z;
      }
    }

    // 再按由近到远的顺序填补墙脚等缺少直接地面回波的列。已确定的本列地面
    // 永不被邻列覆盖，整列点也始终共用这一高度。
    for (const auto & offset : fill_offsets_) {
      for (const int candidate_id : selected) {
        const auto & candidate = candidates_[candidate_id];
        const XYKey target{candidate.key.x + offset.dx, candidate.key.y + offset.dy};
        if (ground_map.find(target) != ground_map.end() ||
          columns_.find(target) == columns_.end())
        {
          continue;
        }
        const double x = centerX(target);
        const double y = centerY(target);
        if (!stable_global_terrain_ &&
          std::hypot(x - odom_x_, y - odom_y_) > local_radius_ + ground_fill_radius_)
        {
          continue;
        }
        ground_map.emplace(target, candidate.z);
      }
    }
    return ground_map;
  }

  void rebuildLocalTerrain()
  {
    const int seed_id = findSeedCandidate();
    if (seed_id < 0) {
      CloudT empty;
      finalizeCloud(empty);
      terrain_msg_ = cloudToMessage(empty);
      selected_ground_msg_ = terrain_msg_;
      free_debug_msg_ = terrain_msg_;
      obstacle_debug_msg_ = terrain_msg_;
      unknown_debug_msg_ = terrain_msg_;
      std::ostringstream status;
      status << "NO_CURRENT_LAYER expected_ground_z=" << (odom_z_ - robot_ground_offset_)
             << " odom=(" << odom_x_ << ',' << odom_y_ << ',' << odom_z_ << ')';
      current_status_ = status.str();
      local_cache_ready_ = !stable_global_terrain_;
      return;
    }

    const std::vector<int> selected = selectConnectedSurfaces(seed_id);
    const GroundMap ground_map = buildGroundMap(selected, candidates_[seed_id].z);
    CloudT terrain;
    CloudT selected_ground;
    CloudT free_debug;
    CloudT obstacle_debug;
    CloudT unknown_debug;
    terrain.points.reserve(selected.size() + ground_map.size() * 4U);
    selected_ground.points.reserve(selected.size());
    free_debug.points.reserve(selected.size() + ground_map.size() * 2U);

    for (const int candidate_id : selected) {
      const auto & candidate = candidates_[candidate_id];
      PointT point;
      point.x = candidate.x;
      point.y = candidate.y;
      point.z = candidate.z;
      point.intensity = 0.0F;
      selected_ground.points.push_back(point);
      terrain.points.push_back(point);
      free_debug.points.push_back(point);
    }

    for (const auto & entry : ground_map) {
      const auto column_iterator = columns_.find(entry.first);
      if (column_iterator == columns_.end()) {
        continue;
      }
      std::vector<PointT> column_free;
      std::vector<PointT> column_obstacles;
      column_free.reserve(column_iterator->second.point_indices.size());
      column_obstacles.reserve(column_iterator->second.point_indices.size());
      PointT unknown_representative;
      bool has_unknown_representative = false;
      for (const auto point_index : column_iterator->second.point_indices) {
        PointT point = source_cloud_->points[point_index];
        const float ground_z = entry.second;
        const double relative_height = static_cast<double>(point.z) - ground_z;
        if (relative_height < -ground_below_tolerance_ ||
          relative_height > obstacle_max_height_)
        {
          if (!has_unknown_representative || point.z < unknown_representative.z) {
            unknown_representative = point;
            has_unknown_representative = true;
          }
          continue;
        }
        point.intensity = std::max(0.0F, static_cast<float>(relative_height));
        if (static_cast<double>(point.intensity) < obstacle_min_height_) {
          column_free.push_back(point);
        } else {
          column_obstacles.push_back(point);
        }
      }

      for (const auto & point : column_free) {
        terrain.points.push_back(point);
        free_debug.points.push_back(point);
      }

      const std::size_t associated_count = column_free.size() + column_obstacles.size();
      const double obstacle_ratio = associated_count == 0U ? 0.0 :
        static_cast<double>(column_obstacles.size()) / static_cast<double>(associated_count);
      const bool obstacle_column_is_valid =
        static_cast<int>(associated_count) >= min_points_per_column_ &&
        static_cast<int>(column_obstacles.size()) >= min_obstacle_points_ &&
        obstacle_ratio >= min_obstacle_ratio_;

      if (obstacle_column_is_valid) {
        std::sort(
          column_obstacles.begin(), column_obstacles.end(),
          [](const PointT & first, const PointT & second) {return first.z < second.z;});
        if (obstacle_column_max_samples_ == 0 ||
          static_cast<int>(column_obstacles.size()) <= obstacle_column_max_samples_)
        {
          for (const auto & point : column_obstacles) {
            terrain.points.push_back(point);
            obstacle_debug.points.push_back(point);
          }
        } else if (obstacle_column_max_samples_ == 1) {
          const auto & point = column_obstacles[column_obstacles.size() / 2U];
          terrain.points.push_back(point);
          obstacle_debug.points.push_back(point);
        } else {
          const std::size_t last = column_obstacles.size() - 1U;
          for (int sample = 0; sample < obstacle_column_max_samples_; ++sample) {
            const double fraction = static_cast<double>(sample) /
              static_cast<double>(obstacle_column_max_samples_ - 1);
            const std::size_t index = static_cast<std::size_t>(
              std::llround(fraction * static_cast<double>(last)));
            const auto & point = column_obstacles[index];
            terrain.points.push_back(point);
            obstacle_debug.points.push_back(point);
          }
        }
      } else if (!column_obstacles.empty()) {
        PointT rejected = column_obstacles.front();
        rejected.intensity = -1.0F;
        unknown_debug.points.push_back(rejected);
      }

      if (associated_count == 0U && has_unknown_representative) {
        unknown_representative.intensity = -1.0F;
        unknown_debug.points.push_back(unknown_representative);
        if (unknown_is_obstacle_) {
          unknown_representative.intensity = static_cast<float>(obstacle_min_height_);
          terrain.points.push_back(unknown_representative);
          obstacle_debug.points.push_back(unknown_representative);
        }
      }
    }

    finalizeCloud(terrain);
    finalizeCloud(selected_ground);
    finalizeCloud(free_debug);
    finalizeCloud(obstacle_debug);
    finalizeCloud(unknown_debug);
    terrain_msg_ = cloudToMessage(terrain);
    selected_ground_msg_ = cloudToMessage(selected_ground);
    free_debug_msg_ = cloudToMessage(free_debug);
    obstacle_debug_msg_ = cloudToMessage(obstacle_debug);
    unknown_debug_msg_ = cloudToMessage(unknown_debug);

    const auto & seed = candidates_[seed_id];
    float selected_min_z = seed.z;
    float selected_max_z = seed.z;
    for (const int candidate_id : selected) {
      selected_min_z = std::min(selected_min_z, candidates_[candidate_id].z);
      selected_max_z = std::max(selected_max_z, candidates_[candidate_id].z);
    }
    last_seed_ground_z_ = seed.z;
    has_last_seed_ = true;
    std::ostringstream status;
    status << "TERRAIN_READY seed_ground_z=" << seed.z
           << " stable_global_terrain=" << (stable_global_terrain_ ? 1 : 0)
           << " selected_surfaces=" << selected.size()
           << " selected_z_range=[" << selected_min_z << ',' << selected_max_z << ']'
           << " terrain_points=" << terrain.size()
           << " free_points=" << free_debug.size()
           << " obstacle_points=" << obstacle_debug.size()
           << " unknown_columns=" << unknown_debug.size()
           << " odom=(" << odom_x_ << ',' << odom_y_ << ',' << odom_z_ << ')';
    current_status_ = status.str();
    local_cache_ready_ = true;
  }

  bool shouldRecompute() const
  {
    if (!local_cache_ready_) {
      return true;
    }
    if (stable_global_terrain_) {
      return false;
    }
    const double planar_distance = std::hypot(
      odom_x_ - last_recompute_x_, odom_y_ - last_recompute_y_);
    return planar_distance >= recompute_distance_ ||
           std::abs(odom_z_ - last_recompute_z_) >= recompute_height_;
  }

  void publishLocalClouds()
  {
    const auto stamp = now();
    terrain_msg_.header.stamp = stamp;
    terrain_local_msg_ = terrain_msg_;
    selected_ground_msg_.header.stamp = stamp;
    free_debug_msg_.header.stamp = stamp;
    obstacle_debug_msg_.header.stamp = stamp;
    unknown_debug_msg_.header.stamp = stamp;
    terrain_pub_->publish(terrain_msg_);
    terrain_local_pub_->publish(terrain_local_msg_);
    selected_ground_pub_->publish(selected_ground_msg_);
    free_debug_pub_->publish(free_debug_msg_);
    obstacle_debug_pub_->publish(obstacle_debug_msg_);
    unknown_debug_pub_->publish(unknown_debug_msg_);
  }

  bool currentRouteBlockedByDynamic() const
  {
    if (!route_active_ || global_route_ids_.empty() ||
      dynamic_candidate_blocked_.size() != candidates_.size())
    {
      return false;
    }
    const std::size_t first_index = nearestRouteIndex(segment_start_route_index_);
    for (std::size_t index = first_index; index < global_route_ids_.size(); ++index) {
      const int candidate_id = global_route_ids_[index];
      if (candidate_id >= 0 &&
        static_cast<std::size_t>(candidate_id) < dynamic_candidate_blocked_.size() &&
        dynamic_candidate_blocked_[candidate_id] != 0U)
      {
        return true;
      }
    }
    return false;
  }

  void maybeReplanForDynamicObstacles(bool dynamic_mask_changed)
  {
    if (!dynamic_obstacles_enabled_ || !stored_raw_goal_valid_) {
      return;
    }
    const auto current_time = std::chrono::steady_clock::now();
    const double since_last_replan = last_dynamic_replan_time_.time_since_epoch().count() == 0 ?
      std::numeric_limits<double>::infinity() :
      std::chrono::duration<double>(current_time - last_dynamic_replan_time_).count();

    bool should_replan = false;
    std::string trigger;
    if (route_active_ && currentRouteBlockedByDynamic()) {
      should_replan = since_last_replan >= dynamic_replan_min_interval_sec_;
      trigger = "LOCAL_ONLY_OBSTACLE_BLOCKS_ROUTE";
    } else if (!route_active_ && dynamic_replan_waiting_) {
      should_replan = since_last_replan >= dynamic_replan_retry_sec_;
      trigger = "DYNAMIC_NO_PATH_RETRY";
    } else if (route_active_ && route_uses_dynamic_overlay_ && dynamic_mask_changed &&
      active_dynamic_voxel_count_ == 0U)
    {
      should_replan = since_last_replan >= dynamic_replan_min_interval_sec_;
      trigger = "DYNAMIC_OBSTACLE_CLEARED";
    }
    if (!should_replan) {
      return;
    }

    last_dynamic_replan_time_ = current_time;
    ++dynamic_replan_attempt_count_;
    dynamic_replan_trigger_ = trigger;
    const geometry_msgs::msg::PointStamped goal = stored_raw_goal_;
    RCLCPP_WARN(
      get_logger(),
      "Incremental global replan trigger=%s active_novel_voxels=%zu "
      "dynamic_blocked_candidates=%zu",
      trigger.c_str(), active_dynamic_voxel_count_, dynamic_blocked_candidate_count_);
    const bool success = planGlobalRoute(goal, true);
    dynamic_replan_waiting_ = !success;
    if (success) {
      ++dynamic_replan_success_count_;
      route_uses_dynamic_overlay_ = active_dynamic_voxel_count_ > 0U;
    }
  }

  void onTimer()
  {
    if (!map_loaded_) {
      publishStatus();
      return;
    }
    if (stable_global_terrain_ && !localization_ready_) {
      current_status_ = "WAITING_LOCALIZATION stable_global_terrain=1";
      publishStatus();
      return;
    }
    if (!odom_ready_) {
      current_status_ = "WAITING_ODOMETRY topic=" + odom_topic_;
      publishStatus();
      return;
    }
    bool dynamic_mask_changed = false;
    if (dynamic_obstacles_enabled_) {
      const int dynamic_seed_id = findSeedCandidate();
      if (dynamic_seed_id >= 0) {
        dynamic_mask_changed = rebuildDynamicCandidateMask(
          candidates_[dynamic_seed_id].z);
      }
    }
    if (has_pending_raw_goal_) {
      has_pending_raw_goal_ = false;
      if (global_route_enabled_) {
        stored_raw_goal_ = pending_raw_goal_;
        stored_raw_goal_valid_ = true;
        planGlobalRoute(pending_raw_goal_, false);
      } else {
        publishLegacySnappedGoal(pending_raw_goal_);
      }
    }
    if (shouldRecompute()) {
      rebuildLocalTerrain();
      last_recompute_x_ = odom_x_;
      last_recompute_y_ = odom_y_;
      last_recompute_z_ = odom_z_;
    }
    if (local_cache_ready_) {
      publishLocalClouds();
    }
    maybeReplanForDynamicObstacles(dynamic_mask_changed);
    updateGlobalRouteProgress();
    retryStageIfNeeded();
    if (route_active_ && !global_guide_path_msg_.poses.empty()) {
      // 周期重发使运行中重启或稍晚启动的局部修复插件无需重新点击 Goalpoint。
      // 路线几何未变化，插件的 samePathGeometry 不会重置单调进度。
      auto guide_path = global_guide_path_msg_;
      guide_path.header.stamp = now();
      global_guide_path_pub_->publish(guide_path);
    }
    if (publish_guide_waypoint_ && route_active_) {
      // final_goal 与首个 guide_waypoint 位于不同话题，DDS 不保证跨话题到达顺序；
      // 周期重发可避免接收端后到的 final_goal 清掉首个航点，也避免动态绕障期间
      // 因长时间未更新而把仍有效的短前视点判为超时。
      auto guide_waypoint = current_stage_goal_msg_;
      guide_waypoint.header.stamp = now();
      guide_waypoint_pub_->publish(guide_waypoint);
    }
    publishStatus();
  }

  void publishStatus()
  {
    if (!status_pub_) {
      return;
    }
    std_msgs::msg::String message;
    message.data = current_status_;
    if (!goal_status_.empty()) {
      message.data += ' ' + goal_status_;
    }
    if (route_active_) {
      message.data += " far_stage=" + far_stage_status_;
      message.data += " stage_trial=" + std::to_string(current_stage_trial_index_ + 1U) +
        "/" + std::to_string(stage_trial_distances_.size());
      if (stage_trials_exhausted_) {
        message.data += " stage_trials=EXHAUSTED_FAR_STILL_RETRYING";
      }
    }
    if (dynamic_obstacles_enabled_) {
      message.data += " dynamic_layer=INCREMENTAL";
      message.data += " dynamic_input=" + std::to_string(dynamic_last_input_points_);
      message.data += " static_matches=" + std::to_string(dynamic_last_static_matches_);
      message.data += " novel_observed=" +
        std::to_string(dynamic_last_novel_observations_);
      message.data += " active_novel_voxels=" +
        std::to_string(active_dynamic_voxel_count_);
      message.data += " dynamic_blocked_candidates=" +
        std::to_string(dynamic_blocked_candidate_count_);
      message.data += " dynamic_replans=" +
        std::to_string(dynamic_replan_success_count_) + "/" +
        std::to_string(dynamic_replan_attempt_count_);
      if (!dynamic_replan_trigger_.empty()) {
        message.data += " dynamic_trigger=" + dynamic_replan_trigger_;
      }
      if (!dynamic_frame_error_.empty()) {
        message.data += " dynamic_frame_error=" + dynamic_frame_error_;
      }
    }
    status_pub_->publish(message);
  }

  std::size_t countZValues(const Column & column, double minimum, double maximum) const
  {
    const auto first = std::lower_bound(
      column.z_values.begin(), column.z_values.end(), static_cast<float>(minimum));
    const auto last = std::upper_bound(
      column.z_values.begin(), column.z_values.end(), static_cast<float>(maximum));
    return static_cast<std::size_t>(std::distance(first, last));
  }

  bool columnIsObstacle(const Column & column, float ground_z) const
  {
    const std::size_t associated_count = countZValues(
      column, static_cast<double>(ground_z) - ground_below_tolerance_,
      static_cast<double>(ground_z) + obstacle_max_height_);
    const std::size_t obstacle_count = countZValues(
      column, static_cast<double>(ground_z) + obstacle_min_height_,
      static_cast<double>(ground_z) + obstacle_max_height_);
    const double ratio = associated_count == 0U ? 0.0 :
      static_cast<double>(obstacle_count) / static_cast<double>(associated_count);
    return static_cast<int>(associated_count) >= min_points_per_column_ &&
           static_cast<int>(obstacle_count) >= min_obstacle_points_ &&
           ratio >= min_obstacle_ratio_;
  }

  float columnGroundNearHeight(
    const Column & column, float expected_height, float seed_height) const
  {
    float result = expected_height;
    double best_error = std::max(support_z_tolerance_, max_height_delta_) +
      slope_height_slack_;
    for (const int candidate_id : column.candidate_ids) {
      if (!candidateIsOnRouteLayer(candidate_id, seed_height)) {
        continue;
      }
      const float height = candidates_[candidate_id].z;
      const double error = std::abs(static_cast<double>(height) - expected_height);
      if (error <= best_error) {
        best_error = error;
        result = height;
      }
    }
    return result;
  }

  bool candidateIsOnRouteLayer(int candidate_id, float seed_height) const
  {
    return stair_enabled_ || heightDifferenceWithin(
      seed_height, candidates_[candidate_id].z, max_height_from_seed_when_stairs_disabled_);
  }

  void buildBlockedCandidateMask(float seed_height)
  {
    candidate_blocked_.assign(candidates_.size(), 1U);
    candidate_proximity_penalty_.assign(candidates_.size(), 0.0F);
    CloudT blocked_debug;
    std::size_t eligible_count = 0U;

    for (std::size_t candidate_id = 0U; candidate_id < candidates_.size(); ++candidate_id) {
      if (!candidateIsOnRouteLayer(static_cast<int>(candidate_id), seed_height)) {
        continue;
      }
      ++eligible_count;
      const auto & candidate = candidates_[candidate_id];
      bool blocked = false;
      double nearest_obstacle = std::numeric_limits<double>::infinity();
      for (const auto & offset : collision_offsets_) {
        const auto column = columns_.find(
          XYKey{candidate.key.x + offset.dx, candidate.key.y + offset.dy});
        if (column == columns_.end()) {
          if (global_unknown_is_blocked_ &&
            offset.distance <= body_clearance_radius_ + 1e-6)
          {
            blocked = true;
            break;
          }
          continue;
        }
        // 每个邻列先使用它自己的同层候选面作为唯一地面；没有直接地面回波的
        // 墙脚列才继承路线候选高度。禁止按障碍点自身高度反选地面，同时避免把
        // 0.15～0.25 m 的真实地面起伏误判成障碍。
        const float column_ground = columnGroundNearHeight(
          column->second, candidate.z, seed_height);
        if (columnIsObstacle(column->second, column_ground)) {
          nearest_obstacle = std::min(nearest_obstacle, offset.distance);
          if (offset.distance <= body_clearance_radius_ + 1e-6) {
            blocked = true;
            break;
          }
        }
      }
      candidate_blocked_[candidate_id] = blocked ? 1U : 0U;
      if (!blocked && std::isfinite(nearest_obstacle) && preferred_clearance_radius_ > 1e-6) {
        candidate_proximity_penalty_[candidate_id] = static_cast<float>(std::clamp(
            (preferred_clearance_radius_ - nearest_obstacle) / preferred_clearance_radius_,
            0.0, 1.0));
      }
      if (blocked) {
        PointT point;
        point.x = candidate.x;
        point.y = candidate.y;
        point.z = candidate.z + 0.03F;
        point.intensity = 1.0F;
        blocked_debug.points.push_back(point);
      }
    }

    finalizeCloud(blocked_debug);
    blocked_candidates_msg_ = cloudToMessage(blocked_debug);
    blocked_candidates_pub_->publish(blocked_candidates_msg_);
    blocked_candidate_count_ = blocked_debug.size();
    eligible_candidate_count_ = eligible_count;
    rebuildDynamicCandidateMask(seed_height);
  }

  bool candidateIsUsable(int candidate_id, float seed_height) const
  {
    return candidate_id >= 0 &&
           static_cast<std::size_t>(candidate_id) < candidate_blocked_.size() &&
           candidateIsOnRouteLayer(candidate_id, seed_height) &&
           candidate_blocked_[candidate_id] == 0U &&
           (dynamic_candidate_blocked_.size() != candidates_.size() ||
           dynamic_candidate_blocked_[candidate_id] == 0U);
  }

  int findFreeStartCandidate(float seed_height) const
  {
    const XYKey center_key = keyOf(static_cast<float>(odom_x_), static_cast<float>(odom_y_));
    const int cell_radius = static_cast<int>(std::ceil(start_snap_radius_ / xy_resolution_));
    int best_id = -1;
    double best_score = std::numeric_limits<double>::infinity();
    for (int dx = -cell_radius; dx <= cell_radius; ++dx) {
      for (int dy = -cell_radius; dy <= cell_radius; ++dy) {
        const auto column = columns_.find(XYKey{center_key.x + dx, center_key.y + dy});
        if (column == columns_.end()) {
          continue;
        }
        for (const int candidate_id : column->second.candidate_ids) {
          if (!candidateIsUsable(candidate_id, seed_height)) {
            continue;
          }
          const auto & candidate = candidates_[candidate_id];
          const double xy_distance = std::hypot(
            static_cast<double>(candidate.x) - odom_x_,
            static_cast<double>(candidate.y) - odom_y_);
          if (xy_distance > start_snap_radius_) {
            continue;
          }
          const double score = xy_distance +
            std::abs(static_cast<double>(candidate.z) - seed_height);
          if (score < best_score) {
            best_score = score;
            best_id = candidate_id;
          }
        }
      }
    }
    return best_id;
  }

  bool hasUsableSurfaceAt(
    const XYKey & key, float expected_height, float seed_height) const
  {
    const auto column = columns_.find(key);
    if (column == columns_.end()) {
      return false;
    }
    const double tolerance = std::max(support_z_tolerance_, max_height_delta_);
    for (const int candidate_id : column->second.candidate_ids) {
      if (candidateIsUsable(candidate_id, seed_height) &&
        std::abs(static_cast<double>(candidates_[candidate_id].z) - expected_height) <= tolerance)
      {
        return true;
      }
    }
    return false;
  }

  bool routeEdgeIsTraversable(int from_id, int to_id, float seed_height) const
  {
    const auto & from = candidates_[from_id];
    const auto & to = candidates_[to_id];
    const int delta_x = to.key.x - from.key.x;
    const int delta_y = to.key.y - from.key.y;
    const int steps = std::max(std::abs(delta_x), std::abs(delta_y));
    const double horizontal_distance = std::hypot(
      static_cast<double>(to.x) - from.x, static_cast<double>(to.y) - from.y);
    if (!surfacesConnect(from, to, horizontal_distance)) {
      return false;
    }

    // 0.20 m 跳边必须有中间地表，不能跨越未知格或薄墙。
    for (int step = 1; step < steps; ++step) {
      const double fraction = static_cast<double>(step) / static_cast<double>(steps);
      const XYKey key{
        static_cast<int>(std::lround(from.key.x + fraction * delta_x)),
        static_cast<int>(std::lround(from.key.y + fraction * delta_y))};
      const float expected_height = static_cast<float>(
        static_cast<double>(from.z) + fraction * (static_cast<double>(to.z) - from.z));
      if (!hasUsableSurfaceAt(key, expected_height, seed_height)) {
        return false;
      }
    }

    // 对角边要求两个正交侧格均可通行，禁止贴着墙角对角切过去。
    if (std::abs(delta_x) == 1 && std::abs(delta_y) == 1) {
      const float middle_height = 0.5F * (from.z + to.z);
      const XYKey side_x{from.key.x + delta_x, from.key.y};
      const XYKey side_y{from.key.x, from.key.y + delta_y};
      if (!hasUsableSurfaceAt(side_x, middle_height, seed_height) ||
        !hasUsableSurfaceAt(side_y, middle_height, seed_height))
      {
        return false;
      }
    }
    return true;
  }

  std::vector<int> findGoalCandidates(
    const geometry_msgs::msg::PointStamped & goal, float seed_height,
    bool require_free) const
  {
    const double expected_ground_z = goal.point.z - robot_ground_offset_;
    const XYKey center_key = keyOf(
      static_cast<float>(goal.point.x), static_cast<float>(goal.point.y));
    const int cell_radius = static_cast<int>(std::ceil(goal_snap_radius_ / xy_resolution_));
    std::vector<int> result;
    for (int dx = -cell_radius; dx <= cell_radius; ++dx) {
      for (int dy = -cell_radius; dy <= cell_radius; ++dy) {
        const auto column = columns_.find(XYKey{center_key.x + dx, center_key.y + dy});
        if (column == columns_.end()) {
          continue;
        }
        for (const int candidate_id : column->second.candidate_ids) {
          const auto & candidate = candidates_[candidate_id];
          const double xy_distance = std::hypot(
            static_cast<double>(candidate.x) - goal.point.x,
            static_cast<double>(candidate.y) - goal.point.y);
          const double z_error = std::abs(static_cast<double>(candidate.z) - expected_ground_z);
          if (xy_distance > goal_snap_radius_ || z_error > goal_max_vertical_error_ ||
            !candidateIsOnRouteLayer(candidate_id, seed_height))
          {
            continue;
          }
          if (!require_free || candidateIsUsable(candidate_id, seed_height)) {
            result.push_back(candidate_id);
          }
        }
      }
    }
    return result;
  }

  std::vector<int> searchGlobalRoute(
    int start_id, const std::vector<int> & goal_ids,
    const geometry_msgs::msg::PointStamped & raw_goal, float seed_height) const
  {
    std::vector<std::uint8_t> goal_mask(candidates_.size(), 0U);
    for (const int goal_id : goal_ids) {
      goal_mask[goal_id] = 1U;
    }

    const double infinity = std::numeric_limits<double>::infinity();
    std::vector<double> path_cost(candidates_.size(), infinity);
    std::vector<int> parent(candidates_.size(), -1);
    std::priority_queue<OpenNode, std::vector<OpenNode>, std::greater<OpenNode>> open;
    const auto heuristic = [this, &raw_goal](int candidate_id) {
        const auto & candidate = candidates_[candidate_id];
        const double click_distance = std::hypot(
          static_cast<double>(candidate.x) - raw_goal.point.x,
          static_cast<double>(candidate.y) - raw_goal.point.y);
        return std::max(0.0, click_distance - goal_snap_radius_);
      };

    path_cost[start_id] = 0.0;
    open.push(OpenNode{heuristic(start_id), 0.0, start_id});
    int reached_id = -1;
    double best_total_cost = infinity;

    while (!open.empty()) {
      const OpenNode current_open = open.top();
      open.pop();
      if (current_open.score >= best_total_cost - 1e-9) {
        break;
      }
      const int current_id = current_open.candidate_id;
      if (current_open.path_cost > path_cost[current_id] + 1e-9) {
        continue;
      }
      if (goal_mask[current_id] != 0U) {
        const auto & candidate = candidates_[current_id];
        const double snap_distance = std::hypot(
          static_cast<double>(candidate.x) - raw_goal.point.x,
          static_cast<double>(candidate.y) - raw_goal.point.y);
        const double total_cost = path_cost[current_id] +
          goal_snap_cost_weight_ * snap_distance;
        if (total_cost < best_total_cost) {
          best_total_cost = total_cost;
          reached_id = current_id;
        }
      }

      const auto & current = candidates_[current_id];
      for (const auto & offset : connectivity_offsets_) {
        const auto neighbor_column = columns_.find(
          XYKey{current.key.x + offset.dx, current.key.y + offset.dy});
        if (neighbor_column == columns_.end()) {
          continue;
        }
        for (const int neighbor_id : neighbor_column->second.candidate_ids) {
          if (!candidateIsUsable(neighbor_id, seed_height) ||
            !routeEdgeIsTraversable(current_id, neighbor_id, seed_height))
          {
            continue;
          }
          const auto & neighbor = candidates_[neighbor_id];
          const double horizontal = std::hypot(
            static_cast<double>(neighbor.x) - current.x,
            static_cast<double>(neighbor.y) - current.y);
          const double vertical = std::abs(static_cast<double>(neighbor.z) - current.z);
          const double proximity_penalty = 0.5 * (
            candidate_proximity_penalty_[current_id] +
            candidate_proximity_penalty_[neighbor_id]);
          const double tentative = path_cost[current_id] +
            horizontal * (1.0 + proximity_cost_weight_ * proximity_penalty) +
            vertical_cost_weight_ * vertical;
          if (tentative + 1e-9 >= path_cost[neighbor_id]) {
            continue;
          }
          path_cost[neighbor_id] = tentative;
          parent[neighbor_id] = current_id;
          open.push(OpenNode{tentative + heuristic(neighbor_id), tentative, neighbor_id});
        }
      }
    }

    if (reached_id < 0) {
      return {};
    }
    std::vector<int> route;
    for (int current_id = reached_id; current_id >= 0; current_id = parent[current_id]) {
      route.push_back(current_id);
      if (current_id == start_id) {
        break;
      }
    }
    if (route.empty() || route.back() != start_id) {
      return {};
    }
    std::reverse(route.begin(), route.end());
    return route;
  }

  double routeLength(const std::vector<int> & route) const
  {
    double length = 0.0;
    for (std::size_t index = 1U; index < route.size(); ++index) {
      const auto & first = candidates_[route[index - 1U]];
      const auto & second = candidates_[route[index]];
      length += std::sqrt(
        std::pow(static_cast<double>(second.x) - first.x, 2.0) +
        std::pow(static_cast<double>(second.y) - first.y, 2.0) +
        std::pow(static_cast<double>(second.z) - first.z, 2.0));
    }
    return length;
  }

  void publishGlobalGuidePath(std::size_t first_index)
  {
    nav_msgs::msg::Path path;
    path.header.frame_id = frame_id_;
    path.header.stamp = now();
    if (first_index < global_route_ids_.size()) {
      path.poses.reserve(global_route_ids_.size() - first_index);
      for (std::size_t index = first_index; index < global_route_ids_.size(); ++index) {
        const auto & candidate = candidates_[global_route_ids_[index]];
        geometry_msgs::msg::PoseStamped pose;
        pose.header = path.header;
        pose.pose.position.x = candidate.x;
        pose.pose.position.y = candidate.y;
        pose.pose.position.z = candidate.z + route_visualization_height_;
        pose.pose.orientation.w = 1.0;
        path.poses.push_back(pose);
      }
    }
    global_guide_path_msg_ = path;
    global_guide_path_pub_->publish(global_guide_path_msg_);
  }

  double trackingDistance(double x, double y, double z) const
  {
    const double planar_distance = std::hypot(x - odom_x_, y - odom_y_);
    return planar_tracking_ ? planar_distance : std::hypot(planar_distance, z - odom_z_);
  }

  std::size_t nearestRouteIndex(std::size_t first_index) const
  {
    std::size_t best_index = std::min(first_index, global_route_ids_.size() - 1U);
    const std::size_t last_index = std::min(
      std::max(best_index, current_stage_route_index_), global_route_ids_.size() - 1U);
    double best_distance = std::numeric_limits<double>::infinity();
    for (std::size_t index = best_index; index <= last_index; ++index) {
      const auto & candidate = candidates_[global_route_ids_[index]];
      const double distance = trackingDistance(candidate.x, candidate.y,
        static_cast<double>(candidate.z) + robot_ground_offset_);
      if (distance < best_distance) {
        best_distance = distance;
        best_index = index;
      }
    }
    return best_index;
  }

  std::size_t stageIndexForDistance(
    std::size_t route_start_index, double requested_distance) const
  {
    if (global_route_ids_.empty() || route_start_index >= global_route_ids_.size()) {
      return route_start_index;
    }
    std::size_t stage_index = route_start_index;
    double accumulated = 0.0;
    while (stage_index + 1U < global_route_ids_.size() && accumulated < requested_distance) {
      const auto & first = candidates_[global_route_ids_[stage_index]];
      const auto & second = candidates_[global_route_ids_[stage_index + 1U]];
      accumulated += std::sqrt(
        std::pow(static_cast<double>(second.x) - first.x, 2.0) +
        std::pow(static_cast<double>(second.y) - first.y, 2.0) +
        std::pow(static_cast<double>(second.z) - first.z, 2.0));
      ++stage_index;
    }
    if (stage_index == route_start_index && stage_index + 1U < global_route_ids_.size()) {
      ++stage_index;
    }
    return stage_index;
  }

  void publishStageTrial(std::size_t route_start_index, std::size_t trial_index)
  {
    if (global_route_ids_.empty() || route_start_index >= global_route_ids_.size() ||
      trial_index >= stage_trial_distances_.size())
    {
      return;
    }

    current_stage_trial_index_ = trial_index;
    const double requested_distance = stage_trial_distances_[trial_index];
    const std::size_t stage_index =
      stageIndexForDistance(route_start_index, requested_distance);
    current_stage_route_index_ = stage_index;
    segment_start_route_index_ = route_start_index;
    const auto & stage = candidates_[global_route_ids_[stage_index]];
    geometry_msgs::msg::PointStamped message;
    message.header.frame_id = frame_id_;
    message.header.stamp = now();
    message.point.x = stage.x;
    message.point.y = stage.y;
    message.point.z = static_cast<double>(stage.z) + robot_ground_offset_;
    current_stage_goal_msg_ = message;
    stage_status_matched_ = false;
    stage_no_path_active_ = false;
    stage_trials_exhausted_ = false;
    far_stage_status_ = "WAITING";
    stage_publish_time_ = std::chrono::steady_clock::now();
    goal_pub_->publish(message);
    if (publish_guide_waypoint_) {
      // 全局路线已经通过静态障碍分类、拐角检查与连通搜索。把短前视点直接交给
      // local_planner，后者继续使用实时局部点云做动态避障；FAR 可见图仍保留为
      // 诊断层，但不再因为 goal_edges=0 阻断已验证的全局指示线。
      guide_waypoint_pub_->publish(message);
    }

    std::ostringstream status;
    status << "global_route=OK length=" << global_route_length_
           << " nodes=" << global_route_ids_.size()
           << " planner=" << (last_plan_was_dynamic_ ? "STATIC_PLUS_LOCAL_INCREMENT" : "STATIC")
           << " stage=" << (stage_index + 1U) << '/' << global_route_ids_.size()
           << " lookahead=" << requested_distance
           << " stage_goal=(" << message.point.x << ',' << message.point.y << ','
           << message.point.z << ')'
           << " start_snap=" << start_snap_distance_
           << " goal_snap=" << goal_snap_distance_
           << " blocked_candidates=" << blocked_candidate_count_
           << " dynamic_blocked_candidates=" << dynamic_blocked_candidate_count_;
    goal_status_ = status.str();
    RCLCPP_INFO(
      get_logger(), "Global guide stage %zu/%zu -> (%.2f, %.2f, %.2f)",
      stage_index + 1U, global_route_ids_.size(), message.point.x, message.point.y,
      message.point.z);
  }

  void publishNextStage(std::size_t route_start_index)
  {
    publishStageTrial(route_start_index, 0U);
  }

  static bool parseOriginalGoalXY(const std::string & status, double & x, double & y)
  {
    constexpr const char * marker = "original_goal=";
    const std::size_t position = status.find(marker);
    if (position == std::string::npos) {
      return false;
    }
    const char * value = status.c_str() + position + std::char_traits<char>::length(marker);
    return std::sscanf(value, "%lf,%lf", &x, &y) == 2;
  }

  static bool parseGoalStampNs(const std::string & status, std::int64_t & stamp_ns)
  {
    constexpr const char * marker = "goal_stamp_ns=";
    const std::size_t position = status.find(marker);
    if (position == std::string::npos) {
      return false;
    }
    const char * value = status.c_str() + position + std::char_traits<char>::length(marker);
    long long parsed = 0;
    if (std::sscanf(value, "%lld", &parsed) != 1) {
      return false;
    }
    stamp_ns = static_cast<std::int64_t>(parsed);
    return true;
  }

  void onFarStatus(const std_msgs::msg::String::SharedPtr status)
  {
    if (!route_active_ || global_route_ids_.empty()) {
      return;
    }
    double goal_x = 0.0;
    double goal_y = 0.0;
    if (!parseOriginalGoalXY(status->data, goal_x, goal_y)) {
      return;
    }
    if (!std::isfinite(goal_x) || !std::isfinite(goal_y)) {
      return;
    }
    std::int64_t received_stamp_ns = 0;
    const bool has_goal_stamp = parseGoalStampNs(status->data, received_stamp_ns);
    const std::int64_t expected_stamp_ns =
      static_cast<std::int64_t>(current_stage_goal_msg_.header.stamp.sec) * 1000000000LL +
      static_cast<std::int64_t>(current_stage_goal_msg_.header.stamp.nanosec);
    if (has_goal_stamp && received_stamp_ns != expected_stamp_ns) {
      return;
    }
    const double match_distance = std::hypot(
      goal_x - current_stage_goal_msg_.point.x,
      goal_y - current_stage_goal_msg_.point.y);
    const double match_tolerance = has_goal_stamp ?
      std::max(0.15, 2.0 * xy_resolution_) : 0.05;
    if (match_distance > match_tolerance) {
      return;
    }

    stage_status_matched_ = true;
    if (status->data.rfind("NO_PATH_RETRYING", 0U) == 0U) {
      if (!stage_no_path_active_) {
        stage_no_path_since_ = std::chrono::steady_clock::now();
        stage_no_path_active_ = true;
      }
      far_stage_status_ = "NO_PATH_RETRYING";
      return;
    }
    if (status->data.rfind("PATH_OK", 0U) == 0U) {
      stage_no_path_active_ = false;
      stage_trials_exhausted_ = false;
      far_stage_status_ = "PATH_OK";
      return;
    }
    if (status->data.rfind("GOAL_REACHED", 0U) == 0U) {
      const double distance_to_requested_stage = trackingDistance(
        current_stage_goal_msg_.point.x, current_stage_goal_msg_.point.y,
        current_stage_goal_msg_.point.z);
      if (distance_to_requested_stage <= stage_reached_tolerance_) {
        stage_no_path_active_ = false;
        stage_trials_exhausted_ = false;
        far_stage_status_ = "GOAL_REACHED";
      } else {
        if (!stage_no_path_active_) {
          stage_no_path_since_ = std::chrono::steady_clock::now();
          stage_no_path_active_ = true;
        }
        far_stage_status_ = "GOAL_REACHED_AWAY_FROM_REQUESTED_STAGE";
      }
    }
  }

  void retryStageIfNeeded()
  {
    if (!route_active_) {
      return;
    }
    if (publish_guide_waypoint_) {
      // 直接引导模式的阶段推进由里程计距离决定。FAR 状态只用于观测，不能在局部
      // 规划器正绕动态障碍时把前视点改到更远处。
      far_stage_status_ = "BYPASSED_BY_GUIDE_WAYPOINT";
      return;
    }
    if (!stage_status_matched_) {
      const double waiting_duration = std::chrono::duration<double>(
        std::chrono::steady_clock::now() - stage_publish_time_).count();
      if (waiting_duration >= stage_retry_timeout_sec_) {
        far_stage_status_ = "FAR_STATUS_TIMEOUT";
      }
      return;
    }
    if (!stage_no_path_active_ || stage_trials_exhausted_) {
      return;
    }
    const double failed_duration = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - stage_no_path_since_).count();
    if (failed_duration < stage_retry_timeout_sec_) {
      return;
    }

    const std::size_t previous_stage_index = current_stage_route_index_;
    // 机器人可能已经沿当前 FAR 路径前进了一段才发生局部断连。若仍从发布该阶段时
    // 的旧 segment_start_route_index_ 计算短前视点，0.3/0.5 m 目标会落在机器人
    // 身后，后续只剩更远且跨拐角的目标可试。每次重试都先按最新里程计重新吸附到
    // 已走过的指示线区间，再从这个位置向前选择阶段点。
    const std::size_t retry_start_index = nearestRouteIndex(segment_start_route_index_);
    for (std::size_t trial = current_stage_trial_index_ + 1U;
      trial < stage_trial_distances_.size(); ++trial)
    {
      const std::size_t next_stage_index =
        stageIndexForDistance(retry_start_index, stage_trial_distances_[trial]);
      if (next_stage_index == previous_stage_index) {
        continue;
      }
      RCLCPP_WARN(
        get_logger(),
        "FAR cannot connect the current guide stage; retrying the same route at %.2f m "
        "lookahead (trial %zu/%zu)",
        stage_trial_distances_[trial], trial + 1U, stage_trial_distances_.size());
      publishStageTrial(retry_start_index, trial);
      return;
    }

    stage_trials_exhausted_ = true;
    stage_no_path_active_ = false;
    far_stage_status_ = "NO_PATH_RETRYING";
    RCLCPP_ERROR(
      get_logger(),
      "FAR cannot connect any configured stage point on the static guide route; "
      "the last FAR goal remains active for map-update retries");
  }

  void cancelCurrentNavigation()
  {
    const bool had_route = route_active_ || !global_route_ids_.empty();
    route_active_ = false;
    global_route_ids_.clear();
    stage_status_matched_ = false;
    stage_no_path_active_ = false;
    stage_trials_exhausted_ = false;
    current_stage_trial_index_ = 0U;
    far_stage_status_ = "CANCELLED";
    route_uses_dynamic_overlay_ = false;
    publishGlobalGuidePath(0U);

    if (!had_route || !odom_ready_) {
      return;
    }
    geometry_msgs::msg::PointStamped stop_goal;
    stop_goal.header.frame_id = frame_id_;
    stop_goal.header.stamp = now();
    stop_goal.point.x = odom_x_;
    stop_goal.point.y = odom_y_;
    stop_goal.point.z = odom_z_;
    current_stage_goal_msg_ = stop_goal;
    final_goal_msg_ = stop_goal;
    goal_pub_->publish(stop_goal);
    if (publish_guide_waypoint_) {
      guide_waypoint_pub_->publish(stop_goal);
    }
    final_goal_pub_->publish(stop_goal);
    RCLCPP_INFO(
      get_logger(),
      "Cancelled the previous global route and published a hold-position goal");
  }

  bool planGlobalRoute(
    const geometry_msgs::msg::PointStamped & raw_goal, const bool dynamic_replan = false)
  {
    // 新目标和增量重规划均具有替换语义。先停止旧路线；如果动态覆盖层暂时封死
    // 所有通路，则保持停车并定时对同一原始 Goalpoint 重试，绝不回退执行已知被堵路线。
    cancelCurrentNavigation();
    last_plan_was_dynamic_ = dynamic_replan;
    auto set_failure = [this, dynamic_replan](const std::string & code) {
        if (dynamic_replan || active_dynamic_voxel_count_ > 0U) {
          goal_status_ = "global_route=DYNAMIC_NO_PATH_RETRYING cause=" + code +
            " active_novel_voxels=" + std::to_string(active_dynamic_voxel_count_) +
            " dynamic_blocked_candidates=" +
            std::to_string(dynamic_blocked_candidate_count_);
          dynamic_replan_waiting_ = true;
        } else {
          goal_status_ = "global_route=" + code;
        }
      };
    const int seed_id = findSeedCandidate();
    if (seed_id < 0) {
      set_failure("NO_START_SURFACE");
      RCLCPP_WARN(get_logger(), "Global route rejected: no surface under the robot");
      return false;
    }
    const float seed_height = candidates_[seed_id].z;
    buildBlockedCandidateMask(seed_height);
    last_plan_was_dynamic_ = dynamic_replan || active_dynamic_voxel_count_ > 0U;
    int start_id = seed_id;
    start_snap_distance_ = 0.0;
    if (!candidateIsUsable(start_id, seed_height)) {
      start_id = findFreeStartCandidate(seed_height);
      if (start_id < 0) {
        set_failure("START_IN_COLLISION");
        RCLCPP_WARN(
          get_logger(), "Global route rejected: no free start surface inside %.2f m",
          start_snap_radius_);
        return false;
      }
      const auto & adjusted = candidates_[start_id];
      start_snap_distance_ = std::hypot(
        static_cast<double>(adjusted.x) - odom_x_,
        static_cast<double>(adjusted.y) - odom_y_);
      RCLCPP_WARN(
        get_logger(),
        "Start footprint is occupied in the static PCD; using nearest free surface %.2f m away",
        start_snap_distance_);
    }

    const std::vector<int> all_goal_candidates =
      findGoalCandidates(raw_goal, seed_height, false);
    const std::vector<int> free_goal_candidates =
      findGoalCandidates(raw_goal, seed_height, true);
    if (all_goal_candidates.empty()) {
      set_failure("NO_GOAL_SURFACE");
      RCLCPP_WARN(get_logger(), "Global route rejected: no surface near the requested goal");
      return false;
    }
    if (free_goal_candidates.empty()) {
      set_failure("GOAL_IN_COLLISION");
      RCLCPP_WARN(get_logger(), "Global route rejected: requested goal footprint is occupied");
      return false;
    }

    std::vector<int> route = searchGlobalRoute(
      start_id, free_goal_candidates, raw_goal, seed_height);
    if (route.empty()) {
      set_failure("GLOBAL_COMPONENT_DISCONNECTED");
      RCLCPP_WARN(
        get_logger(), "Global route rejected: start and goal belong to disconnected free surfaces");
      return false;
    }

    global_route_ids_ = std::move(route);
    global_route_length_ = routeLength(global_route_ids_);
    current_stage_route_index_ = 0U;
    segment_start_route_index_ = 0U;
    route_active_ = true;
    stored_raw_goal_ = raw_goal;
    stored_raw_goal_valid_ = true;
    dynamic_replan_waiting_ = false;
    route_uses_dynamic_overlay_ = last_plan_was_dynamic_;

    const auto & final_surface = candidates_[global_route_ids_.back()];
    goal_snap_distance_ = std::hypot(
      static_cast<double>(final_surface.x) - raw_goal.point.x,
      static_cast<double>(final_surface.y) - raw_goal.point.y);
    final_goal_msg_.header.frame_id = frame_id_;
    final_goal_msg_.header.stamp = now();
    final_goal_msg_.point.x = final_surface.x;
    final_goal_msg_.point.y = final_surface.y;
    final_goal_msg_.point.z = static_cast<double>(final_surface.z) + robot_ground_offset_;
    final_goal_pub_->publish(final_goal_msg_);
    snapped_goal_debug_pub_->publish(final_goal_msg_);
    publishGlobalGuidePath(0U);
    publishNextStage(0U);
    return true;
  }

  void updateGlobalRouteProgress()
  {
    if (!route_active_ || global_route_ids_.empty()) {
      return;
    }
    const double final_distance = trackingDistance(
      final_goal_msg_.point.x, final_goal_msg_.point.y, final_goal_msg_.point.z);
    if (final_distance <= final_reached_tolerance_) {
      route_active_ = false;
      stored_raw_goal_valid_ = false;
      dynamic_replan_waiting_ = false;
      route_uses_dynamic_overlay_ = false;
      std::ostringstream status;
      status << "global_route=GOAL_REACHED distance=" << final_distance
             << " distance_metric=" << (planar_tracking_ ? "XY" : "XYZ");
      goal_status_ = status.str();
      global_route_ids_.clear();
      publishGlobalGuidePath(0U);

      // route_active_ 变为 false 后定时器不再重发阶段航点。若不显式发布一个
      // 机身当前位置，localPlanner 会永久保留最后的阶段/最终航点并继续输出速度。
      geometry_msgs::msg::PointStamped hold_position;
      hold_position.header.frame_id = frame_id_;
      hold_position.header.stamp = now();
      hold_position.point.x = odom_x_;
      hold_position.point.y = odom_y_;
      hold_position.point.z = odom_z_;
      current_stage_goal_msg_ = hold_position;
      goal_pub_->publish(hold_position);
      if (publish_guide_waypoint_) {
        guide_waypoint_pub_->publish(hold_position);
      }
      far_stage_status_ = "GOAL_REACHED";
      return;
    }

    const auto & stage = candidates_[global_route_ids_[current_stage_route_index_]];
    const double stage_distance = trackingDistance(stage.x, stage.y,
      static_cast<double>(stage.z) + robot_ground_offset_);
    if (current_stage_route_index_ + 1U >= global_route_ids_.size() ||
      stage_distance > stage_reached_tolerance_)
    {
      return;
    }

    const std::size_t nearest_index = nearestRouteIndex(segment_start_route_index_);
    publishGlobalGuidePath(nearest_index);
    publishNextStage(nearest_index);
  }

  void publishLegacySnappedGoal(const geometry_msgs::msg::PointStamped & raw_goal)
  {
    const int seed_id = findSeedCandidate();
    if (seed_id < 0) {
      goal_status_ = "goal_snap=NO_START_SURFACE";
      return;
    }
    buildBlockedCandidateMask(candidates_[seed_id].z);
    const auto goal_candidates = findGoalCandidates(raw_goal, candidates_[seed_id].z, true);
    if (goal_candidates.empty()) {
      goal_status_ = "goal_snap=NO_FREE_SURFACE_REJECTED";
      return;
    }
    const auto & surface = candidates_[goal_candidates.front()];
    geometry_msgs::msg::PointStamped output;
    output.header.frame_id = frame_id_;
    output.header.stamp = now();
    output.point.x = surface.x;
    output.point.y = surface.y;
    output.point.z = static_cast<double>(surface.z) + robot_ground_offset_;
    final_goal_pub_->publish(output);
    goal_pub_->publish(output);
    snapped_goal_debug_pub_->publish(output);
    goal_status_ = "goal_snap=OK_GLOBAL_ROUTE_DISABLED";
  }

  void onRawGoal(const geometry_msgs::msg::PointStamped::SharedPtr raw_goal)
  {
    geometry_msgs::msg::PointStamped request = *raw_goal;
    if (request.header.frame_id.empty()) {
      request.header.frame_id = frame_id_;
    }
    if (request.header.frame_id != frame_id_) {
      goal_status_ = "global_route=GOAL_FRAME_MISMATCH expected=" + frame_id_ +
        " received=" + request.header.frame_id;
      RCLCPP_ERROR(
        get_logger(), "Goal frame '%s' does not match map frame '%s'; goal rejected",
        request.header.frame_id.c_str(), frame_id_.c_str());
      publishStatus();
      return;
    }
    if (!map_loaded_) {
      goal_status_ = "global_route=MAP_NOT_READY";
      publishStatus();
      return;
    }
    if (!odom_ready_) {
      pending_raw_goal_ = request;
      has_pending_raw_goal_ = true;
      goal_status_ = "global_route=WAITING_ODOMETRY";
      publishStatus();
      return;
    }

    request.header.stamp = now();
    stored_raw_goal_ = request;
    stored_raw_goal_valid_ = true;
    dynamic_replan_waiting_ = false;
    dynamic_replan_trigger_ = "NEW_GOAL";
    if (!goal_snap_enabled_) {
      cancelCurrentNavigation();
      stored_raw_goal_valid_ = false;
      goal_status_ = "goal_snap=DISABLED_REJECTED_FOR_SAFETY";
    } else if (global_route_enabled_) {
      planGlobalRoute(request, false);
    } else {
      cancelCurrentNavigation();
      stored_raw_goal_valid_ = false;
      publishLegacySnappedGoal(request);
    }
    publishStatus();
  }

  std::string pcd_path_;
  std::string frame_id_;
  double source_voxel_size_{0.05};
  bool publish_full_map_{true};
  double display_voxel_size_{0.20};

  double xy_resolution_{0.10};
  double z_resolution_{0.05};
  double support_radius_{0.30};
  double support_z_tolerance_{0.10};
  int min_support_cells_{8};
  int min_support_sectors_{3};
  double candidate_min_separation_{0.35};
  double neighbor_distance_{0.22};
  double max_height_delta_{0.12};
  double max_slope_deg_{30.0};
  double slope_height_slack_{0.04};
  bool stair_enabled_{false};
  double stair_max_step_height_{0.22};
  double stair_max_horizontal_gap_{0.18};

  double robot_ground_offset_{0.62};
  double sensor_offset_x_{0.0};
  double sensor_offset_y_{0.0};
  double seed_xy_radius_{0.40};
  double seed_z_tolerance_{0.30};
  double search_below_min_{0.35};
  double search_below_max_{0.90};
  double layer_switch_hysteresis_{0.25};
  double max_height_from_seed_when_stairs_disabled_{0.20};
  double local_radius_{8.0};
  bool stable_global_terrain_{false};
  double ground_fill_radius_{0.25};

  double obstacle_min_height_{0.25};
  double obstacle_max_height_{1.20};
  double ground_below_tolerance_{0.12};
  int min_points_per_column_{3};
  int min_obstacle_points_{4};
  double min_obstacle_ratio_{0.15};
  int obstacle_column_max_samples_{2};
  bool unknown_is_obstacle_{false};
  double publish_rate_hz_{2.5};
  double recompute_distance_{0.05};
  double recompute_height_{0.03};

  bool goal_snap_enabled_{true};
  std::string raw_goal_topic_;
  std::string output_goal_topic_;
  std::string final_goal_topic_;
  double goal_snap_radius_{0.60};
  double goal_max_vertical_error_{0.45};
  bool global_route_enabled_{true};
  bool planar_tracking_{false};
  double stage_distance_{2.0};
  double stage_retry_timeout_sec_{2.0};
  std::vector<double> stage_trial_distances_;
  double stage_reached_tolerance_{0.55};
  double final_reached_tolerance_{0.30};
  double body_clearance_radius_{0.10};
  double preferred_clearance_radius_{0.325};
  double proximity_cost_weight_{3.0};
  double goal_snap_cost_weight_{5.0};
  double start_snap_radius_{0.60};
  bool global_unknown_is_blocked_{false};
  double vertical_cost_weight_{2.0};
  double route_visualization_height_{0.08};
  bool publish_guide_waypoint_{false};

  bool dynamic_obstacles_enabled_{true};
  std::string dynamic_obstacle_topic_;
  double dynamic_obstacle_height_threshold_{0.30};
  double dynamic_min_height_above_surface_{0.25};
  double dynamic_max_height_above_surface_{1.20};
  double dynamic_observation_radius_{6.0};
  double dynamic_self_filter_radius_{0.25};
  double dynamic_voxel_size_{0.10};
  int dynamic_confirmation_frames_{2};
  double dynamic_confirmation_max_gap_sec_{0.60};
  double dynamic_persistence_sec_{6.0};
  double dynamic_static_match_radius_{0.18};
  double dynamic_static_match_z_tolerance_{0.15};
  double dynamic_clearance_radius_{0.40};
  double dynamic_replan_min_interval_sec_{0.50};
  double dynamic_replan_retry_sec_{1.0};

  std::string odom_topic_;
  std::string terrain_topic_;
  std::string terrain_local_topic_;
  std::string full_map_topic_;
  std::string candidates_debug_topic_;
  std::string selected_ground_topic_;
  std::string free_debug_topic_;
  std::string obstacle_debug_topic_;
  std::string unknown_debug_topic_;
  std::string snapped_goal_debug_topic_;
  std::string global_guide_path_topic_;
  std::string blocked_candidates_topic_;
  std::string status_topic_;
  std::string far_status_topic_;
  std::string guide_waypoint_topic_;
  std::string dynamic_obstacles_debug_topic_;
  std::string dynamic_blocked_candidates_topic_;

  CloudT::Ptr source_cloud_{new CloudT()};
  ColumnMap columns_;
  std::vector<SurfaceCandidate> candidates_;
  std::vector<NeighborOffset> support_offsets_;
  std::vector<NeighborOffset> connectivity_offsets_;
  std::vector<NeighborOffset> fill_offsets_;
  std::vector<NeighborOffset> collision_offsets_;
  std::vector<NeighborOffset> dynamic_collision_offsets_;
  std::vector<std::uint8_t> candidate_blocked_;
  std::vector<std::uint8_t> dynamic_candidate_blocked_;
  std::vector<float> candidate_proximity_penalty_;
  std::vector<int> global_route_ids_;
  std::unordered_map<DynamicVoxelKey, DynamicObstacleVoxel, DynamicVoxelKeyHash>
    dynamic_obstacle_voxels_;

  bool map_loaded_{false};
  bool odom_ready_{false};
  bool local_cache_ready_{false};
  bool localization_ready_{false};
  bool wait_for_unready_{false};
  double odom_stamp_fence_{0.0};
  bool has_last_seed_{false};
  bool route_active_{false};
  bool has_pending_raw_goal_{false};
  bool stage_status_matched_{false};
  bool stage_no_path_active_{false};
  bool stage_trials_exhausted_{false};
  bool stored_raw_goal_valid_{false};
  bool dynamic_replan_waiting_{false};
  bool route_uses_dynamic_overlay_{false};
  bool last_plan_was_dynamic_{false};
  bool dynamic_observation_dirty_{false};
  double odom_x_{0.0};
  double odom_y_{0.0};
  double odom_z_{0.0};
  double last_recompute_x_{0.0};
  double last_recompute_y_{0.0};
  double last_recompute_z_{0.0};
  double last_seed_ground_z_{0.0};
  double global_route_length_{0.0};
  double start_snap_distance_{0.0};
  double goal_snap_distance_{0.0};
  std::size_t current_stage_route_index_{0U};
  std::size_t segment_start_route_index_{0U};
  std::size_t current_stage_trial_index_{0U};
  std::size_t blocked_candidate_count_{0U};
  std::size_t eligible_candidate_count_{0U};
  std::size_t dynamic_last_input_points_{0U};
  std::size_t dynamic_last_static_matches_{0U};
  std::size_t dynamic_last_novel_observations_{0U};
  std::size_t active_dynamic_voxel_count_{0U};
  std::size_t dynamic_blocked_candidate_count_{0U};
  std::size_t dynamic_replan_attempt_count_{0U};
  std::size_t dynamic_replan_success_count_{0U};
  std::string current_status_{"STARTING"};
  std::string goal_status_;
  std::string far_stage_status_{"IDLE"};
  std::string dynamic_replan_trigger_;
  std::string dynamic_frame_error_;
  std::chrono::steady_clock::time_point stage_no_path_since_{};
  std::chrono::steady_clock::time_point stage_publish_time_{};
  std::chrono::steady_clock::time_point last_dynamic_replan_time_{};
  geometry_msgs::msg::PointStamped pending_raw_goal_;
  geometry_msgs::msg::PointStamped stored_raw_goal_;
  geometry_msgs::msg::PointStamped final_goal_msg_;
  geometry_msgs::msg::PointStamped current_stage_goal_msg_;

  sensor_msgs::msg::PointCloud2 full_map_msg_;
  sensor_msgs::msg::PointCloud2 candidates_debug_msg_;
  sensor_msgs::msg::PointCloud2 terrain_msg_;
  sensor_msgs::msg::PointCloud2 terrain_local_msg_;
  sensor_msgs::msg::PointCloud2 selected_ground_msg_;
  sensor_msgs::msg::PointCloud2 free_debug_msg_;
  sensor_msgs::msg::PointCloud2 obstacle_debug_msg_;
  sensor_msgs::msg::PointCloud2 unknown_debug_msg_;
  sensor_msgs::msg::PointCloud2 blocked_candidates_msg_;
  nav_msgs::msg::Path global_guide_path_msg_;

  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr terrain_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr terrain_local_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr full_map_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr candidates_debug_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr selected_ground_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr free_debug_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr obstacle_debug_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr unknown_debug_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr blocked_candidates_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr dynamic_obstacles_debug_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr
  dynamic_blocked_candidates_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr global_guide_path_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr goal_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr final_goal_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr snapped_goal_debug_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr guide_waypoint_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr ready_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initial_pose_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr raw_goal_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr far_status_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr dynamic_obstacle_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace far_pcd_terrain_adapter

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<far_pcd_terrain_adapter::FarPcdTerrainAdapter>());
  rclcpp::shutdown();
  return 0;
}

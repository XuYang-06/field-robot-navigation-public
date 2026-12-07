#include "ndt_initial_localizer/registration_backend.hpp"
#include "ndt_initial_localizer/robot_ground_support.hpp"
#include "ndt_initial_localizer/candidate_consistency.hpp"

#include <Eigen/Eigenvalues>

#include <pcl/PointIndices.h>
#include <pcl/features/fpfh.h>
#include <pcl/features/normal_3d.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/common/transforms.h>
#include <pcl/search/kdtree.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pclomp/gicp_omp.h>
#include <pclomp/ndt_omp.h>

#ifdef HAVE_TEASERPP
#include <teaser/registration.h>
#endif

#ifdef HAVE_SMALL_GICP
#include <small_gicp/registration/registration_helper.hpp>
#endif

#include <geometry_msgs/msg/pose_array.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2_ros/transform_broadcaster.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cctype>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <memory>
#include <mutex>
#include <numeric>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

using namespace std::chrono_literals;
using ndt_initial_localizer::RegistrationResult;

namespace
{
using PointT = pcl::PointXYZI;
using CloudT = pcl::PointCloud<PointT>;

double normalizeAngle(double angle)
{
  while (angle > M_PI) {
    angle -= 2.0 * M_PI;
  }
  while (angle < -M_PI) {
    angle += 2.0 * M_PI;
  }
  return angle;
}

double deg2rad(double deg) { return deg * M_PI / 180.0; }
double rad2deg(double rad) { return rad * 180.0 / M_PI; }

Eigen::Matrix4f poseToMatrix(const geometry_msgs::msg::Pose & pose)
{
  Eigen::Quaternionf q(
    static_cast<float>(pose.orientation.w),
    static_cast<float>(pose.orientation.x),
    static_cast<float>(pose.orientation.y),
    static_cast<float>(pose.orientation.z));
  if (q.norm() < 1e-6f) {
    q = Eigen::Quaternionf::Identity();
  } else {
    q.normalize();
  }

  Eigen::Matrix4f out = Eigen::Matrix4f::Identity();
  out.block<3, 3>(0, 0) = q.toRotationMatrix();
  out(0, 3) = static_cast<float>(pose.position.x);
  out(1, 3) = static_cast<float>(pose.position.y);
  out(2, 3) = static_cast<float>(pose.position.z);
  return out;
}

geometry_msgs::msg::Pose matrixToPose(const Eigen::Matrix4f & transform)
{
  geometry_msgs::msg::Pose pose;
  pose.position.x = transform(0, 3);
  pose.position.y = transform(1, 3);
  pose.position.z = transform(2, 3);
  Eigen::Quaternionf q(transform.block<3, 3>(0, 0));
  q.normalize();
  pose.orientation.x = q.x();
  pose.orientation.y = q.y();
  pose.orientation.z = q.z();
  pose.orientation.w = q.w();
  return pose;
}

double yawFromMatrix(const Eigen::Matrix4f & transform)
{
  return std::atan2(transform(1, 0), transform(0, 0));
}

Eigen::Matrix4f setYawKeepTranslation(const Eigen::Matrix4f & base, double yaw)
{
  Eigen::Matrix4f out = Eigen::Matrix4f::Identity();
  const float c = static_cast<float>(std::cos(yaw));
  const float s = static_cast<float>(std::sin(yaw));
  out(0, 0) = c;
  out(0, 1) = -s;
  out(1, 0) = s;
  out(1, 1) = c;
  out(0, 3) = base(0, 3);
  out(1, 3) = base(1, 3);
  out(2, 3) = base(2, 3);
  return out;
}

Eigen::Matrix4f setPlanarPoseFromBase(const Eigen::Matrix4f & base, double x, double y, double yaw)
{
  Eigen::Matrix4f out = setYawKeepTranslation(base, yaw);
  out(0, 3) = static_cast<float>(x);
  out(1, 3) = static_cast<float>(y);
  return out;
}

bool matrixFinite(const Eigen::Matrix4f & transform)
{
  for (int r = 0; r < 4; ++r) {
    for (int c = 0; c < 4; ++c) {
      if (!std::isfinite(transform(r, c))) {
        return false;
      }
    }
  }
  return true;
}

void rpyFromMatrix(const Eigen::Matrix4f & transform, double & roll, double & pitch, double & yaw)
{
  const auto pose = matrixToPose(transform);
  tf2::Quaternion q;
  tf2::fromMsg(pose.orientation, q);
  tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);
}

std::string poseSummary(const Eigen::Matrix4f & transform)
{
  double roll = 0.0;
  double pitch = 0.0;
  double yaw = 0.0;
  rpyFromMatrix(transform, roll, pitch, yaw);
  std::ostringstream ss;
  ss << "x=" << transform(0, 3) << " y=" << transform(1, 3) << " z=" << transform(2, 3)
     << " roll_deg=" << rad2deg(roll) << " pitch_deg=" << rad2deg(pitch)
     << " yaw_deg=" << rad2deg(yaw);
  return ss.str();
}

std::string sanitizeFilename(std::string text)
{
  for (auto & ch : text) {
    if (!std::isalnum(static_cast<unsigned char>(ch)) && ch != '_' && ch != '-') {
      ch = '_';
    }
  }
  if (text.size() > 80) {
    text.resize(80);
  }
  return text.empty() ? "unknown" : text;
}

}  // namespace

enum class LocalizationState
{
  UNINITIALIZED,
  TEMP_IDENTITY_TF_ONLY,
  WAITING_FOR_LOCAL_ODOM,
  WAITING_FOR_LOCAL_SCAN,
  WAITING_FOR_INITIALPOSE,
  COLLECTING_SUBMAP,
  GENERATING_CANDIDATES,
  NDT_RUNNING,
  CANDIDATE_READY,
  MATCH_ACCEPTED_NOT_CONFIRMED,
  LOCALIZED,
  LOCALIZATION_DEGRADED,
  RELOCALIZING,
  FAILED_SOURCE_SUBMAP_EMPTY,
  FAILED_ROI_EMPTY,
  FAILED_NDT_NOT_CONVERGED,
  FAILED_LOW_OVERLAP,
  FAILED_HIGH_RMSE,
  FAILED_LARGE_XY_OFFSET,
  FAILED_LARGE_YAW_OFFSET,
  FAILED_SCALE_MISMATCH,
  FAILED_DEGENERATE_STRUCTURE,
  FAILED_AMBIGUOUS_CANDIDATES,
  FAILED_MAP_ROBOT_GROUND_SUPPORT,
};

struct CloudQuality
{
  size_t points{0};
  double non_ground_ratio{0.0};
  double z_span{0.0};
  double xy_eigen_ratio{0.0};
  double scale_extent{0.0};
  double degeneracy_score{0.0};
  std::string degeneracy_reason{"OK"};
  bool degenerate{false};
};

struct OccupancyGrid2D
{
  double resolution{0.2};
  double min_x{0.0};
  double min_y{0.0};
  int width{0};
  int height{0};
  std::vector<uint8_t> occupied;

  bool valid() const
  {
    return resolution > 0.0 && width > 0 && height > 0 &&
      occupied.size() == static_cast<size_t>(width * height);
  }

  int index(int ix, int iy) const
  {
    return iy * width + ix;
  }

  bool inBounds(int ix, int iy) const
  {
    return ix >= 0 && iy >= 0 && ix < width && iy < height;
  }
};

struct VoxelKey3D
{
  int x{0};
  int y{0};
  int z{0};

  bool operator==(const VoxelKey3D & other) const
  {
    return x == other.x && y == other.y && z == other.z;
  }
};

struct VoxelKey3DHash
{
  std::size_t operator()(const VoxelKey3D & key) const
  {
    std::size_t seed = std::hash<int>{}(key.x);
    seed ^= std::hash<int>{}(key.y) + 0x9e3779b9U + (seed << 6U) + (seed >> 2U);
    seed ^= std::hash<int>{}(key.z) + 0x9e3779b9U + (seed << 6U) + (seed >> 2U);
    return seed;
  }
};

struct OccupancyGrid3D
{
  double resolution{0.2};
  std::unordered_set<VoxelKey3D, VoxelKey3DHash> occupied_near;

  bool valid() const
  {
    return resolution > 0.0 && !occupied_near.empty();
  }

  VoxelKey3D key(double x, double y, double z) const
  {
    return VoxelKey3D{
      static_cast<int>(std::floor(x / resolution)),
      static_cast<int>(std::floor(y / resolution)),
      static_cast<int>(std::floor(z / resolution))};
  }
};

struct GridMatchResult
{
  bool valid{false};
  std::string seed_backend{"grid_3d"};
  Eigen::Matrix4f transform{Eigen::Matrix4f::Identity()};
  double score{-std::numeric_limits<double>::infinity()};
  double hit_ratio{0.0};
  double reverse_hit_ratio{0.0};
  double symmetric_hit_ratio{0.0};
  double scale_ratio{0.0};
  double xy_offset{0.0};
  double yaw_offset_deg{0.0};
  double dx{0.0};
  double dy{0.0};
  size_t source_points{0};
  size_t hit_points{0};
  size_t target_hit_points{0};
  size_t local_target_points{0};
  int tested_candidates{0};
  std::string reject_reason;
};

struct FpfhFeatureSet
{
  CloudT::Ptr surface{new CloudT};
  CloudT::Ptr keypoints{new CloudT};
  pcl::PointCloud<pcl::FPFHSignature33>::Ptr descriptors{
    new pcl::PointCloud<pcl::FPFHSignature33>};
};

struct TeaserFrontendResult
{
  bool attempted{false};
  bool valid{false};
  GridMatchResult seed;
  size_t source_keypoints{0};
  size_t target_keypoints{0};
  size_t correspondences{0};
  size_t inliers{0};
  double inlier_ratio{0.0};
  double execution_time_ms{0.0};
  std::string reason;
};

struct FeatureMatch
{
  int source_index{-1};
  int target_index{-1};
  float descriptor_distance{std::numeric_limits<float>::infinity()};
};

struct MapConsistentCore
{
  CloudT::Ptr cloud{new CloudT};
  size_t input_points{0};
  double ratio{0.0};
  double rmse{std::numeric_limits<double>::infinity()};
};

class InitialLocalizerNode : public rclcpp::Node
{
public:
  InitialLocalizerNode()
  : Node("ndt_initial_localizer"),
    map_raw_(new CloudT),
    map_down_(new CloudT),
    planner_terrain_map_(new CloudT),
    planner_free_debug_(new CloudT),
    planner_obstacle_debug_(new CloudT),
    planner_unknown_debug_(new CloudT),
    roi_map_(new CloudT),
    source_submap_(new CloudT)
  {
    loadParams();
    loadMap();

    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    local_cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      local_cloud_topic_, rclcpp::SensorDataQoS(),
      std::bind(&InitialLocalizerNode::cloudCallback, this, std::placeholders::_1));
    local_odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      local_odom_topic_, rclcpp::SensorDataQoS(),
      std::bind(&InitialLocalizerNode::odomCallback, this, std::placeholders::_1));
    initial_pose_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      initial_pose_topic_, 5,
      std::bind(&InitialLocalizerNode::initialPoseCallback, this, std::placeholders::_1));
    confirm_sub_ = create_subscription<std_msgs::msg::Bool>(
      confirm_topic_, 5,
      std::bind(&InitialLocalizerNode::confirmCallback, this, std::placeholders::_1));
    reject_sub_ = create_subscription<std_msgs::msg::Bool>(
      reject_topic_, 5,
      std::bind(&InitialLocalizerNode::rejectCallback, this, std::placeholders::_1));

    auto cloud_qos = rclcpp::QoS(rclcpp::KeepLast(5)).reliable();
    auto map_cloud_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    auto raw_map_cloud_qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort().durability_volatile();
    auto status_qos = rclcpp::QoS(rclcpp::KeepLast(10)).reliable();

    global_cloud_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(global_cloud_topic_, cloud_qos);
    global_odom_pub_ = create_publisher<nav_msgs::msg::Odometry>(global_odom_topic_, 20);
    ready_pub_ = create_publisher<std_msgs::msg::Bool>(ready_topic_, status_qos);
    status_pub_ = create_publisher<std_msgs::msg::String>(status_topic_, status_qos);
    debug_status_pub_ = create_publisher<std_msgs::msg::String>("/ndt_localizer/status", status_qos);

    full_map_raw_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("/ndt_localizer/full_map_raw", raw_map_cloud_qos);
    full_map_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("/ndt_localizer/full_map", map_cloud_qos);
    planner_terrain_map_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(planner_terrain_map_topic_, map_cloud_qos);
    planner_free_debug_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("/ndt_localizer/planner_free_debug", map_cloud_qos);
    planner_obstacle_debug_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("/ndt_localizer/planner_obstacle_debug", map_cloud_qos);
    planner_unknown_debug_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("/ndt_localizer/planner_unknown_debug", map_cloud_qos);
    roi_map_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("/ndt_localizer/roi_map", cloud_qos);
    source_submap_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("/ndt_localizer/source_submap", cloud_qos);
    ndt_aligned_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("/ndt_localizer/ndt_aligned_submap", cloud_qos);
    final_aligned_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("/ndt_localizer/final_aligned_submap", cloud_qos);
    best_candidate_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("/ndt_localizer/best_candidate_submap", cloud_qos);
    second_candidate_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("/ndt_localizer/second_candidate_submap", cloud_qos);
    candidate_submap_pubs_.push_back(create_publisher<sensor_msgs::msg::PointCloud2>("/ndt_localizer/candidate_0_submap", cloud_qos));
    candidate_submap_pubs_.push_back(create_publisher<sensor_msgs::msg::PointCloud2>("/ndt_localizer/candidate_1_submap", cloud_qos));
    candidate_submap_pubs_.push_back(create_publisher<sensor_msgs::msg::PointCloud2>("/ndt_localizer/candidate_2_submap", cloud_qos));
    fused_debug_map_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("/ndt_localizer/fused_debug_map", cloud_qos);
    initial_guess_pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("/ndt_localizer/initial_guess_pose", 2);
    ndt_pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("/ndt_localizer/ndt_pose", 2);
    final_pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("/ndt_localizer/final_pose", 2);
    candidate_poses_pub_ = create_publisher<geometry_msgs::msg::PoseArray>("/ndt_localizer/candidate_poses", 2);

    timer_ = create_wall_timer(500ms, std::bind(&InitialLocalizerNode::timerCallback, this));

    publishStatus(map_loaded_ ?
      "TEMP_IDENTITY_TF_ONLY: map loaded, waiting for local odometry and an initial pose" :
      "MAP_LOAD_FAILED: " + map_load_error_);
    RCLCPP_INFO(
      get_logger(),
      "Optimized matcher active: coarse-to-fine grid search, limited full grid scoring, "
      "reused validation KDTree and aligned-cloud cache");
    publishFullMapRaw(true);
    publishFullMap();
    publishPlannerTerrainMap();
  }

private:
  enum class State
  {
    WAIT_LOCAL_INPUT,
    WAIT_INITIAL_GUESS,
    WAIT_STATIONARY,
    COLLECT_SUBMAP,
    RUN_NDT,
    LOCALIZED,
    FAILED,
  };

  template<typename T>
  void getParam(const std::string & name, T & value, const T & default_value)
  {
    declare_parameter<T>(name, default_value);
    get_parameter(name, value);
  }

  void loadParams()
  {
    getParam(
      "map.pcd_path", pcd_path_,
      std::string("src/slam/point_lio_unilidar/PCD/scans.pcd"));
    getParam("map.frame_id", map_frame_, std::string("map"));
    getParam("map.voxel_size", map_voxel_size_, 0.10);
    getParam("map.full_publish_interval_sec", full_map_publish_interval_sec_, 1.0);
    getParam("map.publish_raw_map", publish_raw_map_, true);
    getParam("map.raw_publish_interval_sec", raw_map_publish_interval_sec_, 5.0);

    getParam("planner_map.enabled", planner_map_enabled_, true);
    getParam("planner_map.topic", planner_terrain_map_topic_, std::string("/ndt_localizer/planner_terrain_map"));
    getParam("planner_map.voxel_size", planner_map_voxel_size_, 0.15);
    getParam("planner_map.free_height_above_min_z", planner_map_free_height_, 0.25);
    getParam("planner_map.ground_height_threshold", planner_ground_height_threshold_, 0.15);
    getParam("planner_map.obstacle_min_height", planner_obstacle_min_height_, 0.25);
    getParam("planner_map.obstacle_max_height", planner_obstacle_max_height_, 1.20);
    getParam("planner_map.min_points_per_cell", planner_min_points_per_cell_, 3);
    getParam("planner_map.min_obstacle_points", planner_min_obstacle_points_, 3);
    getParam("planner_map.min_obstacle_ratio", planner_min_obstacle_ratio_, 0.10);
    getParam(
      "planner_map.preserve_obstacle_columns", planner_preserve_obstacle_columns_, false);
    getParam(
      "planner_map.obstacle_column_max_samples",
      planner_obstacle_column_max_samples_, 0);
    getParam(
      "planner_map.publish_ground_below_obstacles",
      planner_publish_ground_below_obstacles_, false);
    getParam("planner_map.ground_neighborhood_radius", planner_ground_neighborhood_radius_, 0.60);
    getParam("planner_map.ground_quantile", planner_ground_quantile_, 0.25);
    getParam("planner_map.min_ground_neighbors", planner_min_ground_neighbors_, 3);
    getParam("planner_map.unknown_is_obstacle", planner_unknown_is_obstacle_, false);
    getParam("planner_map.obstacle_inflation_radius", planner_obstacle_inflation_radius_, 0.0);
    getParam("planner_map.obstacle_intensity", planner_map_obstacle_intensity_, 1.0);
    getParam("planner_map.free_intensity", planner_map_free_intensity_, 0.0);
    getParam("planner_map.unknown_intensity", planner_map_unknown_intensity_, -1.0);
    getParam("planner_map.publish_debug_layers", publish_planner_debug_layers_, true);

    getParam("topics.local_cloud", local_cloud_topic_, std::string("/registered_scan_local"));
    getParam("topics.local_odometry", local_odom_topic_, std::string("/state_estimation_local"));
    getParam("topics.initial_pose", initial_pose_topic_, std::string("/initialpose"));
    getParam("topics.global_cloud", global_cloud_topic_, std::string("/registered_scan"));
    getParam("topics.global_odometry", global_odom_topic_, std::string("/state_estimation"));
    getParam("topics.ready", ready_topic_, std::string("/localization_ready"));
    getParam("topics.status", status_topic_, std::string("/localization_status"));

    getParam("frames.local", local_frame_, std::string("camera_init"));
    getParam("frames.robot", robot_frame_, std::string("aft_mapped"));
    getParam(
      "visualization.heading_frame", visualization_heading_frame_,
      std::string("vehicle_heading_green"));
    getParam("visualization.heading_yaw_offset_deg", visualization_heading_yaw_offset_deg_, -90.0);

    getParam("initial_guess.roi_size_x", roi_size_x_, 18.0);
    getParam("initial_guess.roi_size_y", roi_size_y_, 18.0);
    getParam("initial_guess.roi_size_z", roi_size_z_, 5.0);
    getParam("initial_guess.yaw_search_range_deg", yaw_search_range_deg_, 5.0);
    getParam("initial_guess.yaw_search_step_deg", yaw_search_step_deg_, 1.0);

    getParam("frontend.grid_match.enabled", grid_match_enabled_, true);
    getParam("frontend.grid_match.required", grid_match_required_, true);
    getParam("frontend.grid_match.use_3d", grid_match_use_3d_, true);
    getParam("frontend.grid_match.resolution", grid_match_resolution_, 0.20);
    getParam("frontend.grid_match.hit_radius", grid_match_hit_radius_, 0.30);
    getParam("frontend.grid_match.xy_search_range", grid_match_xy_search_range_, 3.0);
    getParam("frontend.grid_match.xy_step", grid_match_xy_step_, 0.20);
    getParam("frontend.grid_match.yaw_search_range_deg", grid_match_yaw_search_range_deg_, 5.0);
    getParam("frontend.grid_match.yaw_step_deg", grid_match_yaw_step_deg_, 1.0);
    getParam("frontend.grid_match.min_hit_ratio", grid_match_min_hit_ratio_, 0.18);
    getParam("frontend.grid_match.min_reverse_hit_ratio", grid_match_min_reverse_hit_ratio_, 0.05);
    getParam("frontend.grid_match.min_scale_ratio", grid_match_min_scale_ratio_, 0.35);
    getParam("frontend.grid_match.score_xy_penalty", grid_match_score_xy_penalty_, 0.002);
    getParam("frontend.grid_match.score_yaw_penalty", grid_match_score_yaw_penalty_, 0.001);
    getParam("frontend.grid_match.scale_bbox_margin", grid_match_scale_bbox_margin_, 0.50);
    getParam("frontend.grid_match.top_k", grid_match_top_k_, 5);
    getParam("frontend.grid_match.nms_translation", grid_match_nms_translation_, 0.60);
    getParam("frontend.grid_match.nms_yaw_deg", grid_match_nms_yaw_deg_, 2.0);
    getParam("frontend.grid_match.forward_score_weight", grid_match_forward_weight_, 0.20);
    getParam("frontend.grid_match.reverse_score_weight", grid_match_reverse_weight_, 0.35);
    getParam("frontend.grid_match.symmetric_score_weight", grid_match_symmetric_weight_, 0.35);
    getParam("frontend.grid_match.scale_score_weight", grid_match_scale_weight_, 0.10);

    getParam("frontend.teaser.enabled", teaser_enabled_, true);
    getParam("frontend.teaser.required", teaser_required_, false);
    getParam("frontend.teaser.keep_grid_candidates", teaser_keep_grid_candidates_, true);
    getParam("frontend.teaser.voxel_size", teaser_voxel_size_, 0.25);
    getParam("frontend.teaser.normal_radius", teaser_normal_radius_, 0.60);
    getParam("frontend.teaser.feature_radius", teaser_feature_radius_, 1.00);
    getParam("frontend.teaser.max_keypoints", teaser_max_keypoints_, 1800);
    getParam("frontend.teaser.max_correspondences", teaser_max_correspondences_, 800);
    getParam("frontend.teaser.feature_ratio_threshold", teaser_feature_ratio_threshold_, 0.85);
    getParam("frontend.teaser.mutual_correspondence", teaser_mutual_correspondence_, true);
    getParam("frontend.teaser.min_correspondences", teaser_min_correspondences_, 60);
    getParam("frontend.teaser.min_inliers", teaser_min_inliers_, 15);
    getParam("frontend.teaser.min_inlier_ratio", teaser_min_inlier_ratio_, 0.08);
    getParam("frontend.teaser.min_inlier_xy_extent", teaser_min_inlier_xy_extent_, 2.0);
    getParam("frontend.teaser.min_inlier_z_extent", teaser_min_inlier_z_extent_, 0.60);
    getParam("frontend.teaser.noise_bound", teaser_noise_bound_, 0.30);
    getParam("frontend.teaser.rotation_gnc_factor", teaser_rotation_gnc_factor_, 1.40);
    getParam("frontend.teaser.rotation_max_iterations", teaser_rotation_max_iterations_, 100);
    getParam("frontend.teaser.rotation_cost_threshold", teaser_rotation_cost_threshold_, 1.0e-6);
    getParam("frontend.teaser.max_clique_time_sec", teaser_max_clique_time_sec_, 0.30);
    getParam("frontend.teaser.max_clique_threads", teaser_max_clique_threads_, 4);
    getParam("frontend.teaser.max_translation_from_initial", teaser_max_translation_from_initial_, 3.0);
    getParam("frontend.teaser.max_yaw_from_initial_deg", teaser_max_yaw_from_initial_deg_, 15.0);
    getParam("frontend.teaser.max_tilt_deg", teaser_max_tilt_deg_, 5.0);
    getParam("frontend.teaser.project_seed_to_planar", teaser_project_seed_to_planar_, true);

    teaser_voxel_size_ = std::max(0.05, teaser_voxel_size_);
    teaser_normal_radius_ = std::max(teaser_voxel_size_ * 1.5, teaser_normal_radius_);
    teaser_feature_radius_ = std::max(teaser_normal_radius_ * 1.25, teaser_feature_radius_);
    teaser_max_keypoints_ = std::max(50, teaser_max_keypoints_);
    teaser_max_correspondences_ = std::max(10, teaser_max_correspondences_);
    teaser_min_correspondences_ = std::max(6, teaser_min_correspondences_);
    teaser_min_inliers_ = std::max(3, teaser_min_inliers_);
    teaser_feature_ratio_threshold_ = std::max(
      0.10, std::min(1.0, teaser_feature_ratio_threshold_));
    teaser_min_inlier_ratio_ = std::max(0.0, std::min(1.0, teaser_min_inlier_ratio_));
    teaser_noise_bound_ = std::max(0.01, teaser_noise_bound_);
    teaser_rotation_gnc_factor_ = std::max(1.01, teaser_rotation_gnc_factor_);
    teaser_rotation_max_iterations_ = std::max(1, teaser_rotation_max_iterations_);
    teaser_max_clique_time_sec_ = std::max(0.01, teaser_max_clique_time_sec_);
    teaser_max_clique_threads_ = std::max(1, teaser_max_clique_threads_);

    getParam("submap.accumulation_duration", accumulation_duration_, 3.0);
    getParam("submap.min_frames", min_frames_, 5);
    getParam("submap.max_frames", max_frames_, 50);
    getParam("submap.min_points", min_points_, 1200);
    getParam("submap.voxel_size", submap_voxel_size_, 0.10);
    getParam("submap.min_range", min_range_, 0.8);
    getParam("submap.max_range", max_range_, 25.0);
    getParam("submap.require_stationary", require_stationary_, true);
    getParam("submap.max_stationary_translation", max_stationary_translation_, 0.08);
    getParam("submap.max_stationary_yaw_deg", max_stationary_yaw_deg_, 2.0);

    getParam("registration.enable_gicp_refinement", enable_gicp_refinement_, false);
    getParam("registration.force_planar_result", force_planar_result_, true);
    getParam("registration.backend", registration_backend_, std::string("ndt_omp"));

    getParam("small_gicp.type", small_gicp_type_, std::string("GICP"));
    getParam("small_gicp.downsampling_resolution", small_gicp_downsampling_resolution_, 0.25);
    getParam("small_gicp.voxel_resolution", small_gicp_voxel_resolution_, 1.0);
    getParam("small_gicp.max_correspondence_distance", small_gicp_max_corr_dist_, 1.0);
    getParam("small_gicp.rotation_epsilon_deg", small_gicp_rotation_epsilon_deg_, 0.1);
    getParam("small_gicp.translation_epsilon", small_gicp_translation_epsilon_, 0.001);
    getParam("small_gicp.max_iterations", small_gicp_max_iterations_, 30);
    getParam("small_gicp.num_threads", small_gicp_num_threads_, 4);
    getParam(
      "small_gicp.accept_max_iteration_candidate",
      small_gicp_accept_max_iteration_candidate_, true);
    getParam(
      "small_gicp.min_inliers_for_max_iteration_candidate",
      small_gicp_min_inliers_for_max_iteration_candidate_, 100);

    getParam("confirmation.require_manual_confirmation", require_manual_confirmation_, false);
    getParam("confirmation.confirm_topic", confirm_topic_, std::string("/confirm_localization"));
    getParam("confirmation.reject_topic", reject_topic_, std::string("/reject_localization"));

    getParam("ndt.resolutions", ndt_resolutions_, std::vector<double>{1.0, 0.5, 0.25});
    getParam("ndt.step_sizes", ndt_step_sizes_, std::vector<double>{0.30, 0.15, 0.08});
    getParam("ndt.max_iterations", ndt_max_iterations_, std::vector<int64_t>{40, 35, 30});
    getParam("ndt.transformation_epsilon", ndt_transformation_epsilon_, 0.01);
    getParam("ndt.num_threads", ndt_num_threads_, 4);
    getParam("ndt.neighborhood_search_method", ndt_search_method_, std::string("KDTREE"));

    getParam("gicp.enabled", gicp_enabled_, false);
    getParam("gicp.max_iterations", gicp_max_iterations_, 30);
    getParam("gicp.max_correspondence_distance", gicp_max_corr_dist_, 0.50);
    getParam("gicp.transformation_epsilon", gicp_transformation_epsilon_, 0.0001);
    getParam("gicp.rotation_epsilon", gicp_rotation_epsilon_, 0.0001);
    getParam("gicp.num_threads", gicp_num_threads_, 4);
    getParam("gicp.max_delta_translation_from_ndt", gicp_max_delta_translation_, 0.40);
    getParam("gicp.max_delta_yaw_deg_from_ndt", gicp_max_delta_yaw_deg_, 5.0);

    getParam("validation.inlier_distance", inlier_distance_, 0.50);
    getParam("validation.min_source_points", min_source_points_, 1500);
    getParam("validation.min_overlap_ratio", min_overlap_ratio_, 0.25);
    getParam("validation.min_target_coverage_ratio", min_target_coverage_ratio_, 0.08);
    getParam("validation.min_symmetric_overlap_ratio", min_symmetric_overlap_ratio_, 0.08);
    getParam("validation.max_external_rmse", max_external_rmse_, 0.55);
    getParam("validation.max_trimmed_rmse", max_trimmed_rmse_, 0.25);
    getParam("validation.max_symmetric_rmse", max_symmetric_rmse_, 0.35);
    getParam("validation.local_target_margin", validation_local_target_margin_, 0.50);
    getParam(
      "validation.min_correspondence_scale_ratio",
      min_correspondence_scale_ratio_, 0.65);
    getParam("validation.trim_ratio", trim_ratio_, 0.90);
    getParam("validation.max_roll_deg", max_roll_deg_, 8.0);
    getParam("validation.max_pitch_deg", max_pitch_deg_, 8.0);
    getParam("validation.max_z_difference", max_z_difference_, 0.80);
    getParam("validation.max_abs_roll_deg", max_roll_deg_, max_roll_deg_);
    getParam("validation.max_abs_pitch_deg", max_pitch_deg_, max_pitch_deg_);
    getParam(
      "validation.max_abs_z_correction",
      max_abs_z_correction_, max_abs_z_correction_);
    getParam("validation.max_deviation_from_initial_xy", max_deviation_xy_, 3.0);
    getParam("validation.max_deviation_from_initial_yaw_deg", max_deviation_yaw_deg_, 5.0);
    getParam("validation.required_consistent_results", required_consistent_results_, 2);
    getParam("validation.require_unambiguous_result", require_unambiguous_result_, false);
    getParam("validation.max_consistency_translation", max_consistency_translation_, 0.20);
    getParam("validation.max_consistency_yaw_deg", max_consistency_yaw_deg_, 3.0);
    getParam("validation.max_consistency_tilt_deg", max_consistency_tilt_deg_, 3.0);
    getParam("validation.require_robot_ground_support", require_robot_ground_support_, false);
    getParam("validation.robot_ground_support.sensor_offset_x", ground_support_sensor_offset_x_, 0.0);
    getParam("validation.robot_ground_support.sensor_offset_y", ground_support_sensor_offset_y_, 0.0);
    getParam("validation.robot_ground_support.radius", robot_ground_support_config_.radius, 0.40);
    getParam("validation.robot_ground_support.min_points", robot_ground_support_config_.min_points, 3);
    getParam("validation.robot_ground_support.min_sensor_to_ground_gap",
      robot_ground_support_config_.min_sensor_gap, 0.25);
    getParam("validation.robot_ground_support.max_sensor_to_ground_gap",
      robot_ground_support_config_.max_sensor_gap, 0.90);
    getParam("validation.robot_ground_support.max_height_band",
      robot_ground_support_config_.max_height_band, 0.06);
    getParam("validation.robot_ground_support.min_xy_spread",
      robot_ground_support_config_.min_xy_spread, 0.025);
    if (require_robot_ground_support_ && (!robot_ground_support_config_.valid() ||
      !std::isfinite(ground_support_sensor_offset_x_) ||
      !std::isfinite(ground_support_sensor_offset_y_)))
    {
      throw std::invalid_argument("Invalid validation.robot_ground_support configuration");
    }
    getParam("validation.min_roi_points", min_roi_points_, 500);
    getParam("validation.selection_rmse_weight", selection_rmse_weight_, 0.6);
    getParam("validation.selection_yaw_weight", selection_yaw_weight_, 0.006);
    getParam("validation.selection_xy_weight", selection_xy_weight_, 0.08);
    getParam("validation.selection_initial_bonus", selection_initial_bonus_, 0.05);
    getParam("validation.min_non_ground_ratio", min_non_ground_ratio_, 0.10);
    getParam("validation.min_candidate_score_gap", min_candidate_score_gap_, 0.15);
    getParam(
      "validation.equivalent_candidate_translation",
      equivalent_candidate_translation_, 0.15);
    getParam(
      "validation.equivalent_candidate_yaw_deg",
      equivalent_candidate_yaw_deg_, 1.0);
    getParam(
      "validation.consensus_cluster_translation",
      consensus_cluster_translation_, 0.35);
    getParam(
      "validation.consensus_cluster_yaw_deg",
      consensus_cluster_yaw_deg_, 3.0);
    getParam("validation.consensus_support_weight", consensus_support_weight_, 0.08);
    getParam("validation.min_height_variation", min_height_variation_, 0.15);
    getParam("validation.min_xy_eigen_ratio", min_xy_eigen_ratio_, 0.03);
    getParam("validation.enable_scale_check", enable_scale_check_, false);
    getParam("validation.min_scale_extent_ratio", min_scale_extent_ratio_, 0.08);
    getParam("validation.max_scale_extent_ratio", max_scale_extent_ratio_, 8.0);

    getParam("matching_filter.remove_lowest_z.enabled", remove_lowest_z_enabled_, true);
    getParam("matching_filter.remove_lowest_z.height_above_min", remove_lowest_z_height_, 0.25);
    getParam("matching_filter.remove_lowest_z.min_remaining_ratio", remove_lowest_z_min_ratio_, 0.15);
    getParam("matching_filter.remove_lowest_z.min_remaining_points", remove_lowest_z_min_points_, 900);
    getParam("matching_filter.remove_lowest_z.base_quantile", remove_lowest_z_base_quantile_, 0.05);
    remove_lowest_z_base_quantile_ = std::max(
      0.0, std::min(0.45, remove_lowest_z_base_quantile_));

    getParam(
      "matching_filter.map_consistent_core.enabled",
      map_consistent_core_enabled_, true);
    getParam(
      "matching_filter.map_consistent_core.coarse_max_distance",
      core_coarse_max_distance_, 1.0);
    getParam(
      "matching_filter.map_consistent_core.refined_max_distance",
      core_refined_max_distance_, 0.50);
    getParam(
      "matching_filter.map_consistent_core.min_points",
      core_min_points_, 1500);
    getParam(
      "matching_filter.map_consistent_core.min_ratio",
      core_min_ratio_, 0.25);
    getParam(
      "matching_filter.map_consistent_core.min_full_source_overlap_ratio",
      min_full_source_overlap_ratio_, 0.30);
    core_coarse_max_distance_ = std::max(0.05, core_coarse_max_distance_);
    core_refined_max_distance_ = std::max(0.05, core_refined_max_distance_);
    core_min_points_ = std::max(3, core_min_points_);
    core_min_ratio_ = std::max(0.01, std::min(1.0, core_min_ratio_));
    min_full_source_overlap_ratio_ =
      std::max(0.0, std::min(1.0, min_full_source_overlap_ratio_));

    getParam("matching_filter.ground_z.enabled", ground_z_enabled_, true);
    getParam("matching_filter.ground_z.quantile", ground_z_quantile_, 0.05);
    getParam("matching_filter.ground_z.band_height", ground_z_band_height_, 0.20);
    getParam(
      "matching_filter.ground_z.min_sensor_to_ground_gap",
      ground_z_min_sensor_gap_, 0.0);
    getParam(
      "matching_filter.ground_z.max_sensor_to_ground_gap",
      ground_z_max_sensor_gap_, 10.0);
    getParam(
      "matching_filter.ground_z.source_near_robot_radius",
      ground_z_source_near_robot_radius_, 0.0);
    getParam(
      "matching_filter.ground_z.source_near_robot_min_points",
      ground_z_source_near_robot_min_points_, 300);
    getParam(
      "matching_filter.ground_z.max_xy_correspondence_distance",
      ground_z_max_xy_distance_, 0.50);
    getParam(
      "matching_filter.ground_z.min_correspondences",
      ground_z_min_correspondences_, 300);
    getParam(
      "matching_filter.ground_z.min_correspondence_floor",
      ground_z_min_correspondence_floor_, 150);
    getParam(
      "matching_filter.ground_z.min_correspondence_ratio",
      ground_z_min_correspondence_ratio_, 0.70);
    getParam(
      "matching_filter.ground_z.max_adjustment_from_registration",
      ground_z_max_adjustment_, 0.30);
    getParam(
      "matching_filter.ground_z.max_residual_mad",
      ground_z_max_residual_mad_, 0.15);
    getParam(
      "matching_filter.ground_z.coarse_max_residual_mad",
      ground_z_coarse_max_residual_mad_, ground_z_max_residual_mad_);
    ground_z_quantile_ = std::max(0.0, std::min(0.45, ground_z_quantile_));
    ground_z_band_height_ = std::max(0.02, ground_z_band_height_);
    ground_z_min_sensor_gap_ = std::max(0.0, ground_z_min_sensor_gap_);
    ground_z_max_sensor_gap_ = std::max(
      ground_z_min_sensor_gap_ + 0.05, ground_z_max_sensor_gap_);
    ground_z_source_near_robot_radius_ = std::max(0.0, ground_z_source_near_robot_radius_);
    ground_z_source_near_robot_min_points_ = std::max(10, ground_z_source_near_robot_min_points_);
    ground_z_max_xy_distance_ = std::max(0.05, ground_z_max_xy_distance_);
    ground_z_min_correspondences_ = std::max(3, ground_z_min_correspondences_);
    ground_z_min_correspondence_floor_ = std::max(
      3, std::min(ground_z_min_correspondence_floor_, ground_z_min_correspondences_));
    ground_z_min_correspondence_ratio_ = std::max(
      0.0, std::min(1.0, ground_z_min_correspondence_ratio_));
    ground_z_max_adjustment_ = std::max(0.01, ground_z_max_adjustment_);
    ground_z_max_residual_mad_ = std::max(0.01, ground_z_max_residual_mad_);
    ground_z_coarse_max_residual_mad_ = std::max(
      ground_z_max_residual_mad_, ground_z_coarse_max_residual_mad_);

    getParam("periodic_check.enabled", periodic_check_enabled_, false);
    getParam("periodic_check.interval_sec", periodic_check_interval_sec_, 20.0);
    getParam("periodic_check.update_transform", periodic_check_update_transform_, false);
    getParam("periodic_check.max_translation_correction", periodic_max_translation_correction_, 0.30);
    getParam("periodic_check.max_yaw_correction_deg", periodic_max_yaw_correction_deg_, 3.0);

    getParam("odometry_guard.enabled", odometry_guard_enabled_, true);
    getParam("odometry_guard.max_translation_step", odom_guard_max_translation_step_, 0.80);
    getParam("odometry_guard.max_yaw_step_deg", odom_guard_max_yaw_step_deg_, 45.0);
    getParam("odometry_guard.max_speed_mps", odom_guard_max_speed_mps_, 3.0);
    getParam("odometry_guard.max_yaw_rate_degps", odom_guard_max_yaw_rate_degps_, 240.0);
    getParam("odometry_guard.require_monotonic_time", odom_guard_require_monotonic_time_, true);

    getParam("debug.publish_fused_debug_map", publish_fused_debug_map_, true);
    getParam("debug.fused_debug_interval_sec", fused_debug_interval_sec_, 1.0);
    getParam("debug.fused_debug_voxel_size", fused_debug_voxel_size_, 0.15);
    getParam("debug.publish_scale_diagnostics", publish_scale_diagnostics_, true);

    getParam("debug_dump.enabled", debug_dump_enabled_, true);
    getParam("debug_dump.dump_on_failure", dump_on_failure_, true);
    getParam("debug_dump.dump_on_reject", dump_on_reject_, true);
    getParam("debug_dump.dump_on_success", dump_on_success_, true);
    getParam(
      "debug_dump.dump_dir", debug_dump_dir_,
      std::string("/home/irl/ndt_initial_localizer_debug"));
  }

  void loadMap()
  {
    if (pcd_path_.empty()) {
      map_loaded_ = false;
      map_load_error_ = "map.pcd_path is empty";
      RCLCPP_ERROR(get_logger(), "%s", map_load_error_.c_str());
      return;
    }
    if (pcl::io::loadPCDFile<PointT>(pcd_path_, *map_raw_) != 0) {
      map_loaded_ = false;
      map_load_error_ = "failed to load PCD map: " + pcd_path_;
      RCLCPP_ERROR(get_logger(), "%s", map_load_error_.c_str());
      return;
    }
    map_raw_->is_dense = false;
    map_down_ = downsample(map_raw_, map_voxel_size_);
    buildPlannerTerrainMap();
    map_loaded_ = true;
    map_load_error_.clear();
    RCLCPP_INFO(
      get_logger(), "Loaded PCD map path=%s frame_id=%s raw_points=%zu filtered_points=%zu voxel_leaf=%.3f",
	      pcd_path_.c_str(), map_frame_.c_str(), map_raw_->size(), map_down_->size(), map_voxel_size_);
    RCLCPP_INFO(
      get_logger(),
      "Planner PCD terrain map topic=%s enabled=%d points=%zu free=%zu obstacle=%zu unknown=%zu voxel_leaf=%.3f ground_height=%.3f obstacle_height=[%.3f, %.3f]",
      planner_terrain_map_topic_.c_str(), planner_map_enabled_, planner_terrain_map_->size(),
      planner_free_debug_->size(), planner_obstacle_debug_->size(), planner_unknown_debug_->size(),
      planner_map_voxel_size_, planner_ground_height_threshold_, planner_obstacle_min_height_,
      planner_obstacle_max_height_);
  }

  void buildPlannerTerrainMap()
  {
    planner_terrain_map_->clear();
    planner_free_debug_->clear();
    planner_obstacle_debug_->clear();
    planner_unknown_debug_->clear();
    if (!planner_map_enabled_ || !map_raw_ || map_raw_->empty()) {
      return;
    }

    struct PlannerCell
    {
      std::vector<PointT> samples;
      double sum_x{0.0};
      double sum_y{0.0};
      float min_z{std::numeric_limits<float>::infinity()};
    };

    // 先保留每个 XY 格内的垂直回波，再根据周边格估计局部地面高度。这样地面起伏和
    // 不同楼层不会再统一与整张地图的最低 Z 比较，min_points_per_cell 也真正参与分类。
    const double sample_voxel = std::max(
      0.05, std::min(map_voxel_size_, planner_map_voxel_size_ * 0.5));
    CloudT::Ptr source = downsample(map_raw_, sample_voxel);
    std::unordered_map<VoxelKey3D, PlannerCell, VoxelKey3DHash> cells;
    cells.reserve(source->size() / 2U + 1U);
    for (const auto & p : source->points) {
      if (!pcl::isFinite(p)) {
        continue;
      }
      const VoxelKey3D key{
        static_cast<int>(std::floor(p.x / planner_map_voxel_size_)),
        static_cast<int>(std::floor(p.y / planner_map_voxel_size_)), 0};
      auto & cell = cells[key];
      cell.samples.push_back(p);
      cell.sum_x += p.x;
      cell.sum_y += p.y;
      cell.min_z = std::min(cell.min_z, p.z);
    }
    if (cells.empty()) {
      return;
    }

    planner_terrain_map_->points.reserve(cells.size());
    planner_free_debug_->points.reserve(cells.size() / 2);
    planner_obstacle_debug_->points.reserve(cells.size() / 2);
    planner_unknown_debug_->points.reserve(cells.size() / 4);
    std::vector<PointT> obstacle_seeds;
    const int neighbor_cells = std::max(
      0, static_cast<int>(std::ceil(
        planner_ground_neighborhood_radius_ / planner_map_voxel_size_)));
    const int required_cell_points = std::max(1, planner_min_points_per_cell_);
    const int required_ground_neighbors = std::max(1, planner_min_ground_neighbors_);
    const double ground_quantile = std::clamp(planner_ground_quantile_, 0.0, 1.0);

    for (const auto & entry : cells) {
      const VoxelKey3D & key = entry.first;
      const PlannerCell & cell = entry.second;
      PointT representative;
      const double sample_count = std::max<size_t>(1U, cell.samples.size());
      representative.x = static_cast<float>(cell.sum_x / sample_count);
      representative.y = static_cast<float>(cell.sum_y / sample_count);
      representative.z = cell.min_z;

      std::vector<float> nearby_ground_samples;
      nearby_ground_samples.reserve(
        static_cast<size_t>((2 * neighbor_cells + 1) * (2 * neighbor_cells + 1)));
      for (int dx = -neighbor_cells; dx <= neighbor_cells; ++dx) {
        for (int dy = -neighbor_cells; dy <= neighbor_cells; ++dy) {
          const auto neighbor = cells.find(VoxelKey3D{key.x + dx, key.y + dy, 0});
          if (neighbor == cells.end() ||
            static_cast<int>(neighbor->second.samples.size()) < required_cell_points ||
            !std::isfinite(neighbor->second.min_z))
          {
            continue;
          }
          nearby_ground_samples.push_back(neighbor->second.min_z);
        }
      }

      const bool enough_cell_points =
        static_cast<int>(cell.samples.size()) >= required_cell_points;
      const bool enough_ground_support =
        static_cast<int>(nearby_ground_samples.size()) >= required_ground_neighbors;
      if (!enough_cell_points || !enough_ground_support) {
        representative.intensity = static_cast<float>(planner_map_unknown_intensity_);
        planner_unknown_debug_->points.push_back(representative);
        if (planner_unknown_is_obstacle_) {
          representative.intensity = static_cast<float>(planner_map_obstacle_intensity_);
          planner_terrain_map_->points.push_back(representative);
          planner_obstacle_debug_->points.push_back(representative);
          obstacle_seeds.push_back(representative);
        }
        continue;
      }

      std::sort(nearby_ground_samples.begin(), nearby_ground_samples.end());
      const size_t ground_index = std::min(
        nearby_ground_samples.size() - 1U,
        static_cast<size_t>(std::floor(
          ground_quantile * static_cast<double>(nearby_ground_samples.size() - 1U))));
      const float local_ground_z = nearby_ground_samples[ground_index];
      const bool has_ground_return =
        cell.min_z <= local_ground_z + static_cast<float>(planner_ground_height_threshold_);

      int obstacle_return_count = 0;
      PointT obstacle_point = representative;
      for (const auto & sample : cell.samples) {
        const double relative_height = sample.z - local_ground_z;
        if (relative_height >= planner_obstacle_min_height_ &&
          relative_height <= planner_obstacle_max_height_)
        {
          if (obstacle_return_count == 0) {
            obstacle_point = sample;
          }
          ++obstacle_return_count;
        }
      }
      const double obstacle_ratio = static_cast<double>(obstacle_return_count) / sample_count;
      const bool has_obstacle_return =
        obstacle_return_count >= std::max(1, planner_min_obstacle_points_) &&
        obstacle_ratio >= std::clamp(planner_min_obstacle_ratio_, 0.0, 1.0);

      if (!has_ground_return) {
        representative.intensity = static_cast<float>(planner_map_unknown_intensity_);
        planner_unknown_debug_->points.push_back(representative);
        if (planner_unknown_is_obstacle_) {
          representative.intensity = static_cast<float>(planner_map_obstacle_intensity_);
          planner_terrain_map_->points.push_back(representative);
          planner_obstacle_debug_->points.push_back(representative);
          obstacle_seeds.push_back(representative);
        }
      } else if (has_obstacle_return) {
        // FAR 的动态轮廓滤波统计的是投影到 XY 图像后的命中次数。若把一整根
        // 竖直墙柱压成一个代表点，一格宽的墙只有 3 次相邻投影命中，会被
        // filter_count_value 当成稀疏噪声删除。离线静态 PCD 因此可选择保留
        // 每个 XY 格中的多个 Z 体素；FAR 后续仍会按 voxel_dim 做三维降采样。
        if (planner_preserve_obstacle_columns_) {
          std::vector<PointT> column_samples;
          column_samples.reserve(cell.samples.size());
          for (const auto & sample : cell.samples) {
            const double relative_height = sample.z - local_ground_z;
            if (relative_height < planner_obstacle_min_height_ ||
              relative_height > planner_obstacle_max_height_)
            {
              continue;
            }
            column_samples.push_back(sample);
          }
          std::sort(
            column_samples.begin(), column_samples.end(),
            [](const PointT & lhs, const PointT & rhs) {return lhs.z < rhs.z;});
          const size_t sample_limit = planner_obstacle_column_max_samples_ <= 0 ?
            column_samples.size() :
            std::min(
            column_samples.size(),
            static_cast<size_t>(planner_obstacle_column_max_samples_));
          for (size_t output_index = 0; output_index < sample_limit; ++output_index) {
            // 均匀抽取最低到最高的障碍回波。两层已经足以让连续三格的薄墙通过
            // FAR 的投影计数，同时避免把家具和 PCD 重影放大成十几倍障碍点。
            const size_t source_index = sample_limit <= 1U ? 0U :
              output_index * (column_samples.size() - 1U) / (sample_limit - 1U);
            PointT column_point = column_samples[source_index];
            column_point.intensity = static_cast<float>(planner_map_obstacle_intensity_);
            planner_terrain_map_->points.push_back(column_point);
            planner_obstacle_debug_->points.push_back(column_point);
          }
        } else {
          obstacle_point.intensity = static_cast<float>(planner_map_obstacle_intensity_);
          planner_terrain_map_->points.push_back(obstacle_point);
          planner_obstacle_debug_->points.push_back(obstacle_point);
        }

        // 原 terrainAnalysis 会同时输出墙脚附近的自由地面和墙体高度回波。
        // 保留地面点可避免 FAR 因“有墙就没有地面”而把墙边通道误判为断层。
        if (planner_publish_ground_below_obstacles_) {
          representative.z = cell.min_z;
          representative.intensity = static_cast<float>(planner_map_free_intensity_);
          planner_terrain_map_->points.push_back(representative);
          planner_free_debug_->points.push_back(representative);
        }
        obstacle_seeds.push_back(obstacle_point);
      } else {
        representative.z = cell.min_z;
        representative.intensity = static_cast<float>(planner_map_free_intensity_);
        planner_free_debug_->points.push_back(representative);
        planner_terrain_map_->points.push_back(representative);
      }
    }
    addInflatedPlannerObstacles(obstacle_seeds);
    planner_terrain_map_->width = static_cast<uint32_t>(planner_terrain_map_->points.size());
    planner_terrain_map_->height = 1;
    planner_terrain_map_->is_dense = false;
    finalizeDebugCloud(planner_free_debug_);
    finalizeDebugCloud(planner_obstacle_debug_);
    finalizeDebugCloud(planner_unknown_debug_);
  }

  void addInflatedPlannerObstacles(const std::vector<PointT> & obstacle_seeds)
  {
    if (planner_obstacle_inflation_radius_ <= 0.0 || obstacle_seeds.empty()) {
      return;
    }
    const double step = std::max(0.05, planner_map_voxel_size_);
    const int cells = static_cast<int>(std::ceil(planner_obstacle_inflation_radius_ / step));
    for (const auto & seed : obstacle_seeds) {
      for (int ix = -cells; ix <= cells; ++ix) {
        for (int iy = -cells; iy <= cells; ++iy) {
          const double dx = ix * step;
          const double dy = iy * step;
          if (dx * dx + dy * dy > planner_obstacle_inflation_radius_ * planner_obstacle_inflation_radius_) {
            continue;
          }
          PointT p = seed;
          p.x += static_cast<float>(dx);
          p.y += static_cast<float>(dy);
          p.intensity = static_cast<float>(planner_map_obstacle_intensity_);
          planner_terrain_map_->points.push_back(p);
          planner_obstacle_debug_->points.push_back(p);
        }
      }
    }
  }

  void finalizeDebugCloud(const CloudT::Ptr & cloud) const
  {
    if (!cloud) {
      return;
    }
    cloud->width = static_cast<uint32_t>(cloud->points.size());
    cloud->height = 1;
    cloud->is_dense = false;
  }

  CloudT::Ptr downsample(const CloudT::ConstPtr & input, double voxel_size) const
  {
    CloudT::Ptr output(new CloudT);
    if (!input || input->empty()) {
      return output;
    }
    if (voxel_size <= 0.0) {
      *output = *input;
      return output;
    }
    pcl::VoxelGrid<PointT> voxel;
    voxel.setInputCloud(input);
    const float leaf = static_cast<float>(voxel_size);
    voxel.setLeafSize(leaf, leaf, leaf);
    voxel.filter(*output);
    output->is_dense = false;
    return output;
  }

  CloudT::Ptr cloudFromMsg(const sensor_msgs::msg::PointCloud2 & msg) const
  {
    CloudT raw;
    pcl::fromROSMsg(msg, raw);
    CloudT::Ptr out(new CloudT);
    out->points.reserve(raw.size());
    const double min_r2 = min_range_ * min_range_;
    const double max_r2 = max_range_ * max_range_;
    for (const auto & p : raw.points) {
      if (!pcl::isFinite(p)) {
        continue;
      }
      const double r2 = static_cast<double>(p.x) * p.x + static_cast<double>(p.y) * p.y +
        static_cast<double>(p.z) * p.z;
      if (r2 < min_r2 || (max_range_ > 0.0 && r2 > max_r2)) {
        continue;
      }
      out->points.push_back(p);
    }
    out->width = static_cast<uint32_t>(out->points.size());
    out->height = 1;
    out->is_dense = false;
    return out;
  }

  double zQuantile(const CloudT::ConstPtr & input, double quantile) const
  {
    if (!input || input->empty()) {
      return std::numeric_limits<double>::quiet_NaN();
    }
    std::vector<float> values;
    values.reserve(input->size());
    for (const auto & p : input->points) {
      if (pcl::isFinite(p)) {
        values.push_back(p.z);
      }
    }
    if (values.empty()) {
      return std::numeric_limits<double>::quiet_NaN();
    }
    const double q = std::max(0.0, std::min(1.0, quantile));
    const size_t index = static_cast<size_t>(
      std::floor(q * static_cast<double>(values.size() - 1)));
    std::nth_element(values.begin(), values.begin() + index, values.end());
    return values[index];
  }

  double median(std::vector<double> & values) const
  {
    if (values.empty()) {
      return std::numeric_limits<double>::quiet_NaN();
    }
    const size_t middle = values.size() / 2;
    std::nth_element(values.begin(), values.begin() + middle, values.end());
    const double upper = values[middle];
    if ((values.size() % 2) != 0) {
      return upper;
    }
    const double lower = *std::max_element(values.begin(), values.begin() + middle);
    return 0.5 * (lower + upper);
  }

  bool applyGroundZCorrection(
    const CloudT::ConstPtr & source, const CloudT::ConstPtr & target,
    RegistrationResult & result, const std::string & label) const
  {
    if (!ground_z_enabled_ || !result.converged || !matrixFinite(result.transformation)) {
      return true;
    }
    if (!source || !target || source->empty() || target->empty()) {
      result.converged = false;
      result.reject_reason = label + " ground Z input cloud is empty";
      return false;
    }

    // A whole-scene percentile is easily dominated by distant walls/ceiling:
    // after voxelization a real floor can account for <5% of a tall scan.
    // Estimate the source floor near the robot, where the installation height
    // check is meaningful. Keep the old behavior for other launch profiles.
    if (ground_z_source_near_robot_radius_ > 0.0) {
      if (!have_local_odom_) {
        result.converged = false;
        result.reject_reason = label + " local odometry unavailable for nearby ground check";
        return false;
      }
      const double cx = latest_local_T_robot_(0, 3);
      const double cy = latest_local_T_robot_(1, 3);
      const double radius_sq = ground_z_source_near_robot_radius_ *
        ground_z_source_near_robot_radius_;
      std::vector<float> nearby_z;
      nearby_z.reserve(source->size() / 4);
      for (const auto & p : source->points) {
        const double dx = static_cast<double>(p.x) - cx;
        const double dy = static_cast<double>(p.y) - cy;
        if (pcl::isFinite(p) && dx * dx + dy * dy <= radius_sq) {
          nearby_z.push_back(p.z);
        }
      }
      if (static_cast<int>(nearby_z.size()) < ground_z_source_near_robot_min_points_) {
        result.converged = false;
        result.reject_reason = label + " nearby source ground support too sparse points=" +
          std::to_string(nearby_z.size()) + " required=" +
          std::to_string(ground_z_source_near_robot_min_points_);
        return false;
      }
      const size_t index = static_cast<size_t>(std::floor(
        ground_z_quantile_ * static_cast<double>(nearby_z.size() - 1)));
      std::nth_element(nearby_z.begin(), nearby_z.begin() + index, nearby_z.end());
      result.source_ground_base_z = nearby_z[index];
    } else {
      result.source_ground_base_z = zQuantile(source, ground_z_quantile_);
    }
    result.target_ground_base_z = zQuantile(target, ground_z_quantile_);
    if (!std::isfinite(result.source_ground_base_z) ||
      !std::isfinite(result.target_ground_base_z))
    {
      result.converged = false;
      result.reject_reason = label + " ground Z quantile is invalid";
      return false;
    }
    if (ground_z_min_sensor_gap_ > 0.0) {
      if (!have_local_odom_ ||
        !std::isfinite(latest_local_odom_.pose.pose.position.z))
      {
        result.converged = false;
        result.reject_reason = label + " local sensor height unavailable for ground check";
        return false;
      }
      const double sensor_gap =
        latest_local_odom_.pose.pose.position.z - result.source_ground_base_z;
      if (sensor_gap < ground_z_min_sensor_gap_ ||
        sensor_gap > ground_z_max_sensor_gap_)
      {
        result.converged = false;
        result.reject_reason = label + " implausible source ground height gap=" +
          std::to_string(sensor_gap) + " allowed=[" +
          std::to_string(ground_z_min_sensor_gap_) + "," +
          std::to_string(ground_z_max_sensor_gap_) + "]";
        return false;
      }
    }

    CloudT::Ptr target_ground(new CloudT);
    CloudT::Ptr target_ground_xy(new CloudT);
    target_ground->points.reserve(target->size() / 4);
    target_ground_xy->points.reserve(target->size() / 4);
    const double target_low = result.target_ground_base_z - ground_z_band_height_;
    const double target_high = result.target_ground_base_z + ground_z_band_height_;
    for (const auto & p : target->points) {
      if (!pcl::isFinite(p) || p.z < target_low || p.z > target_high) {
        continue;
      }
      target_ground->points.push_back(p);
      PointT flat = p;
      flat.z = 0.0F;
      target_ground_xy->points.push_back(flat);
    }
    target_ground->width = static_cast<uint32_t>(target_ground->size());
    target_ground->height = 1;
    target_ground->is_dense = false;
    target_ground_xy->width = static_cast<uint32_t>(target_ground_xy->size());
    target_ground_xy->height = 1;
    target_ground_xy->is_dense = false;
    result.target_ground_points = target_ground->size();

    if (static_cast<int>(target_ground_xy->size()) < ground_z_min_correspondences_) {
      result.converged = false;
      result.reject_reason =
        label + " target ground points too few points=" +
        std::to_string(target_ground_xy->size());
      return false;
    }

    pcl::KdTreeFLANN<PointT> ground_xy_tree;
    ground_xy_tree.setInputCloud(target_ground_xy);
    const double source_low = result.source_ground_base_z - ground_z_band_height_;
    const double source_high = result.source_ground_base_z + ground_z_band_height_;
    const double max_xy_distance_sq = ground_z_max_xy_distance_ * ground_z_max_xy_distance_;
    std::vector<double> residuals;
    residuals.reserve(source->size() / 4);
    std::vector<int> indices(1);
    std::vector<float> squared_distances(1);
    for (const auto & p : source->points) {
      if (!pcl::isFinite(p) || p.z < source_low || p.z > source_high) {
        continue;
      }
      ++result.source_ground_points;
      const Eigen::Vector4f transformed = result.transformation *
        Eigen::Vector4f(p.x, p.y, p.z, 1.0F);
      PointT query;
      query.x = transformed.x();
      query.y = transformed.y();
      query.z = 0.0F;
      if (ground_xy_tree.nearestKSearch(query, 1, indices, squared_distances) <= 0 ||
        squared_distances[0] > max_xy_distance_sq)
      {
        continue;
      }
      residuals.push_back(
        static_cast<double>(target_ground->points[indices[0]].z) - transformed.z());
    }
    result.ground_correspondences = residuals.size();
    // A short/occluded scan may contain fewer ground samples than the preferred
    // absolute threshold.  Requiring 300 correspondences when the complete
    // source ground band itself has fewer than 300 points makes a valid match
    // mathematically impossible.  Keep an absolute safety floor, then scale the
    // requirement with the available source support up to the preferred cap.
    const int ratio_requirement = static_cast<int>(std::ceil(
      static_cast<double>(result.source_ground_points) *
      ground_z_min_correspondence_ratio_));
    const int effective_min_correspondences = std::min(
      ground_z_min_correspondences_,
      std::max(ground_z_min_correspondence_floor_, ratio_requirement));
    if (static_cast<int>(residuals.size()) < effective_min_correspondences) {
      result.converged = false;
      result.reject_reason =
        label + " ground XY correspondences too few correspondences=" +
        std::to_string(residuals.size()) +
        " required=" + std::to_string(effective_min_correspondences) +
        " source_ground_points=" + std::to_string(result.source_ground_points) +
        " target_ground_points=" + std::to_string(result.target_ground_points);
      return false;
    }

    result.ndt_z_before_ground = result.transformation(2, 3);
    result.ground_z_adjustment = median(residuals);
    std::vector<double> absolute_deviations;
    absolute_deviations.reserve(residuals.size());
    for (const double residual : residuals) {
      absolute_deviations.push_back(std::abs(residual - result.ground_z_adjustment));
    }
    result.ground_z_residual_mad = median(absolute_deviations);
    if (!std::isfinite(result.ground_z_adjustment) ||
      std::abs(result.ground_z_adjustment) > ground_z_max_adjustment_)
    {
      result.converged = false;
      result.reject_reason =
        label + " ground Z adjustment too large adjustment=" +
        std::to_string(result.ground_z_adjustment) +
        " max=" + std::to_string(ground_z_max_adjustment_);
      return false;
    }
    // The first core registration is intentionally broad (1 m support
    // radius), so its ground residuals are noisier than the refined 0.5 m
    // core.  Allow a separate coarse ceiling, but always re-apply the stricter
    // final ceiling after refinement before a pose can be accepted.
    const bool coarse_ground_check = label.find("COARSE_CORE") != std::string::npos;
    const double residual_mad_limit = coarse_ground_check ?
      ground_z_coarse_max_residual_mad_ : ground_z_max_residual_mad_;
    if (!std::isfinite(result.ground_z_residual_mad) ||
      result.ground_z_residual_mad > residual_mad_limit)
    {
      result.converged = false;
      result.reject_reason =
        label + " ground Z residual dispersion too large mad=" +
        std::to_string(result.ground_z_residual_mad) +
        " max=" + std::to_string(residual_mad_limit);
      return false;
    }

    result.transformation(2, 3) += static_cast<float>(result.ground_z_adjustment);
    result.ground_z_applied = true;
    result.reject_reason +=
      "; " + label + "_ground_z_support correspondences=" +
      std::to_string(result.ground_correspondences) +
      " required=" + std::to_string(effective_min_correspondences) +
      "; " + label + "_ground_z_applied adjustment=" +
      std::to_string(result.ground_z_adjustment) +
      " mad=" + std::to_string(result.ground_z_residual_mad) +
      " mad_limit=" + std::to_string(residual_mad_limit);
    return true;
  }

  CloudT::Ptr removeLowestZBandForMatching(const CloudT::ConstPtr & input, const std::string & label)
  {
    if (!input) {
      return CloudT::Ptr(new CloudT);
    }
    if (!remove_lowest_z_enabled_ || input->empty()) {
      return CloudT::Ptr(new CloudT(*input));
    }

    const double base_z = zQuantile(input, remove_lowest_z_base_quantile_);
    if (!std::isfinite(base_z)) {
      return CloudT::Ptr(new CloudT(*input));
    }

    CloudT::Ptr filtered(new CloudT);
    filtered->points.reserve(input->size());
    const float z_threshold = static_cast<float>(base_z + remove_lowest_z_height_);
    for (const auto & p : input->points) {
      if (pcl::isFinite(p) && p.z >= z_threshold) {
        filtered->points.push_back(p);
      }
    }
    filtered->width = static_cast<uint32_t>(filtered->points.size());
    filtered->height = 1;
    filtered->is_dense = false;

    const double ratio = input->empty() ? 0.0 :
      static_cast<double>(filtered->size()) / static_cast<double>(input->size());
    if (static_cast<int>(filtered->size()) < remove_lowest_z_min_points_ ||
      ratio < remove_lowest_z_min_ratio_)
    {
      publishStatus(
        "MATCH_FILTER_FALLBACK: " + label +
        " non_ground_points=" + std::to_string(filtered->size()) +
        " raw_points=" + std::to_string(input->size()) +
        " ratio=" + std::to_string(ratio) +
        " base_quantile=" + std::to_string(remove_lowest_z_base_quantile_) +
        " base_z=" + std::to_string(base_z) +
        " threshold_z=" + std::to_string(z_threshold));
      return CloudT::Ptr(new CloudT(*input));
    }

    publishStatus(
      "MATCH_FILTER: " + label +
      " raw_points=" + std::to_string(input->size()) +
      " kept_points=" + std::to_string(filtered->size()) +
      " ratio=" + std::to_string(ratio) +
      " base_quantile=" + std::to_string(remove_lowest_z_base_quantile_) +
      " base_z=" + std::to_string(base_z) +
      " threshold_z=" + std::to_string(z_threshold));
    return filtered;
  }

  sensor_msgs::msg::PointCloud2 cloudToMsg(
    const CloudT::ConstPtr & cloud, const std::string & frame_id, const rclcpp::Time & stamp) const
  {
    sensor_msgs::msg::PointCloud2 msg;
    pcl::toROSMsg(*cloud, msg);
    msg.header.frame_id = frame_id;
    msg.header.stamp = stamp;
    return msg;
  }

  void publishStatus(const std::string & text)
  {
    if (text == last_status_) {
      return;
    }
    last_status_ = text;
    publishStatusMessage(text);
    RCLCPP_INFO(get_logger(), "%s", text.c_str());
  }

  void publishStatusMessage(const std::string & text)
  {
    if (text.empty()) {
      return;
    }
    std_msgs::msg::String msg;
    msg.data = text;
    if (status_pub_) {
      status_pub_->publish(msg);
    }
    if (debug_status_pub_) {
      debug_status_pub_->publish(msg);
    }
  }

  std::string stateName(LocalizationState state) const
  {
    switch (state) {
      case LocalizationState::UNINITIALIZED: return "UNINITIALIZED";
      case LocalizationState::TEMP_IDENTITY_TF_ONLY: return "TEMP_IDENTITY_TF_ONLY";
      case LocalizationState::WAITING_FOR_LOCAL_ODOM: return "WAITING_FOR_LOCAL_ODOM";
      case LocalizationState::WAITING_FOR_LOCAL_SCAN: return "WAITING_FOR_LOCAL_SCAN";
      case LocalizationState::WAITING_FOR_INITIALPOSE: return "WAITING_FOR_INITIALPOSE";
      case LocalizationState::COLLECTING_SUBMAP: return "COLLECTING_SUBMAP";
      case LocalizationState::GENERATING_CANDIDATES: return "GENERATING_CANDIDATES";
      case LocalizationState::NDT_RUNNING: return "NDT_RUNNING";
      case LocalizationState::CANDIDATE_READY: return "CANDIDATE_READY";
      case LocalizationState::MATCH_ACCEPTED_NOT_CONFIRMED: return "MATCH_ACCEPTED_NOT_CONFIRMED";
      case LocalizationState::LOCALIZED: return "LOCALIZED";
      case LocalizationState::LOCALIZATION_DEGRADED: return "LOCALIZATION_DEGRADED";
      case LocalizationState::RELOCALIZING: return "RELOCALIZING";
      case LocalizationState::FAILED_SOURCE_SUBMAP_EMPTY: return "FAILED_SOURCE_SUBMAP_EMPTY";
      case LocalizationState::FAILED_ROI_EMPTY: return "FAILED_ROI_EMPTY";
      case LocalizationState::FAILED_NDT_NOT_CONVERGED: return "FAILED_NDT_NOT_CONVERGED";
      case LocalizationState::FAILED_LOW_OVERLAP: return "FAILED_LOW_OVERLAP";
      case LocalizationState::FAILED_HIGH_RMSE: return "FAILED_HIGH_RMSE";
      case LocalizationState::FAILED_LARGE_XY_OFFSET: return "FAILED_LARGE_XY_OFFSET";
      case LocalizationState::FAILED_LARGE_YAW_OFFSET: return "FAILED_LARGE_YAW_OFFSET";
      case LocalizationState::FAILED_SCALE_MISMATCH: return "FAILED_SCALE_MISMATCH";
      case LocalizationState::FAILED_DEGENERATE_STRUCTURE: return "FAILED_DEGENERATE_STRUCTURE";
      case LocalizationState::FAILED_AMBIGUOUS_CANDIDATES: return "FAILED_AMBIGUOUS_CANDIDATES";
      case LocalizationState::FAILED_MAP_ROBOT_GROUND_SUPPORT:
        return "FAILED_MAP_ROBOT_GROUND_SUPPORT";
    }
    return "UNINITIALIZED";
  }

  void setLocalizationState(LocalizationState state, const std::string & detail = "")
  {
    localization_state_ = state;
    publishStatus(detail.empty() ? stateName(state) : stateName(state) + ": " + detail);
  }

  std::string cloudExtentSummary(const CloudT::ConstPtr & cloud, const std::string & label) const
  {
    if (!cloud || cloud->empty()) {
      return label + "_points=0";
    }
    float min_x = std::numeric_limits<float>::infinity();
    float min_y = std::numeric_limits<float>::infinity();
    float min_z = std::numeric_limits<float>::infinity();
    float max_x = -std::numeric_limits<float>::infinity();
    float max_y = -std::numeric_limits<float>::infinity();
    float max_z = -std::numeric_limits<float>::infinity();
    size_t count = 0;
    for (const auto & p : cloud->points) {
      if (!pcl::isFinite(p)) {
        continue;
      }
      min_x = std::min(min_x, p.x);
      min_y = std::min(min_y, p.y);
      min_z = std::min(min_z, p.z);
      max_x = std::max(max_x, p.x);
      max_y = std::max(max_y, p.y);
      max_z = std::max(max_z, p.z);
      ++count;
    }
    if (count == 0) {
      return label + "_points=0";
    }
    std::ostringstream ss;
    ss << label << "_points=" << count
       << " dx=" << (max_x - min_x)
       << " dy=" << (max_y - min_y)
       << " dz=" << (max_z - min_z);
    return ss.str();
  }

  void publishScaleDiagnostics(const CloudT::ConstPtr & source, const CloudT::ConstPtr & target)
  {
    if (!publish_scale_diagnostics_) {
      return;
    }
    publishStatus(
      "SCALE_DIAGNOSTIC: " + cloudExtentSummary(source, "source") +
      " " + cloudExtentSummary(target, "roi") +
      " note=NDT/ICP uses rigid transform only, no scale estimation");
  }

  MapConsistentCore extractMapConsistentCore(
    const CloudT::ConstPtr & source, pcl::KdTreeFLANN<PointT> & target_tree,
    const Eigen::Matrix4f & map_T_source, double max_distance) const
  {
    MapConsistentCore selection;
    if (!source || source->empty() || !matrixFinite(map_T_source)) {
      return selection;
    }

    const float max_distance_sq = static_cast<float>(max_distance * max_distance);
    std::vector<int> indices(1);
    std::vector<float> squared_distances(1);
    double selected_sq_sum = 0.0;
    selection.cloud->points.reserve(source->size());
    for (const auto & point : source->points) {
      if (!pcl::isFinite(point)) {
        continue;
      }
      ++selection.input_points;
      const Eigen::Vector4f map_point =
        map_T_source * Eigen::Vector4f(point.x, point.y, point.z, 1.0f);
      if (!map_point.head<3>().allFinite()) {
        continue;
      }
      PointT query;
      query.x = map_point.x();
      query.y = map_point.y();
      query.z = map_point.z();
      query.intensity = point.intensity;
      if (target_tree.nearestKSearch(query, 1, indices, squared_distances) <= 0 ||
        squared_distances[0] > max_distance_sq)
      {
        continue;
      }
      selection.cloud->points.push_back(point);
      selected_sq_sum += squared_distances[0];
    }
    selection.cloud->width = static_cast<uint32_t>(selection.cloud->size());
    selection.cloud->height = 1;
    selection.cloud->is_dense = false;
    if (selection.input_points > 0) {
      selection.ratio = static_cast<double>(selection.cloud->size()) /
        static_cast<double>(selection.input_points);
    }
    if (!selection.cloud->empty()) {
      selection.rmse = std::sqrt(selected_sq_sum / static_cast<double>(selection.cloud->size()));
    }
    return selection;
  }

  bool mapConsistentCoreUsable(const MapConsistentCore & selection) const
  {
    return static_cast<int>(selection.cloud->size()) >= core_min_points_ &&
      selection.ratio >= core_min_ratio_;
  }

  std::string mapConsistentCoreText(
    const MapConsistentCore & selection, double max_distance) const
  {
    std::ostringstream ss;
    ss << "points=" << selection.cloud->size()
       << " input_points=" << selection.input_points
       << " ratio=" << selection.ratio
       << " seed_rmse=" << selection.rmse
       << " max_distance=" << max_distance
       << " min_points=" << core_min_points_
       << " min_ratio=" << core_min_ratio_;
    return ss.str();
  }

  double mapOverlapRatio(
    const CloudT::ConstPtr & source, pcl::KdTreeFLANN<PointT> & target_tree,
    const Eigen::Matrix4f & map_T_source, double max_distance) const
  {
    if (!source || source->empty() || !matrixFinite(map_T_source)) {
      return 0.0;
    }
    const float max_distance_sq = static_cast<float>(max_distance * max_distance);
    std::vector<int> indices(1);
    std::vector<float> squared_distances(1);
    size_t used = 0;
    size_t matched = 0;
    for (const auto & point : source->points) {
      if (!pcl::isFinite(point)) {
        continue;
      }
      const Eigen::Vector4f map_point =
        map_T_source * Eigen::Vector4f(point.x, point.y, point.z, 1.0f);
      if (!map_point.head<3>().allFinite()) {
        continue;
      }
      ++used;
      PointT query;
      query.x = map_point.x();
      query.y = map_point.y();
      query.z = map_point.z();
      query.intensity = point.intensity;
      if (target_tree.nearestKSearch(query, 1, indices, squared_distances) > 0 &&
        squared_distances[0] <= max_distance_sq)
      {
        ++matched;
      }
    }
    return used > 0 ? static_cast<double>(matched) / static_cast<double>(used) : 0.0;
  }

  void enforceFullSourceSupport(
    const CloudT::ConstPtr & full_source, pcl::KdTreeFLANN<PointT> & target_tree,
    RegistrationResult & result) const
  {
    result.full_source_points = full_source ? full_source->size() : 0;
    result.full_source_overlap_ratio = mapOverlapRatio(
      full_source, target_tree, result.transformation, inlier_distance_);
    if (result.converged &&
      result.full_source_overlap_ratio < min_full_source_overlap_ratio_)
    {
      result.converged = false;
      result.validation_passed = false;
      result.reject_reason =
        "full source support too low ratio=" +
        std::to_string(result.full_source_overlap_ratio) +
        " min_ratio=" + std::to_string(min_full_source_overlap_ratio_);
    }
  }

  CloudQuality analyzeCloudQuality(const CloudT::ConstPtr & cloud, const std::string & label) const
  {
    CloudQuality q;
    if (!cloud || cloud->empty()) {
      q.degenerate = true;
      q.degeneracy_score = 1.0;
      q.degeneracy_reason = "TOO_FEW_POINTS";
      return q;
    }

    float min_x = std::numeric_limits<float>::infinity();
    float min_y = std::numeric_limits<float>::infinity();
    float min_z = std::numeric_limits<float>::infinity();
    float max_x = -std::numeric_limits<float>::infinity();
    float max_y = -std::numeric_limits<float>::infinity();
    float max_z = -std::numeric_limits<float>::infinity();
    Eigen::Vector2d mean = Eigen::Vector2d::Zero();
    size_t count = 0;
    for (const auto & p : cloud->points) {
      if (!pcl::isFinite(p)) {
        continue;
      }
      min_x = std::min(min_x, p.x);
      min_y = std::min(min_y, p.y);
      min_z = std::min(min_z, p.z);
      max_x = std::max(max_x, p.x);
      max_y = std::max(max_y, p.y);
      max_z = std::max(max_z, p.z);
      mean += Eigen::Vector2d(p.x, p.y);
      ++count;
    }
    q.points = count;
    if (count == 0 || !std::isfinite(min_z)) {
      q.degenerate = true;
      q.degeneracy_score = 1.0;
      q.degeneracy_reason = "TOO_FEW_POINTS";
      return q;
    }

    mean /= static_cast<double>(count);
    Eigen::Matrix2d cov = Eigen::Matrix2d::Zero();
    size_t non_ground = 0;
    const double robust_min_z = zQuantile(cloud, remove_lowest_z_base_quantile_);
    const double robust_max_z = zQuantile(cloud, 1.0 - remove_lowest_z_base_quantile_);
    const double non_ground_z = robust_min_z + remove_lowest_z_height_;
    for (const auto & p : cloud->points) {
      if (!pcl::isFinite(p)) {
        continue;
      }
      const Eigen::Vector2d d(p.x - mean.x(), p.y - mean.y());
      cov += d * d.transpose();
      if (p.z >= non_ground_z) {
        ++non_ground;
      }
    }
    cov /= std::max<size_t>(1, count);
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> solver(cov);
    const double eig0 = std::max(0.0, solver.eigenvalues()(0));
    const double eig1 = std::max(1e-9, solver.eigenvalues()(1));
    q.non_ground_ratio = static_cast<double>(non_ground) / static_cast<double>(count);
    q.z_span = std::max(0.0, robust_max_z - robust_min_z);
    q.xy_eigen_ratio = eig0 / eig1;
    q.scale_extent = std::max({static_cast<double>(max_x - min_x), static_cast<double>(max_y - min_y), q.z_span, 1e-6});

    std::vector<std::string> reasons;
    double score = 0.0;
    if (static_cast<int>(q.points) < min_source_points_ && label.find("source") != std::string::npos) {
      reasons.push_back("TOO_FEW_POINTS");
      score = std::max(score, 1.0);
    }
    if (q.non_ground_ratio < min_non_ground_ratio_) {
      reasons.push_back("TOO_MANY_GROUND_POINTS");
      score = std::max(score, 0.8);
    }
    if (q.z_span < min_height_variation_) {
      reasons.push_back("LOW_HEIGHT_VARIATION");
      score = std::max(score, 0.7);
    }
    if (q.xy_eigen_ratio < min_xy_eigen_ratio_) {
      reasons.push_back("LINE_STRUCTURE_ONLY");
      score = std::max(score, 0.7);
    }
    q.degenerate = !reasons.empty();
    q.degeneracy_score = score;
    if (!reasons.empty()) {
      std::ostringstream ss;
      for (size_t i = 0; i < reasons.size(); ++i) {
        if (i > 0) {
          ss << ",";
        }
        ss << reasons[i];
      }
      q.degeneracy_reason = ss.str();
    }
    return q;
  }

  double scaleRatio(const CloudQuality & source, const CloudQuality & target) const
  {
    if (source.scale_extent <= 1e-6 || target.scale_extent <= 1e-6) {
      return 1.0;
    }
    const double ratio = source.scale_extent / target.scale_extent;
    return ratio < 1.0 ? ratio : 1.0 / ratio;
  }

  OccupancyGrid2D buildOccupancyGrid2D(
    const CloudT::ConstPtr & target, double resolution, double margin) const
  {
    OccupancyGrid2D grid;
    grid.resolution = std::max(0.05, resolution);
    if (!target || target->empty()) {
      return grid;
    }

    double min_x = std::numeric_limits<double>::infinity();
    double min_y = std::numeric_limits<double>::infinity();
    double max_x = -std::numeric_limits<double>::infinity();
    double max_y = -std::numeric_limits<double>::infinity();
    for (const auto & p : target->points) {
      if (!pcl::isFinite(p)) {
        continue;
      }
      min_x = std::min(min_x, static_cast<double>(p.x));
      min_y = std::min(min_y, static_cast<double>(p.y));
      max_x = std::max(max_x, static_cast<double>(p.x));
      max_y = std::max(max_y, static_cast<double>(p.y));
    }
    if (!std::isfinite(min_x) || !std::isfinite(max_x)) {
      return grid;
    }

    grid.min_x = min_x - margin;
    grid.min_y = min_y - margin;
    const double span_x = std::max(grid.resolution, (max_x + margin) - grid.min_x);
    const double span_y = std::max(grid.resolution, (max_y + margin) - grid.min_y);
    grid.width = static_cast<int>(std::ceil(span_x / grid.resolution)) + 1;
    grid.height = static_cast<int>(std::ceil(span_y / grid.resolution)) + 1;
    const int64_t cells = static_cast<int64_t>(grid.width) * static_cast<int64_t>(grid.height);
    if (cells <= 0 || cells > 5000000) {
      return OccupancyGrid2D();
    }
    grid.occupied.assign(static_cast<size_t>(cells), 0);
    for (const auto & p : target->points) {
      if (!pcl::isFinite(p)) {
        continue;
      }
      const int ix = static_cast<int>(std::floor((p.x - grid.min_x) / grid.resolution));
      const int iy = static_cast<int>(std::floor((p.y - grid.min_y) / grid.resolution));
      if (grid.inBounds(ix, iy)) {
        grid.occupied[grid.index(ix, iy)] = 1;
      }
    }
    return grid;
  }

  bool gridOccupiedNear(const OccupancyGrid2D & grid, int ix, int iy, int radius_cells) const
  {
    for (int dy = -radius_cells; dy <= radius_cells; ++dy) {
      for (int dx = -radius_cells; dx <= radius_cells; ++dx) {
        const int nx = ix + dx;
        const int ny = iy + dy;
        if (grid.inBounds(nx, ny) && grid.occupied[grid.index(nx, ny)] != 0) {
          return true;
        }
      }
    }
    return false;
  }

  OccupancyGrid3D buildOccupancyGrid3D(
    const CloudT::ConstPtr & target, double resolution, double hit_radius) const
  {
    OccupancyGrid3D grid;
    grid.resolution = std::max(0.05, resolution);
    if (!target || target->empty()) {
      return grid;
    }

    const int radius_cells = std::max(
      0, static_cast<int>(std::ceil(std::max(0.0, hit_radius) / grid.resolution)));
    const double effective_radius = std::max(0.0, hit_radius) + 0.87 * grid.resolution;
    const double effective_radius_sq = effective_radius * effective_radius;
    grid.occupied_near.reserve(target->size() * 12);
    for (const auto & p : target->points) {
      if (!pcl::isFinite(p)) {
        continue;
      }
      const VoxelKey3D center = grid.key(p.x, p.y, p.z);
      for (int dz = -radius_cells; dz <= radius_cells; ++dz) {
        for (int dy = -radius_cells; dy <= radius_cells; ++dy) {
          for (int dx = -radius_cells; dx <= radius_cells; ++dx) {
            const double ox = dx * grid.resolution;
            const double oy = dy * grid.resolution;
            const double oz = dz * grid.resolution;
            if (ox * ox + oy * oy + oz * oz > effective_radius_sq) {
              continue;
            }
            grid.occupied_near.insert(
              VoxelKey3D{center.x + dx, center.y + dy, center.z + dz});
          }
        }
      }
    }
    return grid;
  }

  double boundedScaleRatio(double a, double b) const
  {
    if (a <= 1e-6 || b <= 1e-6 || !std::isfinite(a) || !std::isfinite(b)) {
      return 0.0;
    }
    const double ratio = a / b;
    return ratio < 1.0 ? ratio : 1.0 / ratio;
  }

  GridMatchResult evaluateVoxelCandidateFast(
    const CloudT::ConstPtr & source, const OccupancyGrid3D & grid,
    const Eigen::Matrix4f & transform, double dx, double dy, double yaw_offset_deg) const
  {
    GridMatchResult result;
    result.transform = transform;
    result.dx = dx;
    result.dy = dy;
    result.xy_offset = std::hypot(dx, dy);
    result.yaw_offset_deg = yaw_offset_deg;
    result.scale_ratio = 1.0;
    if (!source || source->empty() || !grid.valid()) {
      result.reject_reason = "3D voxel fast input empty";
      return result;
    }

    size_t used = 0;
    size_t hits = 0;
    for (const auto & p : source->points) {
      if (!pcl::isFinite(p)) {
        continue;
      }
      const Eigen::Vector4f map_p = transform * Eigen::Vector4f(p.x, p.y, p.z, 1.0f);
      if (!map_p.head<3>().allFinite()) {
        continue;
      }
      ++used;
      if (grid.occupied_near.find(grid.key(map_p.x(), map_p.y(), map_p.z())) !=
        grid.occupied_near.end())
      {
        ++hits;
      }
    }
    result.source_points = used;
    result.hit_points = hits;
    if (used == 0) {
      result.reject_reason = "3D voxel fast source empty after transform";
      return result;
    }

    result.hit_ratio = static_cast<double>(hits) / static_cast<double>(used);
    result.score = result.hit_ratio -
      grid_match_score_xy_penalty_ * result.xy_offset -
      grid_match_score_yaw_penalty_ * std::abs(result.yaw_offset_deg);
    result.valid = result.hit_ratio >= 0.5 * grid_match_min_hit_ratio_;
    if (!result.valid) {
      result.reject_reason = "3D voxel fast forward score below relaxed threshold";
    }
    return result;
  }

  GridMatchResult evaluateGridCandidateFast(
    const CloudT::ConstPtr & source, const OccupancyGrid2D & grid,
    const Eigen::Matrix4f & transform, double dx, double dy, double yaw_offset_deg) const
  {
    GridMatchResult result;
    result.transform = transform;
    result.dx = dx;
    result.dy = dy;
    result.xy_offset = std::hypot(dx, dy);
    result.yaw_offset_deg = yaw_offset_deg;
    result.scale_ratio = 1.0;
    if (!source || source->empty() || !grid.valid()) {
      result.reject_reason = "2D grid fast input empty";
      return result;
    }

    const int hit_radius_cells = std::max(
      0, static_cast<int>(std::ceil(grid_match_hit_radius_ / grid.resolution)));
    size_t used = 0;
    size_t hits = 0;
    for (const auto & p : source->points) {
      if (!pcl::isFinite(p)) {
        continue;
      }
      const Eigen::Vector4f map_p = transform * Eigen::Vector4f(p.x, p.y, p.z, 1.0f);
      if (!std::isfinite(map_p.x()) || !std::isfinite(map_p.y())) {
        continue;
      }
      ++used;
      const int ix = static_cast<int>(std::floor((map_p.x() - grid.min_x) / grid.resolution));
      const int iy = static_cast<int>(std::floor((map_p.y() - grid.min_y) / grid.resolution));
      if (gridOccupiedNear(grid, ix, iy, hit_radius_cells)) {
        ++hits;
      }
    }
    result.source_points = used;
    result.hit_points = hits;
    if (used == 0) {
      result.reject_reason = "2D grid fast source empty after transform";
      return result;
    }

    result.hit_ratio = static_cast<double>(hits) / static_cast<double>(used);
    result.score = result.hit_ratio -
      grid_match_score_xy_penalty_ * result.xy_offset -
      grid_match_score_yaw_penalty_ * std::abs(result.yaw_offset_deg);
    result.valid = result.hit_ratio >= 0.5 * grid_match_min_hit_ratio_;
    if (!result.valid) {
      result.reject_reason = "2D grid fast forward score below relaxed threshold";
    }
    return result;
  }

  GridMatchResult evaluateVoxelCandidate(
    const CloudT::ConstPtr & source, const CloudT::ConstPtr & target,
    const OccupancyGrid3D & grid, const OccupancyGrid3D & source_grid,
    const Eigen::Matrix4f & transform,
    double dx, double dy, double yaw_offset_deg) const
  {
    GridMatchResult result;
    result.transform = transform;
    result.dx = dx;
    result.dy = dy;
    result.xy_offset = std::hypot(dx, dy);
    result.yaw_offset_deg = yaw_offset_deg;
    if (!source || source->empty() || !target || target->empty() ||
      !grid.valid() || !source_grid.valid())
    {
      result.reject_reason = "3D voxel input empty";
      return result;
    }

    Eigen::Vector3d source_min = Eigen::Vector3d::Constant(
      std::numeric_limits<double>::infinity());
    Eigen::Vector3d source_max = Eigen::Vector3d::Constant(
      -std::numeric_limits<double>::infinity());
    size_t used = 0;
    size_t hits = 0;
    for (const auto & p : source->points) {
      if (!pcl::isFinite(p)) {
        continue;
      }
      const Eigen::Vector4f map_p = transform * Eigen::Vector4f(p.x, p.y, p.z, 1.0f);
      if (!map_p.head<3>().allFinite()) {
        continue;
      }
      ++used;
      source_min = source_min.cwiseMin(map_p.head<3>().cast<double>());
      source_max = source_max.cwiseMax(map_p.head<3>().cast<double>());
      if (grid.occupied_near.find(grid.key(map_p.x(), map_p.y(), map_p.z())) !=
        grid.occupied_near.end())
      {
        ++hits;
      }
    }
    result.source_points = used;
    result.hit_points = hits;
    if (used == 0 || !source_min.allFinite()) {
      result.reject_reason = "3D voxel source empty after transform";
      return result;
    }

    const double margin = std::max(0.0, grid_match_scale_bbox_margin_);
    Eigen::Vector3d target_min = Eigen::Vector3d::Constant(
      std::numeric_limits<double>::infinity());
    Eigen::Vector3d target_max = Eigen::Vector3d::Constant(
      -std::numeric_limits<double>::infinity());
    const Eigen::Matrix4f inverse = transform.inverse();
    std::unordered_set<VoxelKey3D, VoxelKey3DHash> local_target_voxels;
    std::unordered_set<VoxelKey3D, VoxelKey3DHash> target_hit_voxels;
    local_target_voxels.reserve(target->size() / 2);
    target_hit_voxels.reserve(target->size() / 2);
    for (const auto & p : target->points) {
      if (!pcl::isFinite(p)) {
        continue;
      }
      const Eigen::Vector3d point(p.x, p.y, p.z);
      if ((point.array() < (source_min.array() - margin)).any() ||
        (point.array() > (source_max.array() + margin)).any())
      {
        continue;
      }
      const VoxelKey3D target_key = grid.key(p.x, p.y, p.z);
      if (!local_target_voxels.insert(target_key).second) {
        continue;
      }
      target_min = target_min.cwiseMin(point);
      target_max = target_max.cwiseMax(point);
      const Eigen::Vector4f local_p = inverse * Eigen::Vector4f(p.x, p.y, p.z, 1.0f);
      if (local_p.head<3>().allFinite() &&
        source_grid.occupied_near.find(source_grid.key(local_p.x(), local_p.y(), local_p.z())) !=
        source_grid.occupied_near.end())
      {
        target_hit_voxels.insert(target_key);
      }
    }
    result.local_target_points = local_target_voxels.size();
    result.target_hit_points = target_hit_voxels.size();

    result.hit_ratio = static_cast<double>(hits) / static_cast<double>(used);
    result.reverse_hit_ratio = result.local_target_points > 0 ?
      static_cast<double>(result.target_hit_points) /
      static_cast<double>(result.local_target_points) : 0.0;
    result.symmetric_hit_ratio = std::sqrt(
      std::max(0.0, result.hit_ratio * result.reverse_hit_ratio));
    const double source_diagonal = (source_max - source_min).norm();
    const double target_diagonal = result.local_target_points > 10 ?
      (target_max - target_min).norm() : 0.0;
    result.scale_ratio = boundedScaleRatio(source_diagonal, target_diagonal);
    result.score =
      grid_match_forward_weight_ * result.hit_ratio +
      grid_match_reverse_weight_ * result.reverse_hit_ratio +
      grid_match_symmetric_weight_ * result.symmetric_hit_ratio +
      grid_match_scale_weight_ * result.scale_ratio -
      grid_match_score_xy_penalty_ * result.xy_offset -
      grid_match_score_yaw_penalty_ * std::abs(result.yaw_offset_deg);
    result.valid = result.hit_ratio >= grid_match_min_hit_ratio_ &&
      result.reverse_hit_ratio >= grid_match_min_reverse_hit_ratio_ &&
      result.scale_ratio >= grid_match_min_scale_ratio_;
    if (!result.valid) {
      result.reject_reason =
        "3D voxel score below threshold hit_ratio=" + std::to_string(result.hit_ratio) +
        " min_hit_ratio=" + std::to_string(grid_match_min_hit_ratio_) +
        " reverse_hit_ratio=" + std::to_string(result.reverse_hit_ratio) +
        " min_reverse_hit_ratio=" + std::to_string(grid_match_min_reverse_hit_ratio_) +
        " scale_ratio=" + std::to_string(result.scale_ratio) +
        " min_scale_ratio=" + std::to_string(grid_match_min_scale_ratio_);
    }
    return result;
  }

  GridMatchResult evaluateGridCandidate(
    const CloudT::ConstPtr & source, const CloudT::ConstPtr & target,
    const OccupancyGrid2D & grid, const OccupancyGrid2D & source_grid,
    const Eigen::Matrix4f & transform, double dx, double dy, double yaw_offset_deg) const
  {
    GridMatchResult result;
    result.transform = transform;
    result.dx = dx;
    result.dy = dy;
    result.xy_offset = std::hypot(dx, dy);
    result.yaw_offset_deg = yaw_offset_deg;
    if (!source || source->empty() || !target || target->empty() ||
      !grid.valid() || !source_grid.valid())
    {
      result.reject_reason = "grid input empty";
      return result;
    }

    const int hit_radius_cells = std::max(
      0, static_cast<int>(std::ceil(grid_match_hit_radius_ / grid.resolution)));
    double src_min_x = std::numeric_limits<double>::infinity();
    double src_min_y = std::numeric_limits<double>::infinity();
    double src_max_x = -std::numeric_limits<double>::infinity();
    double src_max_y = -std::numeric_limits<double>::infinity();
    size_t used = 0;
    size_t hits = 0;
    for (const auto & p : source->points) {
      if (!pcl::isFinite(p)) {
        continue;
      }
      const Eigen::Vector4f local(p.x, p.y, p.z, 1.0f);
      const Eigen::Vector4f map_p = transform * local;
      if (!std::isfinite(map_p.x()) || !std::isfinite(map_p.y())) {
        continue;
      }
      ++used;
      src_min_x = std::min(src_min_x, static_cast<double>(map_p.x()));
      src_min_y = std::min(src_min_y, static_cast<double>(map_p.y()));
      src_max_x = std::max(src_max_x, static_cast<double>(map_p.x()));
      src_max_y = std::max(src_max_y, static_cast<double>(map_p.y()));
      const int ix = static_cast<int>(std::floor((map_p.x() - grid.min_x) / grid.resolution));
      const int iy = static_cast<int>(std::floor((map_p.y() - grid.min_y) / grid.resolution));
      if (gridOccupiedNear(grid, ix, iy, hit_radius_cells)) {
        ++hits;
      }
    }
    result.source_points = used;
    result.hit_points = hits;
    if (used == 0 || !std::isfinite(src_min_x)) {
      result.reject_reason = "grid source empty after transform";
      return result;
    }

    double tgt_min_x = std::numeric_limits<double>::infinity();
    double tgt_min_y = std::numeric_limits<double>::infinity();
    double tgt_max_x = -std::numeric_limits<double>::infinity();
    double tgt_max_y = -std::numeric_limits<double>::infinity();
    const double margin = std::max(0.0, grid_match_scale_bbox_margin_);
    const Eigen::Matrix4f inverse = transform.inverse();
    std::unordered_set<uint64_t> local_target_cells;
    std::unordered_set<uint64_t> target_hit_cells;
    local_target_cells.reserve(target->size() / 2);
    target_hit_cells.reserve(target->size() / 2);
    for (const auto & p : target->points) {
      if (!pcl::isFinite(p)) {
        continue;
      }
      if (p.x < src_min_x - margin || p.x > src_max_x + margin ||
        p.y < src_min_y - margin || p.y > src_max_y + margin)
      {
        continue;
      }
      const int target_ix = static_cast<int>(std::floor((p.x - grid.min_x) / grid.resolution));
      const int target_iy = static_cast<int>(std::floor((p.y - grid.min_y) / grid.resolution));
      const uint64_t target_key =
        (static_cast<uint64_t>(static_cast<uint32_t>(target_ix)) << 32U) |
        static_cast<uint32_t>(target_iy);
      if (!local_target_cells.insert(target_key).second) {
        continue;
      }
      tgt_min_x = std::min(tgt_min_x, static_cast<double>(p.x));
      tgt_min_y = std::min(tgt_min_y, static_cast<double>(p.y));
      tgt_max_x = std::max(tgt_max_x, static_cast<double>(p.x));
      tgt_max_y = std::max(tgt_max_y, static_cast<double>(p.y));
      const Eigen::Vector4f local_p = inverse * Eigen::Vector4f(p.x, p.y, p.z, 1.0f);
      const int source_ix = static_cast<int>(
        std::floor((local_p.x() - source_grid.min_x) / source_grid.resolution));
      const int source_iy = static_cast<int>(
        std::floor((local_p.y() - source_grid.min_y) / source_grid.resolution));
      if (local_p.head<2>().allFinite() &&
        gridOccupiedNear(source_grid, source_ix, source_iy, hit_radius_cells))
      {
        target_hit_cells.insert(target_key);
      }
    }
    result.local_target_points = local_target_cells.size();
    result.target_hit_points = target_hit_cells.size();

    result.hit_ratio = static_cast<double>(hits) / static_cast<double>(used);
    result.reverse_hit_ratio = result.local_target_points > 0 ?
      static_cast<double>(result.target_hit_points) /
      static_cast<double>(result.local_target_points) : 0.0;
    result.symmetric_hit_ratio = std::sqrt(
      std::max(0.0, result.hit_ratio * result.reverse_hit_ratio));
    const double src_diag = std::hypot(src_max_x - src_min_x, src_max_y - src_min_y);
    const double tgt_diag = result.local_target_points > 10 ?
      std::hypot(tgt_max_x - tgt_min_x, tgt_max_y - tgt_min_y) : 0.0;
    result.scale_ratio = boundedScaleRatio(src_diag, tgt_diag);
    result.score =
      grid_match_forward_weight_ * result.hit_ratio +
      grid_match_reverse_weight_ * result.reverse_hit_ratio +
      grid_match_symmetric_weight_ * result.symmetric_hit_ratio +
      grid_match_scale_weight_ * result.scale_ratio -
      grid_match_score_xy_penalty_ * result.xy_offset -
      grid_match_score_yaw_penalty_ * std::abs(result.yaw_offset_deg);
    result.valid = result.hit_ratio >= grid_match_min_hit_ratio_ &&
      result.reverse_hit_ratio >= grid_match_min_reverse_hit_ratio_ &&
      result.scale_ratio >= grid_match_min_scale_ratio_;
    if (!result.valid) {
      result.reject_reason =
        "grid score below threshold hit_ratio=" + std::to_string(result.hit_ratio) +
        " min_hit_ratio=" + std::to_string(grid_match_min_hit_ratio_) +
        " reverse_hit_ratio=" + std::to_string(result.reverse_hit_ratio) +
        " min_reverse_hit_ratio=" + std::to_string(grid_match_min_reverse_hit_ratio_) +
        " scale_ratio=" + std::to_string(result.scale_ratio) +
        " min_scale_ratio=" + std::to_string(grid_match_min_scale_ratio_);
    }
    return result;
  }

  std::vector<GridMatchResult> runGridMatchPriors(
    const CloudT::ConstPtr & source, const CloudT::ConstPtr & target)
  {
    GridMatchResult best;
    best.transform = initial_map_camera_guess_;
    if (!grid_match_enabled_) {
      best.valid = true;
      best.score = 0.0;
      best.hit_ratio = 1.0;
      best.reverse_hit_ratio = 1.0;
      best.symmetric_hit_ratio = 1.0;
      best.scale_ratio = 1.0;
      return {best};
    }

    CloudT::Ptr grid_source_cloud = downsample(source, grid_match_resolution_);
    CloudT::Ptr grid_target_cloud = downsample(target, grid_match_resolution_);
    if (grid_source_cloud->empty() || grid_target_cloud->empty()) {
      best.reject_reason = "grid clouds empty after frontend downsampling";
      return {best};
    }

    const double margin = grid_match_xy_search_range_ + grid_match_hit_radius_ +
      grid_match_scale_bbox_margin_ + 1.0;
    const auto grid_2d = grid_match_use_3d_ ?
      OccupancyGrid2D() : buildOccupancyGrid2D(grid_target_cloud, grid_match_resolution_, margin);
    const auto grid_3d = grid_match_use_3d_ ?
      buildOccupancyGrid3D(grid_target_cloud, grid_match_resolution_, grid_match_hit_radius_) :
      OccupancyGrid3D();
    const auto source_grid_2d = grid_match_use_3d_ ?
      OccupancyGrid2D() : buildOccupancyGrid2D(
        grid_source_cloud, grid_match_resolution_, grid_match_hit_radius_ + grid_match_resolution_);
    const auto source_grid_3d = grid_match_use_3d_ ?
      buildOccupancyGrid3D(grid_source_cloud, grid_match_resolution_, grid_match_hit_radius_) :
      OccupancyGrid3D();
    if ((grid_match_use_3d_ && (!grid_3d.valid() || !source_grid_3d.valid())) ||
      (!grid_match_use_3d_ && (!grid_2d.valid() || !source_grid_2d.valid())))
    {
      best.reject_reason = grid_match_use_3d_ ? "3D voxel map invalid" : "2D grid map invalid";
      return {best};
    }

    const double yaw0 = yawFromMatrix(initial_map_camera_guess_);
    const double yaw_range = deg2rad(std::max(0.0, grid_match_yaw_search_range_deg_));
    const double fine_yaw_step = std::max(
      deg2rad(0.1), deg2rad(std::max(0.0, grid_match_yaw_step_deg_)));
    const double xy_range = std::max(0.0, grid_match_xy_search_range_);
    const double fine_xy_step = std::max(0.05, grid_match_xy_step_);
    const double coarse_xy_step = std::max(2.0 * fine_xy_step, grid_match_resolution_);
    const double coarse_yaw_step = std::max(2.0 * fine_yaw_step, deg2rad(1.0));
    const int coarse_seed_limit = std::max(4, std::min(12, std::max(1, grid_match_top_k_) * 3));
    const int full_evaluation_limit = std::max(8, std::min(24, std::max(1, grid_match_top_k_) * 4));

    setLocalizationState(
      LocalizationState::NDT_RUNNING,
      "GRID_MATCH_COARSE_TO_FINE: mode=" + std::string(grid_match_use_3d_ ? "3D" : "2D") +
      " xy_range=" + std::to_string(xy_range) +
      " fine_xy_step=" + std::to_string(fine_xy_step) +
      " coarse_xy_step=" + std::to_string(coarse_xy_step) +
      " yaw_range_deg=" + std::to_string(grid_match_yaw_search_range_deg_) +
      " fine_yaw_step_deg=" + std::to_string(rad2deg(fine_yaw_step)) +
      " coarse_yaw_step_deg=" + std::to_string(rad2deg(coarse_yaw_step)) +
      " top_k=" + std::to_string(grid_match_top_k_));

    const auto evaluate_fast = [&](double dx, double dy, double dyaw) {
        const Eigen::Matrix4f candidate = setPlanarPoseFromBase(
          initial_map_camera_guess_,
          initial_map_camera_guess_(0, 3) + dx,
          initial_map_camera_guess_(1, 3) + dy,
          yaw0 + dyaw);
        return grid_match_use_3d_ ?
          evaluateVoxelCandidateFast(
            grid_source_cloud, grid_3d, candidate, dx, dy, rad2deg(dyaw)) :
          evaluateGridCandidateFast(
            grid_source_cloud, grid_2d, candidate, dx, dy, rad2deg(dyaw));
      };

    const auto evaluate_full = [&](const GridMatchResult & seed) {
        return grid_match_use_3d_ ?
          evaluateVoxelCandidate(
            grid_source_cloud, grid_target_cloud, grid_3d, source_grid_3d,
            seed.transform, seed.dx, seed.dy, seed.yaw_offset_deg) :
          evaluateGridCandidate(
            grid_source_cloud, grid_target_cloud, grid_2d, source_grid_2d,
            seed.transform, seed.dx, seed.dy, seed.yaw_offset_deg);
      };

    const auto score_order = [](const GridMatchResult & a, const GridMatchResult & b) {
        return a.score > b.score;
      };
    const auto separated_from = [&](
      const GridMatchResult & candidate, const std::vector<GridMatchResult> & selected,
      double translation_threshold, double yaw_threshold_deg)
      {
        for (const auto & accepted : selected) {
          const double translation = std::hypot(
            candidate.transform(0, 3) - accepted.transform(0, 3),
            candidate.transform(1, 3) - accepted.transform(1, 3));
          const double yaw = rad2deg(std::abs(normalizeAngle(
            yawFromMatrix(candidate.transform) - yawFromMatrix(accepted.transform))));
          if (translation < translation_threshold && yaw < yaw_threshold_deg) {
            return false;
          }
        }
        return true;
      };

    std::vector<GridMatchResult> coarse_candidates;
    coarse_candidates.reserve(2048);
    int tested_candidates = 0;
    for (double dyaw = -yaw_range; dyaw <= yaw_range + 1e-9; dyaw += coarse_yaw_step) {
      for (double dx = -xy_range; dx <= xy_range + 1e-9; dx += coarse_xy_step) {
        for (double dy = -xy_range; dy <= xy_range + 1e-9; dy += coarse_xy_step) {
          GridMatchResult current = evaluate_fast(dx, dy, dyaw);
          ++tested_candidates;
          current.tested_candidates = tested_candidates;
          if (std::isfinite(current.score)) {
            coarse_candidates.push_back(std::move(current));
          }
        }
      }
    }

    if (coarse_candidates.empty()) {
      best.reject_reason = "coarse grid search produced no finite candidate";
      return {best};
    }
    std::sort(coarse_candidates.begin(), coarse_candidates.end(), score_order);

    std::vector<GridMatchResult> coarse_seeds;
    coarse_seeds.reserve(static_cast<size_t>(coarse_seed_limit));
    for (const auto & candidate : coarse_candidates) {
      if (!separated_from(
          candidate, coarse_seeds,
          std::max(fine_xy_step, 0.5 * grid_match_nms_translation_),
          std::max(rad2deg(fine_yaw_step), 0.5 * grid_match_nms_yaw_deg_)))
      {
        continue;
      }
      coarse_seeds.push_back(candidate);
      if (static_cast<int>(coarse_seeds.size()) >= coarse_seed_limit) {
        break;
      }
    }
    if (coarse_seeds.empty()) {
      coarse_seeds.push_back(coarse_candidates.front());
    }

    std::vector<GridMatchResult> refined_candidates = coarse_candidates;
    refined_candidates.reserve(
      coarse_candidates.size() + static_cast<size_t>(coarse_seed_limit * 125));
    for (const auto & seed : coarse_seeds) {
      const double seed_yaw = deg2rad(seed.yaw_offset_deg);
      for (double local_yaw = -coarse_yaw_step;
        local_yaw <= coarse_yaw_step + 1e-9; local_yaw += fine_yaw_step)
      {
        const double dyaw = std::max(-yaw_range, std::min(yaw_range, seed_yaw + local_yaw));
        for (double local_dx = -coarse_xy_step;
          local_dx <= coarse_xy_step + 1e-9; local_dx += fine_xy_step)
        {
          const double dx = std::max(-xy_range, std::min(xy_range, seed.dx + local_dx));
          for (double local_dy = -coarse_xy_step;
            local_dy <= coarse_xy_step + 1e-9; local_dy += fine_xy_step)
          {
            const double dy = std::max(-xy_range, std::min(xy_range, seed.dy + local_dy));
            GridMatchResult current = evaluate_fast(dx, dy, dyaw);
            ++tested_candidates;
            current.tested_candidates = tested_candidates;
            if (std::isfinite(current.score)) {
              refined_candidates.push_back(std::move(current));
            }
          }
        }
      }
    }
    std::sort(refined_candidates.begin(), refined_candidates.end(), score_order);

    std::vector<GridMatchResult> full_seeds;
    full_seeds.reserve(static_cast<size_t>(full_evaluation_limit));
    for (const auto & candidate : refined_candidates) {
      if (!separated_from(
          candidate, full_seeds,
          std::max(0.5 * fine_xy_step, 0.25 * grid_match_nms_translation_),
          std::max(0.5 * rad2deg(fine_yaw_step), 0.25 * grid_match_nms_yaw_deg_)))
      {
        continue;
      }
      full_seeds.push_back(candidate);
      if (static_cast<int>(full_seeds.size()) >= full_evaluation_limit) {
        break;
      }
    }
    if (full_seeds.empty()) {
      full_seeds.push_back(refined_candidates.front());
    }

    std::vector<GridMatchResult> valid_candidates;
    valid_candidates.reserve(full_seeds.size());
    bool have_full_result = false;
    for (const auto & seed : full_seeds) {
      GridMatchResult current = evaluate_full(seed);
      current.tested_candidates = tested_candidates;
      if (!have_full_result || current.score > best.score) {
        best = current;
        have_full_result = true;
      }
      if (current.valid) {
        valid_candidates.push_back(std::move(current));
      }
    }

    best.tested_candidates = tested_candidates;
    if (valid_candidates.empty()) {
      if (best.reject_reason.empty()) {
        best.reject_reason = "no valid full grid candidate after coarse-to-fine search";
      }
      return {best};
    }

    std::sort(valid_candidates.begin(), valid_candidates.end(), score_order);
    std::vector<GridMatchResult> selected;
    selected.reserve(static_cast<size_t>(std::max(1, grid_match_top_k_)));
    for (const auto & candidate : valid_candidates) {
      if (!separated_from(
          candidate, selected, grid_match_nms_translation_, grid_match_nms_yaw_deg_))
      {
        continue;
      }
      GridMatchResult accepted = candidate;
      accepted.tested_candidates = tested_candidates;
      selected.push_back(std::move(accepted));
      if (static_cast<int>(selected.size()) >= std::max(1, grid_match_top_k_)) {
        break;
      }
    }
    return selected.empty() ? std::vector<GridMatchResult>{best} : selected;
  }

  std::string gridMatchText(const GridMatchResult & result) const
  {
    std::ostringstream ss;
    ss << "score=" << result.score
       << " hit_ratio=" << result.hit_ratio
       << " reverse_hit_ratio=" << result.reverse_hit_ratio
       << " symmetric_hit_ratio=" << result.symmetric_hit_ratio
       << " scale_ratio=" << result.scale_ratio
       << " dx=" << result.dx
       << " dy=" << result.dy
       << " xy_offset=" << result.xy_offset
       << " yaw_offset_deg=" << result.yaw_offset_deg
       << " source_points=" << result.source_points
       << " hit_points=" << result.hit_points
       << " target_hit_points=" << result.target_hit_points
       << " local_target_points=" << result.local_target_points
       << " tested_candidates=" << result.tested_candidates
       << " valid=" << result.valid
       << " reason=" << result.reject_reason;
    return ss.str();
  }

  void publishReady()
  {
    std_msgs::msg::Bool msg;
    msg.data = localized_;
    ready_pub_->publish(msg);
  }

  void publishFullMap(bool force = false)
  {
    if (!full_map_pub_ || !map_down_ || map_down_->empty()) {
      return;
    }
    const rclcpp::Time stamp = now();
    if (!force && full_map_published_ &&
      (full_map_publish_interval_sec_ <= 0.0 ||
      (stamp - last_full_map_publish_time_).seconds() < full_map_publish_interval_sec_))
    {
      return;
    }
    full_map_pub_->publish(cloudToMsg(map_down_, map_frame_, stamp));
    last_full_map_publish_time_ = stamp;
    full_map_published_ = true;
  }

  void publishPlannerTerrainMap()
  {
    if (!planner_map_enabled_ || !planner_terrain_map_pub_ || !planner_terrain_map_ ||
      planner_terrain_map_->empty())
    {
      return;
    }
    planner_terrain_map_pub_->publish(cloudToMsg(planner_terrain_map_, map_frame_, now()));
    if (publish_planner_debug_layers_) {
      if (planner_free_debug_pub_ && planner_free_debug_ && !planner_free_debug_->empty()) {
        planner_free_debug_pub_->publish(cloudToMsg(planner_free_debug_, map_frame_, now()));
      }
      if (planner_obstacle_debug_pub_ && planner_obstacle_debug_ && !planner_obstacle_debug_->empty()) {
        planner_obstacle_debug_pub_->publish(cloudToMsg(planner_obstacle_debug_, map_frame_, now()));
      }
      if (planner_unknown_debug_pub_ && planner_unknown_debug_ && !planner_unknown_debug_->empty()) {
        planner_unknown_debug_pub_->publish(cloudToMsg(planner_unknown_debug_, map_frame_, now()));
      }
    }
  }

  void publishFullMapRaw(bool force = false)
  {
    if (!publish_raw_map_ || !full_map_raw_pub_ || !map_raw_ || map_raw_->empty()) {
      return;
    }
    const rclcpp::Time stamp = now();
    if (!force && raw_map_published_ &&
      (stamp - last_raw_map_publish_time_).seconds() < raw_map_publish_interval_sec_)
    {
      return;
    }
    full_map_raw_pub_->publish(cloudToMsg(map_raw_, map_frame_, stamp));
    last_raw_map_publish_time_ = stamp;
    raw_map_published_ = true;
  }

  void publishGlobalOdom(const builtin_interfaces::msg::Time & stamp)
  {
    if (!have_local_odom_) {
      return;
    }
    nav_msgs::msg::Odometry out = latest_local_odom_;
    out.header.stamp = stamp;
    out.header.frame_id = map_frame_;
    out.child_frame_id = robot_frame_;
    out.pose.pose = matrixToPose(map_T_camera_init_ * latest_local_T_robot_);
    global_odom_pub_->publish(out);
  }

  void publishFusedDebugMap(
    const CloudT::ConstPtr & global_local_cloud, const builtin_interfaces::msg::Time & stamp, bool force = false)
  {
    if (!publish_fused_debug_map_ || !localized_ || !fused_debug_map_pub_ || !map_down_ || map_down_->empty()) {
      return;
    }

    const rclcpp::Time stamp_time(stamp);
    if (!force && fused_debug_published_ && fused_debug_interval_sec_ > 0.0 &&
      (stamp_time - last_fused_debug_publish_time_).seconds() < fused_debug_interval_sec_)
    {
      return;
    }

    CloudT::Ptr fused(new CloudT);
    *fused = *map_down_;
    if (global_local_cloud && !global_local_cloud->empty()) {
      *fused += *global_local_cloud;
    }
    fused->is_dense = false;
    if (fused_debug_voxel_size_ > 0.0) {
      fused = downsample(fused, fused_debug_voxel_size_);
    }
    fused_debug_map_pub_->publish(cloudToMsg(fused, map_frame_, stamp_time));
    last_fused_debug_publish_time_ = stamp_time;
    fused_debug_published_ = true;
  }

  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const Eigen::Matrix4f new_local_T_robot = poseToMatrix(msg->pose.pose);
    if (!matrixFinite(new_local_T_robot)) {
      degradeLocalization("local odometry transform contains non-finite values");
      return;
    }
    std::string guard_reason;
    if (localized_ && !localOdomStepSafe(new_local_T_robot, msg->header.stamp, guard_reason)) {
      latest_local_odom_ = *msg;
      latest_local_T_robot_ = new_local_T_robot;
      have_local_odom_ = true;
      degradeLocalization("local odometry jump detected: " + guard_reason);
      return;
    }
    latest_local_odom_ = *msg;
    latest_local_T_robot_ = new_local_T_robot;
    have_local_odom_ = true;
    previous_local_T_robot_ = latest_local_T_robot_;
    previous_local_odom_time_ = msg->header.stamp;
    have_previous_local_odom_ = true;

    if (state_ == State::WAIT_LOCAL_INPUT) {
      state_ = have_initial_guess_ ? State::WAIT_STATIONARY : State::WAIT_INITIAL_GUESS;
      setLocalizationState(have_initial_guess_ ?
        LocalizationState::WAITING_FOR_LOCAL_SCAN :
        LocalizationState::WAITING_FOR_INITIALPOSE,
        have_initial_guess_ ?
        "local odometry ready, collecting stable local submap" :
        "local odometry ready, send an initial pose");
    }

    if (localized_) {
      publishGlobalOdom(msg->header.stamp);
    }
  }

  bool localOdomStepSafe(
    const Eigen::Matrix4f & new_local_T_robot, const builtin_interfaces::msg::Time & stamp,
    std::string & reason) const
  {
    if (!odometry_guard_enabled_ || !have_previous_local_odom_) {
      return true;
    }
    const Eigen::Matrix4f delta = previous_local_T_robot_.inverse() * new_local_T_robot;
    const double translation = delta.block<3, 1>(0, 3).norm();
    const double yaw = std::abs(normalizeAngle(yawFromMatrix(delta)));
    const rclcpp::Time t(stamp);
    const rclcpp::Time prev(previous_local_odom_time_);
    const double dt = (t - prev).seconds();
    if (odom_guard_require_monotonic_time_ && dt <= 0.0) {
      reason = "non-monotonic timestamp dt=" + std::to_string(dt);
      return false;
    }
    const double safe_dt = std::max(dt, 1e-3);
    const double speed = translation / safe_dt;
    const double yaw_rate = rad2deg(yaw) / safe_dt;
    if (translation > odom_guard_max_translation_step_) {
      reason =
        "translation_step=" + std::to_string(translation) +
        " max=" + std::to_string(odom_guard_max_translation_step_);
      return false;
    }
    if (rad2deg(yaw) > odom_guard_max_yaw_step_deg_) {
      reason =
        "yaw_step_deg=" + std::to_string(rad2deg(yaw)) +
        " max=" + std::to_string(odom_guard_max_yaw_step_deg_);
      return false;
    }
    if (speed > odom_guard_max_speed_mps_) {
      reason =
        "speed_mps=" + std::to_string(speed) +
        " max=" + std::to_string(odom_guard_max_speed_mps_) +
        " dt=" + std::to_string(dt);
      return false;
    }
    if (yaw_rate > odom_guard_max_yaw_rate_degps_) {
      reason =
        "yaw_rate_degps=" + std::to_string(yaw_rate) +
        " max=" + std::to_string(odom_guard_max_yaw_rate_degps_) +
        " dt=" + std::to_string(dt);
      return false;
    }
    return true;
  }

  void degradeLocalization(const std::string & reason)
  {
    localized_ = false;
    pending_confirmation_valid_ = false;
    periodic_collecting_ = false;
    have_initial_guess_ = false;
    pending_result_valid_ = false;
    consistent_count_ = 0;
    clearSubmap();
    setLocalizationState(
      LocalizationState::LOCALIZATION_DEGRADED,
      reason + "; /localization_ready=false, gate stops autonomous motion. Send a new RViz 2D Pose Estimate.");
  }

  void initialPoseCallback(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!initialPoseFrameValid(msg->header.frame_id)) {
      return;
    }
    if (!have_local_odom_) {
      pending_initial_pose_ = *msg;
      have_pending_initial_pose_ = true;
      setLocalizationState(
        LocalizationState::WAITING_FOR_LOCAL_ODOM,
        "received /initialpose but /state_estimation_local is not ready");
      return;
    }
    setInitialGuess(*msg);
  }

  bool initialPoseFrameValid(const std::string & frame_id)
  {
    if (frame_id.empty() || frame_id == map_frame_ || frame_id == "/" + map_frame_) {
      return true;
    }
    setLocalizationState(
      LocalizationState::WAITING_FOR_INITIALPOSE,
      "rejected /initialpose frame_id=" + frame_id +
      ", expected " + map_frame_ + ". Set RViz Fixed Frame to map.");
    return false;
  }

  void setInitialGuess(const geometry_msgs::msg::PoseWithCovarianceStamped & msg)
  {
    initial_map_robot_guess_ = poseToMatrix(msg.pose.pose);
    initial_map_camera_guess_ = initial_map_robot_guess_ * latest_local_T_robot_.inverse();
    have_initial_guess_ = true;
    localized_ = false;
    pending_result_valid_ = false;
    pending_confirmation_valid_ = false;
    pending_confirmation_source_.reset();
    periodic_collecting_ = false;
    consistent_count_ = 0;
    clearSubmap();
    cropRoiMap();
    publishPose(initial_guess_pose_pub_, initial_map_camera_guess_, "initial_guess");
    setLocalizationState(
      LocalizationState::COLLECTING_SUBMAP,
      "received /initialpose, roi_points=" +
      std::to_string(roi_map_->size()) +
      ", collecting a stable local-frame submap. " + poseSummary(initial_map_camera_guess_));
    state_ = State::WAIT_STATIONARY;
  }

  void cloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (localized_) {
      CloudT::Ptr local = cloudFromMsg(*msg);
      CloudT::Ptr global(new CloudT);
      pcl::transformPointCloud(*local, *global, map_T_camera_init_);
      global_cloud_pub_->publish(cloudToMsg(global, map_frame_, msg->header.stamp));
      publishFusedDebugMap(global, msg->header.stamp);
      collectPeriodicCheck(local, msg->header.stamp);
      return;
    }

    if (!have_local_odom_) {
      state_ = State::WAIT_LOCAL_INPUT;
      if (!map_loaded_) {
        setLocalizationState(LocalizationState::UNINITIALIZED, "MAP_LOAD_FAILED: " + map_load_error_);
      } else {
        setLocalizationState(LocalizationState::WAITING_FOR_LOCAL_ODOM, "waiting for /state_estimation_local");
      }
      return;
    }
    if (have_pending_initial_pose_) {
      setInitialGuess(pending_initial_pose_);
      have_pending_initial_pose_ = false;
    }
    if (!have_initial_guess_) {
      state_ = State::WAIT_INITIAL_GUESS;
      setLocalizationState(LocalizationState::WAITING_FOR_INITIALPOSE, "send RViz 2D Pose Estimate");
      return;
    }

    CloudT::Ptr cloud = cloudFromMsg(*msg);
    if (cloud->empty()) {
      setLocalizationState(LocalizationState::WAITING_FOR_LOCAL_SCAN, "local cloud empty after filtering");
      return;
    }

    if (source_submap_->empty()) {
      collection_start_time_ = msg->header.stamp;
      collection_start_T_robot_ = latest_local_T_robot_;
      submap_frame_id_ = msg->header.frame_id;
      if (submap_frame_id_ != local_frame_) {
        publishStatus("WARN: local cloud frame is " + submap_frame_id_ + ", expected " + local_frame_);
      }
      state_ = State::COLLECT_SUBMAP;
      setLocalizationState(LocalizationState::COLLECTING_SUBMAP, "started source_submap collection");
    }

    if (require_stationary_ && !stationaryEnough()) {
      clearSubmap();
      publishStatus("WAITING_FOR_LOCAL_SCAN: robot moved during submap collection, reset accumulation");
      return;
    }

    *source_submap_ += *cloud;
    ++submap_frames_;
    source_submap_pub_->publish(cloudToMsg(source_submap_, local_frame_, msg->header.stamp));
    if (submap_frames_ == 1 || submap_frames_ % 5 == 0) {
      publishStatus(
        "NDT_RUNNING: collecting source_submap frames=" +
        std::to_string(submap_frames_) +
        " raw_points=" + std::to_string(source_submap_->size()) +
        " min_points=" + std::to_string(min_points_));
    }

    const double duration = (rclcpp::Time(msg->header.stamp) - collection_start_time_).seconds();
    if ((duration >= accumulation_duration_ && submap_frames_ >= min_frames_ &&
      static_cast<int>(source_submap_->size()) >= min_points_) || submap_frames_ >= max_frames_)
    {
      runLocalization(msg->header.stamp);
    }
  }

  bool stationaryEnough() const
  {
    const Eigen::Matrix4f delta = collection_start_T_robot_.inverse() * latest_local_T_robot_;
    const double translation = delta.block<3, 1>(0, 3).norm();
    const double yaw = std::abs(normalizeAngle(yawFromMatrix(delta)));
    return translation <= max_stationary_translation_ && yaw <= deg2rad(max_stationary_yaw_deg_);
  }

  void clearSubmap()
  {
    source_submap_->clear();
    submap_frames_ = 0;
  }

  void cropRoiMap()
  {
    cropRoiMapAround(
      initial_map_robot_guess_(0, 3), initial_map_robot_guess_(1, 3), initial_map_robot_guess_(2, 3));
  }

  void cropRoiMapAround(double cx, double cy, double cz)
  {
    roi_map_->clear();
    if (!map_down_ || map_down_->empty()) {
      return;
    }
    const double hx = roi_size_x_ * 0.5;
    const double hy = roi_size_y_ * 0.5;
    const double hz = roi_size_z_ * 0.5;
    roi_map_->points.reserve(map_down_->size() / 4);
    for (const auto & p : map_down_->points) {
      if (!pcl::isFinite(p)) {
        continue;
      }
      if (std::abs(p.x - cx) <= hx && std::abs(p.y - cy) <= hy && std::abs(p.z - cz) <= hz) {
        roi_map_->points.push_back(p);
      }
    }
    roi_map_->width = static_cast<uint32_t>(roi_map_->points.size());
    roi_map_->height = 1;
    roi_map_->is_dense = false;
    roi_map_pub_->publish(cloudToMsg(roi_map_, map_frame_, now()));
  }

  bool fpfhDescriptorFinite(const pcl::FPFHSignature33 & descriptor) const
  {
    double magnitude = 0.0;
    for (const float value : descriptor.histogram) {
      if (!std::isfinite(value)) {
        return false;
      }
      magnitude += std::abs(static_cast<double>(value));
    }
    return magnitude > 1.0e-6;
  }

  FpfhFeatureSet computeFpfhFeatureSet(const CloudT::ConstPtr & input) const
  {
    FpfhFeatureSet result;
    if (!input || input->empty()) {
      return result;
    }

    result.surface = downsample(input, teaser_voxel_size_);
    if (result.surface->size() < 10) {
      return result;
    }

    pcl::PointCloud<pcl::Normal>::Ptr normals(new pcl::PointCloud<pcl::Normal>);
    pcl::search::KdTree<PointT>::Ptr search_tree(new pcl::search::KdTree<PointT>);
    pcl::NormalEstimation<PointT, pcl::Normal> normal_estimator;
    normal_estimator.setInputCloud(result.surface);
    normal_estimator.setSearchMethod(search_tree);
    normal_estimator.setRadiusSearch(teaser_normal_radius_);
    normal_estimator.compute(*normals);

    pcl::PointIndices::Ptr selected_indices(new pcl::PointIndices);
    const size_t selected_count = std::min(
      result.surface->size(), static_cast<size_t>(teaser_max_keypoints_));
    selected_indices->indices.reserve(selected_count);
    if (selected_count == result.surface->size()) {
      for (size_t i = 0; i < result.surface->size(); ++i) {
        selected_indices->indices.push_back(static_cast<int>(i));
      }
    } else {
      for (size_t i = 0; i < selected_count; ++i) {
        selected_indices->indices.push_back(static_cast<int>(
          (i * result.surface->size()) / selected_count));
      }
    }

    pcl::PointCloud<pcl::FPFHSignature33>::Ptr raw_descriptors(
      new pcl::PointCloud<pcl::FPFHSignature33>);
    pcl::FPFHEstimation<PointT, pcl::Normal, pcl::FPFHSignature33> fpfh;
    fpfh.setInputCloud(result.surface);
    fpfh.setSearchSurface(result.surface);
    fpfh.setInputNormals(normals);
    fpfh.setIndices(selected_indices);
    fpfh.setSearchMethod(search_tree);
    fpfh.setRadiusSearch(teaser_feature_radius_);
    fpfh.compute(*raw_descriptors);

    const size_t usable = std::min(raw_descriptors->size(), selected_indices->indices.size());
    result.keypoints->reserve(usable);
    result.descriptors->reserve(usable);
    for (size_t i = 0; i < usable; ++i) {
      const int point_index = selected_indices->indices[i];
      if (point_index < 0 || static_cast<size_t>(point_index) >= result.surface->size() ||
        !fpfhDescriptorFinite(raw_descriptors->points[i]))
      {
        continue;
      }
      const auto & point = result.surface->points[static_cast<size_t>(point_index)];
      if (!pcl::isFinite(point)) {
        continue;
      }
      result.keypoints->push_back(point);
      result.descriptors->push_back(raw_descriptors->points[i]);
    }
    result.keypoints->width = static_cast<uint32_t>(result.keypoints->size());
    result.keypoints->height = 1;
    result.keypoints->is_dense = true;
    result.descriptors->width = static_cast<uint32_t>(result.descriptors->size());
    result.descriptors->height = 1;
    result.descriptors->is_dense = true;
    return result;
  }

  std::vector<FeatureMatch> matchFpfhFeatures(
    const FpfhFeatureSet & source, const FpfhFeatureSet & target) const
  {
    std::vector<FeatureMatch> matches;
    if (source.descriptors->size() < 2 || target.descriptors->size() < 2) {
      return matches;
    }

    pcl::KdTreeFLANN<pcl::FPFHSignature33> target_tree;
    target_tree.setInputCloud(target.descriptors);
    pcl::KdTreeFLANN<pcl::FPFHSignature33> source_tree;
    if (teaser_mutual_correspondence_) {
      source_tree.setInputCloud(source.descriptors);
    }

    const float ratio_sq = static_cast<float>(
      teaser_feature_ratio_threshold_ * teaser_feature_ratio_threshold_);
    std::vector<int> target_indices(2);
    std::vector<float> target_distances(2);
    std::vector<int> reverse_index(1);
    std::vector<float> reverse_distance(1);
    matches.reserve(source.descriptors->size());
    for (size_t source_index = 0; source_index < source.descriptors->size(); ++source_index) {
      if (target_tree.nearestKSearch(
          source.descriptors->points[source_index], 2,
          target_indices, target_distances) != 2)
      {
        continue;
      }
      if (target_distances[1] <= 1.0e-12f ||
        target_distances[0] > ratio_sq * target_distances[1])
      {
        continue;
      }
      const int target_index = target_indices[0];
      if (target_index < 0 ||
        static_cast<size_t>(target_index) >= target.descriptors->size())
      {
        continue;
      }
      if (teaser_mutual_correspondence_) {
        if (source_tree.nearestKSearch(
            target.descriptors->points[static_cast<size_t>(target_index)], 1,
            reverse_index, reverse_distance) != 1 ||
          reverse_index[0] != static_cast<int>(source_index))
        {
          continue;
        }
      }
      matches.push_back(FeatureMatch{
        static_cast<int>(source_index), target_index, target_distances[0]});
    }
    std::sort(
      matches.begin(), matches.end(),
      [](const FeatureMatch & a, const FeatureMatch & b) {
        return a.descriptor_distance < b.descriptor_distance;
      });
    if (matches.size() > static_cast<size_t>(teaser_max_correspondences_)) {
      matches.resize(static_cast<size_t>(teaser_max_correspondences_));
    }
    return matches;
  }

  TeaserFrontendResult runTeaserFrontend(
    const CloudT::ConstPtr & source, const CloudT::ConstPtr & target,
    const Eigen::Matrix4f & initial_guess) const
  {
    TeaserFrontendResult result;
    result.seed.seed_backend = "teaser_fpfh";
    if (!teaser_enabled_) {
      result.reason = "disabled";
      return result;
    }
    result.attempted = true;

#ifndef HAVE_TEASERPP
    (void)source;
    (void)target;
    (void)initial_guess;
    result.reason = "TEASER++ library unavailable at build time";
    return result;
#else
    const auto start = std::chrono::steady_clock::now();
    const FpfhFeatureSet source_features = computeFpfhFeatureSet(source);
    const FpfhFeatureSet target_features = computeFpfhFeatureSet(target);
    result.source_keypoints = source_features.keypoints->size();
    result.target_keypoints = target_features.keypoints->size();
    if (result.source_keypoints < static_cast<size_t>(teaser_min_correspondences_) ||
      result.target_keypoints < static_cast<size_t>(teaser_min_correspondences_))
    {
      result.reason = "not enough finite FPFH keypoints";
      return result;
    }

    const std::vector<FeatureMatch> matches = matchFpfhFeatures(source_features, target_features);
    result.correspondences = matches.size();
    if (matches.size() < static_cast<size_t>(teaser_min_correspondences_)) {
      result.reason = "FPFH correspondences below threshold";
      return result;
    }

    Eigen::Matrix<double, 3, Eigen::Dynamic> source_correspondences(3, matches.size());
    Eigen::Matrix<double, 3, Eigen::Dynamic> target_correspondences(3, matches.size());
    for (size_t i = 0; i < matches.size(); ++i) {
      source_correspondences.col(static_cast<Eigen::Index>(i)) =
        source_features.keypoints->points[static_cast<size_t>(matches[i].source_index)]
        .getVector3fMap().cast<double>();
      target_correspondences.col(static_cast<Eigen::Index>(i)) =
        target_features.keypoints->points[static_cast<size_t>(matches[i].target_index)]
        .getVector3fMap().cast<double>();
    }

    teaser::RobustRegistrationSolver::Params params;
    params.noise_bound = teaser_noise_bound_;
    params.cbar2 = 1.0;
    params.estimate_scaling = false;
    params.rotation_estimation_algorithm =
      teaser::RobustRegistrationSolver::ROTATION_ESTIMATION_ALGORITHM::GNC_TLS;
    params.rotation_gnc_factor = teaser_rotation_gnc_factor_;
    params.rotation_max_iterations = static_cast<size_t>(teaser_rotation_max_iterations_);
    params.rotation_cost_threshold = teaser_rotation_cost_threshold_;
    params.inlier_selection_mode =
      teaser::RobustRegistrationSolver::INLIER_SELECTION_MODE::PMC_HEU;
    params.max_clique_time_limit = teaser_max_clique_time_sec_;
    params.max_clique_num_threads = teaser_max_clique_threads_;

    teaser::RegistrationSolution solution;
    std::vector<int> inliers;
    try {
      teaser::RobustRegistrationSolver solver(params);
      solution = solver.solve(source_correspondences, target_correspondences);
      inliers = solver.getInputOrderedTranslationInliers();
    } catch (const std::exception & e) {
      result.reason = std::string("TEASER++ exception: ") + e.what();
      return result;
    }
    const auto end = std::chrono::steady_clock::now();
    result.execution_time_ms =
      std::chrono::duration<double, std::milli>(end - start).count();
    if (!solution.valid || !solution.rotation.allFinite() || !solution.translation.allFinite()) {
      result.reason = "TEASER++ returned an invalid transform";
      return result;
    }

    std::vector<int> valid_inliers;
    valid_inliers.reserve(inliers.size());
    for (const int index : inliers) {
      if (index >= 0 && static_cast<size_t>(index) < matches.size()) {
        valid_inliers.push_back(index);
      }
    }
    result.inliers = valid_inliers.size();
    result.inlier_ratio = static_cast<double>(result.inliers) /
      static_cast<double>(std::max<size_t>(1, matches.size()));
    if (result.inliers < static_cast<size_t>(teaser_min_inliers_) ||
      result.inlier_ratio < teaser_min_inlier_ratio_)
    {
      result.reason = "TEASER++ inlier support below threshold";
      return result;
    }

    Eigen::Vector3d source_min = Eigen::Vector3d::Constant(
      std::numeric_limits<double>::infinity());
    Eigen::Vector3d source_max = Eigen::Vector3d::Constant(
      -std::numeric_limits<double>::infinity());
    Eigen::Vector3d target_min = source_min;
    Eigen::Vector3d target_max = source_max;
    for (const int inlier_index : valid_inliers) {
      const auto & match = matches[static_cast<size_t>(inlier_index)];
      const Eigen::Vector3d source_point =
        source_features.keypoints->points[static_cast<size_t>(match.source_index)]
        .getVector3fMap().cast<double>();
      const Eigen::Vector3d target_point =
        target_features.keypoints->points[static_cast<size_t>(match.target_index)]
        .getVector3fMap().cast<double>();
      source_min = source_min.cwiseMin(source_point);
      source_max = source_max.cwiseMax(source_point);
      target_min = target_min.cwiseMin(target_point);
      target_max = target_max.cwiseMax(target_point);
    }
    const double source_xy_extent = (source_max - source_min).head<2>().norm();
    const double target_xy_extent = (target_max - target_min).head<2>().norm();
    const double source_z_extent = source_max.z() - source_min.z();
    const double target_z_extent = target_max.z() - target_min.z();
    if (std::min(source_xy_extent, target_xy_extent) < teaser_min_inlier_xy_extent_ ||
      std::min(source_z_extent, target_z_extent) < teaser_min_inlier_z_extent_)
    {
      result.reason = "TEASER++ inliers are spatially concentrated";
      return result;
    }

    Eigen::Matrix4f transform = Eigen::Matrix4f::Identity();
    transform.block<3, 3>(0, 0) = solution.rotation.cast<float>();
    transform.block<3, 1>(0, 3) = solution.translation.cast<float>();
    if (!matrixFinite(transform)) {
      result.reason = "TEASER++ transform contains non-finite values";
      return result;
    }
    double roll = 0.0;
    double pitch = 0.0;
    double yaw = 0.0;
    rpyFromMatrix(transform, roll, pitch, yaw);
    if (std::abs(rad2deg(roll)) > teaser_max_tilt_deg_ ||
      std::abs(rad2deg(pitch)) > teaser_max_tilt_deg_)
    {
      result.reason = "TEASER++ tilt exceeds gravity-aligned limit";
      return result;
    }
    if (teaser_project_seed_to_planar_) {
      transform = projectTransformToPlanar(transform, initial_guess);
    }
    const double xy_offset = xyDeviation(transform, initial_guess);
    const double yaw_offset = yawDeviationDeg(transform, initial_guess);
    if (xy_offset > teaser_max_translation_from_initial_ ||
      yaw_offset > teaser_max_yaw_from_initial_deg_)
    {
      result.reason = "TEASER++ seed outside manual initial-pose bounds";
      return result;
    }

    result.seed.valid = true;
    result.seed.transform = transform;
    result.seed.score = result.inlier_ratio -
      grid_match_score_xy_penalty_ * xy_offset -
      grid_match_score_yaw_penalty_ * yaw_offset;
    result.seed.hit_ratio = result.inlier_ratio;
    result.seed.reverse_hit_ratio = result.inlier_ratio;
    result.seed.symmetric_hit_ratio = result.inlier_ratio;
    result.seed.scale_ratio = 1.0;
    result.seed.xy_offset = xy_offset;
    result.seed.yaw_offset_deg = yaw_offset;
    result.seed.source_points = result.source_keypoints;
    result.seed.hit_points = result.inliers;
    result.seed.target_hit_points = result.inliers;
    result.seed.local_target_points = result.target_keypoints;
    result.seed.tested_candidates = 1;
    result.seed.reject_reason = "accepted";
    result.valid = true;
    result.reason = "accepted";
    return result;
#endif
  }

  std::string teaserFrontendText(const TeaserFrontendResult & result) const
  {
    std::ostringstream ss;
    ss << "valid=" << result.valid
       << " source_keypoints=" << result.source_keypoints
       << " target_keypoints=" << result.target_keypoints
       << " correspondences=" << result.correspondences
       << " inliers=" << result.inliers
       << " inlier_ratio=" << result.inlier_ratio
       << " time_ms=" << result.execution_time_ms
       << " reason=" << result.reason;
    if (result.valid) {
      ss << " " << poseSummary(result.seed.transform);
    }
    return ss.str();
  }

  void runLocalization(const builtin_interfaces::msg::Time & stamp)
  {
    state_ = State::RUN_NDT;
    last_matching_core_.reset(new CloudT);
    setLocalizationState(LocalizationState::NDT_RUNNING, "building source/ROI metrics before registration");
    CloudT::Ptr source_raw = downsample(source_submap_, submap_voxel_size_);
    CloudQuality source_quality = analyzeCloudQuality(source_raw, "source_submap");
    CloudQuality roi_quality = analyzeCloudQuality(roi_map_, "roi_map");
    CloudT::Ptr source = removeLowestZBandForMatching(source_raw, "source_submap");
    CloudT::Ptr target = removeLowestZBandForMatching(roi_map_, "roi_map");
    publishStatus(
      "NDT_RUNNING: source_points=" + std::to_string(source->size()) +
      " roi_points=" + std::to_string(target->size()) +
      " source_raw_points=" + std::to_string(source_raw->size()) +
      " roi_raw_points=" + std::to_string(roi_map_->size()) +
      " non_ground_source_ratio=" + std::to_string(source_quality.non_ground_ratio) +
      " non_ground_roi_ratio=" + std::to_string(roi_quality.non_ground_ratio) +
      " degeneracy_source=" + source_quality.degeneracy_reason +
      " degeneracy_roi=" + roi_quality.degeneracy_reason);
    publishScaleDiagnostics(source, target);

    if (!map_loaded_) {
      rejectAndReset("PCD map is not loaded: " + map_load_error_);
      return;
    }
    if (static_cast<int>(target->size()) < min_roi_points_) {
      rejectAndReset(
        "ROI map has too few points roi_points=" + std::to_string(target->size()) +
        " raw_roi_points=" + std::to_string(roi_map_->size()) +
        " min_roi_points=" + std::to_string(min_roi_points_));
      return;
    }
    if (static_cast<int>(source->size()) < min_points_) {
      rejectAndReset(
        "source submap has too few points after downsample source_points=" +
        std::to_string(source->size()) +
        " raw_points=" + std::to_string(source_submap_->size()) +
        " min_points=" + std::to_string(min_points_));
      return;
    }
    if (source_quality.degenerate || roi_quality.degenerate) {
      rejectAndReset(
        "degenerate structure source=" + source_quality.degeneracy_reason +
        " roi=" + roi_quality.degeneracy_reason +
        " source_non_ground_ratio=" + std::to_string(source_quality.non_ground_ratio) +
        " roi_non_ground_ratio=" + std::to_string(roi_quality.non_ground_ratio));
      return;
    }

    Eigen::Matrix4f registration_center = initial_map_camera_guess_;
    std::vector<GridMatchResult> registration_seeds;
    const TeaserFrontendResult teaser_result = runTeaserFrontend(
      source, target, initial_map_camera_guess_);
    if (teaser_enabled_) {
      publishStatus("TEASER_FRONTEND " + teaserFrontendText(teaser_result));
    }

    std::vector<GridMatchResult> grid_seeds;
    if (grid_match_enabled_) {
      grid_seeds = runGridMatchPriors(source, target);
      for (size_t i = 0; i < grid_seeds.size(); ++i) {
        publishStatus(
          "GRID_MATCH_SEED rank=" + std::to_string(i) + " " +
          gridMatchText(grid_seeds[i]));
      }
    }

    if (teaser_result.valid) {
      registration_seeds.push_back(teaser_result.seed);
    }
    if (teaser_keep_grid_candidates_ || !teaser_result.valid) {
      for (auto & grid_seed : grid_seeds) {
        if (!grid_seed.valid) {
          continue;
        }
        grid_seed.seed_backend = grid_match_use_3d_ ? "grid_3d" : "grid_2d";
        registration_seeds.push_back(std::move(grid_seed));
      }
    }

    if (teaser_required_ && !teaser_result.valid) {
      rejectAndReset("required TEASER++ frontend failed: " + teaserFrontendText(teaser_result));
      return;
    }
    if (registration_seeds.empty() && grid_match_enabled_ && grid_match_required_) {
      const std::string grid_detail = grid_seeds.empty() ?
        "no grid seed" : gridMatchText(grid_seeds.front());
      rejectAndReset(
        "all robust frontends failed; grid=" + grid_detail +
        "; teaser=" + teaserFrontendText(teaser_result));
      return;
    }

    if (registration_seeds.empty()) {
      const double yaw0 = yawFromMatrix(initial_map_camera_guess_);
      const double range = deg2rad(std::max(0.0, yaw_search_range_deg_));
      const double step = std::max(deg2rad(1.0), deg2rad(yaw_search_step_deg_));
      for (double dyaw = -range; dyaw <= range + 1e-6; dyaw += step) {
        GridMatchResult seed;
        seed.valid = true;
        seed.seed_backend = "manual_yaw_fallback";
        seed.transform = setYawKeepTranslation(initial_map_camera_guess_, yaw0 + dyaw);
        seed.yaw_offset_deg = rad2deg(dyaw);
        registration_seeds.push_back(seed);
      }
    }
    if (registration_seeds.empty()) {
      GridMatchResult seed;
      seed.valid = true;
      seed.seed_backend = "manual_pose_fallback";
      seed.transform = registration_center;
      registration_seeds.push_back(seed);
    }
    registration_center = registration_seeds.front().transform;
    publishPose(initial_guess_pose_pub_, registration_center, registration_seeds.front().seed_backend);
    ndt_aligned_pub_->publish(
      cloudToMsg(transformCloud(source, registration_center), map_frame_, stamp));

    std::vector<RegistrationResult> candidates;
    std::vector<CloudT::Ptr> candidate_aligned_clouds;
    std::vector<CloudT::Ptr> candidate_core_clouds;
    candidate_aligned_clouds.reserve(registration_seeds.size());
    candidate_core_clouds.reserve(registration_seeds.size());
    pcl::KdTreeFLANN<PointT> validation_target_tree;
    validation_target_tree.setInputCloud(target);
    geometry_msgs::msg::PoseArray candidate_msg;
    candidate_msg.header.frame_id = map_frame_;
    candidate_msg.header.stamp = stamp;

    int candidate_id = 0;
    setLocalizationState(
      LocalizationState::GENERATING_CANDIDATES,
      "center=" + poseSummary(registration_center) +
      " independent_seeds=" + std::to_string(registration_seeds.size()) +
      " first_seed_backend=" + registration_seeds.front().seed_backend +
      " manual_yaw_limit_deg=" + std::to_string(max_deviation_yaw_deg_));
    for (const auto & seed : registration_seeds) {
      const Eigen::Matrix4f guess = seed.transform;
      candidate_msg.poses.push_back(matrixToPose(guess));
      setLocalizationState(LocalizationState::NDT_RUNNING, "candidate_id=" + std::to_string(candidate_id) +
        " seed_backend=" + seed.seed_backend +
        " seed_score=" + std::to_string(seed.score) +
        " seed_forward=" + std::to_string(seed.hit_ratio) +
        " seed_reverse=" + std::to_string(seed.reverse_hit_ratio));
      CloudT::Ptr aligned_candidate;
      CloudT::Ptr matching_core;
      RegistrationResult result = runMapConsistentCoreRegistration(
        source, target, source_raw, roi_map_, guess, initial_map_camera_guess_,
        source_quality, roi_quality,
        validation_target_tree, "NDT", &aligned_candidate, &matching_core);
      result.candidate_id = candidate_id;
      result.seed_backend = seed.seed_backend;
      result.yaw_search_offset_deg = seed.yaw_offset_deg;
      result.grid_seed_score = seed.score;
      result.grid_forward_hit_ratio = seed.hit_ratio;
      result.grid_reverse_hit_ratio = seed.reverse_hit_ratio;
      result.grid_symmetric_hit_ratio = seed.symmetric_hit_ratio;
      candidates.push_back(result);
      candidate_aligned_clouds.push_back(aligned_candidate);
      candidate_core_clouds.push_back(matching_core);
      if (matching_core &&
        (!last_matching_core_ || matching_core->size() > last_matching_core_->size()))
      {
        last_matching_core_.reset(new CloudT(*matching_core));
      }
      publishStatus("NDT_CANDIDATE " + candidateMetricsText(result));
      ++candidate_id;
    }
    candidate_poses_pub_->publish(candidate_msg);

    std::vector<RegistrationResult> ranked = rankConsensusCandidates(candidates);
    for (size_t rank = 0; rank < ranked.size(); ++rank) {
      if (!ranked[rank].converged) {
        continue;
      }
      publishStatus(
        "CONSENSUS_CLUSTER rank=" + std::to_string(rank) + " " +
        candidateMetricsText(ranked[rank]));
    }
    publishTopCandidateClouds(source, ranked, stamp, &candidate_aligned_clouds);

    auto best_it = std::find_if(ranked.begin(), ranked.end(), [](const auto & c) {return c.converged;});
    if (best_it == ranked.end()) {
      const std::string reason = ranked.empty() ? "no NDT candidate" : ranked.front().reject_reason;
      rejectAndReset(reason);
      return;
    }

    RegistrationResult final_result = *best_it;
    setLocalizationState(LocalizationState::CANDIDATE_READY, "best " + candidateMetricsText(final_result));
    const auto second_it = std::find_if(
      std::next(best_it), ranked.end(),
      [this, &final_result](const auto & c) {
        return c.converged && !equivalentCandidate(final_result, c);
      });
    if (second_it != ranked.end()) {
      const double score_gap = final_result.consensus_score - second_it->consensus_score;
      publishStatus(
        "CONSENSUS_SCORE_GAP: best_id=" + std::to_string(final_result.candidate_id) +
        " second_id=" + std::to_string(second_it->candidate_id) +
        " gap=" + std::to_string(score_gap) +
        " best_support=" + std::to_string(final_result.consensus_support) +
        " second_support=" + std::to_string(second_it->consensus_support) +
        " min_gap=" + std::to_string(min_candidate_score_gap_));
      if (score_gap < min_candidate_score_gap_) {
        // Repeated observations of the same ambiguous geometry do not resolve
        // the competing location. Wheel launches require both a unique result
        // and temporal consistency; preserve legacy behavior for other entries.
        if (require_unambiguous_result_ || required_consistent_results_ <= 1) {
          rejectAndReset(
            "ambiguous candidates best_id=" + std::to_string(final_result.candidate_id) +
            " second_id=" + std::to_string(second_it->candidate_id) +
            " consensus_score_gap=" + std::to_string(score_gap));
          return;
        }
        publishStatus(
          "AMBIGUOUS_CANDIDATES_DEFERRED_TO_CONSISTENCY: best_id=" +
          std::to_string(final_result.candidate_id) +
          " second_id=" + std::to_string(second_it->candidate_id) +
          " consensus_score_gap=" + std::to_string(score_gap));
      }
    }
    CloudT::Ptr final_aligned_cached;
    if (final_result.candidate_id >= 0 &&
      static_cast<size_t>(final_result.candidate_id) < candidate_aligned_clouds.size())
    {
      final_aligned_cached = candidate_aligned_clouds[static_cast<size_t>(final_result.candidate_id)];
    }
    if (!final_aligned_cached || final_aligned_cached->empty()) {
      final_aligned_cached = transformCloud(source, final_result.transformation);
    }
    CloudT::Ptr final_matching_source;
    if (final_result.candidate_id >= 0 &&
      static_cast<size_t>(final_result.candidate_id) < candidate_core_clouds.size())
    {
      final_matching_source = candidate_core_clouds[static_cast<size_t>(final_result.candidate_id)];
    }
    if (!final_matching_source || final_matching_source->empty()) {
      final_matching_source = source;
    }
    ndt_aligned_pub_->publish(cloudToMsg(final_aligned_cached, map_frame_, stamp));
    publishPose(ndt_pose_pub_, final_result.transformation, "ndt_pose");

    if (enable_gicp_refinement_ && gicp_enabled_) {
      RegistrationResult gicp = runGicp(final_matching_source, target, final_result.transformation);
      gicp.candidate_id = final_result.candidate_id;
      gicp.seed_backend = final_result.seed_backend;
      gicp.yaw_search_offset_deg = final_result.yaw_search_offset_deg;
      gicp.grid_seed_score = final_result.grid_seed_score;
      gicp.grid_forward_hit_ratio = final_result.grid_forward_hit_ratio;
      gicp.grid_reverse_hit_ratio = final_result.grid_reverse_hit_ratio;
      gicp.grid_symmetric_hit_ratio = final_result.grid_symmetric_hit_ratio;
      gicp.consensus_support = final_result.consensus_support;
      gicp.full_source_points = final_result.full_source_points;
      gicp.coarse_core_points = final_result.coarse_core_points;
      gicp.matching_core_points = final_result.matching_core_points;
      gicp.coarse_core_ratio = final_result.coarse_core_ratio;
      gicp.matching_core_ratio = final_result.matching_core_ratio;
      gicp.coarse_core_seed_rmse = final_result.coarse_core_seed_rmse;
      gicp.matching_core_seed_rmse = final_result.matching_core_seed_rmse;
      projectResultToPlanar(gicp, initial_map_camera_guess_, "GICP");
      applyGroundZCorrection(source_raw, roi_map_, gicp, "GICP");
      CloudT::Ptr gicp_aligned;
      const CloudQuality gicp_source_quality = analyzeCloudQuality(
        final_matching_source, "source_core_gicp");
      validateResult(
        final_matching_source, target, gicp, initial_map_camera_guess_,
        gicp_source_quality, roi_quality,
        &validation_target_tree, &gicp_aligned);
      enforceFullSourceSupport(source, validation_target_tree, gicp);
      gicp.consensus_score = gicp.selection_score + consensus_support_weight_ *
        std::log(static_cast<double>(std::max(1, gicp.consensus_support)));
      if (shouldAcceptGicp(final_result, gicp)) {
        final_result = gicp;
        if (gicp_aligned && !gicp_aligned->empty()) {
          final_aligned_cached = gicp_aligned;
        }
      } else {
        publishStatus("GICP_REJECTED: " + gicp.reject_reason + ", keep NDT result");
      }
    }

    if (!final_result.converged) {
      rejectAndReset(final_result.reject_reason);
      return;
    }

    setLocalizationState(
      LocalizationState::MATCH_ACCEPTED_NOT_CONFIRMED,
      "candidate passed validation " + candidateMetricsText(final_result));
    CloudT::Ptr final_aligned = final_aligned_cached;
    if (!final_aligned || final_aligned->empty()) {
      final_aligned = transformCloud(source, final_result.transformation);
    }
    final_aligned_pub_->publish(cloudToMsg(final_aligned, map_frame_, stamp));
    last_final_aligned_cloud_ = final_aligned;
    last_accepted_result_ = final_result;
    last_accepted_result_valid_ = true;

    if (require_manual_confirmation_) {
      pending_confirmation_result_ = final_result;
      pending_confirmation_source_.reset(new CloudT(*source));
      pending_confirmation_stamp_ = stamp;
      pending_confirmation_valid_ = true;
      publishStatus(
        "MATCH_ACCEPTED_NOT_CONFIRMED: publish /confirm_localization std_msgs/Bool true to accept, "
        "or /reject_localization true to reject. " + candidateMetricsText(final_result));
      clearSubmap();
      return;
    }

    if (!passesConsistency(final_result)) {
      clearSubmap();
      state_ = State::COLLECT_SUBMAP;
      return;
    }

    acceptLocalization(final_result, source, stamp, "automatic_consistency_passed");
    clearSubmap();
  }

  void confirmCallback(const std_msgs::msg::Bool::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!msg->data) {
      return;
    }
    if (!pending_confirmation_valid_ || !pending_confirmation_source_) {
      setLocalizationState(
        LocalizationState::WAITING_FOR_INITIALPOSE,
        "confirm requested but no pending accepted candidate exists");
      return;
    }
    acceptLocalization(
      pending_confirmation_result_, pending_confirmation_source_, pending_confirmation_stamp_,
      "manual_confirmed");
    pending_confirmation_valid_ = false;
    pending_confirmation_source_.reset();
    clearSubmap();
  }

  void rejectCallback(const std_msgs::msg::Bool::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!msg->data) {
      return;
    }
    if (dump_on_reject_) {
      dumpDebugSnapshot("manual_reject");
    }
    pending_confirmation_valid_ = false;
    pending_confirmation_source_.reset();
    localized_ = false;
    have_initial_guess_ = false;
    pending_result_valid_ = false;
    consistent_count_ = 0;
    clearSubmap();
    setLocalizationState(
      LocalizationState::WAITING_FOR_INITIALPOSE,
      "manual reject received; send a new RViz 2D Pose Estimate");
  }

  void acceptLocalization(
    RegistrationResult result, const CloudT::ConstPtr & source,
    const builtin_interfaces::msg::Time & stamp, const std::string & reason)
  {
    if (!result.backend_converged || !result.validation_passed || !result.converged) {
      rejectAndReset(
        "internal acceptance guard rejected candidate backend_converged=" +
        std::to_string(result.backend_converged) +
        " validation_passed=" + std::to_string(result.validation_passed));
      return;
    }
    // Manual confirmation may occur after odometry has moved. Recheck the
    // current base location instead of accepting a stale support measurement.
    if (!validateRobotGroundSupport(result)) {
      rejectAndReset(result.reject_reason);
      return;
    }
    map_T_camera_init_ = result.transformation;
    localized_ = true;
    state_ = State::LOCALIZED;
    localization_state_ = LocalizationState::LOCALIZED;
    pending_confirmation_valid_ = false;
    CloudT::Ptr final_aligned = transformCloud(source, map_T_camera_init_);
    last_final_aligned_cloud_ = final_aligned;
    last_accepted_result_ = result;
    last_accepted_result_valid_ = true;
    final_aligned_pub_->publish(cloudToMsg(final_aligned, map_frame_, stamp));
    global_cloud_pub_->publish(cloudToMsg(final_aligned, map_frame_, stamp));
    publishGlobalOdom(stamp);
    publishFusedDebugMap(final_aligned, stamp, true);
    publishPose(final_pose_pub_, map_T_camera_init_, "final_pose");
    last_periodic_check_time_ = rclcpp::Time(stamp);
    have_last_periodic_check_time_ = true;
    periodic_collecting_ = false;
    publishStatus(
      "LOCALIZED: reason=" + reason + " " + candidateMetricsText(result) +
      " " + poseSummary(map_T_camera_init_));
    if (dump_on_success_) {
      dumpDebugSnapshot("localized_success");
    }
  }

  std::string candidateMetricsText(const RegistrationResult & result) const
  {
    std::ostringstream ss;
    ss << "candidate_id=" << result.candidate_id
       << " seed_backend=" << result.seed_backend
       << " yaw_offset_deg=" << result.yaw_search_offset_deg
       << " backend_converged=" << result.backend_converged
       << " validation_passed=" << result.validation_passed
       << " fitness_score=" << result.internal_fitness
       << " external_rmse=" << result.external_rmse
       << " trimmed_rmse=" << result.trimmed_rmse
       << " source_overlap_ratio=" << result.overlap_ratio
       << " target_coverage_ratio=" << result.target_coverage_ratio
       << " symmetric_overlap_ratio=" << result.symmetric_overlap_ratio
       << " symmetric_rmse=" << result.symmetric_rmse
       << " correspondence_scale_ratio=" << result.correspondence_scale_ratio
       << " local_target_points=" << result.local_target_points
       << " full_source_points=" << result.full_source_points
       << " coarse_core_points=" << result.coarse_core_points
       << " coarse_core_ratio=" << result.coarse_core_ratio
       << " coarse_core_seed_rmse=" << result.coarse_core_seed_rmse
       << " matching_core_points=" << result.matching_core_points
       << " matching_core_ratio=" << result.matching_core_ratio
       << " matching_core_seed_rmse=" << result.matching_core_seed_rmse
       << " full_source_overlap_ratio=" << result.full_source_overlap_ratio
       << " xy_offset_from_initial=" << result.xy_offset_from_initial
       << " yaw_offset_from_initial_deg=" << result.yaw_offset_from_initial_deg
       << " z_offset=" << result.z_offset
       << " raw_z=" << result.raw_z
       << " raw_roll_deg=" << result.raw_roll_deg
       << " raw_pitch_deg=" << result.raw_pitch_deg
       << " final_z=" << result.final_z
       << " final_roll_deg=" << result.final_roll_deg
       << " final_pitch_deg=" << result.final_pitch_deg
       << " ground_z_applied=" << result.ground_z_applied
       << " source_ground_points=" << result.source_ground_points
       << " target_ground_points=" << result.target_ground_points
       << " ground_correspondences=" << result.ground_correspondences
       << " source_ground_base_z=" << result.source_ground_base_z
       << " target_ground_base_z=" << result.target_ground_base_z
       << " ndt_z_before_ground=" << result.ndt_z_before_ground
       << " ground_z_adjustment=" << result.ground_z_adjustment
       << " ground_z_residual_mad=" << result.ground_z_residual_mad
       << " map_robot_ground_checked=" << result.map_robot_ground_checked
       << " map_robot_ground_supported=" << result.map_robot_ground_supported
       << " map_robot_ground_nearby_points=" << result.map_robot_ground_nearby_points
       << " map_robot_ground_support_points=" << result.map_robot_ground_support_points
       << " map_robot_base_x=" << result.map_robot_base_x
       << " map_robot_base_y=" << result.map_robot_base_y
       << " map_robot_sensor_z=" << result.map_robot_sensor_z
       << " map_robot_ground_gap=" << result.map_robot_ground_gap
       << " map_robot_nearest_ground_gap=" << result.map_robot_nearest_ground_gap
       << " map_robot_ground_xy_spread=" << result.map_robot_ground_xy_spread
       << " source_points=" << result.source_points
       << " roi_points=" << result.roi_points
       << " non_ground_source_ratio=" << result.non_ground_source_ratio
       << " non_ground_roi_ratio=" << result.non_ground_roi_ratio
       << " scale_diagnostic_ratio=" << result.scale_diagnostic_ratio
       << " degeneracy_score=" << result.degeneracy_score
       << " degeneracy_reason=" << result.degeneracy_reason
       << " selection_score=" << result.selection_score
       << " grid_seed_score=" << result.grid_seed_score
       << " grid_forward_hit_ratio=" << result.grid_forward_hit_ratio
       << " grid_reverse_hit_ratio=" << result.grid_reverse_hit_ratio
       << " grid_symmetric_hit_ratio=" << result.grid_symmetric_hit_ratio
       << " consensus_support=" << result.consensus_support
       << " consensus_score=" << result.consensus_score
       << " iterations=" << result.iterations
       << " time_ms=" << result.execution_time_ms
       << " reason=" << result.reject_reason;
    return ss.str();
  }

  void publishTopCandidateClouds(
    const CloudT::ConstPtr & source, const std::vector<RegistrationResult> & ranked,
    const builtin_interfaces::msg::Time & stamp,
    const std::vector<CloudT::Ptr> * aligned_cache = nullptr)
  {
    size_t published = 0;
    for (const auto & candidate : ranked) {
      if (!candidate.converged) {
        continue;
      }
      CloudT::Ptr aligned;
      if (aligned_cache && candidate.candidate_id >= 0 &&
        static_cast<size_t>(candidate.candidate_id) < aligned_cache->size())
      {
        aligned = (*aligned_cache)[static_cast<size_t>(candidate.candidate_id)];
      }
      if (!aligned || aligned->empty()) {
        aligned = transformCloud(source, candidate.transformation);
      }
      if (published < candidate_submap_pubs_.size()) {
        candidate_submap_pubs_[published]->publish(cloudToMsg(aligned, map_frame_, stamp));
      }
      if (published == 0) {
        best_candidate_pub_->publish(cloudToMsg(aligned, map_frame_, stamp));
        last_best_candidate_cloud_ = aligned;
      } else if (published == 1) {
        second_candidate_pub_->publish(cloudToMsg(aligned, map_frame_, stamp));
        last_second_candidate_cloud_ = aligned;
      }
      ++published;
      if (published >= 3) {
        break;
      }
    }
  }

  void collectPeriodicCheck(const CloudT::ConstPtr & cloud, const builtin_interfaces::msg::Time & stamp)
  {
    if (!periodic_check_enabled_ || !localized_ || !cloud || cloud->empty()) {
      return;
    }

    const rclcpp::Time stamp_time(stamp);
    if (!periodic_collecting_) {
      if (have_last_periodic_check_time_ &&
        (stamp_time - last_periodic_check_time_).seconds() < periodic_check_interval_sec_)
      {
        return;
      }
      clearSubmap();
      collection_start_time_ = stamp;
      collection_start_T_robot_ = latest_local_T_robot_;
      periodic_collecting_ = true;
      publishStatus("PERIODIC_CHECK: collecting local submap");
    }

    if (require_stationary_ && !stationaryEnough()) {
      clearSubmap();
      periodic_collecting_ = false;
      last_periodic_check_time_ = stamp_time;
      have_last_periodic_check_time_ = true;
      publishStatus("PERIODIC_CHECK_SKIPPED: robot moved during collection");
      return;
    }

    *source_submap_ += *cloud;
    ++submap_frames_;
    source_submap_pub_->publish(cloudToMsg(source_submap_, local_frame_, stamp));

    const double duration = (stamp_time - collection_start_time_).seconds();
    if ((duration >= accumulation_duration_ && submap_frames_ >= min_frames_ &&
      static_cast<int>(source_submap_->size()) >= min_points_) || submap_frames_ >= max_frames_)
    {
      setLocalizationState(LocalizationState::RELOCALIZING, "periodic check running");
      runPeriodicCheck(stamp);
    }
  }

  void runPeriodicCheck(const builtin_interfaces::msg::Time & stamp)
  {
    CloudT::Ptr source = downsample(source_submap_, submap_voxel_size_);
    const Eigen::Matrix4f current_map_robot = map_T_camera_init_ * latest_local_T_robot_;
    cropRoiMapAround(current_map_robot(0, 3), current_map_robot(1, 3), current_map_robot(2, 3));

    if (static_cast<int>(roi_map_->size()) < min_roi_points_ ||
      static_cast<int>(source->size()) < min_points_)
    {
      publishStatus("PERIODIC_CHECK_REJECTED: too few source or ROI points");
      finishPeriodicCheck(stamp);
      return;
    }

    CloudQuality source_quality = analyzeCloudQuality(source, "periodic_source");
    CloudQuality roi_quality = analyzeCloudQuality(roi_map_, "periodic_roi");
    pcl::KdTreeFLANN<PointT> periodic_target_tree;
    periodic_target_tree.setInputCloud(roi_map_);
    CloudT::Ptr periodic_aligned;
    CloudT::Ptr periodic_core;
    RegistrationResult result = runMapConsistentCoreRegistration(
      source, roi_map_, source, roi_map_, map_T_camera_init_, map_T_camera_init_,
      source_quality, roi_quality,
      periodic_target_tree, "PERIODIC_NDT", &periodic_aligned, &periodic_core);
    if (!result.converged) {
      publishStatus("PERIODIC_CHECK_REJECTED: " + result.reject_reason);
      finishPeriodicCheck(stamp);
      return;
    }

    const Eigen::Matrix4f delta = result.transformation * map_T_camera_init_.inverse();
    const double translation = delta.block<3, 1>(0, 3).norm();
    const double yaw = std::abs(normalizeAngle(yawFromMatrix(delta)));
    if (translation > periodic_max_translation_correction_ ||
      yaw > deg2rad(periodic_max_yaw_correction_deg_))
    {
      publishStatus(
        "PERIODIC_CHECK_REJECTED: correction too large translation=" + std::to_string(translation) +
        " yaw_deg=" + std::to_string(rad2deg(yaw)));
    } else if (periodic_check_update_transform_) {
      map_T_camera_init_ = result.transformation;
      final_aligned_pub_->publish(cloudToMsg(periodic_aligned, map_frame_, stamp));
      publishPose(final_pose_pub_, map_T_camera_init_, "periodic_pose");
      publishStatus(
        "PERIODIC_CHECK_UPDATED: overlap=" + std::to_string(result.overlap_ratio) +
        " rmse=" + std::to_string(result.external_rmse) + " " + poseSummary(map_T_camera_init_));
    } else {
      final_aligned_pub_->publish(cloudToMsg(periodic_aligned, map_frame_, stamp));
      publishPose(ndt_pose_pub_, result.transformation, "periodic_check_pose");
      publishStatus(
        "PERIODIC_CHECK_ACCEPTED_NO_UPDATE: overlap=" + std::to_string(result.overlap_ratio) +
        " rmse=" + std::to_string(result.external_rmse) +
        " correction_translation=" + std::to_string(translation) +
        " correction_yaw_deg=" + std::to_string(rad2deg(yaw)));
    }

    finishPeriodicCheck(stamp);
  }

  void finishPeriodicCheck(const builtin_interfaces::msg::Time & stamp)
  {
    clearSubmap();
    periodic_collecting_ = false;
    last_periodic_check_time_ = rclcpp::Time(stamp);
    have_last_periodic_check_time_ = true;
  }

  RegistrationResult runNdtPyramid(
    const CloudT::ConstPtr & source, const CloudT::ConstPtr & target, const Eigen::Matrix4f & initial_guess)
  {
    RegistrationResult result;
    result.backend = "ndt_omp";
    Eigen::Matrix4f guess = initial_guess;
    const size_t levels = std::min({ndt_resolutions_.size(), ndt_step_sizes_.size(), ndt_max_iterations_.size()});
    for (size_t i = 0; i < levels; ++i) {
      auto start = std::chrono::steady_clock::now();
      pclomp::NormalDistributionsTransform<PointT, PointT> ndt;
      ndt.setResolution(ndt_resolutions_[i]);
      ndt.setStepSize(ndt_step_sizes_[i]);
      ndt.setMaximumIterations(static_cast<int>(ndt_max_iterations_[i]));
      ndt.setTransformationEpsilon(ndt_transformation_epsilon_);
      ndt.setNumThreads(ndt_num_threads_);
      ndt.setNeighborhoodSearchMethod(searchMethodFromString(ndt_search_method_));
      ndt.setInputTarget(target);
      ndt.setInputSource(source);
      CloudT aligned;
      ndt.align(aligned, guess);
      auto end = std::chrono::steady_clock::now();
      result.execution_time_ms += std::chrono::duration<double, std::milli>(end - start).count();
      result.iterations += ndt.getFinalNumIteration();
      result.converged = ndt.hasConverged();
      result.internal_fitness = ndt.getFitnessScore();
      result.transformation = ndt.getFinalTransformation();
      result.backend = "ndt_omp_level_" + std::to_string(i);
      if (!result.converged || !matrixFinite(result.transformation)) {
        result.reject_reason = "NDT did not converge at level " + std::to_string(i);
        return result;
      }
      guess = result.transformation;
    }
    result.backend = "ndt_omp";
    return result;
  }

  RegistrationResult runRegistrationBackend(
    const CloudT::ConstPtr & source, const CloudT::ConstPtr & target, const Eigen::Matrix4f & initial_guess)
  {
    if (registration_backend_ == "small_gicp" || registration_backend_ == "small_gicp_gicp" ||
      registration_backend_ == "small_gicp_vgicp" || registration_backend_ == "small_gicp_icp" ||
      registration_backend_ == "small_gicp_plane_icp")
    {
      return runSmallGicp(source, target, initial_guess);
    }
    return runNdtPyramid(source, target, initial_guess);
  }

  RegistrationResult runMapConsistentCoreRegistration(
    const CloudT::ConstPtr & full_source, const CloudT::ConstPtr & target,
    const CloudT::ConstPtr & ground_source, const CloudT::ConstPtr & ground_target,
    const Eigen::Matrix4f & seed, const Eigen::Matrix4f & validation_reference,
    const CloudQuality & full_source_quality, const CloudQuality & roi_quality,
    pcl::KdTreeFLANN<PointT> & target_tree, const std::string & label,
    CloudT::Ptr * aligned_output = nullptr, CloudT::Ptr * matching_core_output = nullptr)
  {
    if (!map_consistent_core_enabled_) {
      RegistrationResult result = runRegistrationBackend(full_source, target, seed);
      result.full_source_points = full_source ? full_source->size() : 0;
      result.coarse_core_points = result.full_source_points;
      result.matching_core_points = result.full_source_points;
      result.coarse_core_ratio = 1.0;
      result.matching_core_ratio = 1.0;
      projectResultToPlanar(result, validation_reference, label);
      if (!applyGroundZCorrection(ground_source, ground_target, result, label)) {
        fillResultMetrics(result, validation_reference);
        return result;
      }
      validateResult(
        full_source, target, result, validation_reference, full_source_quality, roi_quality,
        &target_tree, aligned_output);
      result.full_source_overlap_ratio = result.overlap_ratio;
      if (matching_core_output) {
        *matching_core_output = full_source ? CloudT::Ptr(new CloudT(*full_source)) : CloudT::Ptr(new CloudT);
      }
      return result;
    }

    const MapConsistentCore coarse = extractMapConsistentCore(
      full_source, target_tree, seed, core_coarse_max_distance_);
    RegistrationResult result;
    result.transformation = seed;
    result.backend = "map_consistent_core";
    result.full_source_points = full_source ? full_source->size() : 0;
    result.coarse_core_points = coarse.cloud->size();
    result.coarse_core_ratio = coarse.ratio;
    result.coarse_core_seed_rmse = coarse.rmse;
    if (!mapConsistentCoreUsable(coarse)) {
      result.reject_reason =
        "coarse map-consistent core too small " +
        mapConsistentCoreText(coarse, core_coarse_max_distance_);
      fillResultMetrics(result, validation_reference);
      return result;
    }

    RegistrationResult coarse_result = runRegistrationBackend(coarse.cloud, target, seed);
    coarse_result.full_source_points = result.full_source_points;
    coarse_result.coarse_core_points = coarse.cloud->size();
    coarse_result.coarse_core_ratio = coarse.ratio;
    coarse_result.coarse_core_seed_rmse = coarse.rmse;
    projectResultToPlanar(coarse_result, validation_reference, label + "_COARSE_CORE");
    if (!applyGroundZCorrection(
        ground_source, ground_target, coarse_result, label + "_COARSE_CORE"))
    {
      coarse_result.backend_converged = coarse_result.converged;
      fillResultMetrics(coarse_result, validation_reference);
      return coarse_result;
    }
    if (!coarse_result.converged || !matrixFinite(coarse_result.transformation)) {
      coarse_result.backend_converged = coarse_result.converged;
      if (coarse_result.reject_reason.empty()) {
        coarse_result.reject_reason = "coarse core registration did not converge";
      }
      fillResultMetrics(coarse_result, validation_reference);
      return coarse_result;
    }

    const MapConsistentCore refined = extractMapConsistentCore(
      full_source, target_tree, coarse_result.transformation, core_refined_max_distance_);
    coarse_result.matching_core_points = refined.cloud->size();
    coarse_result.matching_core_ratio = refined.ratio;
    coarse_result.matching_core_seed_rmse = refined.rmse;
    if (!mapConsistentCoreUsable(refined)) {
      coarse_result.converged = false;
      coarse_result.backend_converged = true;
      coarse_result.reject_reason =
        "refined map-consistent core too small " +
        mapConsistentCoreText(refined, core_refined_max_distance_);
      fillResultMetrics(coarse_result, validation_reference);
      return coarse_result;
    }

    RegistrationResult refined_result = runRegistrationBackend(
      refined.cloud, target, coarse_result.transformation);
    refined_result.execution_time_ms += coarse_result.execution_time_ms;
    refined_result.iterations += coarse_result.iterations;
    refined_result.full_source_points = result.full_source_points;
    refined_result.coarse_core_points = coarse.cloud->size();
    refined_result.coarse_core_ratio = coarse.ratio;
    refined_result.coarse_core_seed_rmse = coarse.rmse;
    refined_result.matching_core_points = refined.cloud->size();
    refined_result.matching_core_ratio = refined.ratio;
    refined_result.matching_core_seed_rmse = refined.rmse;
    projectResultToPlanar(refined_result, validation_reference, label + "_REFINED_CORE");
    refined_result.backend = "map_consistent_core+" + refined_result.backend;
    if (!applyGroundZCorrection(
        ground_source, ground_target, refined_result, label + "_REFINED_CORE"))
    {
      refined_result.backend_converged = refined_result.converged;
      fillResultMetrics(refined_result, validation_reference);
      return refined_result;
    }

    const CloudQuality core_quality = analyzeCloudQuality(refined.cloud, "source_core");
    validateResult(
      refined.cloud, target, refined_result, validation_reference, core_quality, roi_quality,
      &target_tree, aligned_output);
    enforceFullSourceSupport(full_source, target_tree, refined_result);
    if (matching_core_output) {
      *matching_core_output = refined.cloud;
    }
    return refined_result;
  }

  Eigen::Isometry3d matrix4fToIsometry3d(const Eigen::Matrix4f & m) const
  {
    Eigen::Isometry3d iso = Eigen::Isometry3d::Identity();
    iso.matrix() = m.cast<double>();
    return iso;
  }

  std::vector<Eigen::Vector4f> cloudToEigenPoints(const CloudT::ConstPtr & cloud) const
  {
    std::vector<Eigen::Vector4f> points;
    if (!cloud) {
      return points;
    }
    points.reserve(cloud->size());
    for (const auto & p : cloud->points) {
      if (pcl::isFinite(p)) {
        points.emplace_back(p.x, p.y, p.z, 1.0f);
      }
    }
    return points;
  }

  RegistrationResult runSmallGicp(
    const CloudT::ConstPtr & source, const CloudT::ConstPtr & target, const Eigen::Matrix4f & initial_guess)
  {
    RegistrationResult result;
#ifndef HAVE_SMALL_GICP
    (void)source;
    (void)target;
    (void)initial_guess;
    result.backend = "small_gicp_unavailable";
    result.converged = false;
    result.reject_reason = "small_gicp was not found at build time";
    return result;
#else
    auto start = std::chrono::steady_clock::now();
    const auto target_points = cloudToEigenPoints(target);
    const auto source_points = cloudToEigenPoints(source);
    if (target_points.empty() || source_points.empty()) {
      result.backend = "small_gicp";
      result.converged = false;
      result.reject_reason = "small_gicp input cloud is empty";
      return result;
    }

    small_gicp::RegistrationSetting setting;
    setting.num_threads = small_gicp_num_threads_;
    setting.downsampling_resolution = small_gicp_downsampling_resolution_;
    setting.voxel_resolution = small_gicp_voxel_resolution_;
    setting.max_correspondence_distance = small_gicp_max_corr_dist_;
    setting.rotation_eps = deg2rad(small_gicp_rotation_epsilon_deg_);
    setting.translation_eps = small_gicp_translation_epsilon_;
    setting.max_iterations = small_gicp_max_iterations_;
    setting.verbose = false;
    const std::string type = registration_backend_.find("small_gicp_") == 0 ?
      registration_backend_.substr(std::string("small_gicp_").size()) :
      small_gicp_type_;
    if (type == "ICP" || type == "icp") {
      setting.type = small_gicp::RegistrationSetting::ICP;
    } else if (type == "PLANE_ICP" || type == "plane_icp") {
      setting.type = small_gicp::RegistrationSetting::PLANE_ICP;
    } else if (type == "VGICP" || type == "vgicp") {
      setting.type = small_gicp::RegistrationSetting::VGICP;
    } else {
      setting.type = small_gicp::RegistrationSetting::GICP;
    }

    const auto sg_result = small_gicp::align(
      target_points, source_points, matrix4fToIsometry3d(initial_guess), setting);
    auto end = std::chrono::steady_clock::now();
    result.backend = "small_gicp_" + type;
    result.transformation = sg_result.T_target_source.matrix().cast<float>();
    result.internal_fitness = sg_result.error;
    result.iterations = static_cast<int>(sg_result.iterations);
    result.execution_time_ms = std::chrono::duration<double, std::milli>(end - start).count();
    const bool transform_usable =
      matrixFinite(result.transformation) && std::isfinite(sg_result.error);
    const bool reached_iteration_limit =
      result.iterations + 1 >= small_gicp_max_iterations_;
    const bool max_iteration_candidate =
      small_gicp_accept_max_iteration_candidate_ && !sg_result.converged &&
      reached_iteration_limit && transform_usable &&
      static_cast<int>(sg_result.num_inliers) >=
      small_gicp_min_inliers_for_max_iteration_candidate_;
    result.converged = sg_result.converged || max_iteration_candidate;
    if (max_iteration_candidate) {
      result.backend += "_max_iteration_candidate";
      result.reject_reason =
        "small_gicp reached iteration limit with a finite candidate; "
        "pending strict external validation error=" + std::to_string(sg_result.error) +
        " inliers=" + std::to_string(sg_result.num_inliers);
    } else if (!result.converged || !transform_usable) {
      result.converged = false;
      result.reject_reason =
        "small_gicp did not converge error=" + std::to_string(sg_result.error) +
        " inliers=" + std::to_string(sg_result.num_inliers);
    }
    return result;
#endif
  }

  RegistrationResult runGicp(
    const CloudT::ConstPtr & source, const CloudT::ConstPtr & target, const Eigen::Matrix4f & initial_guess)
  {
    RegistrationResult result;
    result.backend = "gicp_omp";
    auto start = std::chrono::steady_clock::now();
    pclomp::GeneralizedIterativeClosestPoint<PointT, PointT> gicp;
    gicp.setMaximumIterations(gicp_max_iterations_);
    gicp.setMaxCorrespondenceDistance(gicp_max_corr_dist_);
    gicp.setTransformationEpsilon(gicp_transformation_epsilon_);
    gicp.setRotationEpsilon(gicp_rotation_epsilon_);
    gicp.setInputTarget(target);
    gicp.setInputSource(source);
    CloudT aligned;
    gicp.align(aligned, initial_guess);
    auto end = std::chrono::steady_clock::now();
    result.execution_time_ms = std::chrono::duration<double, std::milli>(end - start).count();
    result.converged = gicp.hasConverged();
    result.internal_fitness = gicp.getFitnessScore();
    result.transformation = gicp.getFinalTransformation();
    result.iterations = 0;
    return result;
  }

  pclomp::NeighborSearchMethod searchMethodFromString(const std::string & method) const
  {
    if (method == "DIRECT7") {
      return pclomp::DIRECT7;
    }
    if (method == "DIRECT1") {
      return pclomp::DIRECT1;
    }
    return pclomp::KDTREE;
  }

  bool validateRobotGroundSupport(RegistrationResult & result) const
  {
    if (!require_robot_ground_support_) {
      return true;
    }
    result.map_robot_ground_checked = true;
    ndt_initial_localizer::RobotGroundSupportResult support;
    support.reason = "LOCAL_ODOMETRY_OR_MAP_UNAVAILABLE";
    if (have_local_odom_ && map_down_ && !map_down_->empty() &&
      matrixFinite(result.transformation) && matrixFinite(latest_local_T_robot_))
    {
      const Eigen::Matrix4f map_sensor = result.transformation * latest_local_T_robot_;
      const double yaw = yawFromMatrix(map_sensor);
      // Match far_pcd_terrain_adapter::onOdometry: base XY, sensor Z.
      result.map_robot_base_x = map_sensor(0, 3) -
        std::cos(yaw) * ground_support_sensor_offset_x_ +
        std::sin(yaw) * ground_support_sensor_offset_y_;
      result.map_robot_base_y = map_sensor(1, 3) -
        std::sin(yaw) * ground_support_sensor_offset_x_ -
        std::cos(yaw) * ground_support_sensor_offset_y_;
      result.map_robot_sensor_z = map_sensor(2, 3);
      // The registration target removes ground. Inspect the full downsampled
      // map instead, with the exact final candidate after its Z correction.
      support = ndt_initial_localizer::checkRobotGroundSupport(map_down_->points,
        result.map_robot_base_x, result.map_robot_base_y, result.map_robot_sensor_z,
        robot_ground_support_config_);
    }
    result.map_robot_ground_supported = support.passed;
    result.map_robot_ground_nearby_points = support.nearby_points;
    result.map_robot_ground_support_points = support.support_points;
    result.map_robot_ground_gap = support.sensor_gap;
    result.map_robot_nearest_ground_gap = support.nearest_sensor_gap;
    result.map_robot_ground_xy_spread = support.xy_spread;
    if (!support.passed) {
      result.converged = false;
      result.validation_passed = false;
      std::ostringstream reason;
      reason << "map_robot_ground_support " << support.reason
             << " map_base=(" << result.map_robot_base_x << ',' << result.map_robot_base_y << ')'
             << " map_sensor_z=" << result.map_robot_sensor_z
             << " nearby_points=" << support.nearby_points
             << " support_points=" << support.support_points
             << " sensor_gap=" << support.sensor_gap
             << " nearest_sensor_gap=" << support.nearest_sensor_gap
             << " allowed_gap=[" << robot_ground_support_config_.min_sensor_gap << ','
             << robot_ground_support_config_.max_sensor_gap << ']'
             << " spatial_spread=" << support.xy_spread;
      result.reject_reason = reason.str();
    }
    return support.passed;
  }

  void validateResult(
    const CloudT::ConstPtr & source, const CloudT::ConstPtr & target, RegistrationResult & result,
    const Eigen::Matrix4f & initial_guess, const CloudQuality & source_quality,
    const CloudQuality & roi_quality, pcl::KdTreeFLANN<PointT> * reusable_target_tree = nullptr,
    CloudT::Ptr * aligned_output = nullptr) const
  {
    result.backend_converged = result.converged;
    result.validation_passed = false;
    result.source_points = source ? source->size() : 0;
    result.roi_points = target ? target->size() : 0;
    result.non_ground_source_ratio = source_quality.non_ground_ratio;
    result.non_ground_roi_ratio = roi_quality.non_ground_ratio;
    result.scale_diagnostic_ratio = scaleRatio(source_quality, roi_quality);
    result.degeneracy_score = std::max(source_quality.degeneracy_score, roi_quality.degeneracy_score);
    result.degeneracy_reason = source_quality.degenerate ?
      "source:" + source_quality.degeneracy_reason :
      (roi_quality.degenerate ? "roi:" + roi_quality.degeneracy_reason : "OK");

    if (static_cast<int>(result.source_points) < min_source_points_) {
      result.converged = false;
      result.reject_reason = "source points below validation threshold";
      return;
    }
    if (static_cast<int>(result.roi_points) < min_roi_points_) {
      result.converged = false;
      result.reject_reason = "ROI points below validation threshold";
      return;
    }
    if (source_quality.degenerate || roi_quality.degenerate) {
      result.converged = false;
      result.reject_reason = "degenerate structure " + result.degeneracy_reason;
      return;
    }
    if (enable_scale_check_ &&
      (result.scale_diagnostic_ratio < min_scale_extent_ratio_ ||
      result.scale_diagnostic_ratio > max_scale_extent_ratio_))
    {
      result.converged = false;
      result.reject_reason =
        "scale diagnostic ratio outside threshold ratio=" + std::to_string(result.scale_diagnostic_ratio);
      return;
    }

    if (!result.backend_converged || !matrixFinite(result.transformation)) {
      result.converged = false;
      if (result.reject_reason.empty()) {
        result.reject_reason = "registration did not converge or transform is invalid";
      }
      return;
    }

    pcl::KdTreeFLANN<PointT> local_target_tree;
    pcl::KdTreeFLANN<PointT> * target_tree = reusable_target_tree;
    if (!target_tree) {
      local_target_tree.setInputCloud(target);
      target_tree = &local_target_tree;
    }
    CloudT::Ptr aligned = transformCloud(source, result.transformation);
    if (aligned_output) {
      *aligned_output = aligned;
    }
    std::vector<float> distances;
    distances.reserve(aligned->size());
    std::vector<Eigen::Vector3f> source_inlier_points;
    std::vector<Eigen::Vector3f> matched_target_points;
    source_inlier_points.reserve(aligned->size());
    matched_target_points.reserve(aligned->size());
    int inliers = 0;
    double inlier_sq_sum = 0.0;
    float aligned_min_x = std::numeric_limits<float>::infinity();
    float aligned_min_y = std::numeric_limits<float>::infinity();
    float aligned_min_z = std::numeric_limits<float>::infinity();
    float aligned_max_x = -std::numeric_limits<float>::infinity();
    float aligned_max_y = -std::numeric_limits<float>::infinity();
    float aligned_max_z = -std::numeric_limits<float>::infinity();
    std::vector<int> indices(1);
    std::vector<float> d2(1);
    for (const auto & p : aligned->points) {
      if (!pcl::isFinite(p)) {
        continue;
      }
      aligned_min_x = std::min(aligned_min_x, p.x);
      aligned_min_y = std::min(aligned_min_y, p.y);
      aligned_min_z = std::min(aligned_min_z, p.z);
      aligned_max_x = std::max(aligned_max_x, p.x);
      aligned_max_y = std::max(aligned_max_y, p.y);
      aligned_max_z = std::max(aligned_max_z, p.z);
      if (target_tree->nearestKSearch(p, 1, indices, d2) <= 0) {
        continue;
      }
      const float dist = std::sqrt(d2[0]);
      distances.push_back(dist);
      if (dist <= inlier_distance_) {
        ++inliers;
        inlier_sq_sum += static_cast<double>(dist) * dist;
        source_inlier_points.push_back(p.getVector3fMap());
        matched_target_points.push_back(target->points[indices[0]].getVector3fMap());
      }
    }

    if (distances.empty() || inliers == 0) {
      result.converged = false;
      result.reject_reason = "no nearest-neighbor inliers";
      return;
    }
    result.overlap_ratio = static_cast<double>(inliers) / static_cast<double>(distances.size());
    result.external_rmse = std::sqrt(inlier_sq_sum / static_cast<double>(inliers));

    CloudT::Ptr local_target(new CloudT);
    const float margin = static_cast<float>(std::max(0.0, validation_local_target_margin_));
    if (std::isfinite(aligned_min_x)) {
      local_target->points.reserve(target->size() / 4);
      for (const auto & p : target->points) {
        if (!pcl::isFinite(p)) {
          continue;
        }
        if (p.x < aligned_min_x - margin || p.x > aligned_max_x + margin ||
          p.y < aligned_min_y - margin || p.y > aligned_max_y + margin ||
          p.z < aligned_min_z - margin || p.z > aligned_max_z + margin)
        {
          continue;
        }
        local_target->points.push_back(p);
      }
    }
    local_target->width = static_cast<uint32_t>(local_target->size());
    local_target->height = 1;
    local_target->is_dense = false;
    result.local_target_points = local_target->size();
    if (local_target->empty()) {
      result.converged = false;
      result.reject_reason = "local target crop is empty";
      fillResultMetrics(result, initial_guess);
      return;
    }

    pcl::KdTreeFLANN<PointT> aligned_tree;
    aligned_tree.setInputCloud(aligned);
    int target_inliers = 0;
    double target_inlier_sq_sum = 0.0;
    for (const auto & p : local_target->points) {
      if (aligned_tree.nearestKSearch(p, 1, indices, d2) <= 0) {
        continue;
      }
      const double dist = std::sqrt(d2[0]);
      if (dist <= inlier_distance_) {
        ++target_inliers;
        target_inlier_sq_sum += dist * dist;
      }
    }
    result.target_coverage_ratio = static_cast<double>(target_inliers) /
      static_cast<double>(local_target->size());
    result.symmetric_overlap_ratio = std::sqrt(
      std::max(0.0, result.overlap_ratio * result.target_coverage_ratio));
    const int symmetric_inliers = inliers + target_inliers;
    result.symmetric_rmse = symmetric_inliers > 0 ?
      std::sqrt((inlier_sq_sum + target_inlier_sq_sum) / static_cast<double>(symmetric_inliers)) :
      std::numeric_limits<double>::infinity();

    const auto rmsExtent = [](const std::vector<Eigen::Vector3f> & points) {
        if (points.size() < 3) {
          return 0.0;
        }
        Eigen::Vector3d mean = Eigen::Vector3d::Zero();
        for (const auto & p : points) {
          mean += p.cast<double>();
        }
        mean /= static_cast<double>(points.size());
        double sum = 0.0;
        for (const auto & p : points) {
          sum += (p.cast<double>() - mean).squaredNorm();
        }
        return std::sqrt(sum / static_cast<double>(points.size()));
      };
    const double source_extent = rmsExtent(source_inlier_points);
    const double target_extent = rmsExtent(matched_target_points);
    result.correspondence_scale_ratio = boundedScaleRatio(source_extent, target_extent);

    std::sort(distances.begin(), distances.end());
    const size_t keep = std::max<size_t>(1, static_cast<size_t>(std::floor(trim_ratio_ * distances.size())));
    double trimmed_sq = 0.0;
    for (size_t i = 0; i < keep; ++i) {
      trimmed_sq += static_cast<double>(distances[i]) * distances[i];
    }
    result.trimmed_rmse = std::sqrt(trimmed_sq / static_cast<double>(keep));

    double roll = 0.0, pitch = 0.0, yaw = 0.0;
    rpyFromMatrix(result.transformation, roll, pitch, yaw);
    const double xy_dev = std::hypot(
      result.transformation(0, 3) - initial_guess(0, 3),
      result.transformation(1, 3) - initial_guess(1, 3));
    const double yaw_dev = std::abs(normalizeAngle(yaw - yawFromMatrix(initial_guess)));
    const double z_dev = std::abs(result.transformation(2, 3) - initial_guess(2, 3));

    if (result.overlap_ratio < min_overlap_ratio_) {
      result.converged = false;
      result.reject_reason = "source overlap too low";
    } else if (result.target_coverage_ratio < min_target_coverage_ratio_) {
      result.converged = false;
      result.reject_reason = "target coverage too low";
    } else if (result.symmetric_overlap_ratio < min_symmetric_overlap_ratio_) {
      result.converged = false;
      result.reject_reason = "symmetric overlap too low";
    } else if (result.external_rmse > max_external_rmse_) {
      result.converged = false;
      result.reject_reason = "external RMSE too high";
    } else if (result.trimmed_rmse > max_trimmed_rmse_) {
      result.converged = false;
      result.reject_reason = "trimmed RMSE too high";
    } else if (result.symmetric_rmse > max_symmetric_rmse_) {
      result.converged = false;
      result.reject_reason = "symmetric RMSE too high";
    } else if (result.correspondence_scale_ratio < min_correspondence_scale_ratio_) {
      result.converged = false;
      result.reject_reason = "correspondence scale consistency too low";
    } else if (std::abs(rad2deg(roll)) > max_roll_deg_ || std::abs(rad2deg(pitch)) > max_pitch_deg_) {
      if (!force_planar_result_) {
        result.converged = false;
        result.reject_reason = "roll/pitch too large";
      } else {
        result.reject_reason += "; raw roll/pitch warning above threshold but force_planar_result is true";
      }
    } else if (z_dev > max_z_difference_) {
      result.converged = false;
      result.reject_reason = "z deviation too large";
    } else if (std::abs(result.transformation(2, 3)) > max_abs_z_correction_) {
      result.converged = false;
      result.reject_reason = "absolute z correction too large";
    } else if (xy_dev > max_deviation_xy_) {
      result.converged = false;
      result.reject_reason = "xy deviation from initialpose too large";
    } else if (yaw_dev > deg2rad(max_deviation_yaw_deg_)) {
      result.converged = false;
      result.reject_reason =
        "yaw deviation from initialpose too large yaw_dev_deg=" + std::to_string(rad2deg(yaw_dev)) +
        " max_yaw_dev_deg=" + std::to_string(max_deviation_yaw_deg_);
    } else {
      result.reject_reason = result.reject_reason.empty() ?
        "accepted" : result.reject_reason + "; accepted";
    }
    if (result.converged) {
      validateRobotGroundSupport(result);
    }
    fillResultMetrics(result, initial_guess);
    result.validation_passed = result.converged;
  }

  void fillResultMetrics(RegistrationResult & result, const Eigen::Matrix4f & initial_guess) const
  {
    double roll = 0.0;
    double pitch = 0.0;
    double yaw = 0.0;
    rpyFromMatrix(result.transformation, roll, pitch, yaw);
    result.final_roll_deg = rad2deg(roll);
    result.final_pitch_deg = rad2deg(pitch);
    result.final_yaw_deg = rad2deg(yaw);
    result.final_z = result.transformation(2, 3);
    result.xy_offset_from_initial = xyDeviation(result.transformation, initial_guess);
    result.yaw_offset_from_initial_deg = yawDeviationDeg(result.transformation, initial_guess);
    result.z_offset = std::abs(result.transformation(2, 3) - initial_guess(2, 3));
    result.selection_score = selectionScore(result);
    result.consensus_score = result.selection_score;
  }

  bool shouldAcceptGicp(const RegistrationResult & ndt, const RegistrationResult & gicp) const
  {
    if (!gicp.converged) {
      return false;
    }
    const Eigen::Matrix4f delta = gicp.transformation * ndt.transformation.inverse();
    const double translation = delta.block<3, 1>(0, 3).norm();
    const double yaw = std::abs(normalizeAngle(yawFromMatrix(delta)));
    if (translation > gicp_max_delta_translation_ || yaw > deg2rad(gicp_max_delta_yaw_deg_)) {
      return false;
    }
    return gicp.overlap_ratio >= ndt.overlap_ratio && gicp.external_rmse <= ndt.external_rmse;
  }

  bool equivalentCandidate(
    const RegistrationResult & a, const RegistrationResult & b) const
  {
    const Eigen::Matrix4f delta = a.transformation * b.transformation.inverse();
    const double translation = delta.block<3, 1>(0, 3).norm();
    const double yaw = std::abs(normalizeAngle(yawFromMatrix(delta)));
    return translation <= equivalent_candidate_translation_ &&
      rad2deg(yaw) <= equivalent_candidate_yaw_deg_;
  }

  bool sameConsensusCluster(
    const RegistrationResult & a, const RegistrationResult & b) const
  {
    const Eigen::Matrix4f delta = a.transformation * b.transformation.inverse();
    const double translation = delta.block<3, 1>(0, 3).norm();
    const double yaw = std::abs(normalizeAngle(yawFromMatrix(delta)));
    return translation <= consensus_cluster_translation_ &&
      rad2deg(yaw) <= consensus_cluster_yaw_deg_;
  }

  std::vector<RegistrationResult> rankConsensusCandidates(
    const std::vector<RegistrationResult> & candidates) const
  {
    std::vector<RegistrationResult> fallback = candidates;
    std::sort(
      fallback.begin(), fallback.end(),
      [](const RegistrationResult & a, const RegistrationResult & b) {
        if (a.converged != b.converged) {
          return a.converged > b.converged;
        }
        if (std::abs(a.selection_score - b.selection_score) > 1e-6) {
          return a.selection_score > b.selection_score;
        }
        return a.external_rmse < b.external_rmse;
      });

    std::vector<std::vector<size_t>> clusters;
    for (size_t i = 0; i < fallback.size(); ++i) {
      if (!fallback[i].converged) {
        continue;
      }
      bool assigned = false;
      for (auto & cluster : clusters) {
        if (sameConsensusCluster(fallback[i], fallback[cluster.front()])) {
          cluster.push_back(i);
          assigned = true;
          break;
        }
      }
      if (!assigned) {
        clusters.push_back({i});
      }
    }
    if (clusters.empty()) {
      return fallback;
    }

    std::vector<RegistrationResult> representatives;
    representatives.reserve(clusters.size());
    for (const auto & cluster : clusters) {
      size_t best_index = cluster.front();
      for (const size_t index : cluster) {
        if (fallback[index].selection_score > fallback[best_index].selection_score) {
          best_index = index;
        }
      }
      RegistrationResult representative = fallback[best_index];
      representative.consensus_support = static_cast<int>(cluster.size());
      representative.consensus_score = representative.selection_score +
        consensus_support_weight_ * std::log(
        static_cast<double>(std::max<size_t>(1, cluster.size())));
      representatives.push_back(std::move(representative));
    }
    std::sort(
      representatives.begin(), representatives.end(),
      [](const RegistrationResult & a, const RegistrationResult & b) {
        if (std::abs(a.consensus_score - b.consensus_score) > 1e-6) {
          return a.consensus_score > b.consensus_score;
        }
        return a.selection_score > b.selection_score;
      });
    return representatives;
  }

  Eigen::Matrix4f projectTransformToPlanar(
    const Eigen::Matrix4f & transform, const Eigen::Matrix4f & reference) const
  {
    Eigen::Matrix4f projected = Eigen::Matrix4f::Identity();
    const double yaw = yawFromMatrix(transform);
    const float c = static_cast<float>(std::cos(yaw));
    const float s = static_cast<float>(std::sin(yaw));
    projected(0, 0) = c;
    projected(0, 1) = -s;
    projected(1, 0) = s;
    projected(1, 1) = c;
    projected(0, 3) = transform(0, 3);
    projected(1, 3) = transform(1, 3);
    projected(2, 3) = reference(2, 3);
    return projected;
  }

  void projectResultToPlanar(
    RegistrationResult & result, const Eigen::Matrix4f & reference, const std::string & label) const
  {
    if (!matrixFinite(result.transformation)) {
      return;
    }
    double roll = 0.0;
    double pitch = 0.0;
    double yaw = 0.0;
    rpyFromMatrix(result.transformation, roll, pitch, yaw);
    result.raw_z = result.transformation(2, 3);
    result.raw_roll_deg = rad2deg(roll);
    result.raw_pitch_deg = rad2deg(pitch);
    result.raw_yaw_deg = rad2deg(yaw);
    if (!force_planar_result_) {
      result.final_z = result.raw_z;
      result.final_roll_deg = result.raw_roll_deg;
      result.final_pitch_deg = result.raw_pitch_deg;
      result.final_yaw_deg = result.raw_yaw_deg;
      return;
    }
    result.transformation = projectTransformToPlanar(result.transformation, reference);
    double final_roll = 0.0;
    double final_pitch = 0.0;
    double final_yaw = 0.0;
    rpyFromMatrix(result.transformation, final_roll, final_pitch, final_yaw);
    result.final_z = result.transformation(2, 3);
    result.final_roll_deg = rad2deg(final_roll);
    result.final_pitch_deg = rad2deg(final_pitch);
    result.final_yaw_deg = rad2deg(final_yaw);
    result.backend += "_planar";
    result.reject_reason =
      label + "_planar_projection_applied raw_roll_deg=" + std::to_string(rad2deg(roll)) +
      " raw_pitch_deg=" + std::to_string(rad2deg(pitch)) +
      " raw_yaw_deg=" + std::to_string(rad2deg(yaw)) +
      " final_z=" + std::to_string(result.final_z) +
      " final_roll_deg=" + std::to_string(result.final_roll_deg) +
      " final_pitch_deg=" + std::to_string(result.final_pitch_deg);
  }

  double yawDeviationDeg(const Eigen::Matrix4f & transform, const Eigen::Matrix4f & reference) const
  {
    return rad2deg(std::abs(normalizeAngle(yawFromMatrix(transform) - yawFromMatrix(reference))));
  }

  double xyDeviation(const Eigen::Matrix4f & transform, const Eigen::Matrix4f & reference) const
  {
    return std::hypot(transform(0, 3) - reference(0, 3), transform(1, 3) - reference(1, 3));
  }

  double selectionScore(const RegistrationResult & result) const
  {
    if (!result.converged) {
      return -std::numeric_limits<double>::infinity();
    }
    const double yaw_dev = yawDeviationDeg(result.transformation, initial_map_camera_guess_);
    const double xy_dev = xyDeviation(result.transformation, initial_map_camera_guess_);
    const double rmse = std::isfinite(result.external_rmse) ? result.external_rmse : 10.0;
    const bool close_to_initial = yaw_dev <= yaw_search_step_deg_ + 1e-3 && xy_dev <= 0.5;
    const double geometry_score =
      0.45 * result.overlap_ratio +
      0.35 * result.target_coverage_ratio +
      0.20 * result.symmetric_overlap_ratio;
    return geometry_score -
      selection_rmse_weight_ * rmse -
      selection_yaw_weight_ * yaw_dev -
      selection_xy_weight_ * xy_dev +
      (close_to_initial ? selection_initial_bonus_ : 0.0);
  }

  bool passesConsistency(const RegistrationResult & result)
  {
    if (required_consistent_results_ <= 1) {
      return true;
    }
    if (!pending_result_valid_) {
      pending_result_ = result;
      pending_result_valid_ = true;
      consistent_count_ = 1;
      publishStatus("WAIT_CONSISTENCY: first valid result stored; collecting another independent submap");
      return false;
    }
    const Eigen::Matrix4f delta = result.transformation * pending_result_.transformation.inverse();
    const double translation = ndt_initial_localizer::candidateTranslationDistance(
      result.transformation, pending_result_.transformation);
    double roll = 0.0;
    double pitch = 0.0;
    double yaw = 0.0;
    rpyFromMatrix(delta, roll, pitch, yaw);
    roll = std::abs(normalizeAngle(roll));
    pitch = std::abs(normalizeAngle(pitch));
    yaw = std::abs(normalizeAngle(yaw));
    if (
      translation <= max_consistency_translation_ &&
      yaw <= deg2rad(max_consistency_yaw_deg_) &&
      roll <= deg2rad(max_consistency_tilt_deg_) &&
      pitch <= deg2rad(max_consistency_tilt_deg_))
    {
      ++consistent_count_;
      return consistent_count_ >= required_consistent_results_;
    }
    pending_result_ = result;
    consistent_count_ = 1;
    publishStatus(
      "WAIT_CONSISTENCY: result changed too much, reset consistency counter"
      " translation=" + std::to_string(translation) +
      " roll_deg=" + std::to_string(rad2deg(roll)) +
      " pitch_deg=" + std::to_string(rad2deg(pitch)) +
      " yaw_deg=" + std::to_string(rad2deg(yaw)));
    return false;
  }

  void rejectAndReset(const std::string & reason)
  {
    state_ = State::FAILED;
    localized_ = false;
    have_initial_guess_ = false;
    setLocalizationState(failureState(reason), reason + "; waiting for a new /initialpose");
    if (dump_on_failure_) {
      dumpDebugSnapshot(reason);
    }
    clearSubmap();
    pending_result_valid_ = false;
    consistent_count_ = 0;
  }

  LocalizationState failureState(const std::string & reason) const
  {
    if (reason.find("map_robot_ground_support") != std::string::npos) {
      return LocalizationState::FAILED_MAP_ROBOT_GROUND_SUPPORT;
    }
    if (reason.find("ROI") != std::string::npos) {
      return LocalizationState::FAILED_ROI_EMPTY;
    }
    if (reason.find("source") != std::string::npos || reason.find("local cloud") != std::string::npos) {
      return LocalizationState::FAILED_SOURCE_SUBMAP_EMPTY;
    }
    if (reason.find("overlap") != std::string::npos ||
      reason.find("coverage") != std::string::npos ||
      reason.find("inliers") != std::string::npos)
    {
      return LocalizationState::FAILED_LOW_OVERLAP;
    }
    if (reason.find("RMSE") != std::string::npos) {
      return LocalizationState::FAILED_HIGH_RMSE;
    }
    if (reason.find("xy") != std::string::npos) {
      return LocalizationState::FAILED_LARGE_XY_OFFSET;
    }
    if (reason.find("yaw") != std::string::npos) {
      return LocalizationState::FAILED_LARGE_YAW_OFFSET;
    }
    if (reason.find("scale") != std::string::npos) {
      return LocalizationState::FAILED_SCALE_MISMATCH;
    }
    if (reason.find("degenerate") != std::string::npos) {
      return LocalizationState::FAILED_DEGENERATE_STRUCTURE;
    }
    if (reason.find("ambiguous") != std::string::npos) {
      return LocalizationState::FAILED_AMBIGUOUS_CANDIDATES;
    }
    return LocalizationState::FAILED_NDT_NOT_CONVERGED;
  }

  void dumpDebugSnapshot(const std::string & reason)
  {
    if (!debug_dump_enabled_) {
      return;
    }
    try {
      std::filesystem::create_directories(debug_dump_dir_);
      const auto ns = now().nanoseconds();
      const std::string prefix =
        debug_dump_dir_ + "/" + std::to_string(ns) + "_" + sanitizeFilename(reason);
      saveCloud(source_submap_, prefix + "_source_submap.pcd");
      saveCloud(roi_map_, prefix + "_roi_map.pcd");
      saveCloud(
        transformCloud(source_submap_, initial_map_camera_guess_),
        prefix + "_manual_guess_aligned.pcd");
      saveCloud(last_best_candidate_cloud_, prefix + "_best_candidate.pcd");
      saveCloud(last_second_candidate_cloud_, prefix + "_second_candidate.pcd");
      saveCloud(last_final_aligned_cloud_, prefix + "_final_aligned_submap.pcd");
      saveCloud(last_matching_core_, prefix + "_matching_core.pcd");

      std::ofstream status(prefix + "_localization_status.txt");
      status << last_status_ << "\n";

      std::ofstream metrics(prefix + "_candidate_metrics.yaml");
      if (last_accepted_result_valid_) {
        metrics << "last_accepted: \"" << candidateMetricsText(last_accepted_result_) << "\"\n";
      } else {
        metrics << "last_accepted: null\n";
      }
      metrics << "reason: \"" << reason << "\"\n";

      std::ofstream guess(prefix + "_initial_guess.yaml");
      guess << "initial_map_camera_guess: \"" << poseSummary(initial_map_camera_guess_) << "\"\n";
      guess << "initial_map_robot_guess: \"" << poseSummary(initial_map_robot_guess_) << "\"\n";
      guess << "accepted_map_camera: \"" << poseSummary(map_T_camera_init_) << "\"\n";
      guess << "latest_local_robot: \"" << poseSummary(latest_local_T_robot_) << "\"\n";
      guess << "initial_map_camera_matrix: [";
      for (int r = 0; r < 4; ++r) {
        for (int c = 0; c < 4; ++c) {
          if (r != 0 || c != 0) {
            guess << ", ";
          }
          guess << initial_map_camera_guess_(r, c);
        }
      }
      guess << "]\naccepted_map_camera_matrix: [";
      for (int r = 0; r < 4; ++r) {
        for (int c = 0; c < 4; ++c) {
          if (r != 0 || c != 0) {
            guess << ", ";
          }
          guess << map_T_camera_init_(r, c);
        }
      }
      guess << "]\n";
      RCLCPP_WARN(get_logger(), "Dumped localization debug snapshot prefix=%s", prefix.c_str());
    } catch (const std::exception & e) {
      RCLCPP_WARN(get_logger(), "Failed to dump localization debug snapshot: %s", e.what());
    }
  }

  void saveCloud(const CloudT::ConstPtr & cloud, const std::string & path) const
  {
    if (!cloud || cloud->empty()) {
      return;
    }
    pcl::io::savePCDFileBinary(path, *cloud);
  }

  std::string failureCode(const std::string & reason) const
  {
    if (reason.find("map_robot_ground_support") != std::string::npos) {
      return "MAP_ROBOT_GROUND_SUPPORT";
    }
    if (reason.find("PCD map") != std::string::npos || reason.find("map is not loaded") != std::string::npos) {
      return "PCD_MAP_EMPTY";
    }
    if (reason.find("ROI map") != std::string::npos) {
      return "ROI_EMPTY";
    }
    if (reason.find("source submap") != std::string::npos || reason.find("local cloud") != std::string::npos) {
      return "SOURCE_SUBMAP_EMPTY";
    }
    if (reason.find("NDT") != std::string::npos ||
      reason.find("registration") != std::string::npos ||
      reason.find("candidate") != std::string::npos ||
      reason.find("converge") != std::string::npos)
    {
      return "NDT_NOT_CONVERGED";
    }
    if (reason.find("overlap") != std::string::npos ||
      reason.find("coverage") != std::string::npos ||
      reason.find("inliers") != std::string::npos)
    {
      return "VALIDATION_REJECTED_LOW_OVERLAP";
    }
    if (reason.find("RMSE") != std::string::npos) {
      return "VALIDATION_REJECTED_HIGH_RMSE";
    }
    if (reason.find("deviation") != std::string::npos ||
      reason.find("roll/pitch") != std::string::npos ||
      reason.find("z deviation") != std::string::npos)
    {
      return "VALIDATION_REJECTED_LARGE_OFFSET";
    }
    return "VALIDATION_REJECTED";
  }

  CloudT::Ptr transformCloud(const CloudT::ConstPtr & source, const Eigen::Matrix4f & transform) const
  {
    CloudT::Ptr out(new CloudT);
    if (!source || source->empty()) {
      return out;
    }
    pcl::transformPointCloud(*source, *out, transform);
    out->is_dense = false;
    return out;
  }

  void publishPose(
    const rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr & pub,
    const Eigen::Matrix4f & transform, const std::string &)
  {
    geometry_msgs::msg::PoseStamped msg;
    msg.header.frame_id = map_frame_;
    msg.header.stamp = now();
    msg.pose = matrixToPose(transform);
    pub->publish(msg);
  }

  void timerCallback()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    publishReady();
    publishStatusMessage(last_status_);
    publishFullMapRaw();
    // The filtered map is transient-local, so late RViz subscribers receive the
    // latest sample. Respect the configured interval instead of forcing a
    // multi-megabyte publish every timer tick, which can starve RViz rendering.
    publishFullMap();
    publishPlannerTerrainMap();
    geometry_msgs::msg::TransformStamped tf;
    tf.header.frame_id = map_frame_;
    tf.header.stamp = now();
    tf.child_frame_id = local_frame_;
    tf.transform.translation.x = map_T_camera_init_(0, 3);
    tf.transform.translation.y = map_T_camera_init_(1, 3);
    tf.transform.translation.z = map_T_camera_init_(2, 3);
    tf.transform.rotation = matrixToPose(map_T_camera_init_).orientation;
    tf_broadcaster_->sendTransform(tf);

    // RViz Axes uses red +X, green +Y and blue +Z. Keep the navigation frame
    // unchanged, but expose a level display frame whose green axis is forward.
    if (have_local_odom_ && !visualization_heading_frame_.empty()) {
      // Before localization succeeds, immediately preview the RViz 2D Pose
      // Estimate. This is display-only; map->camera_init and the navigation
      // gate remain unchanged until the registration is fully accepted.
      const Eigen::Matrix4f map_T_robot = !localized_ && have_initial_guess_ ?
        initial_map_robot_guess_ : map_T_camera_init_ * latest_local_T_robot_;
      const Eigen::Matrix4f map_T_heading = setYawKeepTranslation(
        map_T_robot,
        yawFromMatrix(map_T_robot) + deg2rad(visualization_heading_yaw_offset_deg_));
      geometry_msgs::msg::TransformStamped heading_tf;
      heading_tf.header.frame_id = map_frame_;
      heading_tf.header.stamp = tf.header.stamp;
      heading_tf.child_frame_id = visualization_heading_frame_;
      heading_tf.transform.translation.x = map_T_heading(0, 3);
      heading_tf.transform.translation.y = map_T_heading(1, 3);
      heading_tf.transform.translation.z = map_T_heading(2, 3);
      heading_tf.transform.rotation = matrixToPose(map_T_heading).orientation;
      tf_broadcaster_->sendTransform(heading_tf);
    }
  }

  std::mutex mutex_;
  State state_{State::WAIT_LOCAL_INPUT};
  LocalizationState localization_state_{LocalizationState::UNINITIALIZED};

  std::string pcd_path_;
  std::string map_frame_;
  std::string local_frame_;
  std::string robot_frame_;
  std::string visualization_heading_frame_;
  std::string local_cloud_topic_;
  std::string local_odom_topic_;
  std::string initial_pose_topic_;
  std::string global_cloud_topic_;
  std::string global_odom_topic_;
  std::string ready_topic_;
  std::string status_topic_;
  std::string planner_terrain_map_topic_;
  std::string registration_backend_{"ndt_omp"};
  std::string small_gicp_type_{"GICP"};
  std::string confirm_topic_;
  std::string reject_topic_;
  std::string debug_dump_dir_;
  std::string last_status_;
  std::string map_load_error_;

  double map_voxel_size_{0.1};
  bool planner_map_enabled_{true};
  double planner_map_voxel_size_{0.15};
  double planner_map_free_height_{0.25};
  double planner_ground_height_threshold_{0.15};
  double planner_obstacle_min_height_{0.25};
  double planner_obstacle_max_height_{1.20};
  int planner_min_points_per_cell_{3};
  int planner_min_obstacle_points_{3};
  double planner_min_obstacle_ratio_{0.10};
  bool planner_preserve_obstacle_columns_{false};
  int planner_obstacle_column_max_samples_{0};
  bool planner_publish_ground_below_obstacles_{false};
  double planner_ground_neighborhood_radius_{0.60};
  double planner_ground_quantile_{0.25};
  int planner_min_ground_neighbors_{3};
  bool planner_unknown_is_obstacle_{false};
  double planner_obstacle_inflation_radius_{0.0};
  double planner_map_obstacle_intensity_{1.0};
  double planner_map_free_intensity_{0.0};
  double planner_map_unknown_intensity_{-1.0};
  bool publish_planner_debug_layers_{true};
  double roi_size_x_{18.0};
  double roi_size_y_{18.0};
  double roi_size_z_{5.0};
  double yaw_search_range_deg_{5.0};
  double yaw_search_step_deg_{1.0};
  bool grid_match_enabled_{true};
  bool grid_match_required_{true};
  bool grid_match_use_3d_{true};
  double grid_match_resolution_{0.20};
  double grid_match_hit_radius_{0.30};
  double grid_match_xy_search_range_{3.0};
  double grid_match_xy_step_{0.20};
  double grid_match_yaw_search_range_deg_{5.0};
  double grid_match_yaw_step_deg_{1.0};
  double grid_match_min_hit_ratio_{0.18};
  double grid_match_min_reverse_hit_ratio_{0.05};
  double grid_match_min_scale_ratio_{0.35};
  double grid_match_score_xy_penalty_{0.002};
  double grid_match_score_yaw_penalty_{0.001};
  double grid_match_scale_bbox_margin_{0.50};
  int grid_match_top_k_{5};
  double grid_match_nms_translation_{0.60};
  double grid_match_nms_yaw_deg_{2.0};
  double grid_match_forward_weight_{0.20};
  double grid_match_reverse_weight_{0.35};
  double grid_match_symmetric_weight_{0.35};
  double grid_match_scale_weight_{0.10};
  bool teaser_enabled_{true};
  bool teaser_required_{false};
  bool teaser_keep_grid_candidates_{true};
  double teaser_voxel_size_{0.25};
  double teaser_normal_radius_{0.60};
  double teaser_feature_radius_{1.00};
  int teaser_max_keypoints_{1800};
  int teaser_max_correspondences_{800};
  double teaser_feature_ratio_threshold_{0.85};
  bool teaser_mutual_correspondence_{true};
  int teaser_min_correspondences_{60};
  int teaser_min_inliers_{15};
  double teaser_min_inlier_ratio_{0.08};
  double teaser_min_inlier_xy_extent_{2.0};
  double teaser_min_inlier_z_extent_{0.60};
  double teaser_noise_bound_{0.30};
  double teaser_rotation_gnc_factor_{1.40};
  int teaser_rotation_max_iterations_{100};
  double teaser_rotation_cost_threshold_{1.0e-6};
  double teaser_max_clique_time_sec_{0.30};
  int teaser_max_clique_threads_{4};
  double teaser_max_translation_from_initial_{3.0};
  double teaser_max_yaw_from_initial_deg_{15.0};
  double teaser_max_tilt_deg_{5.0};
  bool teaser_project_seed_to_planar_{true};
  double accumulation_duration_{3.0};
  int min_frames_{5};
  int max_frames_{50};
  int min_points_{1200};
  double submap_voxel_size_{0.1};
  double min_range_{0.8};
  double max_range_{25.0};
  bool require_stationary_{true};
  double max_stationary_translation_{0.08};
  double max_stationary_yaw_deg_{2.0};
  bool enable_gicp_refinement_{false};
  bool force_planar_result_{true};
  double small_gicp_downsampling_resolution_{0.25};
  double small_gicp_voxel_resolution_{1.0};
  double small_gicp_max_corr_dist_{1.0};
  double small_gicp_rotation_epsilon_deg_{0.1};
  double small_gicp_translation_epsilon_{0.001};
  int small_gicp_max_iterations_{30};
  int small_gicp_num_threads_{4};
  bool small_gicp_accept_max_iteration_candidate_{true};
  int small_gicp_min_inliers_for_max_iteration_candidate_{100};
  bool require_manual_confirmation_{false};
  bool gicp_enabled_{false};
  std::vector<double> ndt_resolutions_{1.0, 0.5, 0.25};
  std::vector<double> ndt_step_sizes_{0.30, 0.15, 0.08};
  std::vector<int64_t> ndt_max_iterations_{40, 35, 30};
  double ndt_transformation_epsilon_{0.01};
  int ndt_num_threads_{4};
  std::string ndt_search_method_{"KDTREE"};
  int gicp_max_iterations_{30};
  double gicp_max_corr_dist_{0.5};
  double gicp_transformation_epsilon_{0.0001};
  double gicp_rotation_epsilon_{0.0001};
  int gicp_num_threads_{4};
  double gicp_max_delta_translation_{0.40};
  double gicp_max_delta_yaw_deg_{5.0};
  double inlier_distance_{0.50};
  int min_source_points_{1500};
  double min_overlap_ratio_{0.25};
  double min_target_coverage_ratio_{0.08};
  double min_symmetric_overlap_ratio_{0.08};
  double max_external_rmse_{0.55};
  double max_trimmed_rmse_{0.25};
  double max_symmetric_rmse_{0.35};
  double validation_local_target_margin_{0.50};
  double min_correspondence_scale_ratio_{0.65};
  double trim_ratio_{0.90};
  double max_roll_deg_{8.0};
  double max_pitch_deg_{8.0};
  double max_z_difference_{0.80};
  double max_abs_z_correction_{0.70};
  double max_deviation_xy_{3.0};
  double max_deviation_yaw_deg_{5.0};
  int required_consistent_results_{2};
  bool require_unambiguous_result_{false};
  double max_consistency_translation_{0.20};
  double max_consistency_yaw_deg_{3.0};
  double max_consistency_tilt_deg_{3.0};
  bool require_robot_ground_support_{false};
  double ground_support_sensor_offset_x_{0.0};
  double ground_support_sensor_offset_y_{0.0};
  ndt_initial_localizer::RobotGroundSupportConfig robot_ground_support_config_;
  double visualization_heading_yaw_offset_deg_{-90.0};
  int min_roi_points_{500};
  double selection_rmse_weight_{0.6};
  double selection_yaw_weight_{0.006};
  double selection_xy_weight_{0.08};
  double selection_initial_bonus_{0.05};
  double min_non_ground_ratio_{0.10};
  double min_candidate_score_gap_{0.15};
  double equivalent_candidate_translation_{0.15};
  double equivalent_candidate_yaw_deg_{1.0};
  double consensus_cluster_translation_{0.35};
  double consensus_cluster_yaw_deg_{3.0};
  double consensus_support_weight_{0.08};
  double min_height_variation_{0.15};
  double min_xy_eigen_ratio_{0.03};
  bool enable_scale_check_{false};
  double min_scale_extent_ratio_{0.08};
  double max_scale_extent_ratio_{8.0};
  bool remove_lowest_z_enabled_{true};
  double remove_lowest_z_height_{0.25};
  double remove_lowest_z_min_ratio_{0.15};
  int remove_lowest_z_min_points_{900};
  double remove_lowest_z_base_quantile_{0.05};
  bool map_consistent_core_enabled_{true};
  double core_coarse_max_distance_{1.0};
  double core_refined_max_distance_{0.50};
  int core_min_points_{1500};
  double core_min_ratio_{0.25};
  double min_full_source_overlap_ratio_{0.30};
  bool ground_z_enabled_{true};
  double ground_z_quantile_{0.05};
  double ground_z_band_height_{0.20};
  double ground_z_min_sensor_gap_{0.0};
  double ground_z_max_sensor_gap_{10.0};
  double ground_z_source_near_robot_radius_{0.0};
  int ground_z_source_near_robot_min_points_{300};
  double ground_z_max_xy_distance_{0.50};
  int ground_z_min_correspondences_{300};
  int ground_z_min_correspondence_floor_{150};
  double ground_z_min_correspondence_ratio_{0.70};
  double ground_z_max_adjustment_{0.30};
  double ground_z_max_residual_mad_{0.15};
  double ground_z_coarse_max_residual_mad_{0.15};
  bool publish_raw_map_{true};
  double raw_map_publish_interval_sec_{5.0};
  double full_map_publish_interval_sec_{1.0};
  bool periodic_check_enabled_{false};
  double periodic_check_interval_sec_{20.0};
  bool periodic_check_update_transform_{false};
  double periodic_max_translation_correction_{0.30};
  double periodic_max_yaw_correction_deg_{3.0};
  bool odometry_guard_enabled_{true};
  bool odom_guard_require_monotonic_time_{true};
  double odom_guard_max_translation_step_{0.80};
  double odom_guard_max_yaw_step_deg_{45.0};
  double odom_guard_max_speed_mps_{3.0};
  double odom_guard_max_yaw_rate_degps_{240.0};
  bool publish_fused_debug_map_{true};
  double fused_debug_interval_sec_{1.0};
  double fused_debug_voxel_size_{0.15};
  bool publish_scale_diagnostics_{true};
  bool debug_dump_enabled_{false};
  bool dump_on_failure_{true};
  bool dump_on_reject_{true};
  bool dump_on_success_{true};

  bool have_local_odom_{false};
  bool have_initial_guess_{false};
  bool have_pending_initial_pose_{false};
  bool localized_{false};
  bool map_loaded_{false};
  bool pending_result_valid_{false};
  bool periodic_collecting_{false};
  bool have_last_periodic_check_time_{false};
  bool raw_map_published_{false};
  bool full_map_published_{false};
  bool fused_debug_published_{false};
  bool pending_confirmation_valid_{false};
  bool last_accepted_result_valid_{false};
  bool have_previous_local_odom_{false};
  int consistent_count_{0};
  int submap_frames_{0};
  std::string submap_frame_id_;

  nav_msgs::msg::Odometry latest_local_odom_;
  geometry_msgs::msg::PoseWithCovarianceStamped pending_initial_pose_;
  builtin_interfaces::msg::Time pending_confirmation_stamp_;
  builtin_interfaces::msg::Time previous_local_odom_time_;
  rclcpp::Time collection_start_time_;
  rclcpp::Time last_periodic_check_time_;
  rclcpp::Time last_raw_map_publish_time_;
  rclcpp::Time last_full_map_publish_time_;
  rclcpp::Time last_fused_debug_publish_time_;
  Eigen::Matrix4f latest_local_T_robot_{Eigen::Matrix4f::Identity()};
  Eigen::Matrix4f previous_local_T_robot_{Eigen::Matrix4f::Identity()};
  Eigen::Matrix4f collection_start_T_robot_{Eigen::Matrix4f::Identity()};
  Eigen::Matrix4f initial_map_robot_guess_{Eigen::Matrix4f::Identity()};
  Eigen::Matrix4f initial_map_camera_guess_{Eigen::Matrix4f::Identity()};
  Eigen::Matrix4f map_T_camera_init_{Eigen::Matrix4f::Identity()};
  RegistrationResult pending_result_;
  RegistrationResult pending_confirmation_result_;
  RegistrationResult last_accepted_result_;

  CloudT::Ptr map_raw_;
  CloudT::Ptr map_down_;
  CloudT::Ptr planner_terrain_map_;
  CloudT::Ptr planner_free_debug_;
  CloudT::Ptr planner_obstacle_debug_;
  CloudT::Ptr planner_unknown_debug_;
  CloudT::Ptr roi_map_;
  CloudT::Ptr source_submap_;
  CloudT::Ptr pending_confirmation_source_;
  CloudT::Ptr last_best_candidate_cloud_;
  CloudT::Ptr last_second_candidate_cloud_;
  CloudT::Ptr last_final_aligned_cloud_;
  CloudT::Ptr last_matching_core_;

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr local_cloud_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr local_odom_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initial_pose_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr confirm_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr reject_sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr global_cloud_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr global_odom_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr ready_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr debug_status_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr full_map_raw_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr full_map_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr planner_terrain_map_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr planner_free_debug_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr planner_obstacle_debug_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr planner_unknown_debug_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr roi_map_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr source_submap_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr ndt_aligned_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr final_aligned_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr best_candidate_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr second_candidate_pub_;
  std::vector<rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr> candidate_submap_pubs_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr fused_debug_map_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr initial_guess_pose_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr ndt_pose_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr final_pose_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr candidate_poses_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<InitialLocalizerNode>());
  rclcpp::shutdown();
  return 0;
}

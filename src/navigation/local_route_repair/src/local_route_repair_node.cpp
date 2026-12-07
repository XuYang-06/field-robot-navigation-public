#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <pluginlib/class_loader.hpp>
#include <pluginlib/exceptions.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <limits>
#include <memory>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "local_route_repair/local_route_repair_plugin.hpp"
#include "local_route_repair/types.hpp"

namespace local_route_repair
{

class LocalRouteRepairNode : public rclcpp::Node
{
public:
  LocalRouteRepairNode()
  : Node("local_route_repair"),
    loader_("local_route_repair", "local_route_repair::LocalRouteRepairPlugin")
  {
    loadParameters();
    loadPlugin();

    // 使用 Volatile 请求可同时兼容普通和 transient-local 全局规划器；真机静态
    // 适配器会周期重发活动路线，因此局部节点晚启动也能自动接入。
    auto route_qos = rclcpp::QoS(rclcpp::KeepLast(5)).reliable();
    auto output_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    auto status_qos = rclcpp::QoS(rclcpp::KeepLast(10)).reliable().transient_local();

    global_path_sub_ = create_subscription<nav_msgs::msg::Path>(
      global_path_topic_, route_qos,
      std::bind(&LocalRouteRepairNode::globalPathCallback, this, std::placeholders::_1));
    odometry_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      odometry_topic_, rclcpp::SensorDataQoS(),
      std::bind(&LocalRouteRepairNode::odometryCallback, this, std::placeholders::_1));
    obstacle_cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      obstacle_cloud_topic_, rclcpp::SensorDataQoS(),
      std::bind(&LocalRouteRepairNode::obstacleCloudCallback, this, std::placeholders::_1));

    active_path_pub_ = create_publisher<nav_msgs::msg::Path>(active_path_topic_, output_qos);
    detour_path_pub_ = create_publisher<nav_msgs::msg::Path>(detour_path_topic_, output_qos);
    status_pub_ = create_publisher<std_msgs::msg::String>(status_topic_, status_qos);
    path_valid_pub_ = create_publisher<std_msgs::msg::Bool>(path_valid_topic_, status_qos);
    marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(marker_topic_, output_qos);
    if (tracking_enabled_) {
      tracking_waypoint_pub_ = create_publisher<geometry_msgs::msg::PointStamped>(
        tracking_waypoint_topic_, output_qos);
    }

    const auto period = std::chrono::duration<double>(1.0 / planning_frequency_);
    timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(period),
      std::bind(&LocalRouteRepairNode::planningTimer, this));

    publishFailure("WAITING_FOR_INPUT", "waiting for global path, odometry and local cloud");
    RCLCPP_INFO(
      get_logger(),
      "Loaded local repair plugin=%s input_path=%s input_cloud=%s mode=%s outputs=%s,%s "
      "tracking=%s waypoint=%s lookahead=%.2f",
      plugin_type_.c_str(), global_path_topic_.c_str(), obstacle_cloud_topic_.c_str(),
      cloud_mode_.c_str(), active_path_topic_.c_str(), detour_path_topic_.c_str(),
      tracking_enabled_ ? "enabled" : "shadow", tracking_waypoint_topic_.c_str(),
      tracking_lookahead_);
  }

private:
  template<typename T>
  T declareAndGet(const std::string & name, const T & default_value)
  {
    declare_parameter<T>(name, default_value);
    T value = default_value;
    get_parameter(name, value);
    return value;
  }

  void loadParameters()
  {
    plugin_type_ = declareAndGet<std::string>(
      "plugin", "local_route_repair/GridAStarRejoin");
    global_frame_ = declareAndGet<std::string>("global_frame", "map");
    global_path_topic_ = declareAndGet<std::string>(
      "topics.global_path", "/global_plan_static");
    odometry_topic_ = declareAndGet<std::string>("topics.odometry", "/state_estimation");
    obstacle_cloud_topic_ = declareAndGet<std::string>(
      "topics.obstacle_cloud", "/terrain_map");
    active_path_topic_ = declareAndGet<std::string>(
      "topics.active_path", "/active_tracking_path");
    detour_path_topic_ = declareAndGet<std::string>(
      "topics.detour_path", "/local_detour_path");
    status_topic_ = declareAndGet<std::string>(
      "topics.status", "/local_route_repair/status");
    path_valid_topic_ = declareAndGet<std::string>(
      "topics.path_valid", "/local_route_repair/path_valid");
    marker_topic_ = declareAndGet<std::string>(
      "topics.markers", "/local_route_repair/markers");
    tracking_waypoint_topic_ = declareAndGet<std::string>(
      "topics.tracking_waypoint", "/local_route_repair/way_point");

    // 独立启动默认只做影子诊断；真机总启动文件显式开启该输出，并关闭全局适配器
    // 对 /way_point 的直接发布，保证任意时刻只有一个局部航点权威来源。
    tracking_enabled_ = declareAndGet<bool>("tracking.enabled", false);
    tracking_lookahead_ = declareAndGet<double>("tracking.lookahead", 2.0);
    sensor_offset_x_ = declareAndGet<double>("tracking.sensor_offset_x", 0.0);
    sensor_offset_y_ = declareAndGet<double>("tracking.sensor_offset_y", 0.0);

    planning_frequency_ = declareAndGet<double>("planning_frequency", 10.0);
    maximum_cloud_age_ = declareAndGet<double>("maximum_cloud_age", 1.20);
    maximum_odometry_age_ = declareAndGet<double>("maximum_odometry_age", 0.50);
    maximum_same_layer_z_span_ = declareAndGet<double>(
      "maximum_same_layer_z_span", 0.35);
    cloud_mode_ = declareAndGet<std::string>("cloud_filter.mode", "terrain_intensity");
    obstacle_height_threshold_ = declareAndGet<double>(
      "cloud_filter.obstacle_height_threshold", 0.15);
    obstacle_min_relative_z_ = declareAndGet<double>(
      "cloud_filter.minimum_relative_z", -0.20);
    obstacle_max_relative_z_ = declareAndGet<double>(
      "cloud_filter.maximum_relative_z", 0.80);
    self_filter_radius_ = declareAndGet<double>("cloud_filter.self_filter_radius", 0.38);

    repair_parameters_.grid_resolution = declareAndGet<double>(
      "repair.grid_resolution", 0.05);
    repair_parameters_.local_radius = declareAndGet<double>("repair.local_radius", 2.5);
    repair_parameters_.footprint_radius = declareAndGet<double>(
      "repair.footprint_radius", 0.20);
    repair_parameters_.safety_margin = declareAndGet<double>("repair.safety_margin", 0.05);
    repair_parameters_.min_points_per_obstacle_cell = declareAndGet<int>(
      "repair.min_points_per_obstacle_cell", 1);
    repair_parameters_.collision_sample_step = declareAndGet<double>(
      "repair.collision_sample_step", 0.025);
    repair_parameters_.block_confirm_frames = declareAndGet<int>(
      "repair.block_confirm_frames", 2);
    repair_parameters_.clear_confirm_frames = declareAndGet<int>(
      "repair.clear_confirm_frames", 3);
    repair_parameters_.minimum_rejoin_advance = declareAndGet<double>(
      "repair.minimum_rejoin_advance", 0.40);
    repair_parameters_.rejoin_candidate_spacing = declareAndGet<double>(
      "repair.rejoin_candidate_spacing", 0.20);
    repair_parameters_.rejoin_clear_ahead = declareAndGet<double>(
      "repair.rejoin_clear_ahead", 0.35);
    repair_parameters_.maximum_rejoin_candidates = declareAndGet<int>(
      "repair.maximum_rejoin_candidates", 12);
    repair_parameters_.projection_backtrack_window = declareAndGet<double>(
      "repair.projection_backtrack_window", 0.20);
    repair_parameters_.clearance_cost_weight = declareAndGet<double>(
      "repair.clearance_cost_weight", 0.40);
    repair_parameters_.preferred_clearance = declareAndGet<double>(
      "repair.preferred_clearance", 0.40);
    repair_parameters_.heading_cost_weight = declareAndGet<double>(
      "repair.heading_cost_weight", 0.25);

    if (planning_frequency_ <= 0.0 || maximum_cloud_age_ <= 0.0 ||
      maximum_odometry_age_ <= 0.0 || maximum_same_layer_z_span_ <= 0.0 ||
      self_filter_radius_ < 0.0 || tracking_lookahead_ <= 0.0 ||
      (tracking_enabled_ && tracking_waypoint_topic_.empty()) ||
      (cloud_mode_ != "terrain_intensity" && cloud_mode_ != "raw_height" &&
      cloud_mode_ != "pre_filtered"))
    {
      throw std::invalid_argument("invalid local_route_repair node parameters");
    }
  }

  void loadPlugin()
  {
    try {
      plugin_ = loader_.createSharedInstance(plugin_type_);
      if (!plugin_) {
        throw std::runtime_error("pluginlib returned a null plugin instance");
      }
      if (plugin_->apiVersion() != 1U) {
        throw std::runtime_error("local route repair plugin API version mismatch");
      }
      plugin_->configure(repair_parameters_);
    } catch (const pluginlib::PluginlibException & error) {
      throw std::runtime_error(std::string("failed to load local repair plugin: ") + error.what());
    }
  }

  void globalPathCallback(const nav_msgs::msg::Path::SharedPtr message)
  {
    std::lock_guard<std::mutex> lock(data_mutex_);
    const bool route_changed = !global_path_ || !samePathGeometry(*global_path_, *message);
    global_path_ = message;
    if (route_changed) {
      ++route_version_;
      progress_ = 0.0;
      plugin_->reset();
    }
  }

  void odometryCallback(const nav_msgs::msg::Odometry::SharedPtr message)
  {
    std::lock_guard<std::mutex> lock(data_mutex_);
    odometry_ = message;
    odometry_received_at_ = now();
  }

  void obstacleCloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr message)
  {
    std::lock_guard<std::mutex> lock(data_mutex_);
    obstacle_cloud_ = message;
    obstacle_cloud_received_at_ = now();
  }

  static bool hasField(const sensor_msgs::msg::PointCloud2 & cloud, const std::string & name)
  {
    return std::any_of(
      cloud.fields.begin(), cloud.fields.end(),
      [&name](const sensor_msgs::msg::PointField & field) {return field.name == name;});
  }

  static bool samePathGeometry(
    const nav_msgs::msg::Path & left, const nav_msgs::msg::Path & right)
  {
    if (left.header.frame_id != right.header.frame_id || left.poses.size() != right.poses.size()) {
      return false;
    }
    constexpr double position_tolerance = 1.0e-3;
    for (std::size_t i = 0; i < left.poses.size(); ++i) {
      const auto & left_position = left.poses[i].pose.position;
      const auto & right_position = right.poses[i].pose.position;
      if (std::abs(left_position.x - right_position.x) > position_tolerance ||
        std::abs(left_position.y - right_position.y) > position_tolerance ||
        std::abs(left_position.z - right_position.z) > position_tolerance)
      {
        return false;
      }
    }
    return true;
  }

  bool extractObstaclePoints(
    const sensor_msgs::msg::PointCloud2 & cloud, const Point3D & robot,
    std::vector<Point3D> & points, std::string & error) const
  {
    if (!hasField(cloud, "x") || !hasField(cloud, "y") || !hasField(cloud, "z")) {
      error = "obstacle cloud has no x/y/z fields";
      return false;
    }
    const bool needs_intensity = cloud_mode_ == "terrain_intensity";
    if (needs_intensity && !hasField(cloud, "intensity")) {
      error = "terrain_intensity mode requires an intensity field";
      return false;
    }

    try {
      sensor_msgs::PointCloud2ConstIterator<float> x(cloud, "x");
      sensor_msgs::PointCloud2ConstIterator<float> y(cloud, "y");
      sensor_msgs::PointCloud2ConstIterator<float> z(cloud, "z");
      std::unique_ptr<sensor_msgs::PointCloud2ConstIterator<float>> intensity;
      if (needs_intensity) {
        intensity = std::make_unique<sensor_msgs::PointCloud2ConstIterator<float>>(
          cloud,
          "intensity");
      }

      points.clear();
      points.reserve(static_cast<std::size_t>(cloud.width) * cloud.height / 4U + 1U);
      for (; x != x.end(); ++x, ++y, ++z) {
        const Point3D point{static_cast<double>(*x), static_cast<double>(*y),
          static_cast<double>(*z)};
        if (intensity) {
          const double height = static_cast<double>(**intensity);
          ++(*intensity);
          if (!std::isfinite(height) || height <= obstacle_height_threshold_) {
            continue;
          }
        }
        if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
          continue;
        }
        const double planar_distance = std::hypot(point.x - robot.x, point.y - robot.y);
        if (planar_distance < self_filter_radius_ ||
          planar_distance > repair_parameters_.local_radius)
        {
          continue;
        }
        if (cloud_mode_ == "raw_height") {
          const double relative_z = point.z - robot.z;
          if (relative_z < obstacle_min_relative_z_ || relative_z > obstacle_max_relative_z_) {
            continue;
          }
        }
        points.push_back(point);
      }
    } catch (const std::runtime_error & exception) {
      error = std::string("failed to iterate obstacle cloud: ") + exception.what();
      return false;
    }
    return true;
  }

  static std::vector<Point3D> convertPath(const nav_msgs::msg::Path & path)
  {
    std::vector<Point3D> points;
    points.reserve(path.poses.size());
    for (const auto & pose : path.poses) {
      Point3D point{pose.pose.position.x, pose.pose.position.y, pose.pose.position.z};
      if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
        points.push_back(point);
        continue;
      }
      if (points.empty() ||
        std::hypot(point.x - points.back().x, point.y - points.back().y) > 1.0e-4)
      {
        points.push_back(point);
      }
    }
    return points;
  }

  bool sameLayerWindow(
    const std::vector<Point3D> & path, const Point3D & robot, double & z_span) const
  {
    double minimum_z = std::numeric_limits<double>::infinity();
    double maximum_z = -std::numeric_limits<double>::infinity();
    std::size_t nearby_points = 0;
    for (const auto & point : path) {
      if (!std::isfinite(point.z) ||
        std::hypot(point.x - robot.x, point.y - robot.y) > repair_parameters_.local_radius)
      {
        continue;
      }
      minimum_z = std::min(minimum_z, point.z);
      maximum_z = std::max(maximum_z, point.z);
      ++nearby_points;
    }
    z_span = nearby_points > 0 ? maximum_z - minimum_z : 0.0;
    return nearby_points > 0 && z_span <= maximum_same_layer_z_span_;
  }

  nav_msgs::msg::Path toPath(
    const std::vector<Point3D> & points, const rclcpp::Time & stamp) const
  {
    nav_msgs::msg::Path path;
    path.header.frame_id = global_frame_;
    path.header.stamp = stamp;
    path.poses.reserve(points.size());
    for (std::size_t i = 0; i < points.size(); ++i) {
      geometry_msgs::msg::PoseStamped pose;
      pose.header = path.header;
      pose.pose.position.x = points[i].x;
      pose.pose.position.y = points[i].y;
      pose.pose.position.z = points[i].z;
      double yaw = 0.0;
      if (i + 1 < points.size()) {
        yaw = std::atan2(points[i + 1].y - points[i].y, points[i + 1].x - points[i].x);
      } else if (i > 0) {
        yaw = std::atan2(points[i].y - points[i - 1].y, points[i].x - points[i - 1].x);
      }
      tf2::Quaternion orientation;
      orientation.setRPY(0.0, 0.0, yaw);
      pose.pose.orientation.x = orientation.x();
      pose.pose.orientation.y = orientation.y();
      pose.pose.orientation.z = orientation.z();
      pose.pose.orientation.w = orientation.w();
      path.poses.push_back(std::move(pose));
    }
    return path;
  }

  Point3D robotFromOdometry(const nav_msgs::msg::Odometry & odometry) const
  {
    const auto & position = odometry.pose.pose.position;
    const auto & orientation = odometry.pose.pose.orientation;
    const double sin_yaw = 2.0 * (
      orientation.w * orientation.z + orientation.x * orientation.y);
    const double cos_yaw = 1.0 - 2.0 * (
      orientation.y * orientation.y + orientation.z * orientation.z);
    const double yaw = std::atan2(sin_yaw, cos_yaw);
    return Point3D{
      position.x - std::cos(yaw) * sensor_offset_x_ +
        std::sin(yaw) * sensor_offset_y_,
      position.y - std::sin(yaw) * sensor_offset_x_ -
        std::cos(yaw) * sensor_offset_y_,
      position.z};
  }

  Point3D trackingWaypoint(
    const std::vector<Point3D> & path, const Point3D & robot) const
  {
    if (path.empty()) {
      return robot;
    }
    Point3D previous = robot;
    double remaining = tracking_lookahead_;
    for (const auto & current : path) {
      const double segment = std::hypot(current.x - previous.x, current.y - previous.y);
      if (segment > 1.0e-6 && segment >= remaining) {
        const double ratio = remaining / segment;
        return Point3D{
          previous.x + ratio * (current.x - previous.x),
          previous.y + ratio * (current.y - previous.y),
          previous.z + ratio * (current.z - previous.z)};
      }
      remaining -= segment;
      previous = current;
    }
    return path.back();
  }

  void publishTrackingWaypoint(
    const std::vector<Point3D> & path, const Point3D & robot, const rclcpp::Time & stamp)
  {
    if (!tracking_enabled_ || !tracking_waypoint_pub_) {
      return;
    }
    // path 为空即 fail-closed：发布机身当前位置，使下游 localPlanner 生成单点
    // 停车路径。有效时沿“局部绕障段 + 原全局线”取足够远的前视点；这恢复了
    // 上游 FAR 给轨迹库提供长视距航点的设计，而不是把目标夹在障碍物后 0.8 m。
    const Point3D waypoint = trackingWaypoint(path, robot);
    geometry_msgs::msg::PointStamped message;
    message.header.frame_id = global_frame_;
    message.header.stamp = stamp;
    message.point.x = waypoint.x;
    message.point.y = waypoint.y;
    message.point.z = waypoint.z;
    tracking_waypoint_pub_->publish(message);
  }

  void publishMarkers(
    const RepairResult & result, const Point3D & robot, const rclcpp::Time & stamp)
  {
    visualization_msgs::msg::MarkerArray markers;
    visualization_msgs::msg::Marker clear;
    clear.header.frame_id = global_frame_;
    clear.header.stamp = stamp;
    clear.action = visualization_msgs::msg::Marker::DELETEALL;
    markers.markers.push_back(clear);

    visualization_msgs::msg::Marker detour;
    detour.header = clear.header;
    detour.ns = "local_route_repair";
    detour.id = 1;
    detour.type = visualization_msgs::msg::Marker::LINE_STRIP;
    detour.action = visualization_msgs::msg::Marker::ADD;
    detour.pose.orientation.w = 1.0;
    detour.scale.x = 0.07;
    detour.color.r = 1.0F;
    detour.color.g = 0.45F;
    detour.color.b = 0.05F;
    detour.color.a = 1.0F;
    for (const auto & point : result.detour_path) {
      geometry_msgs::msg::Point output;
      output.x = point.x;
      output.y = point.y;
      output.z = point.z + 0.06;
      detour.points.push_back(output);
    }
    markers.markers.push_back(detour);

    visualization_msgs::msg::Marker text;
    text.header = clear.header;
    text.ns = "local_route_repair";
    text.id = 2;
    text.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    text.action = visualization_msgs::msg::Marker::ADD;
    text.pose.position.x = robot.x;
    text.pose.position.y = robot.y;
    text.pose.position.z = robot.z + 0.8;
    text.pose.orientation.w = 1.0;
    text.scale.z = 0.22;
    text.color.r = result.path_valid ? 0.1F : 1.0F;
    text.color.g = result.path_valid ? 1.0F : 0.1F;
    text.color.b = 0.1F;
    text.color.a = 1.0F;
    text.text = stateName(result.state);
    markers.markers.push_back(text);
    marker_pub_->publish(markers);
  }

  void publishResult(
    const RepairResult & result, const Point3D & robot, const std::size_t obstacle_points,
    const double elapsed_ms)
  {
    const rclcpp::Time stamp = now();
    active_path_pub_->publish(
      toPath(
        result.path_valid ? result.active_path : std::vector<Point3D>{},
        stamp));
    detour_path_pub_->publish(
      toPath(
        result.path_valid ? result.detour_path : std::vector<Point3D>{},
        stamp));

    std_msgs::msg::Bool valid;
    valid.data = result.path_valid;
    path_valid_pub_->publish(valid);
    publishTrackingWaypoint(result.path_valid ? result.active_path : std::vector<Point3D>{},
      robot, stamp);

    std::ostringstream status;
    status << std::fixed << std::setprecision(3) <<
      "state=" << stateName(result.state) <<
      " valid=" << (result.path_valid ? 1 : 0) <<
      " route_version=" << route_version_ <<
      " progress=" << result.progress <<
      " block_begin=" << result.block_begin_s <<
      " block_end=" << result.block_end_s <<
      " rejoin=" << result.rejoin_s <<
      " min_clearance=" << result.minimum_clearance <<
      " cloud_points=" << obstacle_points <<
      " obstacle_cells=" << result.obstacle_cells <<
      " expanded=" << result.expanded_nodes <<
      " planning_ms=" << elapsed_ms <<
      " reason=" << result.reason;
    std_msgs::msg::String status_message;
    status_message.data = status.str();
    status_pub_->publish(status_message);
    publishMarkers(result, robot, stamp);
  }

  void publishFailure(
    const std::string & state, const std::string & reason,
    const nav_msgs::msg::Odometry * odometry = nullptr)
  {
    const rclcpp::Time stamp = now();
    active_path_pub_->publish(toPath({}, stamp));
    detour_path_pub_->publish(toPath({}, stamp));
    std_msgs::msg::Bool valid;
    valid.data = false;
    path_valid_pub_->publish(valid);
    std_msgs::msg::String status;
    status.data = "state=" + state + " valid=0 reason=" + reason;
    status_pub_->publish(status);
    if (odometry != nullptr) {
      const Point3D robot = robotFromOdometry(*odometry);
      publishTrackingWaypoint({}, robot, stamp);
    }

    visualization_msgs::msg::MarkerArray markers;
    visualization_msgs::msg::Marker clear;
    clear.header.frame_id = global_frame_;
    clear.header.stamp = stamp;
    clear.action = visualization_msgs::msg::Marker::DELETEALL;
    markers.markers.push_back(clear);
    marker_pub_->publish(markers);
  }

  void planningTimer()
  {
    nav_msgs::msg::Path::SharedPtr global_path;
    nav_msgs::msg::Odometry::SharedPtr odometry;
    sensor_msgs::msg::PointCloud2::SharedPtr cloud;
    rclcpp::Time odometry_received;
    rclcpp::Time cloud_received;
    std::uint64_t route_version = 0;
    double previous_progress = 0.0;
    {
      std::lock_guard<std::mutex> lock(data_mutex_);
      global_path = global_path_;
      odometry = odometry_;
      cloud = obstacle_cloud_;
      odometry_received = odometry_received_at_;
      cloud_received = obstacle_cloud_received_at_;
      route_version = route_version_;
      previous_progress = progress_;
    }

    if (!global_path || !odometry || !cloud) {
      publishFailure(
        "WAITING_FOR_INPUT", "global path, odometry or local cloud is missing", odometry.get());
      return;
    }
    const rclcpp::Time current_time = now();
    if ((current_time - cloud_received).seconds() > maximum_cloud_age_) {
      publishFailure(
        "STALE_CLOUD", "local obstacle cloud exceeded maximum_cloud_age", odometry.get());
      return;
    }
    if ((current_time - odometry_received).seconds() > maximum_odometry_age_) {
      publishFailure(
        "STALE_ODOMETRY", "robot odometry exceeded maximum_odometry_age", odometry.get());
      return;
    }

    const std::string path_frame = global_path->header.frame_id.empty() ?
      global_frame_ : global_path->header.frame_id;
    const std::string odometry_frame = odometry->header.frame_id.empty() ?
      global_frame_ : odometry->header.frame_id;
    const std::string cloud_frame = cloud->header.frame_id.empty() ?
      global_frame_ : cloud->header.frame_id;
    if (path_frame != global_frame_ || odometry_frame != global_frame_ ||
      cloud_frame != global_frame_)
    {
      publishFailure(
        "FRAME_MISMATCH",
        "path, odometry and obstacle cloud must already be expressed in global_frame",
        odometry.get());
      return;
    }

    const std::vector<Point3D> global_points = convertPath(*global_path);
    if (global_points.size() < 2) {
      publishFailure(
        "INVALID_GLOBAL_PATH", "global path contains fewer than two unique points",
        odometry.get());
      return;
    }
    const Point3D robot = robotFromOdometry(*odometry);
    double nearby_z_span = 0.0;
    if (!sameLayerWindow(global_points, robot, nearby_z_span)) {
      std::ostringstream reason;
      reason << "nearby global path z span=" << nearby_z_span <<
        " exceeds same-layer limit=" << maximum_same_layer_z_span_;
      publishFailure("CONNECTOR_SEGMENT_UNSUPPORTED", reason.str(), odometry.get());
      return;
    }

    std::vector<Point3D> obstacle_points;
    std::string cloud_error;
    if (!extractObstaclePoints(*cloud, robot, obstacle_points, cloud_error)) {
      publishFailure("INVALID_CLOUD", cloud_error, odometry.get());
      return;
    }

    RepairRequest request;
    request.route_version = route_version;
    request.robot = robot;
    request.global_path = global_points;
    request.obstacle_points = std::move(obstacle_points);
    request.previous_progress = previous_progress;

    const auto started = std::chrono::steady_clock::now();
    RepairResult result;
    try {
      result = plugin_->repair(request);
    } catch (const std::exception & exception) {
      publishFailure("PLUGIN_EXCEPTION", exception.what(), odometry.get());
      return;
    }
    const double elapsed_ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - started).count();

    {
      std::lock_guard<std::mutex> lock(data_mutex_);
      if (route_version == route_version_) {
        progress_ = result.progress;
      }
    }
    publishResult(result, robot, request.obstacle_points.size(), elapsed_ms);
  }

  pluginlib::ClassLoader<LocalRouteRepairPlugin> loader_;
  std::shared_ptr<LocalRouteRepairPlugin> plugin_;

  RepairParameters repair_parameters_;
  std::string plugin_type_;
  std::string global_frame_;
  std::string global_path_topic_;
  std::string odometry_topic_;
  std::string obstacle_cloud_topic_;
  std::string active_path_topic_;
  std::string detour_path_topic_;
  std::string status_topic_;
  std::string path_valid_topic_;
  std::string marker_topic_;
  std::string tracking_waypoint_topic_;
  std::string cloud_mode_;
  bool tracking_enabled_{false};
  double tracking_lookahead_{2.0};
  double sensor_offset_x_{0.0};
  double sensor_offset_y_{0.0};
  double planning_frequency_{10.0};
  double maximum_cloud_age_{1.20};
  double maximum_odometry_age_{0.50};
  double maximum_same_layer_z_span_{0.35};
  double obstacle_height_threshold_{0.15};
  double obstacle_min_relative_z_{-0.20};
  double obstacle_max_relative_z_{0.80};
  double self_filter_radius_{0.38};

  std::mutex data_mutex_;
  nav_msgs::msg::Path::SharedPtr global_path_;
  nav_msgs::msg::Odometry::SharedPtr odometry_;
  sensor_msgs::msg::PointCloud2::SharedPtr obstacle_cloud_;
  rclcpp::Time odometry_received_at_{0, 0, RCL_ROS_TIME};
  rclcpp::Time obstacle_cloud_received_at_{0, 0, RCL_ROS_TIME};
  std::uint64_t route_version_{0};
  double progress_{0.0};

  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr global_path_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odometry_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr obstacle_cloud_sub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr active_path_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr detour_path_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr path_valid_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr tracking_waypoint_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace local_route_repair

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<local_route_repair::LocalRouteRepairNode>());
  } catch (const std::exception & exception) {
    RCLCPP_FATAL(rclcpp::get_logger("local_route_repair"), "%s", exception.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}

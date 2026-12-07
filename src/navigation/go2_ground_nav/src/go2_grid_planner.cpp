#include "go2_ground_nav/ground_grid.hpp"
#include "go2_ground_nav/route_segment_diagnostics.hpp"
#include "go2_ground_nav/bidirectional_tracking.hpp"
#include "go2_ground_nav/raw_near_field.hpp"
#include "go2_ground_nav/route_tracking.hpp"
#include "go2_ground_nav/control_continuity.hpp"
#include "go2_ground_nav/dynamic_obstacles.hpp"
#include "go2_ground_nav/timed_pose_buffer.hpp"
#include "go2_ground_nav/turn_progress.hpp"
#include "go2_ground_nav/ordered_route_executor.hpp"
#include "go2_ground_nav/route_switch_policy.hpp"
#include "go2_ground_nav/route_task_progress.hpp"

#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/string.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <deque>
#include <limits>
#include <memory>
#include <stdexcept>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

using namespace std::chrono_literals;

namespace {
std::string normalizeFrame(std::string frame) {
  if (!frame.empty() && frame.front() == '/') frame.erase(0, 1);
  return frame;
}

double yawOf(const geometry_msgs::msg::Quaternion& q) {
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                    1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}
}  // namespace

class Go2GridPlanner : public rclcpp::Node {
 public:
  Go2GridPlanner() : Node("go2_grid_planner") {
    const std::string platform = declare_parameter<std::string>("robot.platform", "go2");
    if (platform != "go2" && platform != "wheeled")
      throw std::invalid_argument("unsupported robot.platform");
    wheel_brake_yaw_reversal_ = platform == "wheeled";
    local_priority_ = declare_parameter<bool>("local_priority.enabled", false);
    unified_route_ = declare_parameter<bool>("unified_route.enabled", false);
    executable_min_speed_ = declare_parameter<double>("unified_route.minimum_speed", .15);
    executable_min_yaw_ = declare_parameter<double>("unified_route.minimum_yaw_rate", .15);
    // Shared odometry/raw/obstacle-sync freshness limit. 0.5 s keeps the
    // original contract; a loaded computer may need a little more margin.
    input_max_age_ = declare_parameter<double>("unified_route.input_max_age", .5);
    // Keep the current FAR route through a brief empty FAR message for the
    // same task. Every tick still rechecks it against local obstacles and the
    // global_route.max_age timeout still stops a route that is not renewed.
    hold_route_on_empty_ = declare_parameter<bool>("unified_route.hold_on_empty_route", false);
    // Clearance used to keep executing FAR's route and its commanded sweep.
    // <=0 keeps grid.inflation_radius. Set it to FAR's retained-route clearance
    // (native_path_clearance - native_path_retain_margin) so a route FAR still
    // holds is not simultaneously refused here, which deadlocks the robot.
    route_clearance_ = declare_parameter<double>("unified_route.route_clearance", 0.0);
    // Live terrain heights flicker a few cm around grid.obstacle_height on flat
    // floor (observed 0.11-0.14 m on surveyed 0.00-0.08 m floor). On cells the
    // static PCD layer shows as floor, a live point must reach this height to
    // count as an obstacle. <=grid.obstacle_height disables the rule. Raw
    // confirmed obstacles are overlaid separately and are not affected.
    live_floor_min_height_ = declare_parameter<double>("grid.live_mapped_floor_min_obstacle_height", 0.0);
    // Escape: when the robot is already closer than route_clearance to an
    // obstacle, accept motion/route segments that never get closer than now
    // (minus nothing). Without it every segment from the robot fails and the
    // robot locks itself next to a wall it drove up to.
    escape_enabled_ = declare_parameter<bool>("unified_route.escape_enabled", false);
    // Stop on "turned but heading/task did not progress" watchdogs.
    turn_watchdogs_ = declare_parameter<bool>("unified_route.turn_watchdogs", true);
    // Measured actual/commanded yaw-rate ratio of an uncalibrated base. The
    // controller plans and collision-checks the ACTUAL rate; only the published
    // command is divided by this ratio. 1.0 = calibrated (no change).
    // Route commitment: while the route being executed still passes this
    // controller's own per-tick check, ignore a FAR switch to a different
    // detour for up to this many seconds (0 disables). FAR alternated sides of
    // one obstacle every 3-10 s and each turn was aborted half way (17:20 run).
    route_commit_seconds_ = declare_parameter<double>("unified_route.commit_seconds", 0.0);
    route_commit_switch_distance_ = declare_parameter<double>("unified_route.commit_switch_distance", 0.6);
    route_switch_stable_seconds_ = declare_parameter<double>("unified_route.switch_stable_seconds", 1.2);
    if (!std::isfinite(route_commit_seconds_) || route_commit_seconds_ < 0. || route_commit_seconds_ > 20. ||
        !std::isfinite(route_commit_switch_distance_) || route_commit_switch_distance_ < .2 ||
        !std::isfinite(route_switch_stable_seconds_) || route_switch_stable_seconds_<.3 ||
        route_switch_stable_seconds_>3.)
      throw std::invalid_argument("invalid unified_route.commit_seconds/commit_switch_distance");
    yaw_ratio_left_ = declare_parameter<double>("control.measured_yaw_ratio_left", 1.0);
    yaw_ratio_right_ = declare_parameter<double>("control.measured_yaw_ratio_right", 1.0);
    if (!std::isfinite(yaw_ratio_left_) || !std::isfinite(yaw_ratio_right_) ||
        yaw_ratio_left_ < 1.0 || yaw_ratio_left_ > 5.0 ||
        yaw_ratio_right_ < 1.0 || yaw_ratio_right_ > 5.0)
      throw std::invalid_argument("measured yaw ratios must be within [1, 5]");
    if (!std::isfinite(input_max_age_) || input_max_age_ < .3 || input_max_age_ > 1.)
      throw std::invalid_argument("unified_route.input_max_age must be within [0.3,1.0] s");
    lidar_translation_ = declare_parameter<std::vector<double>>(
        "local_priority.lidar_translation", {0., 0., 0.});
    lidar_rotation_ = declare_parameter<std::vector<double>>(
        "local_priority.lidar_rotation", {1., 0., 0., 0., 1., 0., 0., 0., 1.});
    if (lidar_translation_.size() != 3 || lidar_rotation_.size() != 9 ||
        !std::all_of(lidar_translation_.begin(), lidar_translation_.end(),
                     [](double v) { return std::isfinite(v); }) ||
        !std::all_of(lidar_rotation_.begin(), lidar_rotation_.end(),
                     [](double v) { return std::isfinite(v); }))
      throw std::invalid_argument("invalid local obstacle lidar extrinsic");
    competition_enabled_ = declare_parameter<bool>("competition.enabled", false);
    recovery_enabled_ = declare_parameter<bool>("competition.recovery_enabled", false);
    recovery_max_distance_ = declare_parameter<double>("competition.recovery_max_distance", .40);
    recovery_speed_ = declare_parameter<double>("competition.recovery_speed", .06);
    recovery_timeout_ = declare_parameter<double>("competition.recovery_timeout", 8.0);
    resolution_ = declare_parameter<double>("grid.resolution", 0.15);
    half_width_ = declare_parameter<double>("grid.half_width", 8.0);
    inflation_radius_ = declare_parameter<double>("grid.inflation_radius", 0.42);
    precise_inflation_ = declare_parameter<bool>("grid.precise_inflation", false);
    free_height_ = declare_parameter<double>("grid.free_height", 0.10);
    obstacle_height_ = declare_parameter<double>("grid.obstacle_height", 0.30);
    min_ground_hits_ = declare_parameter<int>("grid.minimum_ground_hits", 2);
    min_obstacle_hits_ = declare_parameter<int>("grid.minimum_obstacle_hits", 2);
    max_step_ = declare_parameter<double>("grid.max_step_height", 0.10);
    max_slope_ = declare_parameter<double>("grid.max_slope", 0.30);
    slope_filter_radius_ = declare_parameter<int>("grid.slope_filter_radius", 0);
    slope_filter_tolerance_ = declare_parameter<double>("grid.slope_filter_tolerance", 0.05);
    sensor_offset_x_ = declare_parameter<double>("robot.sensor_offset_x", 0.22);
    sensor_offset_y_ = declare_parameter<double>("robot.sensor_offset_y", 0.0);
    max_speed_ = declare_parameter<double>("control.max_speed", 0.20);
    max_yaw_rate_ = declare_parameter<double>("control.max_yaw_rate", 0.35);
    const double linear_acceleration = declare_parameter<double>(
        "control.max_linear_acceleration", 0.6);
    const double yaw_acceleration = declare_parameter<double>(
        "control.max_yaw_acceleration", 1.5);
    if (!std::isfinite(linear_acceleration) || linear_acceleration <= 0. ||
        linear_acceleration > (platform == "wheeled" ? 3.0 : 0.6) ||
        !std::isfinite(yaw_acceleration) || yaw_acceleration <= 0. ||
        yaw_acceleration > (platform == "wheeled" ? 6.0 : 1.5))
      throw std::invalid_argument("unsafe control acceleration parameters");
    continuity_ = go2_ground_nav::ControlContinuity(linear_acceleration, yaw_acceleration);
    if (unified_route_ && (!std::isfinite(executable_min_speed_) || executable_min_speed_<0. ||
        executable_min_speed_>max_speed_ || !std::isfinite(executable_min_yaw_) ||
        executable_min_yaw_<0. || executable_min_yaw_>max_yaw_rate_))
      throw std::invalid_argument("executable motion minimum exceeds configured maximum");
    allow_reverse_ = declare_parameter<bool>("control.allow_reverse", false);
    reverse_max_speed_ = declare_parameter<double>("control.reverse_max_speed", 0.10);
    reverse_distance_limit_ = declare_parameter<double>("control.reverse_distance_limit", 0.0);
    lookahead_ = declare_parameter<double>("control.lookahead", 0.60);
    goal_tolerance_ = declare_parameter<double>("control.goal_tolerance", 0.40);
    frontier_buffer_ = declare_parameter<double>("control.frontier_buffer", 0.45);
    raw_min_rel_z_ = declare_parameter<double>("raw.min_rel_z", -0.42);
    raw_max_rel_z_ = declare_parameter<double>("raw.max_rel_z", 0.25);
    raw_min_range_ = declare_parameter<double>("raw.min_range", 0.25);
    raw_support_radius_ = declare_parameter<double>("raw.support_radius", 0.12);
    raw_reliable_qos_ = declare_parameter<bool>("raw.reliable_qos", false);
    raw_max_source_age_ = declare_parameter<double>("raw.max_source_age", 0.0);
    sensor_queue_depth_ = declare_parameter<int>("input.sensor_queue_depth", 5);
    callback_log_interval_ = declare_parameter<double>("diagnostics.callback_log_interval_sec", 0.0);
    if (sensor_queue_depth_ < 1 || sensor_queue_depth_ > 2000 ||
        !std::isfinite(callback_log_interval_) || callback_log_interval_ < 0.0)
      throw std::invalid_argument("invalid sensor queue or callback diagnostic interval");
    raw_guard_radius_ = declare_parameter<double>("raw.guard_radius", 2.5);
    raw_bounds_.forward_max_x = declare_parameter<double>("raw.forward_max_x", 0.85);
    raw_bounds_.forward_half_width = declare_parameter<double>("raw.forward_half_width", 0.38);
    raw_bounds_.turning_half_width = declare_parameter<double>("raw.turning_half_width", 0.32);
    turning_use_planning_radius_ = declare_parameter<bool>("raw.turning_use_planning_radius", false);
    raw_obstacle_hold_seconds_ = declare_parameter<double>("raw.obstacle_hold_seconds", 0.80);
    global_path_topic_ = declare_parameter<std::string>("global_route.path_topic", "");
    static_terrain_topic_ = declare_parameter<std::string>("global_route.static_terrain_topic", "");
    global_path_max_age_ = declare_parameter<double>("global_route.max_age", 1.20);
    global_lookahead_ = declare_parameter<double>("global_route.lookahead", 2.0);
    global_start_max_distance_ =
        declare_parameter<double>("global_route.max_start_distance", 1.5);
    global_mode_ = !global_path_topic_.empty();
    if (!std::isfinite(live_floor_min_height_) || live_floor_min_height_ > .5)
      throw std::invalid_argument("grid.live_mapped_floor_min_obstacle_height must be <= 0.5 m");
    if (route_clearance_ <= 0.) route_clearance_ = inflation_radius_;
    active_route_clearance_ = active_raw_clearance_ = route_clearance_;
    if (!std::isfinite(route_clearance_) || route_clearance_ < .20 ||
        route_clearance_ > inflation_radius_ + 1e-9)
      throw std::invalid_argument("unified_route.route_clearance must be within [0.20, grid.inflation_radius]");
    if (unified_route_ && (!local_priority_ || !global_mode_ || !precise_inflation_))
      throw std::invalid_argument("unified route requires global route, local obstacle fusion and precise geometry");
    ordered_route_.configure(lookahead_, std::max(global_lookahead_,lookahead_),
                             global_start_max_distance_);
    if (local_priority_ && !precise_inflation_)
      throw std::invalid_argument("local priority requires precise collision geometry");
    go2_ground_nav::DynamicObstacleOptions dynamic_options;
    dynamic_options.support_radius = raw_support_radius_;
    dynamic_options.hold_seconds = raw_obstacle_hold_seconds_;
    dynamic_options.window_half_width = half_width_;
    dynamic_obstacles_ = std::make_unique<go2_ground_nav::DynamicObstacleLayer>(dynamic_options);
    if (!std::isfinite(raw_max_source_age_) || raw_max_source_age_ < 0.0 ||
        raw_max_source_age_ > 0.5 ||
        resolution_ < 0.05 || half_width_ < 2.0 || half_width_ > 25.0 ||
        !std::isfinite(max_speed_) || max_speed_ <= 0.0 ||
        max_speed_ > (platform == "wheeled" ? 3.0 : 0.80) ||
        !std::isfinite(max_yaw_rate_) || max_yaw_rate_ <= 0.0 || max_yaw_rate_ > 1.00 ||
        !std::isfinite(reverse_max_speed_) || reverse_max_speed_ <= 0.0 || reverse_max_speed_ > 0.25 ||
        !std::isfinite(reverse_distance_limit_) || reverse_distance_limit_ < 0.0 ||
        reverse_distance_limit_ > 10.0 ||
        !std::isfinite(inflation_radius_) ||
        inflation_radius_ < (platform == "wheeled" ? 0.25 : competition_enabled_ ? 0.25 : 0.35) ||
        !std::isfinite(goal_tolerance_) || goal_tolerance_ < 0.15 || goal_tolerance_ > 1.0 ||
        !std::isfinite(lookahead_) || lookahead_ < 0.15 || lookahead_ > half_width_ - 1. ||
        max_slope_ <= 0.0 || min_ground_hits_ < 1 || min_obstacle_hits_ < 1 ||
        slope_filter_radius_ < 0 || slope_filter_radius_ > 2 ||
        !std::isfinite(slope_filter_tolerance_) || slope_filter_tolerance_ < 0.0 ||
        slope_filter_tolerance_ > 0.05 ||
        raw_obstacle_hold_seconds_ < 0.2 || raw_obstacle_hold_seconds_ > 2.0 ||
        !std::isfinite(raw_bounds_.forward_half_width) ||
        !std::isfinite(raw_bounds_.forward_max_x) ||
        raw_bounds_.forward_max_x < (platform == "wheeled" ?
            std::max(0.60, inflation_radius_ + 1.2 * max_speed_ + .03) :
            competition_enabled_ && allow_reverse_ ?
            std::max(0.40, inflation_radius_ + 1.2 * max_speed_ + .03) : 0.60) ||
        // The existing 1.2 s forward check needs 1.24 m at 0.8 m/s / 0.25 m radius.
        raw_bounds_.forward_max_x > (platform == "wheeled" ? half_width_ - 1.0 : 1.25) ||
        !std::isfinite(raw_guard_radius_) || raw_guard_radius_ <= 0. ||
        (platform == "wheeled" && (raw_guard_radius_ < raw_bounds_.forward_max_x ||
            raw_guard_radius_ > half_width_ ||
            global_lookahead_ < inflation_radius_ + 1.2 * max_speed_ + .03)) ||
        !std::isfinite(raw_bounds_.turning_half_width) ||
        raw_bounds_.forward_half_width < (platform == "wheeled" ? 0.25 : competition_enabled_ ? 0.20 : 0.30) ||
        raw_bounds_.forward_half_width > 0.60 ||
        raw_bounds_.turning_half_width < (platform == "wheeled" ? 0.25 : 0.28) ||
        raw_bounds_.turning_half_width > 0.60 ||
        !std::isfinite(raw_obstacle_hold_seconds_) ||
        (recovery_enabled_ && (!competition_enabled_ ||
            !std::isfinite(recovery_max_distance_) || recovery_max_distance_ < .10 ||
            recovery_max_distance_ > .50 || !std::isfinite(recovery_speed_) ||
            recovery_speed_ < .02 || recovery_speed_ > .10 || recovery_speed_ > max_speed_ ||
            !std::isfinite(recovery_timeout_) || recovery_timeout_ < 1.0 || recovery_timeout_ > 10.0)) ||
        (global_mode_ != !static_terrain_topic_.empty()) ||
        global_path_max_age_ < 0.5 || global_path_max_age_ > 3.0 ||
        global_lookahead_ < 0.5 || global_lookahead_ > half_width_ - 1.0 ||
        global_start_max_distance_ < 0.2 || global_start_max_distance_ > 2.0) {
      throw std::invalid_argument("unsafe grid or speed parameters");
    }
    if (competition_enabled_) {
      RCLCPP_WARN(get_logger(),
          "CONTACT-TOLERANT COMPETITION POLICY: %.2f m centre clearance is NOT a full-body "
          "footprint. Physical contact may occur. Controlled closed-course use only; "
          "emergency stop, source freshness and speed limits remain enabled.", inflation_radius_);
    }

    auto sensor_qos = rclcpp::SensorDataQoS();
    sensor_qos.keep_last(sensor_queue_depth_);
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        // Keep the original five-sample odometry history: per-return deskew
        // needs intervening poses even when an old cloud can be superseded.
        "/state_estimation", rclcpp::SensorDataQoS(),
        std::bind(&Go2GridPlanner::onOdom, this, std::placeholders::_1));
    terrain_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        "/terrain_map", sensor_qos,
        std::bind(&Go2GridPlanner::onTerrain, this, std::placeholders::_1));
    subscribeRaw();
    ready_sub_ = create_subscription<std_msgs::msg::Bool>(
        "/localization_ready", 10,
        std::bind(&Go2GridPlanner::onReady, this, std::placeholders::_1));
    reset_sub_ = create_subscription<std_msgs::msg::Empty>(
        "/go2_ground_nav/reset_navigation", 10,
        [this](std_msgs::msg::Empty::SharedPtr) { resetNavigation(); });
    initial_pose_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
        "/initialpose", 10,
        [this](geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg) {
          if (normalizeFrame(msg->header.frame_id) == "map") resetNavigation();
        });
    if (global_mode_) {
      // A prebuilt-map goal must pass through surface snapping and global A*.
      // Never accept the old direct /goal_point shortcut in this mode.
      global_path_sub_ = create_subscription<nav_msgs::msg::Path>(
          global_path_topic_, rclcpp::QoS(5).reliable().durability_volatile(),
          std::bind(&Go2GridPlanner::onGlobalPath, this, std::placeholders::_1));
      subscribeStaticTerrain();
    } else {
      goal_sub_ = create_subscription<geometry_msgs::msg::PointStamped>(
          "/goal_point", 10,
          std::bind(&Go2GridPlanner::onGoal, this, std::placeholders::_1));
    }
    grid_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>("/go2_ground_nav/grid", 2);
    path_pub_ = create_publisher<nav_msgs::msg::Path>("/go2_ground_nav/path", 2);
    cmd_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>("/go2_ground_nav/cmd_vel_raw", 5);
    if (local_priority_) {
      gated_cmd_sub_ = create_subscription<geometry_msgs::msg::TwistStamped>(
          "/go2_ground_nav/cmd_vel_gated", 10,
          std::bind(&Go2GridPlanner::onGatedCommand, this, std::placeholders::_1));
    }
    status_pub_ = create_publisher<std_msgs::msg::String>("/go2_ground_nav/status", 5);
    source_status_pub_ = create_publisher<std_msgs::msg::String>(
        "/go2_ground_nav/terrain_source_status", 5);
    control_status_pub_ = create_publisher<std_msgs::msg::String>(
        "/go2_ground_nav/control_status", 5);
    if (unified_route_) {
      shared_obstacles_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
          "/go2_ground_nav/shared_obstacles", rclcpp::QoS(1).reliable().durability_volatile());
      shared_timer_ = create_wall_timer(100ms, std::bind(&Go2GridPlanner::publishSharedObstacles, this));
    }
    plan_timer_ = create_wall_timer(200ms, std::bind(&Go2GridPlanner::planTick, this));
    control_timer_ = create_wall_timer(100ms, std::bind(&Go2GridPlanner::controlTick, this));
  }

 private:
  using SteadyTime = std::chrono::steady_clock::time_point;
  static double age(SteadyTime then) {
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - then).count();
  }

  struct CallbackTiming {
    double total_ms{0.}, maximum_ms{0.};
    std::size_t count{0};
    double average() const { return count ? total_ms / count : 0.; }
  };

  class ScopedCallbackTiming {
   public:
    explicit ScopedCallbackTiming(CallbackTiming& timing)
        : timing_(timing), start_(std::chrono::steady_clock::now()) {}
    ~ScopedCallbackTiming() {
      const double milliseconds = age(start_) * 1000.;
      timing_.total_ms += milliseconds;
      timing_.maximum_ms = std::max(timing_.maximum_ms, milliseconds);
      ++timing_.count;
    }
   private:
    CallbackTiming& timing_;
    SteadyTime start_;
  };

  void logCallbackTimings() {
    if (callback_log_interval_ <= 0. || age(callback_log_time_) < callback_log_interval_) return;
    const double raw_source_age = raw_last_source_stamp_ > 0 ?
        (now().nanoseconds() - raw_last_source_stamp_) * 1e-9 : -1.;
    RCLCPP_INFO(get_logger(),
        "Planner callbacks: terrain_ms_avg=%.2f terrain_ms_max=%.2f terrain_n=%zu "
        "raw_ms_avg=%.2f raw_ms_max=%.2f raw_n=%zu "
        "fusion_ms_avg=%.2f fusion_ms_max=%.2f fusion_n=%zu "
        "plan_ms_avg=%.2f plan_ms_max=%.2f plan_n=%zu "
        "control_ms_avg=%.2f control_ms_max=%.2f control_n=%zu "
        "sensor_queue_depth=%d odom_queue_depth=5 raw_source_age=%.3f raw_received=%zu raw_accepted=%zu "
        "raw_rejected_stamp=%zu pending_raw=%zu dynamic_points=%zu static_points=%zu "
        "static_received=%zu static_age=%.3f static_source_age=%.3f static_reconnects=%zu "
        "live_floor_noise_skipped=%zu",
        terrain_callback_timing_.average(), terrain_callback_timing_.maximum_ms, terrain_callback_timing_.count,
        raw_callback_timing_.average(), raw_callback_timing_.maximum_ms, raw_callback_timing_.count,
        fusion_callback_timing_.average(), fusion_callback_timing_.maximum_ms, fusion_callback_timing_.count,
        plan_callback_timing_.average(), plan_callback_timing_.maximum_ms, plan_callback_timing_.count,
        control_callback_timing_.average(), control_callback_timing_.maximum_ms, control_callback_timing_.count,
        sensor_queue_depth_, raw_source_age, raw_received_count_, raw_accepted_count_,
        raw_rejected_stamp_count_, pending_raw_.size(), dynamic_obstacles_->size(),
        static_terrain_ ? static_cast<std::size_t>(static_terrain_->width) * static_terrain_->height : 0U,
        static_received_count_, age(static_terrain_time_),
        static_terrain_ ? now().seconds()-
            (static_terrain_->header.stamp.sec+static_terrain_->header.stamp.nanosec*1e-9) : -1.,
        static_reconnect_count_, live_floor_noise_skipped_);
    terrain_callback_timing_ = {};
    raw_callback_timing_ = {};
    fusion_callback_timing_ = {};
    plan_callback_timing_ = {};
    control_callback_timing_ = {};
    callback_log_time_ = std::chrono::steady_clock::now();
  }

  bool turnProgressOdomFresh() const {
    if (turn_progress_odom_stamp_ <= 0) return false;
    const double source_age = (now().nanoseconds() - turn_progress_odom_stamp_) * 1e-9;
    return have_odom_ && age(odom_time_) <= input_max_age_ && source_age >= -.05 &&
        source_age <= input_max_age_;
  }

  void onGatedCommand(const geometry_msgs::msg::TwistStamped::SharedPtr msg) {
    const auto& t = msg->twist;
    const bool valid_stamp = msg->header.stamp.sec > 0 && msg->header.stamp.nanosec < 1000000000u;
    const double stamp = msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9;
    const double source_age = now().seconds() - stamp;
    const bool finite = normalizeFrame(msg->header.frame_id) == "vehicle" && valid_stamp &&
        std::isfinite(t.linear.x) && std::isfinite(t.linear.y) && std::isfinite(t.linear.z) &&
        std::isfinite(t.angular.x) && std::isfinite(t.angular.y) && std::isfinite(t.angular.z) &&
        std::abs(t.linear.x) <= max_speed_ + 1e-6 && std::abs(t.linear.y) <= 1e-4 &&
        std::abs(t.linear.z) <= 1e-4 && std::abs(t.angular.x) <= 1e-4 &&
        std::abs(t.angular.y) <= 1e-4 && std::abs(t.angular.z) <= max_yaw_rate_ + 1e-6 &&
        inputsFresh() && turnProgressOdomFresh();
    if (unified_route_) route_task_progress_.observeApplied(steadySeconds(),stamp,source_age,
        t.angular.z,robot_x_,robot_y_,ordered_route_.taskProgress(),finite);
    const bool valid=finite && std::abs(t.linear.x)<=1e-4;
    clearing_turn_progress_.observeApplied(steadySeconds(), stamp, source_age,
                                          t.angular.z, yaw_, valid);
  }

  void subscribeRaw() {
    // Real MID-360 frames are fragmented DDS samples. A reliable reader can
    // recover missing fragments after the initial static-map traffic burst.
    // Keep the existing shallow history and receipt-based freshness checks.
    auto qos = rclcpp::SensorDataQoS();
    qos.keep_last(sensor_queue_depth_);
    if (raw_reliable_qos_) qos.reliable();
    raw_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        "/utlidar/transformed_cloud", qos,
        std::bind(&Go2GridPlanner::onRaw, this, std::placeholders::_1));
    raw_subscription_time_ = std::chrono::steady_clock::now();
  }

  void reconnectStaleRaw() {
    // A stalled DDS reader must not permanently immobilize navigation while
    // other readers receive the same live sensor. Never renew scan freshness
    // here: only onRaw may do that after parsing a new valid body-frame scan.
    if ((have_raw_ && age(raw_time_) < 2.0) || age(raw_subscription_time_) < 2.0) return;
    RCLCPP_WARN(get_logger(),
        "Raw scan stale; rebuilding subscription (received=%zu accepted=%zu)",
        raw_received_count_, raw_accepted_count_);
    have_raw_ = false;
    raw_sub_.reset();
    subscribeRaw();
  }

  void subscribeStaticTerrain() {
    // Preserve the adapter's retained-layer QoS when recovering a stalled
    // reader. Recreating the reader does not refresh or authorize its cache.
    static_terrain_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        static_terrain_topic_, rclcpp::QoS(1).reliable().transient_local(),
        std::bind(&Go2GridPlanner::onStaticTerrain, this, std::placeholders::_1));
    static_subscription_time_=std::chrono::steady_clock::now();
  }

  void reconnectStaleStaticTerrain() {
    if (!global_mode_ || age(static_terrain_time_)<2. ||
        age(static_subscription_time_)<2.) return;
    RCLCPP_WARN(get_logger(),"Static terrain reader stale; rebuilding subscription (received=%zu)",
        static_received_count_);
    ++static_reconnect_count_;
    static_terrain_sub_.reset();
    subscribeStaticTerrain();
  }

  void onOdom(const nav_msgs::msg::Odometry::SharedPtr msg) {
    const std::string frame = normalizeFrame(msg->header.frame_id);
    if (frame != "map" && frame != "camera_init") return;
    const auto& p = msg->pose.pose.position;
    const auto& q = msg->pose.pose.orientation;
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
        !std::isfinite(q.w) || !std::isfinite(q.x) || !std::isfinite(q.y) ||
        !std::isfinite(q.z)) { if (local_priority_) dynamic_ready_=false; return; }
    if (local_priority_) {
      const double stamp = msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9;
      go2_ground_nav::DynamicObstaclePose pose;
      pose.x=p.x; pose.y=p.y; pose.z=p.z;
      pose.qx=q.x; pose.qy=q.y; pose.qz=q.z; pose.qw=q.w;
      if (!pose_history_.add(stamp, pose)) {
        dynamic_ready_=false;
        clearing_turn_progress_.pause();
        route_task_progress_.pause(true);
        return;
      }
      const int64_t stamp_ns = static_cast<int64_t>(msg->header.stamp.sec) * 1000000000LL +
          msg->header.stamp.nanosec;
      if (turn_progress_odom_stamp_ > 0 &&
          (stamp_ns - turn_progress_odom_stamp_ > 250000000LL || age(odom_time_) > input_max_age_)) {
        clearing_turn_progress_.pause();
        route_task_progress_.pause(true);
      }
      turn_progress_odom_stamp_ = msg->header.stamp.sec > 0 &&
          msg->header.stamp.nanosec < 1000000000u ? stamp_ns : 0;
    }
    yaw_ = yawOf(q);
    const double c = std::cos(yaw_), s = std::sin(yaw_);
    robot_x_ = p.x - (c * sensor_offset_x_ - s * sensor_offset_y_);
    robot_y_ = p.y - (s * sensor_offset_x_ + c * sensor_offset_y_);
    robot_z_ = p.z;
    have_odom_ = true;
    odom_time_ = std::chrono::steady_clock::now();
    if (local_priority_) {
      fusePendingRaw();
    }
  }

  void onReady(const std_msgs::msg::Bool::SharedPtr msg) {
    ready_ = msg->data;
    ready_time_ = std::chrono::steady_clock::now();
  }

  void onGoal(const geometry_msgs::msg::PointStamped::SharedPtr msg) {
    const std::string frame = normalizeFrame(msg->header.frame_id);
    if ((frame != "map" && frame != "camera_init") ||
        !std::isfinite(msg->point.x) || !std::isfinite(msg->point.y)) {
      publishStatus("GOAL_REJECTED_FRAME_OR_NONFINITE");
      return;
    }
    if (std::hypot(msg->point.x - goal_x_, msg->point.y - goal_y_) > .01) {
      resetCompetitionRecovery();
      reverse_tracking_ = false;
      forward_turn_.reset();
      continuity_.reset();
      clearing_turn_progress_.reset();
    }
    goal_x_ = msg->point.x;
    goal_y_ = msg->point.y;
    have_goal_ = true;
    path_.clear();
    publishStatus("GOAL_ACCEPTED_WAITING_FOR_GROUND");
  }

  void clearGlobalRoute(const std::string& status) {
    route_switch_policy_.reset();
    global_route_points_.clear();
    have_goal_ = false;
    path_.clear();
    exact_path_ = false;
    continuity_.reset();
    tracking_turning_ = false;
    clearing_turn_progress_.request(steadySeconds(), 0., false);
    ordered_route_.clearRoute();
    unified_route_result_ = go2_ground_nav::OrderedRouteResult{};
    route_task_progress_.request(steadySeconds(),0.,false);
    local_choice_time_ = last_control_time_ = SteadyTime{};
    // have_goal_=false stops output, but preserve the bounded recovery state:
    // resuming the SAME route must still pass the full turning-clearance check
    // and must not obtain a new distance/time budget after an empty heartbeat.
    publishStatus(status);
  }

  void resetNavigation() {
    resetCompetitionRecovery();
    reverse_tracking_ = false;
    forward_turn_.reset();
    clearGlobalRoute("WAIT_NEW_NAVIGATION_TASK");
    // Explicit task/pose resets also invalidate old raw obstacle hold latches.
    // Require a fresh scan before accepting a new route at the new pose.
    have_raw_ = false;
    seen_raw_forward_ = seen_raw_turning_ = seen_raw_rear_ = false;
    raw_forward_blocked_ = raw_turning_blocked_ = raw_rear_blocked_ = false;
    raw_guard_points_.clear();
    continuity_.reset();
    pose_history_.clear();
    pending_raw_.clear();
    dynamic_obstacles_->clear();
    dynamic_ready_ = false;
    clearing_turn_progress_.reset();
    ordered_route_.reset(); route_task_progress_.reset(); unified_align_=false;
    route_alignment_.reset();
    route_steering_.reset();
    turn_progress_odom_stamp_ = 0;
    if (unified_route_) global_route_stamp_fence_.reset(now().nanoseconds());
    if (local_priority_ && terrain_grid_) grid_.reset(new go2_ground_nav::GroundGrid(*terrain_grid_));
  }

  void onGlobalPath(const nav_msgs::msg::Path::SharedPtr msg) {
    if (unified_route_) {
      const int64_t stamp=static_cast<int64_t>(msg->header.stamp.sec)*1000000000LL+msg->header.stamp.nanosec;
      const double source_age=(now().nanoseconds()-stamp)*1e-9;
      if (normalizeFrame(msg->header.frame_id)!="map" || msg->header.stamp.sec<=0 ||
          msg->header.stamp.nanosec>=1000000000U ||
          !global_route_stamp_fence_.accept(stamp,source_age,global_path_max_age_)) {
        clearGlobalRoute("STOP_UNIFIED_ROUTE_INVALID_TIMESTAMP"); return;
      }
    }
    if (unified_route_ && hold_route_on_empty_ && msg->poses.empty() && have_goal_ &&
        !global_route_points_.empty() && normalizeFrame(msg->header.frame_id) == "map") {
      // Do not renew global_path_time_: the route expires at global_route.max_age.
      // A brief empty heartbeat must not indefinitely restart confirmation
      // of the same checked candidate. Its own 0.6 s receipt-gap bound applies.
      publishStatus("HOLD_ROUTE_DURING_EMPTY_FAR_PATH");
      return;
    }
    if (normalizeFrame(msg->header.frame_id) != "map" || msg->poses.empty()) {
      clearGlobalRoute(msg->poses.empty() ? "WAIT_GLOBAL_ROUTE" : "STOP_GLOBAL_ROUTE_FRAME");
      return;
    }
    std::vector<std::pair<double, double>> next;
    next.reserve(msg->poses.size());
    for (const auto& pose : msg->poses) {
      const auto& p = pose.pose.position;
      if ((!pose.header.frame_id.empty() && normalizeFrame(pose.header.frame_id) != "map") ||
          !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
        clearGlobalRoute("STOP_GLOBAL_ROUTE_INVALID");
        return;
      }
      next.emplace_back(p.x, p.y);
    }
    const bool same_route = go2_ground_nav::sameRouteOrTrimmedPrefix(global_route_points_, next) ||
        (allow_reverse_ && go2_ground_nav::resampledRouteEquivalent(global_route_points_, next));
    const bool same_task = !global_route_points_.empty() &&
        std::hypot(next.back().first-goal_x_, next.back().second-goal_y_) <= .01;
    if (std::hypot(next.back().first - goal_x_, next.back().second - goal_y_) > .01) {
      resetCompetitionRecovery();
      reverse_tracking_ = false;
      forward_turn_.reset();
      clearing_turn_progress_.reset();
      if (unified_route_) {
        ordered_route_.reset(); route_task_progress_.reset(); unified_align_=false;
        route_switch_policy_.reset();
        route_alignment_.reset();
        route_steering_.reset();
      }
    }
    // A route heartbeat changes guidance, not the task. Keep the still-fresh
    // local path until the next synchronous replan; control rechecks its arc
    // against the latest local grid on every tick. Cancel/new goal still stop.
    if (local_priority_ ? !same_task : !same_route) {
      path_.clear();
      continuity_.reset();
      tracking_turning_ = false;
      // A temporarily withdrawn route can return for the same blocked goal.
      // Only the distinct-goal check above grants a new local turn budget.
      if (!local_priority_) clearing_turn_progress_.reset();
      local_choice_time_ = last_control_time_ = SteadyTime{};
    }
    if (unified_route_ && route_commit_seconds_>0. && same_task && have_goal_ &&
        !global_route_points_.empty()) {
      // Evaluate both choices with the current geometry. Selection never
      // grants movement: the control tick independently stops a blocked old
      // route while a candidate is being confirmed.
      updateActiveClearance();
      go2_ground_nav::OrderedRouteExecutor candidate;
      candidate.configure(lookahead_,std::max(global_lookahead_,lookahead_),global_start_max_distance_);
      if (!candidate.setRoute(next)) { clearGlobalRoute("STOP_UNIFIED_ROUTE_INVALID"); return; }
      const auto checked=inputsFresh() ? candidate.update(robot_x_,robot_y_,
          [this](double ax,double ay,double bx,double by){return segmentSafe(ax,ay,bx,by);}) :
          go2_ground_nav::OrderedRouteResult{};
      const auto current=inputsFresh() ? checkUnifiedRoute() : go2_ground_nav::OrderedRouteResult{};
      const auto decision=route_switch_policy_.consider(current,checked,next,robot_x_,robot_y_,
          steadySeconds(),age(route_commit_time_),route_commit_seconds_,
          route_switch_stable_seconds_,route_commit_switch_distance_);
      if (!go2_ground_nav::acceptRouteSwitch(decision)) {
        // Only a fresh, checked alternative renews the same task's heartbeat.
        // Unsafe candidates never renew the old route's expiry time.
        if (checked.ok()) global_path_time_=std::chrono::steady_clock::now();
        publishStatus(std::string("ROUTE_SWITCH_")+go2_ground_nav::routeSwitchDecisionName(decision));
        return;
      }
      if (decision!=go2_ground_nav::RouteSwitchDecision::HEARTBEAT) {
        route_commit_time_=std::chrono::steady_clock::now();
        publishStatus(std::string("ROUTE_SWITCH_ACCEPT_")+go2_ground_nav::routeSwitchDecisionName(decision));
      }
    } else if (unified_route_) {
      route_commit_time_=std::chrono::steady_clock::now();
      route_switch_policy_.reset();
    }
    global_route_points_ = std::move(next);
    if (unified_route_ && !ordered_route_.setRoute(global_route_points_)) {
      clearGlobalRoute("STOP_UNIFIED_ROUTE_INVALID"); return;
    }
    global_path_time_ = std::chrono::steady_clock::now();
    goal_x_ = global_route_points_.back().first;
    goal_y_ = global_route_points_.back().second;
    // A heartbeat for a completed route must not restart it. A new click is
    // preceded by an empty route from the adapter, so it still starts normally.
    if ((local_priority_ ? !same_task : !same_route) || have_goal_) have_goal_ = true;
  }

  void onStaticTerrain(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
    if (normalizeFrame(msg->header.frame_id) != "map") return;
    ++static_received_count_;
    static_terrain_ = msg;
    static_terrain_time_ = std::chrono::steady_clock::now();
  }

  bool addTerrainCloud(const sensor_msgs::msg::PointCloud2& msg,
                       go2_ground_nav::GroundGrid& grid,
                       const std::vector<std::uint8_t>* static_floor = nullptr) {
    try {
      sensor_msgs::PointCloud2ConstIterator<float> x(msg, "x");
      sensor_msgs::PointCloud2ConstIterator<float> y(msg, "y");
      sensor_msgs::PointCloud2ConstIterator<float> z(msg, "z");
      sensor_msgs::PointCloud2ConstIterator<float> height(msg, "intensity");
      for (; x != x.end(); ++x, ++y, ++z, ++height) {
        if (static_floor && *height >= obstacle_height_ && *height < live_floor_min_height_ &&
            grid.maskedFloor(*static_floor, *x, *y)) {
          ++live_floor_noise_skipped_;
          continue;
        }
        grid.addPoint(*x, *y, *z, *height, free_height_, obstacle_height_);
      }
    } catch (const std::exception& e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Bad terrain cloud: %s", e.what());
      return false;
    }
    return true;
  }

  void onTerrain(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
    ScopedCallbackTiming timing(terrain_callback_timing_);
    if (!have_odom_ || age(odom_time_) > input_max_age_ ||
        normalizeFrame(msg->header.frame_id) != "map")
      return;
    if (!staticTerrainFresh()) {
      // An empty PCD layer must never silently become live-cloud-only planning.
      grid_.reset();
      publishTerrainSourceStatus("STOP_STATIC_PCD_TERRAIN_MISSING_OR_EMPTY");
      return;
    }
    int size = static_cast<int>(std::ceil(2.0 * half_width_ / resolution_));
    // Put the actual robot at a cell centre, not near a quantization boundary.
    if (precise_inflation_ && size % 2 == 0) ++size;
    const double grid_half_span = precise_inflation_ ? size * resolution_ * 0.5 : half_width_;
    auto next = std::make_unique<go2_ground_nav::GroundGrid>(
        size, size, resolution_, robot_x_ - grid_half_span, robot_y_ - grid_half_span);
    if (global_mode_ && !addTerrainCloud(*static_terrain_, *next)) return;
    std::vector<std::uint8_t> static_floor;
    if (global_mode_ && live_floor_min_height_ > obstacle_height_) static_floor = next->floorOnlyMask();
    if (!addTerrainCloud(*msg, *next, static_floor.empty() ? nullptr : &static_floor)) return;
    next->finalize(min_ground_hits_, min_obstacle_hits_, inflation_radius_, precise_inflation_,
                   slope_filter_radius_, slope_filter_tolerance_);
    if (local_priority_) {
      terrain_grid_ = std::move(next);
      refreshDynamicGrid();
    } else grid_ = std::move(next);
    terrain_time_ = std::chrono::steady_clock::now();
    publishTerrainSourceStatus(
        "FUSED static_points=" + std::to_string(global_mode_ ?
            static_terrain_->width * static_terrain_->height : 0U) +
        " live_points=" + std::to_string(msg->width * msg->height));
    publishGrid();
  }

  void onRaw(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
    ScopedCallbackTiming timing(raw_callback_timing_);
    ++raw_received_count_;
    if (normalizeFrame(msg->header.frame_id) != "body") return;
    if (local_priority_) {
      bool schema_ok = msg->width > 0 && msg->height > 0 && !msg->data.empty() &&
          !msg->is_bigendian && msg->point_step >= 16 && msg->point_step % 4 == 0 &&
          static_cast<uint64_t>(msg->row_step) == static_cast<uint64_t>(msg->width)*msg->point_step &&
          static_cast<uint64_t>(msg->data.size()) == static_cast<uint64_t>(msg->height)*msg->row_step;
      for (const std::string name : {"x", "y", "z", "time"}) {
        int matches=0;
        for (const auto& field : msg->fields) if (field.name==name) {
          ++matches;
          schema_ok = schema_ok && field.datatype==sensor_msgs::msg::PointField::FLOAT32 &&
              field.count==1 && field.offset % 4 == 0 &&
              static_cast<uint64_t>(field.offset)+4 <= msg->point_step;
        }
        schema_ok = schema_ok && matches==1;
      }
      if (!schema_ok) { dynamic_ready_=false; raw_failure_time_=std::chrono::steady_clock::now(); return; }
    }
    const auto source_stamp = static_cast<int64_t>(msg->header.stamp.sec) * 1000000000LL +
        msg->header.stamp.nanosec;
    if (raw_max_source_age_ > 0.0) {
      const double source_age = (now().nanoseconds() - source_stamp) * 1e-9;
      if (msg->header.stamp.sec <= 0 || msg->header.stamp.nanosec >= 1000000000U ||
          source_age > raw_max_source_age_ || source_age < -0.05 ||
          source_stamp <= raw_last_source_stamp_) {
        ++raw_rejected_stamp_count_;
        // A delayed/replayed DDS packet cannot revoke a newer observation.
        // Unified control separately expires the last accepted source stamp;
        // rejecting this packet never refreshes either source or receipt time.
        if (local_priority_ && !unified_route_) {
          dynamic_ready_=false; raw_failure_time_=std::chrono::steady_clock::now();
        }
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
            "Raw scan rejected: stale/future/nonmonotonic source stamp (age=%.3f rejected=%zu)",
            source_age, raw_rejected_stamp_count_);
        return;
      }
    }
    std::vector<std::pair<float, float>> forward_candidates, turning_candidates, rear_candidates;
    PendingRaw pending;
    pending.stamp = source_stamp * 1e-9;
    pending.received = std::chrono::steady_clock::now();
    std::unique_ptr<sensor_msgs::PointCloud2ConstIterator<float>> point_time;
    try {
      if (local_priority_) {
        for (const auto& field : msg->fields) if (field.name == "time") {
          if (field.datatype != sensor_msgs::msg::PointField::FLOAT32 || field.count != 1) {
            pending.valid = false;
          } else point_time.reset(new sensor_msgs::PointCloud2ConstIterator<float>(*msg, "time"));
        }
      }
      sensor_msgs::PointCloud2ConstIterator<float> x(*msg, "x");
      sensor_msgs::PointCloud2ConstIterator<float> y(*msg, "y");
      sensor_msgs::PointCloud2ConstIterator<float> z(*msg, "z");
      for (; x != x.end(); ++x, ++y, ++z) {
        const double offset = point_time ? static_cast<double>(**point_time) * .001 : 0.;
        if (point_time) ++(*point_time);
        if (!std::isfinite(*x) || !std::isfinite(*y) || !std::isfinite(*z) ||
            *z < raw_min_rel_z_ || *z > raw_max_rel_z_ ||
            std::hypot(*x, *y) < raw_min_range_) continue;
        const double cx = *x + sensor_offset_x_, cy = *y + sensor_offset_y_;
        if (raw_bounds_.containsForward(cx, cy)) forward_candidates.emplace_back(*x, *y);
        // The interactive simulator represents the body by the displayed
        // planning circle. Opt in there so rotation uses that same geometry;
        // real/legacy launches retain their rectangular near-body envelope.
        const bool inside_turn = turning_use_planning_radius_ ?
            std::hypot(cx, cy) < inflation_radius_ : raw_bounds_.containsTurning(cx, cy);
        if (inside_turn) turning_candidates.emplace_back(*x, *y);
        const bool recovery_rear = competition_enabled_ && recovery_enabled_ &&
            cx < -.05 && cx > -.60 && std::abs(cy) < raw_bounds_.forward_half_width;
        if (recovery_rear || (allow_reverse_ && raw_bounds_.containsRear(cx, cy)))
          rear_candidates.emplace_back(*x, *y);
        const bool brake_region = raw_bounds_.containsForward(cx, cy) || inside_turn ||
            recovery_rear || (allow_reverse_ && raw_bounds_.containsRear(cx, cy));
        // Keep observing known obstacles when a turn moves them to the side.
        // Wider samples only corroborate existing occupied geometry; they do
        // not introduce new obstacles using the unverified raw height band.
        if (local_priority_ && (brake_region || std::hypot(cx, cy) <= raw_guard_radius_)) {
          if (!std::isfinite(offset) || offset < 0. || offset > .2) pending.valid = false;
          if (pending.points.size() >= 65536) pending.valid = false;
          else pending.points.push_back({{*x, *y, *z}, offset, brake_region});
        }
      }
    } catch (const std::exception& e) {
      if (local_priority_) { dynamic_ready_ = false; raw_failure_time_=std::chrono::steady_clock::now(); }
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Bad raw cloud: %s", e.what());
      return;
    }
    auto update_latch = [this](const std::vector<std::pair<float, float>>& candidates,
                               SteadyTime& last, bool& seen) {
      const bool confirmed = go2_ground_nav::supportedRawObstacle(candidates, raw_support_radius_);
      if (confirmed) { last = std::chrono::steady_clock::now(); seen = true; }
      return confirmed || (seen && age(last) < raw_obstacle_hold_seconds_);
    };
    // A forward brake must not veto an in-place avoidance turn when the actual
    // close-body region is clear. Keep a separate hold latch for each region.
    raw_forward_blocked_ = update_latch(forward_candidates, last_raw_forward_time_, seen_raw_forward_);
    raw_turning_blocked_ = update_latch(turning_candidates, last_raw_turning_time_, seen_raw_turning_);
    raw_rear_blocked_ = update_latch(rear_candidates, last_raw_rear_time_, seen_raw_rear_);
    if (local_priority_) {
      if (unified_route_ && pending.valid) {
        std::vector<go2_ground_nav::DynamicObstaclePoint> sensor_points;
        sensor_points.reserve(pending.points.size());
        for (const auto& sample:pending.points) sensor_points.push_back(sample.point);
        pending.valid=go2_ground_nav::supportedDynamicObstacleIndices(
            sensor_points,raw_support_radius_,pending.supported);
        if (pending.valid) {
          raw_guard_points_.clear();
          for (const auto index:pending.supported) {
            const auto& sample=pending.points[index];
            // Turning can sweep outside the old forward rectangle before
            // LIO makes that point available in the canonical map.
            raw_guard_points_.emplace_back(
                sample.point.x+sensor_offset_x_,sample.point.y+sensor_offset_y_);
          }
        }
      }
      if (!pending.valid) { dynamic_ready_=false; raw_failure_time_=pending.received; }
      if (pending_raw_.size() >= 8) { pending_raw_.clear(); dynamic_ready_ = false; }
      pending_raw_.push_back(std::move(pending));
      fusePendingRaw();
    }
    raw_time_ = std::chrono::steady_clock::now();
    have_raw_ = true;
    raw_last_source_stamp_ = source_stamp;
    ++raw_accepted_count_;
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 10000,
        "Raw scan accepted (received=%zu accepted=%zu rejected_stamp=%zu qos=%s)",
        raw_received_count_, raw_accepted_count_, raw_rejected_stamp_count_,
        raw_reliable_qos_ ? "reliable" : "best_effort");
  }

  void publishGrid() {
    nav_msgs::msg::OccupancyGrid msg;
    msg.header.stamp = now();
    msg.header.frame_id = "map";
    msg.info.resolution = static_cast<float>(grid_->resolution());
    msg.info.width = grid_->width();
    msg.info.height = grid_->height();
    msg.info.origin.position.x = grid_->originX();
    msg.info.origin.position.y = grid_->originY();
    msg.info.origin.orientation.w = 1.0;
    msg.data.reserve(static_cast<std::size_t>(grid_->width() * grid_->height()));
    for (int y = 0; y < grid_->height(); ++y) {
      for (int x = 0; x < grid_->width(); ++x) {
        const auto state = grid_->state(x, y);
        msg.data.push_back(state == 2 ? 100 : (state == 1 ? 0 : -1));
      }
    }
    grid_pub_->publish(msg);
  }

  static double steadySeconds() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
  }

  void refreshDynamicGrid() {
    if (!local_priority_ || !terrain_grid_) return;
    grid_.reset(new go2_ground_nav::GroundGrid(*terrain_grid_));
    const auto points = dynamic_obstacles_->active(steadySeconds(), robot_x_, robot_y_);
    std::vector<std::pair<double, double>> xy;
    xy.reserve(points.size());
    for (const auto& p : points) xy.emplace_back(p.x, p.y);
    grid_->overlayConfirmedObstacles(xy, inflation_radius_);
  }

  bool inRawBrakeRegion(const go2_ground_nav::DynamicObstaclePoint& point) const {
    if (!go2_ground_nav::dynamic_obstacle_detail::finite(point) ||
        point.z < raw_min_rel_z_ || point.z > raw_max_rel_z_ ||
        std::hypot(point.x, point.y) < raw_min_range_) return false;
    const double cx = point.x + sensor_offset_x_, cy = point.y + sensor_offset_y_;
    const bool inside_turn = turning_use_planning_radius_ ?
        std::hypot(cx, cy) < inflation_radius_ : raw_bounds_.containsTurning(cx, cy);
    const bool recovery_rear = competition_enabled_ && recovery_enabled_ &&
        cx < -.05 && cx > -.60 && std::abs(cy) < raw_bounds_.forward_half_width;
    return raw_bounds_.containsForward(cx, cy) || inside_turn || recovery_rear ||
        (allow_reverse_ && raw_bounds_.containsRear(cx, cy));
  }

  void fusePendingRaw() {
    ScopedCallbackTiming timing(fusion_callback_timing_);
    if (!local_priority_) return;
    bool updated=false;
    while (!pending_raw_.empty()) {
      const auto& pending = pending_raw_.front();
      if (!pending.valid || !std::isfinite(pending.stamp) || pending.stamp <= 0. ||
          age(pending.received) > input_max_age_) {
        dynamic_ready_ = false;
        pending_raw_.pop_front();
        continue;
      }
      std::vector<go2_ground_nav::DynamicObstaclePoint> map_points;
      std::vector<go2_ground_nav::DynamicObstaclePoint> corroborating_points;
      map_points.reserve(pending.points.size());
      std::vector<std::size_t> legacy_supported;
      const auto* supported=&pending.supported;
      if (!unified_route_) {
        std::vector<go2_ground_nav::DynamicObstaclePoint> sensor_points;
        sensor_points.reserve(pending.points.size());
        for (const auto& sample : pending.points) sensor_points.push_back(sample.point);
        if (!go2_ground_nav::supportedDynamicObstacleIndices(sensor_points,raw_support_radius_,legacy_supported)) {
          dynamic_ready_ = false; pending_raw_.pop_front(); continue;
        }
        supported=&legacy_supported;
      }
      std::function<bool(const go2_ground_nav::DynamicObstaclePoint&)> currently_in_direct_region;
      if (!supported->empty()) {
        double end_offset = 0.;
        for (const auto index : *supported)
          end_offset = std::max(end_offset, pending.points[index].offset);
        go2_ground_nav::DynamicObstaclePose end_pose;
        go2_ground_nav::dynamic_obstacle_detail::Transform map_from_imu, imu_from_raw, raw_from_map;
        std::copy(lidar_rotation_.begin(), lidar_rotation_.end(), imu_from_raw.rotation.begin());
        imu_from_raw.translation = {lidar_translation_[0], lidar_translation_[1], lidar_translation_[2]};
        // Classify old geometry in the SAME scan's end frame. Never use the
        // newest pose to associate an older scan, and never suppress a true
        // side-only point merely because it is close to a fresh direct point.
        if (!pose_history_.lookup(pending.stamp + end_offset, end_pose) ||
            !go2_ground_nav::dynamic_obstacle_detail::makeTransform(end_pose, map_from_imu) ||
            !go2_ground_nav::dynamic_obstacle_detail::inverse(
                go2_ground_nav::dynamic_obstacle_detail::compose(map_from_imu, imu_from_raw),
                raw_from_map)) break;
        currently_in_direct_region = [this, raw_from_map](const go2_ground_nav::DynamicObstaclePoint& point) {
          return inRawBrakeRegion(go2_ground_nav::dynamic_obstacle_detail::apply(raw_from_map, point));
        };
      }
      bool aligned = true;
      for (const auto index : *supported) {
        const auto& sample = pending.points[index];
        go2_ground_nav::DynamicObstaclePose pose;
        if (!pose_history_.lookup(pending.stamp + sample.offset, pose)) { aligned = false; break; }
        const auto& p = sample.point;
        // Exactly the fixed lidar->IMU calibration used by Point-LIO. Then
        // use a pose at each return's source time, including roll and pitch.
        go2_ground_nav::DynamicObstaclePoint imu{
          lidar_rotation_[0]*p.x+lidar_rotation_[1]*p.y+lidar_rotation_[2]*p.z+lidar_translation_[0],
          lidar_rotation_[3]*p.x+lidar_rotation_[4]*p.y+lidar_rotation_[5]*p.z+lidar_translation_[1],
          lidar_rotation_[6]*p.x+lidar_rotation_[7]*p.y+lidar_rotation_[8]*p.z+lidar_translation_[2]};
        go2_ground_nav::DynamicObstaclePoint map;
        if (!go2_ground_nav::transformDynamicObstaclePoint(imu, pose, map)) { aligned = false; break; }
        if (sample.brake_region) map_points.push_back(map);
        else corroborating_points.push_back(map);
      }
      // Raw reception may precede the matching LIO odometry. Wait for that
      // pose instead of moving historical obstacles with the newest pose.
      if (!aligned) break;
      const auto fused_at = std::chrono::steady_clock::now();
      const auto result = dynamic_obstacles_->observeConfirmed(
          map_points, std::chrono::duration<double>(fused_at.time_since_epoch()).count(),
          robot_x_, robot_y_, corroborating_points, currently_in_direct_region);
      dynamic_ready_ = result.ok() && pending.received > raw_failure_time_;
      // LIO legitimately arrives after the raw frame. Measure the obstacle
      // hold from the same fusion instant used by the layer, while retaining
      // the processed sensor timestamp as an independent hard freshness limit.
      dynamic_time_ = unified_route_ ? fused_at : pending.received;
      dynamic_source_stamp_ = pending.stamp;
      pending_raw_.pop_front();
      updated=true;
    }
    if (updated) refreshDynamicGrid();
  }

  void publishStatus(const std::string& value) {
    std_msgs::msg::String msg;
    msg.data = value;
    status_pub_->publish(msg);
  }

  void publishTerrainSourceStatus(const std::string& value) {
    std_msgs::msg::String msg;
    msg.data = value;
    source_status_pub_->publish(msg);
  }

  void publishSharedObstacles() {
    // No goal, FAR path or terrain-grid prerequisite: this is a sensor-owned
    // snapshot, so global planning can consume it before producing a route.
    const double raw_source_age=(now().nanoseconds()-raw_last_source_stamp_)*1e-9;
    const bool healthy=ready_ && age(ready_time_)<=.75 && turnProgressOdomFresh() &&
        have_raw_ && age(raw_time_)<=input_max_age_ && raw_last_source_stamp_>0 &&
        raw_source_age>=-.05 && raw_source_age<=input_max_age_ && dynamic_ready_ &&
        dynamic_obstacles_->healthy() &&
        age(dynamic_time_)<=std::min(input_max_age_,raw_obstacle_hold_seconds_) &&
        dynamicObservationSourceFresh();
    const auto points=healthy ? dynamic_obstacles_->active(steadySeconds(),robot_x_,robot_y_) :
        std::vector<go2_ground_nav::DynamicObstaclePoint>{};
    sensor_msgs::msg::PointCloud2 cloud;
    const int64_t stamp=std::max(now().nanoseconds(),shared_last_stamp_+1);
    shared_last_stamp_=stamp;
    cloud.header.stamp=rclcpp::Time(stamp);
    cloud.header.frame_id="map";
    sensor_msgs::PointCloud2Modifier modifier(cloud);
    modifier.setPointCloud2Fields(4,"x",1,sensor_msgs::msg::PointField::FLOAT32,
        "y",1,sensor_msgs::msg::PointField::FLOAT32,
        "z",1,sensor_msgs::msg::PointField::FLOAT32,
        "intensity",1,sensor_msgs::msg::PointField::FLOAT32);
    cloud.height=1; modifier.resize(points.size());
    cloud.height=healthy ? 1U : 0U; cloud.width=static_cast<uint32_t>(points.size());
    cloud.row_step=cloud.width*cloud.point_step; cloud.is_dense=true; cloud.is_bigendian=false;
    if (!points.empty()) {
      sensor_msgs::PointCloud2Iterator<float> x(cloud,"x"),y(cloud,"y"),z(cloud,"z"),intensity(cloud,"intensity");
      for (const auto& p:points) { *x=p.x; *y=p.y; *z=p.z; *intensity=1.f; ++x; ++y; ++z; ++intensity; }
    }
    // height=0 is the opt-in atomic UNHEALTHY envelope; it is never interpreted
    // as a valid empty scene. A healthy empty scene has height=1,width=0.
    shared_obstacles_pub_->publish(cloud);
  }

  bool staticTerrainFresh() const {
    if (!global_mode_) return true;
    if (!static_terrain_ || age(static_terrain_time_)>1.2 ||
        static_terrain_->width==0 || static_terrain_->height==0 ||
        static_terrain_->data.empty()) return false;
    if (!unified_route_) return true;
    const double source_age=now().seconds()-
        (static_terrain_->header.stamp.sec+static_terrain_->header.stamp.nanosec*1e-9);
    // In particular, a retained pre-reconnect sample is not a new heartbeat.
    return static_terrain_->header.stamp.sec>0 &&
        static_terrain_->header.stamp.nanosec<1000000000U &&
        source_age>=-.05 && source_age<=1.2;
  }

  bool dynamicObservationSourceFresh() const {
    if (!unified_route_) return true;
    const double source_age = now().seconds()-dynamic_source_stamp_;
    return dynamic_source_stamp_>0. && source_age>=-.05 && source_age<=input_max_age_;
  }

  std::string inputStopReason() const {
    if (!ready_) return "STOP_LOCALIZATION_NOT_READY";
    if (age(ready_time_) > 0.75) return "STOP_LOCALIZATION_HEARTBEAT_STALE";
    if (!have_odom_ || age(odom_time_) > input_max_age_) return "STOP_ODOMETRY_STALE";
    if (!have_raw_ || age(raw_time_) > input_max_age_) return "STOP_RAW_SCAN_STALE";
    if (unified_route_) {
      const double source_age=(now().nanoseconds()-raw_last_source_stamp_)*1e-9;
      if (raw_last_source_stamp_<=0 || source_age<-.05 || source_age>input_max_age_)
        return "STOP_RAW_SCAN_SOURCE_STALE";
    }
    if (local_priority_ && (!dynamic_ready_ || !dynamic_obstacles_->healthy() ||
        age(dynamic_time_) > (unified_route_ ?
            std::min(input_max_age_,raw_obstacle_hold_seconds_) : input_max_age_) ||
        !dynamicObservationSourceFresh())) return "STOP_LOCAL_OBSTACLE_SYNC";
    if (!staticTerrainFresh()) return "STOP_STATIC_PCD_TERRAIN_MISSING_OR_EMPTY";
    if (!grid_ || age(terrain_time_) > 1.2) return "STOP_TERRAIN_STALE_OR_MISSING";
    return "";
  }

  bool inputsFresh() const { return inputStopReason().empty(); }

  bool globalLocalTarget(double& x, double& y, go2_ground_nav::RouteLookaheadReason& reason) const {
    go2_ground_nav::RoutePoint target;
    if (!go2_ground_nav::routeLookahead(global_route_points_, robot_x_, robot_y_,
            global_lookahead_, global_start_max_distance_, half_width_ - 1., target, &reason)) return false;
    x = target.first;
    y = target.second;
    return true;
  }

  go2_ground_nav::OrderedRouteResult checkUnifiedRoute() {
    bool failed=false;
    double fax=0.,fay=0.,fbx=0.,fby=0.;
    const auto result=ordered_route_.update(robot_x_,robot_y_,[&](double ax,double ay,double bx,double by) {
      const bool safe=segmentSafe(ax,ay,bx,by);
      if (!safe && !failed) { failed=true; fax=ax; fay=ay; fbx=bx; fby=by; }
      return safe;
    });
    if (result.ok()) last_route_block_detail_.clear();
    else if (failed && grid_ && age(route_block_detail_time_)>=.5) {
      const auto detail=go2_ground_nav::diagnoseRouteSegment(*grid_,fax,fay,fbx,fby,
          active_route_clearance_,max_step_,max_slope_);
      std::ostringstream text;
      text << "cause=" << detail.reason << " segment=" << fax << "," << fay << "->" << fbx << "," << fby
           << " point=" << detail.x << "," << detail.y << " obstacle=" << detail.obstacle_x << "," << detail.obstacle_y
           << " distance=" << detail.distance << " required=" << active_route_clearance_
           << " ground_z=" << detail.from_height << "," << detail.to_height;
      last_route_block_detail_=text.str();
      route_block_detail_time_=std::chrono::steady_clock::now();
    }
    return result;
  }

  // Per-tick clearance: route_clearance_, or the robot's current clearance when
  // escape is enabled and it is already inside that band ("never closer").
  void updateActiveClearance() {
    active_route_clearance_ = active_raw_clearance_ = route_clearance_;
    escaping_ = false;
    if (!escape_enabled_) return;
    if (grid_) {
      const double now_clearance = grid_->nearestObstacleDistance(robot_x_, robot_y_, route_clearance_);
      if (now_clearance < route_clearance_) {
        active_route_clearance_ = std::max(0., now_clearance - 1e-3); escaping_ = true;
      }
    }
    double raw_now = std::numeric_limits<double>::infinity();
    for (const auto& p : raw_guard_points_) raw_now = std::min(raw_now, std::hypot(p.first, p.second));
    if (raw_now < route_clearance_) { active_raw_clearance_ = std::max(0., raw_now - 1e-3); escaping_ = true; }
  }

  void planUnifiedTick() {
    updateActiveClearance();
    nav_msgs::msg::Path message;
    message.header.stamp=now(); message.header.frame_id="map";
    path_.clear(); exact_path_=false;
    std::string status;
    if (have_goal_ && age(global_path_time_)>global_path_max_age_) {
      clearGlobalRoute("STOP_GLOBAL_ROUTE_STALE"); path_pub_->publish(message); return;
    }
    if (!have_goal_) status="WAIT_GOAL";
    else if (!inputsFresh()) status=inputStopReason();
    else {
      unified_route_result_=checkUnifiedRoute();
      if (go2_ground_nav::orderedRouteComplete(unified_route_result_,
            std::hypot(goal_x_-robot_x_,goal_y_-robot_y_),goal_tolerance_)) {
        have_goal_=false; status="GOAL_REACHED";
      } else if (unified_route_result_.ok()) {
        path_=unified_route_result_.prefix;
        exact_path_=true; path_time_=std::chrono::steady_clock::now();
        status="UNIFIED_ROUTE_CHECKED corner="+std::to_string(unified_route_result_.corner_index)+
            " remaining_m="+std::to_string(unified_route_result_.remaining);
        for (const auto& p:path_) {
          geometry_msgs::msg::PoseStamped pose; pose.header=message.header;
          pose.pose.position.x=p.first; pose.pose.position.y=p.second; pose.pose.position.z=robot_z_;
          pose.pose.orientation.w=1.; message.poses.push_back(pose);
        }
      } else status=std::string("STOP_UNIFIED_ROUTE_")+
          go2_ground_nav::orderedRouteReasonName(unified_route_result_.reason);
    }
    publishStatus(status); path_pub_->publish(message);
  }

  void planTick() {
    ScopedCallbackTiming timing(plan_callback_timing_);
    if (unified_route_) { planUnifiedTick(); return; }
    nav_msgs::msg::Path path_msg;
    path_msg.header.stamp = now();
    path_msg.header.frame_id = "map";
    const auto previous_path = path_;
    const bool previous_exact = exact_path_;
    path_.clear();
    if (global_mode_ && have_goal_ && age(global_path_time_) > global_path_max_age_) {
      clearGlobalRoute("STOP_GLOBAL_ROUTE_STALE");
      path_pub_->publish(path_msg);
      return;
    }
    if (!staticTerrainFresh()) {
      path_pub_->publish(path_msg);
      publishStatus("STOP_STATIC_PCD_TERRAIN_MISSING_OR_EMPTY");
      return;
    }
    if (!have_goal_) {
      publishStatus("WAIT_GOAL");
    } else if (!inputsFresh()) {
      publishStatus(inputStopReason());
    } else if (std::hypot(goal_x_ - robot_x_, goal_y_ - robot_y_) <= goal_tolerance_) {
      have_goal_ = false;
      publishStatus("GOAL_REACHED");
    } else {
      int sx = 0, sy = 0, gx = 0, gy = 0;
      if (!grid_->worldToCell(robot_x_, robot_y_, sx, sy)) {
        publishStatus("STOP_ROBOT_OUTSIDE_GRID");
      } else {
        // In precise mode, never plan from a fictitious free start while the
        // controller is still standing inside an occupied/unsupported cell.
        if (precise_inflation_ && !grid_->traversable(sx, sy)) {
          publishStatus("STOP_ROBOT_START_NOT_TRAVERSABLE");
          path_pub_->publish(path_msg);
          return;
        }
        // Only relocate to a directly supported nearby ground cell; never mark unknown free.
        if (!grid_->traversable(sx, sy)) {
          int best_x = sx, best_y = sy;
          double best_distance = std::numeric_limits<double>::infinity();
          for (int dy = -2; dy <= 2; ++dy) for (int dx = -2; dx <= 2; ++dx) {
            if (!grid_->traversable(sx + dx, sy + dy)) continue;
            const double distance = std::hypot(dx, dy);
            if (distance < best_distance) {
              best_distance = distance; best_x = sx + dx; best_y = sy + dy;
            }
          }
          if (best_distance * resolution_ <= 0.30) { sx = best_x; sy = best_y; }
        }
        // Goal indices may be outside this rolling window; A* then returns the best
        // reachable cell toward that goal without treating unknown as free.
        double local_goal_x = goal_x_, local_goal_y = goal_y_;
        auto target_reason = go2_ground_nav::RouteLookaheadReason::OK;
        if (global_mode_ && !globalLocalTarget(local_goal_x, local_goal_y, target_reason)) {
          publishStatus(std::string("STOP_GLOBAL_ROUTE_") +
                        go2_ground_nav::routeLookaheadReasonName(target_reason));
          path_pub_->publish(path_msg);
          return;
        }
        gx = static_cast<int>(std::floor((local_goal_x - grid_->originX()) / resolution_));
        gy = static_cast<int>(std::floor((local_goal_y - grid_->originY()) / resolution_));
        double local_target_snap = 0.;
        if (competition_enabled_ && global_mode_ && !grid_->traversable(gx, gy)) {
          // A global column centre can land on an occupied neighbour of a
          // recentered fine grid. Use a truly supported free target within
          // ONE cell; do not move the start, fill unknown, or modify the final
          // global goal. A* and command prediction still validate the route.
          int snapped_x = gx, snapped_y = gy;
          if (grid_->nearbyTraversableTarget(local_goal_x, local_goal_y, resolution_,
                                             snapped_x, snapped_y)) {
            gx = snapped_x; gy = snapped_y;
            double snapped_wx = 0., snapped_wy = 0.;
            grid_->cellToWorld(gx, gy, snapped_wx, snapped_wy);
            local_target_snap = std::hypot(snapped_wx - local_goal_x,
                                           snapped_wy - local_goal_y);
          }
        }
        const auto started = std::chrono::steady_clock::now();
        const auto ids = grid_->plan(sx, sy, gx, gy, true, max_step_, max_slope_);
        const auto milliseconds = std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - started).count();
        for (int id : ids) {
          double x = 0.0, y = 0.0;
          grid_->cellToWorld(id % grid_->width(), id / grid_->width(), x, y);
          path_.emplace_back(x, y);
          geometry_msgs::msg::PoseStamped pose;
          pose.header = path_msg.header;
          pose.pose.position.x = x;
          pose.pose.position.y = y;
          pose.pose.position.z = robot_z_;
          pose.pose.orientation.w = 1.0;
          path_msg.poses.push_back(pose);
        }
        path_time_ = std::chrono::steady_clock::now();
        const bool exact = !ids.empty() &&
            gx >= 0 && gy >= 0 && gx < grid_->width() && gy < grid_->height() &&
            ids.back() == gy * grid_->width() + gx;
        exact_path_ = exact;
        if (path_.size() < 2 ||
            (!exact && std::hypot(path_.back().first - robot_x_,
                                  path_.back().second - robot_y_) < 1.0)) {
          const double partial_distance = path_.empty() ? 0. :
              std::hypot(path_.back().first - robot_x_, path_.back().second - robot_y_);
          // Diagnostic searches never become motion paths. Distinguish missing
          // support/occupancy from step/slope disconnection so a running FAR
          // graph + a stopped local controller is not mistaken for a gate veto.
          std::string blocked_reason = "NO_CONNECTED_GROUND";
          if (!grid_->traversable(gx, gy)) {
            blocked_reason = grid_->state(gx, gy) == 2 ?
                "LOCAL_TARGET_OCCUPIED" : "LOCAL_TARGET_UNSUPPORTED";
          } else if (!grid_->plan(sx, sy, gx, gy, false, max_step_,
                                 std::numeric_limits<double>::infinity()).empty()) {
            blocked_reason = "SLOPE_DISCONNECTED";
          } else if (!grid_->plan(sx, sy, gx, gy, false,
                                 std::numeric_limits<double>::infinity(),
                                 std::numeric_limits<double>::infinity()).empty()) {
            blocked_reason = "STEP_DISCONNECTED";
          }
          path_.clear();
          path_msg.poses.clear();
          publishStatus("STOP_NO_SUPPORTED_PATH reason=" + blocked_reason +
                        " partial_distance_m=" + std::to_string(partial_distance) +
                        " target_x=" + std::to_string(local_goal_x) +
                        " target_y=" + std::to_string(local_goal_y) +
                        " plan_ms=" + std::to_string(milliseconds));
        } else {
          // Keep the chosen local side briefly when a nearly equal path is
          // still completely supported and clear in the CURRENT local map.
          // A new obstacle invalidates this immediately; no blind time hold.
          if (local_priority_ && previous_exact && exact_path_ &&
              age(local_choice_time_) < .6 && previous_path.size() >= 2 &&
              std::hypot(previous_path.back().first-path_.back().first,
                         previous_path.back().second-path_.back().second) <= .35) {
            std::size_t nearest = 0;
            double distance = std::numeric_limits<double>::infinity();
            for (std::size_t i=0; i<previous_path.size(); ++i) {
              const double d = std::hypot(previous_path[i].first-robot_x_, previous_path[i].second-robot_y_);
              if (d < distance) { distance=d; nearest=i; }
            }
            std::vector<std::pair<double,double>> retained{{robot_x_,robot_y_}};
            retained.insert(retained.end(), previous_path.begin()+nearest, previous_path.end());
            bool clear = distance <= .35;
            double retained_length=0., next_length=0.;
            for (std::size_t i=1; i<retained.size() && clear; ++i) {
              clear = segmentSafe(retained[i-1].first,retained[i-1].second,
                                  retained[i].first,retained[i].second);
              retained_length += std::hypot(retained[i].first-retained[i-1].first,
                                             retained[i].second-retained[i-1].second);
            }
            for (std::size_t i=1; i<path_.size(); ++i)
              next_length += std::hypot(path_[i].first-path_[i-1].first,
                                        path_[i].second-path_[i-1].second);
            if (clear && retained_length <= 1.25*next_length+.2) path_ = std::move(retained);
          } else local_choice_time_ = std::chrono::steady_clock::now();
          path_msg.poses.clear();
          for (const auto& point : path_) {
            geometry_msgs::msg::PoseStamped pose;
            pose.header=path_msg.header; pose.pose.position.x=point.first;
            pose.pose.position.y=point.second; pose.pose.position.z=robot_z_;
            pose.pose.orientation.w=1.; path_msg.poses.push_back(pose);
          }
          publishStatus(std::string(exact ? "PATH_EXACT" : "PATH_PARTIAL_FRONTIER") +
                        " plan_ms=" + std::to_string(milliseconds) +
                        " cells=" + std::to_string(ids.size()) +
                        " local_target_snap_m=" + std::to_string(local_target_snap) +
                        " global_target=" + go2_ground_nav::routeLookaheadReasonName(target_reason));
        }
      }
    }
    path_pub_->publish(path_msg);
  }

  bool segmentSafe(double from_x, double from_y, double target_x, double target_y) const {
    if (!grid_) return false;
    if (unified_route_ && precise_inflation_)
      return go2_ground_nav::orderedRouteSupportedSegment(*grid_,from_x,from_y,target_x,target_y,
          active_route_clearance_,max_step_,max_slope_);
    if (precise_inflation_ && !grid_->segmentHasClearance(
          from_x, from_y, target_x, target_y, inflation_radius_)) return false;
    const double distance = std::hypot(target_x - from_x, target_y - from_y);
    const int steps = std::max(1, static_cast<int>(std::ceil(distance / (resolution_ * 0.5))));
    int previous_x = 0, previous_y = 0;
    for (int i = 0; i <= steps; ++i) {
      const double ratio = static_cast<double>(i) / steps;
      int ix = 0, iy = 0;
      if (!grid_->worldToCell(from_x + ratio * (target_x - from_x),
                              from_y + ratio * (target_y - from_y), ix, iy) ||
          !grid_->traversable(ix, iy)) return false;
      if (i > 0 && !grid_->canTraverse(previous_x, previous_y, ix, iy, max_step_, max_slope_))
        return false;
      previous_x = ix;
      previous_y = iy;
    }
    return true;
  }

  bool lineSafe(double x, double y) const { return segmentSafe(robot_x_, robot_y_, x, y); }

  bool motionSafe(double speed, double yaw_rate) const {
    // Check the commanded arc, not merely the straight chord to the carrot.
    // This exceeds command freshness + one controller/gate cycle at low speed.
    return go2_ground_nav::sweptMotionSafe(robot_x_, robot_y_, yaw_, speed, yaw_rate,
        [this](double x, double y, double nx, double ny) { return segmentSafe(x, y, nx, ny); });
  }

  bool unifiedMotionSafe(double speed,double yaw_rate) const {
    // This check does not wait for LIO; a new return on the commanded arc
    // brakes immediately. Mapped points and ground are checked independently.
    if (!go2_ground_nav::rawRouteSweepClear(raw_guard_points_,speed,yaw_rate,active_raw_clearance_))
      return false;
    return go2_ground_nav::sweptMotionSafe(robot_x_,robot_y_,yaw_,speed,yaw_rate,
        [this](double ax,double ay,double bx,double by) {
          return ordered_route_.withinActiveCorridor(bx,by) && segmentSafe(ax,ay,bx,by);
        });
  }

  void publishControlStatus(const std::string& value) {
    if (value!=last_control_status_ || age(control_status_time_)>=1.) {
      std_msgs::msg::String message; message.data=value; control_status_pub_->publish(message);
      RCLCPP_INFO_THROTTLE(get_logger(),*get_clock(),1000,
          "Control decision: %s body=(%.3f,%.3f) yaw=%.4f target=(%.3f,%.3f) corner=(%.3f,%.3f) remaining=%.3f %s",
          value.c_str(),robot_x_,robot_y_,yaw_,unified_route_result_.target.first,unified_route_result_.target.second,
          unified_route_result_.active_corner.first,unified_route_result_.active_corner.second,
          unified_route_result_.remaining,last_route_block_detail_.c_str());
      last_control_status_=value; control_status_time_=std::chrono::steady_clock::now();
    }
  }

  void controlUnifiedTick() {
    reconnectStaleRaw(); reconnectStaleStaticTerrain(); refreshDynamicGrid();
    updateActiveClearance();
    geometry_msgs::msg::TwistStamped command;
    command.header.stamp=now(); command.header.frame_id="vehicle";
    std::string status=inputStopReason();
    bool aligning=false;
    bool have_far_heading=false;
    double far_heading=0.;
    if (status.empty()) {
      if (!have_goal_) status="WAIT_GOAL";
      else if (age(global_path_time_)>global_path_max_age_) status="STOP_GLOBAL_ROUTE_STALE";
      else {
        // Recheck the sole FAR prefix against the newest canonical obstacles
        // at every control tick. A newly blocked route never retains motion.
        unified_route_result_=checkUnifiedRoute();
        if (go2_ground_nav::orderedRouteComplete(unified_route_result_,
              std::hypot(goal_x_-robot_x_,goal_y_-robot_y_),goal_tolerance_)) {
          have_goal_=false; status="GOAL_REACHED";
        } else if (!unified_route_result_.ok()) status=std::string("STOP_UNIFIED_ROUTE_")+
            go2_ground_nav::orderedRouteReasonName(unified_route_result_.reason);
        else {
          const auto target=unified_route_result_.target;
          const double bearing=std::atan2(target.second-robot_y_,target.first-robot_x_);
          const double body_heading=std::atan2(std::sin(bearing-yaw_),std::cos(bearing-yaw_));
          const bool reverse_allowed=allow_reverse_ && reverse_distance_limit_>0. &&
              unified_route_result_.remaining<=reverse_distance_limit_;
          reverse_tracking_=go2_ground_nav::selectReverseTracking(reverse_allowed,reverse_tracking_,body_heading);
          double heading=go2_ground_nav::directionalHeading(body_heading,reverse_tracking_);
          far_heading=heading; have_far_heading=true;
          if (unified_align_ && std::abs(heading)<.35) {
            unified_align_=false; clearing_turn_progress_.reset();
          } else if (!unified_align_ && std::abs(heading)>.70) {
            unified_align_=true; route_alignment_.reset();
          }
          const double distance=std::hypot(target.first-robot_x_,target.second-robot_y_);
          if (unified_align_) {
            heading=route_alignment_.update(heading,unified_route_result_.active_corner);
            command.twist.angular.z=go2_ground_nav::executableRouteRate(
                heading,executable_min_yaw_,max_yaw_rate_);
            status="UNIFIED_ALIGN_ROUTE"; aligning=true;
          } else {
            const double slow_distance=std::min(
                std::min(unified_route_result_.remaining,unified_route_result_.remaining_to_corner),
                unified_route_result_.target_distance_limited ? distance :
                    std::numeric_limits<double>::infinity());
            const auto tracking=go2_ground_nav::directionalTrackingCommand(heading,reverse_tracking_,
                distance,slow_distance,
                reverse_tracking_ ? std::min(max_speed_,reverse_max_speed_) : max_speed_,max_yaw_rate_,.75);
            command.twist.linear.x=go2_ground_nav::executableRouteSpeed(
                tracking.speed,executable_min_speed_,max_speed_);
            command.twist.angular.z=route_steering_.update(heading) ?
                go2_ground_nav::executableRouteRate(tracking.yaw_rate,executable_min_yaw_,max_yaw_rate_) : 0.;
            status=reverse_tracking_ ? "UNIFIED_TRACK_ROUTE_REVERSE" : "UNIFIED_TRACK_ROUTE";
          }
          // The long raw rectangle admits evidence to the canonical layer;
          // it is not a second route veto. The exact 1.2 s commanded sweep
          // below checks those same points with FAR's clearance and corridor.
          // A confirmed return inside the body circle remains an immediate
          // stop for translation AND rotation, independent of a FAR update.
          if (raw_turning_blocked_) {
            status="STOP_UNIFIED_RAW_NEAR_BODY"; command.twist.linear.x=command.twist.angular.z=0.;
          }
        }
      }
    }
    const double dt=last_control_time_==SteadyTime{} ? .1 : age(last_control_time_);
    last_control_time_=std::chrono::steady_clock::now();
    const bool rotation_reversal_braked=wheel_brake_yaw_reversal_ &&
        continuity_.brakeRotationReversal(command.twist.angular.z);
    if (rotation_reversal_braked) command.twist.angular.z=0.;
    const bool hard_stop=status.compare(0,4,"STOP")==0 || status.compare(0,4,"WAIT")==0 ||
        (command.twist.linear.x==0. && command.twist.angular.z==0.);
    if (command.twist.linear.x==0.) continuity_.stopTranslation();
    if (command.twist.angular.z==0.) continuity_.stopRotation();
    const auto filtered=continuity_.update(command.twist.linear.x,command.twist.angular.z,dt,hard_stop);
    command.twist.linear.x=go2_ground_nav::executableRouteSpeed(
        filtered.speed,executable_min_speed_,max_speed_);
    command.twist.angular.z=go2_ground_nav::executableRouteRate(
        filtered.yaw_rate,executable_min_yaw_,max_yaw_rate_);
    if (raw_turning_blocked_ &&
        (std::abs(command.twist.linear.x)>1e-4 || std::abs(command.twist.angular.z)>1e-4)) {
      command.twist.linear.x=command.twist.angular.z=0.; continuity_.reset();
      status="STOP_UNIFIED_RAW_VETO";
    }
    if (!hard_stop && !unifiedMotionSafe(command.twist.linear.x,command.twist.angular.z)) {
      command.twist.linear.x=command.twist.angular.z=0.; continuity_.reset();
      status="STOP_UNIFIED_ARC_UNSAFE";
      // A rejected straight braking sample must stop both axes. Do not let
      // alignment fallback skip the zero-yaw sample required by a reversal.
      const double alignment=have_far_heading && !rotation_reversal_braked ?
          go2_ground_nav::orderedRouteSafeAlignmentRate(
          far_heading,max_yaw_rate_,raw_turning_blocked_,[this](double rate) {
            return unifiedMotionSafe(0.,rate);
          },executable_min_yaw_) : 0.;
      if (std::abs(alignment)>1e-4) {
        const auto turn=continuity_.update(0.,alignment,dt,false);
        const double rate=go2_ground_nav::executableRouteRate(turn.yaw_rate,executable_min_yaw_,max_yaw_rate_);
        if (std::abs(rate)>1e-4 && unifiedMotionSafe(0.,rate)) {
          command.twist.angular.z=rate;
          aligning=true; status="UNIFIED_ALIGN_ROUTE";
        } else continuity_.reset();
      }
    }
    // Hysteresis may request zero before the arc fallback selects the other
    // turn side. Check the actual publication sequence as well as the ramp
    // state, so neither fallback nor a route reset can skip a braking sample.
    if (wheel_brake_yaw_reversal_ &&
        ((last_unified_published_yaw_>0. && command.twist.angular.z<0.) ||
         (last_unified_published_yaw_<0. && command.twist.angular.z>0.))) {
      command.twist.linear.x=command.twist.angular.z=0.;
      continuity_.reset();
      status="UNIFIED_BRAKE_TURN_REVERSAL";
    }
    const bool eligible=inputsFresh() && turnProgressOdomFresh() && have_goal_ &&
        std::abs(command.twist.angular.z)>1e-4;
    route_task_progress_.request(steadySeconds(),command.twist.angular.z,eligible);
    clearing_turn_progress_.request(steadySeconds(),command.twist.angular.z,
        eligible && aligning && std::abs(command.twist.linear.x)<=1e-4);
    if (turn_watchdogs_ && (route_task_progress_.failed() || clearing_turn_progress_.failed())) {
      command.twist.linear.x=command.twist.angular.z=0.; continuity_.reset();
      status=route_task_progress_.failed() ? "STOP_UNIFIED_TURN_NO_TASK_PROGRESS" :
                                           "STOP_UNIFIED_TURN_NO_RESPONSE";
    }
    continuity_.acceptCollisionChecked({command.twist.linear.x,command.twist.angular.z});
    last_unified_published_yaw_=command.twist.angular.z;
    if (escaping_) status+=" ESCAPE clearance="+std::to_string(active_route_clearance_);
    // Ratio >= 1 only shrinks the published rate; gate limits still hold.
    command.twist.angular.z /= command.twist.angular.z >= 0. ? yaw_ratio_left_ : yaw_ratio_right_;
    cmd_pub_->publish(command); publishControlStatus(status);
  }

  void resetCompetitionRecovery() {
    recovery_active_ = recovery_attempted_ = recovery_failed_ = false;
  }

  bool departureSafe(double target_x, double target_y) const {
    if (!grid_ || !grid_->departureHasClearance(robot_x_, robot_y_, target_x, target_y,
                                               inflation_radius_)) return false;
    const double distance = std::hypot(target_x - robot_x_, target_y - robot_y_);
    const int steps = std::max(1, static_cast<int>(std::ceil(distance / (resolution_ * .5))));
    int previous_x = 0, previous_y = 0;
    for (int i = 0; i <= steps; ++i) {
      const double ratio = static_cast<double>(i) / steps;
      int ix = 0, iy = 0;
      if (!grid_->worldToCell(robot_x_ + ratio * (target_x - robot_x_),
                              robot_y_ + ratio * (target_y - robot_y_), ix, iy) ||
          !grid_->directlySupported(ix, iy)) return false;
      if (i > 0 && !grid_->departureTransition(previous_x, previous_y, ix, iy,
                                               max_step_, max_slope_)) return false;
      previous_x = ix; previous_y = iy;
    }
    return true;
  }

  bool competitionRecovery(geometry_msgs::msg::TwistStamped& command, std::string& status) {
    if (!competition_enabled_ || !recovery_enabled_ || !have_goal_ || !inputsFresh() ||
        (global_mode_ && age(global_path_time_) > global_path_max_age_)) return false;
    const double turning_clearance = turning_use_planning_radius_ ? inflation_radius_ :
        std::hypot(.45, raw_bounds_.turning_half_width) + .005;
    if (recovery_failed_) {
      // The recovery budget authorizes only the special bounded retreat; it
      // is not a veto over ordinary tracking. FAR's bidirectional controller
      // must still independently check fresh terrain/path, directional raw
      // returns, turning envelope and the actual signed 1.2 s motion sweep.
      // Keep this budget spent until a new task/reset, but do not permanently
      // latch STOP just because the conservative circumscribed turning circle
      // includes a side point that permits a checked straight departure.
      if (allow_reverse_) return false;
      status = "STOP_COMPETITION_RECOVERY_LIMIT";
      return true;
    }
    if (!recovery_active_) {
      const bool circle_intrusion = grid_->frontIntrusionOnly(
          robot_x_, robot_y_, yaw_, inflation_radius_);
      // FAR can correctly plan around a newly observed box while its leading
      // edge already prevents turning but has not entered the smaller circle.
      // Permit the same bounded, supported reverse escape in this front-only
      // case; a side/rear return or an absent fresh route cannot trigger it.
      const bool front_turning_intrusion = allow_reverse_ && raw_turning_blocked_ &&
          !raw_rear_blocked_ && !path_.empty() && age(path_time_) <= .5 &&
          grid_->frontIntrusionOnly(robot_x_, robot_y_, yaw_, turning_clearance);
      if (!circle_intrusion && !front_turning_intrusion) return false;
      if (recovery_attempted_) {
        recovery_failed_ = true;
        status = "STOP_COMPETITION_RECOVERY_LIMIT";
        return true;
      }
      recovery_attempted_ = recovery_active_ = true;
      recovery_start_x_ = robot_x_; recovery_start_y_ = robot_y_; recovery_start_yaw_ = yaw_;
      recovery_start_time_ = std::chrono::steady_clock::now();
    }
    const double travelled = std::hypot(robot_x_ - recovery_start_x_, robot_y_ - recovery_start_y_);
    const double yaw_error = std::atan2(std::sin(yaw_ - recovery_start_yaw_),
                                       std::cos(yaw_ - recovery_start_yaw_));
    if (age(recovery_start_time_) > recovery_timeout_ || travelled >= recovery_max_distance_ ||
        std::abs(yaw_error) > .10) {
      recovery_active_ = false; recovery_failed_ = true;
      status = "STOP_COMPETITION_RECOVERY_LIMIT";
      return true;
    }
    // Check static geometry too: the raw sensor minimum-range filter can hide
    // the first front returns. Exiting the 25 cm circle alone is insufficient
    // to clear the larger, existing close-body turning envelope.
    if (grid_->segmentHasClearance(robot_x_, robot_y_, robot_x_, robot_y_, turning_clearance)) {
      // An axis-aligned clear box can become occupied during the first turn.
      // Its circumscribed circle covers every yaw of the raw turning envelope.
      // Wait at zero velocity for a raw hold latch instead of overshooting the
      // retreat distance while waiting for it to expire.
      if (raw_turning_blocked_) {
        status = "COMPETITION_RECOVERY_CLEAR_WAIT_TURN";
        return true;
      }
      recovery_active_ = false;
      return false;  // Resume the normal path/arc-checked controller.
    }
    const double speed = std::min(recovery_speed_, (recovery_max_distance_ - travelled) / 1.2);
    const double target_x = robot_x_ - speed * 1.2 * std::cos(yaw_);
    const double target_y = robot_y_ - speed * 1.2 * std::sin(yaw_);
    if (raw_rear_blocked_ || speed < .005 || !departureSafe(target_x, target_y)) {
      recovery_active_ = false; recovery_failed_ = true;
      status = "STOP_COMPETITION_RECOVERY_BLOCKED";
      return true;
    }
    command.twist.linear.x = -speed;
    command.twist.angular.z = 0.;
    status = "COMPETITION_REVERSE_RECOVERY";
    return true;
  }

  void controlTick() {
    logCallbackTimings();
    ScopedCallbackTiming timing(control_callback_timing_);
    if (unified_route_) { controlUnifiedTick(); return; }
    reconnectStaleRaw();
    if (local_priority_) refreshDynamicGrid();
    bool special_straight_departure = false;
    bool clearing_turn_candidate = false;
    geometry_msgs::msg::TwistStamped command;
    command.header.stamp = now();
    command.header.frame_id = "vehicle";
    std::string control_status = inputStopReason();
    if (inputsFresh()) {
      if (raw_turning_blocked_) control_status = "STOP_RAW_NEAR_FIELD_OBSTACLE";
      else if (!have_goal_) control_status = "WAIT_GOAL";
      else if (path_.empty() || age(path_time_) > 0.5) control_status = "STOP_NO_FRESH_PATH";
      else control_status = "STOP_NO_SAFE_LOOKAHEAD";
    }
    const bool recovering = competitionRecovery(command, control_status);
    if (!recovering && inputsFresh() && (!raw_turning_blocked_ || competition_enabled_ || allow_reverse_) &&
        have_goal_ && !path_.empty() &&
        age(path_time_) <= 0.5) {
      const double end_distance = std::hypot(path_.back().first - robot_x_,
                                             path_.back().second - robot_y_);
      if (exact_path_ || end_distance > frontier_buffer_) {
        std::pair<double, double> carrot = path_.front();
        bool safe = false;
        for (const auto& point : path_) {
          if (!lineSafe(point.first, point.second)) break;
          carrot = point;
          safe = true;
          if (std::hypot(point.first - robot_x_, point.second - robot_y_) >= lookahead_)
            break;
        }
        if (safe && std::hypot(carrot.first - robot_x_, carrot.second - robot_y_) >
            go2_ground_nav::minimumCarrotDistance(resolution_)) {
          const double error = std::atan2(carrot.second - robot_y_, carrot.first - robot_x_) - yaw_;
          const double body_heading = std::atan2(std::sin(error), std::cos(error));
          const double remaining_distance = reverse_distance_limit_ > 0.0 ?
              go2_ground_nav::remainingRouteLength(global_mode_ ? global_route_points_ : path_,
                  robot_x_, robot_y_, global_start_max_distance_) : 0.0;
          const bool forward_required = reverse_distance_limit_ > 0.0 &&
              remaining_distance > reverse_distance_limit_;
          const bool turning_forward = forward_turn_.update(
              allow_reverse_ && reverse_distance_limit_ > 0.0, forward_required, body_heading);
          reverse_tracking_ = go2_ground_nav::selectReverseTracking(
              allow_reverse_ && !forward_required && !turning_forward, reverse_tracking_, body_heading);
          const double heading = turning_forward ? forward_turn_.heading(body_heading) :
              go2_ground_nav::directionalHeading(body_heading, reverse_tracking_);
          const double speed_limit = reverse_tracking_ ? std::min(max_speed_, reverse_max_speed_) : max_speed_;
          const double slow_distance = exact_path_ ? end_distance : end_distance - frontier_buffer_;
          const double carrot_distance = std::hypot(carrot.first - robot_x_, carrot.second - robot_y_);
          const auto tracking = go2_ground_nav::directionalTrackingCommand(
              heading, reverse_tracking_, carrot_distance, slow_distance, speed_limit, max_yaw_rate_,
              local_priority_ ? .75 : .65);
          command.twist.linear.x = tracking.speed;
          command.twist.angular.z = tracking.yaw_rate;
          control_status = reverse_tracking_ ? "TRACKING_SUPPORTED_PATH_REVERSE" : "TRACKING_SUPPORTED_PATH";
          if (local_priority_) {
            if (tracking_turning_ && std::abs(heading) < .45) tracking_turning_ = false;
            else if (!tracking_turning_ && std::abs(heading) > .70) tracking_turning_ = true;
            if (tracking_turning_) {
              command.twist.linear.x=0.;
              command.twist.angular.z=std::max(-max_yaw_rate_,std::min(max_yaw_rate_,heading));
              control_status="TURNING_TO_LOCAL_PATH";
            }
          }
          if (turning_forward) {
            command.twist.linear.x = 0.;
            command.twist.angular.z = std::max(-max_yaw_rate_, std::min(max_yaw_rate_, heading));
            control_status = "TURNING_TO_FORWARD_ROUTE";
          }
          const bool travel_blocked = reverse_tracking_ ? raw_rear_blocked_ : raw_forward_blocked_;
          if (travel_blocked) {
            command.twist.linear.x = 0.;
            if (local_priority_ && !turning_forward) {
              // A pure-pursuit yaw was computed for a moving arc. Once that
              // translation is vetoed, turn toward the LOCAL detour instead.
              command.twist.angular.z = std::abs(heading) > .08 ?
                  std::copysign(std::min(max_yaw_rate_, std::max(.35, std::abs(heading))), heading) : 0.;
              clearing_turn_candidate = std::abs(command.twist.angular.z) > 1e-4;
            }
            // Do not invent a turn direction when the local path is straight.
            if (!turning_forward) control_status = std::abs(command.twist.angular.z) > 1e-4 ?
                (reverse_tracking_ ? "ROTATING_CLEARING_RAW_REAR_OBSTACLE" :
                                     "ROTATING_CLEARING_RAW_FORWARD_OBSTACLE") :
                (reverse_tracking_ ? "STOP_RAW_REAR_OBSTACLE" : "STOP_RAW_NEAR_FIELD_OBSTACLE");
          } else clearing_turn_progress_.reset();
          if (raw_turning_blocked_) {
            // A turning veto does not imply that a supported straight action
            // cannot approach the current path. The normal tracker may choose
            // pure rotation for an oblique carrot: evaluate a separate, slow
            // straight candidate along the selected travel axis.
            const double straight_speed = std::min(.05, std::min(speed_limit,
                std::abs(command.twist.linear.x) > 0. ? std::abs(command.twist.linear.x) : speed_limit));
            if (!turning_forward && go2_ground_nav::competitionStraightDeparture(
                    competition_enabled_ || (allow_reverse_ && reverse_tracking_),
                    raw_turning_blocked_, travel_blocked, heading,
                    straight_speed)) {
              // No rotation near the return: only attempt supported progress
              // along the selected travel axis. The actual signed straight
              // command is checked below, not the old curved command.
              command.twist.linear.x = reverse_tracking_ ? -straight_speed : straight_speed;
              command.twist.angular.z = 0.;
              special_straight_departure = true;
              control_status = reverse_tracking_ ? "REVERSE_STRAIGHT_DEPARTURE" : "COMPETITION_STRAIGHT_DEPARTURE";
            } else {
              command.twist.linear.x = 0.;
              command.twist.angular.z = 0.;
              control_status = "STOP_RAW_TURNING_ENVELOPE";
            }
          }
          if (!motionSafe(command.twist.linear.x, command.twist.angular.z)) {
            bool reduced_safe = false;
            if (local_priority_ && std::abs(command.twist.linear.x) > 1e-6) {
              for (const double scale : {.8, .6, .4, .2, .1}) {
                const double speed = command.twist.linear.x * scale;
                if (motionSafe(speed, command.twist.angular.z)) {
                  command.twist.linear.x = speed;
                  control_status = "LOCAL_PATH_SPEED_LIMITED";
                  reduced_safe = true;
                  break;
                }
              }
            }
            if (!reduced_safe) {
            command.twist.linear.x = 0.;
            command.twist.angular.z = !raw_turning_blocked_ && std::abs(heading) > .05 &&
                motionSafe(0., command.twist.angular.z) ?
                command.twist.angular.z : 0.;
            control_status = std::abs(command.twist.angular.z) > 1e-4 ?
                "ROTATING_TO_SAFE_PATH" : "STOP_COMMANDED_ARC_NOT_SAFE";
            }
          }
        }
      }
    }
    if (local_priority_) {
      const double dt = last_control_time_ == SteadyTime{} ? .1 : age(last_control_time_);
      last_control_time_ = std::chrono::steady_clock::now();
      const bool hard_stop = control_status.compare(0, 4, "STOP") == 0 ||
          control_status.compare(0, 4, "WAIT") == 0 ||
          (command.twist.linear.x == 0. && command.twist.angular.z == 0.);
      // Raw/terrain vetoes must never leave a previous forward velocity in a
      // smoothing filter. Keep only a separately collision-checked turn.
      if (command.twist.linear.x == 0. &&
          control_status.find("RAW_") != std::string::npos) continuity_.stopTranslation();
      if (command.twist.linear.x == 0. &&
          control_status == "ROTATING_TO_SAFE_PATH") continuity_.stopTranslation();
      if (raw_turning_blocked_) continuity_.stopRotation();
      if (special_straight_departure) continuity_.reset();
      if (recovering) {
        // Preserve the existing bounded departure policy; do not blend a
        // prior forward/turn command into its special straight retreat.
        continuity_.reset();
      } else {
        const auto filtered = continuity_.update(command.twist.linear.x,
            command.twist.angular.z, dt, hard_stop);
        command.twist.linear.x = filtered.speed;
        command.twist.angular.z = filtered.yaw_rate;
        // Enforce physical vetoes independently of the diagnostic state name.
        // In-place route-turn states must not retain a prior forward command.
        if ((command.twist.linear.x > 0. && raw_forward_blocked_) ||
            (command.twist.linear.x < 0. && raw_rear_blocked_)) {
          command.twist.linear.x=0.; continuity_.stopTranslation();
        }
        if (raw_turning_blocked_) { command.twist.angular.z=0.; continuity_.stopRotation(); }
        if (!hard_stop && !motionSafe(command.twist.linear.x, command.twist.angular.z)) {
          bool reduced_safe = false;
          const double requested_speed = command.twist.linear.x;
          for (const double scale : {.8, .6, .4, .2, .1, 0.}) {
            const double speed = requested_speed * scale;
            if ((std::abs(speed) > 1e-4 || std::abs(command.twist.angular.z) > 1e-4) &&
                motionSafe(speed, command.twist.angular.z)) {
              command.twist.linear.x = speed;
              continuity_.limitTranslation(std::abs(speed));
              control_status = speed == 0. ? "ROTATING_TO_SAFE_PATH" : "LOCAL_COMMAND_SPEED_LIMITED";
              reduced_safe = true;
              break;
            }
          }
          if (!reduced_safe) {
            continuity_.reset();
            command.twist.linear.x = command.twist.angular.z = 0.;
            control_status = "STOP_FILTERED_ARC_NOT_SAFE";
          }
        }
      }
    }
    if (local_priority_) {
      // Observe only the final collision-checked, smoothed in-place command.
      // Gate feedback subsequently accounts for actual forwarded exposure.
      const bool eligible = clearing_turn_candidate && inputsFresh() && turnProgressOdomFresh() &&
          std::abs(command.twist.linear.x) <= 1e-4 &&
          std::abs(command.twist.angular.z) > 1e-4;
      clearing_turn_progress_.request(steadySeconds(), command.twist.angular.z, eligible);
      // Keep a real failure dominant over recovery and later safety branches.
      if (clearing_turn_progress_.failed()) {
        command.twist.linear.x = command.twist.angular.z = 0.;
        continuity_.reset();
        control_status = "STOP_LOCAL_TURN_NO_PROGRESS";
      }
    }
    cmd_pub_->publish(command);
    // Heartbeat makes a steady stop observable by a late diagnostic subscriber.
    if (control_status != last_control_status_ || age(control_status_time_) >= 1.0) {
      std_msgs::msg::String message;
      message.data = control_status;
      control_status_pub_->publish(message);
      last_control_status_ = control_status;
      control_status_time_ = std::chrono::steady_clock::now();
    }
  }

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr gated_cmd_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr terrain_sub_, raw_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr static_terrain_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr ready_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr goal_sub_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr global_path_sub_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr reset_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initial_pose_sub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr grid_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr shared_obstacles_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr source_status_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr control_status_pub_;
  rclcpp::TimerBase::SharedPtr plan_timer_, control_timer_, shared_timer_;
  std::unique_ptr<go2_ground_nav::GroundGrid> grid_;
  std::unique_ptr<go2_ground_nav::GroundGrid> terrain_grid_;
  struct TimedRawPoint {
    go2_ground_nav::DynamicObstaclePoint point;
    double offset;
    bool brake_region;
  };
  struct PendingRaw {
    double stamp{0.};
    SteadyTime received{};
    bool valid{true};
    std::vector<TimedRawPoint> points;
    std::vector<std::size_t> supported;
  };
  bool local_priority_{false}, dynamic_ready_{false};
  bool unified_route_{false},unified_align_{false},hold_route_on_empty_{false};
  double input_max_age_{.5}, route_clearance_{0.}, live_floor_min_height_{0.};
  double active_route_clearance_{0.}, active_raw_clearance_{0.};
  bool escape_enabled_{false}, turn_watchdogs_{true}, escaping_{false};
  double yaw_ratio_left_{1.0}, yaw_ratio_right_{1.0};
  double route_commit_seconds_{0.}, route_commit_switch_distance_{.6}, route_switch_stable_seconds_{1.2};
  go2_ground_nav::RouteSwitchPolicy route_switch_policy_;
  SteadyTime route_commit_time_{};
  std::size_t live_floor_noise_skipped_{0};
  bool wheel_brake_yaw_reversal_{false};
  double last_unified_published_yaw_{0.};
  double executable_min_speed_{.15},executable_min_yaw_{.15};
  go2_ground_nav::RouteSteeringHysteresis route_steering_;
  go2_ground_nav::RouteAlignmentDirection route_alignment_;
  std::vector<go2_ground_nav::RoutePoint> raw_guard_points_;
  go2_ground_nav::OrderedRouteExecutor ordered_route_;
  go2_ground_nav::OrderedRouteResult unified_route_result_;
  std::string last_route_block_detail_;
  SteadyTime route_block_detail_time_{};
  go2_ground_nav::RouteTaskProgressGuard route_task_progress_;
  int64_t shared_last_stamp_{0};
  go2_ground_nav::OrderedRouteStampFence global_route_stamp_fence_;
  bool tracking_turning_{false};
  std::vector<double> lidar_translation_, lidar_rotation_;
  std::deque<PendingRaw> pending_raw_;
  go2_ground_nav::TimedPoseBuffer pose_history_;
  std::unique_ptr<go2_ground_nav::DynamicObstacleLayer> dynamic_obstacles_;
  go2_ground_nav::ControlContinuity continuity_;
  SteadyTime dynamic_time_{}, last_control_time_{}, raw_failure_time_{};
  double dynamic_source_stamp_{0.};
  SteadyTime local_choice_time_{};
  go2_ground_nav::TurnProgressWatchdog clearing_turn_progress_;
  int64_t turn_progress_odom_stamp_{0};
  std::vector<std::pair<double, double>> path_;
  std::vector<std::pair<double, double>> global_route_points_;
  sensor_msgs::msg::PointCloud2::SharedPtr static_terrain_;
  SteadyTime odom_time_{}, terrain_time_{}, raw_time_{}, ready_time_{}, path_time_{};
  SteadyTime global_path_time_{}, static_terrain_time_{};
  SteadyTime raw_subscription_time_{};
  SteadyTime static_subscription_time_{};
  std::size_t static_received_count_{0},static_reconnect_count_{0};
  std::size_t raw_received_count_{0}, raw_accepted_count_{0};
  std::size_t raw_rejected_stamp_count_{0};
  int64_t raw_last_source_stamp_{0};
  SteadyTime last_raw_forward_time_{}, last_raw_turning_time_{}, last_raw_rear_time_{};
  SteadyTime recovery_start_time_{};
  SteadyTime control_status_time_{};
  go2_ground_nav::RawNearFieldBounds raw_bounds_;
  double resolution_{0.15}, half_width_{8.0}, inflation_radius_{0.42};
  double free_height_{0.10}, obstacle_height_{0.30}, max_step_{0.10}, max_slope_{0.30};
  int slope_filter_radius_{0};
  double slope_filter_tolerance_{0.05};
  double sensor_offset_x_{0.22}, sensor_offset_y_{0.0};
  double max_speed_{0.20}, max_yaw_rate_{0.35}, lookahead_{0.60};
  double reverse_max_speed_{0.10};
  double reverse_distance_limit_{0.0};
  bool allow_reverse_{false}, reverse_tracking_{false};
  bool turning_use_planning_radius_{false};
  go2_ground_nav::ForwardTurnLatch forward_turn_;
  double goal_tolerance_{0.40}, frontier_buffer_{0.45};
  double raw_min_rel_z_{-0.42}, raw_max_rel_z_{0.25}, raw_min_range_{0.25};
  double raw_support_radius_{0.12};
  bool raw_reliable_qos_{false};
  double raw_max_source_age_{0.0};
  int sensor_queue_depth_{5};
  double callback_log_interval_{0.0};
  SteadyTime callback_log_time_{};
  CallbackTiming terrain_callback_timing_, raw_callback_timing_, fusion_callback_timing_;
  CallbackTiming plan_callback_timing_, control_callback_timing_;
  double raw_guard_radius_{2.5};
  double raw_obstacle_hold_seconds_{0.80};
  double global_path_max_age_{1.20}, global_lookahead_{2.0}, global_start_max_distance_{1.5};
  std::string global_path_topic_, static_terrain_topic_;
  bool global_mode_{false};
  bool competition_enabled_{false};
  bool recovery_enabled_{false}, recovery_active_{false}, recovery_attempted_{false}, recovery_failed_{false};
  double recovery_max_distance_{.40}, recovery_speed_{.06}, recovery_timeout_{8.0};
  double recovery_start_x_{0.}, recovery_start_y_{0.}, recovery_start_yaw_{0.};
  bool precise_inflation_{false};
  double robot_x_{0.0}, robot_y_{0.0}, robot_z_{0.0}, yaw_{0.0};
  double goal_x_{0.0}, goal_y_{0.0};
  int min_ground_hits_{2}, min_obstacle_hits_{2};
  bool have_odom_{false}, have_raw_{false}, ready_{false}, have_goal_{false};
  bool raw_forward_blocked_{false}, raw_turning_blocked_{false}, raw_rear_blocked_{false}, exact_path_{false};
  bool seen_raw_forward_{false}, seen_raw_turning_{false}, seen_raw_rear_{false};
  std::string last_control_status_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<Go2GridPlanner>());
  } catch (const std::exception& e) {
    RCLCPP_FATAL(rclcpp::get_logger("go2_grid_planner"), "Fatal: %s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}

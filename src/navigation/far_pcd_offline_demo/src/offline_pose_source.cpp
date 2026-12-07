#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/empty.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2_ros/transform_broadcaster.h"

class OfflinePoseSource : public rclcpp::Node
{
public:
  OfflinePoseSource()
  : Node("far_offline_pose_source")
  {
    frame_id_ = declare_parameter<std::string>("frame_id", "map");
    // 复用现有 RViz 配置中的机器人朝向坐标系，避免离线模式持续报告缺少 TF。
    child_frame_id_ = declare_parameter<std::string>("child_frame_id", "vehicle_heading_green");
    x_ = declare_parameter<double>("x", -17.04);
    y_ = declare_parameter<double>("y", -6.39);
    z_ = declare_parameter<double>("z", -0.19);
    yaw_deg_ = declare_parameter<double>("yaw_deg", -168.0);
    auto_move_ = declare_parameter<bool>("auto_move", true);
    update_rate_hz_ = std::max(1.0, declare_parameter<double>("update_rate_hz", 20.0));
    linear_speed_mps_ = std::max(0.0, declare_parameter<double>("linear_speed_mps", 0.60));
    vertical_speed_mps_ = std::max(0.0, declare_parameter<double>("vertical_speed_mps", 0.25));
    max_yaw_rate_degps_ = std::max(
      0.0, declare_parameter<double>("max_yaw_rate_degps", 120.0));
    waypoint_tolerance_ = std::max(
      0.01, declare_parameter<double>("waypoint_tolerance", 0.12));
    goal_tolerance_ = std::max(0.01, declare_parameter<double>("goal_tolerance", 0.30));
    waypoint_timeout_sec_ = std::max(
      0.1, declare_parameter<double>("waypoint_timeout_sec", 2.0));
    final_goal_topic_ = declare_parameter<std::string>(
      "final_goal_topic", "/far_offline/final_goal");
    preserve_z_on_initialpose_ = declare_parameter<bool>("preserve_z_on_initialpose", true);
    reset_graph_on_initialpose_ = declare_parameter<bool>("reset_graph_on_initialpose", true);
    trace_min_spacing_ = std::max(
      0.01, declare_parameter<double>("trace_min_spacing", 0.05));
    max_trace_points_ = static_cast<int>(std::max<int64_t>(
        10, declare_parameter<int>("max_trace_points", 20000)));

    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("/state_estimation", 10);
    trace_pub_ = create_publisher<nav_msgs::msg::Path>("/far_offline/robot_trace", 10);
    auto status_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    status_pub_ = create_publisher<std_msgs::msg::String>(
      "/far_offline/simulation_status", status_qos);
    reset_graph_pub_ = create_publisher<std_msgs::msg::Empty>("/reset_visibility_graph", 5);

    initial_pose_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "/initialpose", 10,
      std::bind(&OfflinePoseSource::onInitialPose, this, std::placeholders::_1));
    waypoint_sub_ = create_subscription<geometry_msgs::msg::PointStamped>(
      "/far_offline/way_point", 10,
      std::bind(&OfflinePoseSource::onWaypoint, this, std::placeholders::_1));
    goal_sub_ = create_subscription<geometry_msgs::msg::PointStamped>(
      final_goal_topic_, 10,
      std::bind(&OfflinePoseSource::onGoal, this, std::placeholders::_1));
    reach_goal_sub_ = create_subscription<std_msgs::msg::Bool>(
      "/far_reach_goal_status", 10,
      std::bind(&OfflinePoseSource::onReachGoal, this, std::placeholders::_1));
    auto_move_sub_ = create_subscription<std_msgs::msg::Bool>(
      "/far_offline/auto_move", 10,
      std::bind(&OfflinePoseSource::onAutoMove, this, std::placeholders::_1));

    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    const auto period = std::chrono::duration<double>(1.0 / update_rate_hz_);
    timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(period),
      std::bind(&OfflinePoseSource::onTimer, this));
    last_update_time_ = std::chrono::steady_clock::now();
    last_waypoint_time_ = last_update_time_;
    addTracePoint(true);

    RCLCPP_INFO(
      get_logger(),
      "FAR 增量仿真起点: x=%.3f y=%.3f z=%.3f yaw=%.1f deg；自动移动=%d 速度=%.2f m/s；最终目标=%s。",
      x_, y_, z_, yaw_deg_, auto_move_, linear_speed_mps_, final_goal_topic_.c_str());
  }

private:
  static constexpr double kPi = 3.14159265358979323846;

  static double normalizeAngleDeg(double angle)
  {
    while (angle > 180.0) {
      angle -= 360.0;
    }
    while (angle < -180.0) {
      angle += 360.0;
    }
    return angle;
  }

  void onInitialPose(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg)
  {
    x_ = msg->pose.pose.position.x;
    y_ = msg->pose.pose.position.y;
    if (!preserve_z_on_initialpose_) {
      z_ = msg->pose.pose.position.z;
    }
    const auto & q = msg->pose.pose.orientation;
    yaw_deg_ = std::atan2(
      2.0 * (q.w * q.z + q.x * q.y),
      1.0 - 2.0 * (q.y * q.y + q.z * q.z)) * 180.0 / kPi;
    have_goal_ = false;
    have_waypoint_ = false;
    goal_reached_ = false;
    trace_.clear();
    addTracePoint(true);
    if (reset_graph_on_initialpose_) {
      reset_graph_pub_->publish(std_msgs::msg::Empty());
    }
    RCLCPP_INFO(
      get_logger(),
      "已更新 FAR 增量仿真起点: x=%.3f y=%.3f z=%.3f yaw=%.1f deg；请重新设置 Goalpoint。",
      x_, y_, z_, yaw_deg_);
  }

  void onWaypoint(const geometry_msgs::msg::PointStamped::SharedPtr msg)
  {
    waypoint_x_ = msg->point.x;
    waypoint_y_ = msg->point.y;
    waypoint_z_ = msg->point.z;
    have_waypoint_ = true;
    last_waypoint_time_ = std::chrono::steady_clock::now();
  }

  void onGoal(const geometry_msgs::msg::PointStamped::SharedPtr msg)
  {
    goal_x_ = msg->point.x;
    goal_y_ = msg->point.y;
    goal_z_ = msg->point.z;
    have_goal_ = true;
    have_waypoint_ = false;
    goal_reached_ = false;
    RCLCPP_INFO(
      get_logger(), "收到离线仿真目标: x=%.3f y=%.3f z=%.3f，等待全局路线短前视点。",
      goal_x_, goal_y_, goal_z_);
  }

  void onReachGoal(const std_msgs::msg::Bool::SharedPtr msg)
  {
    if (!msg->data || !have_goal_ || goal_reached_) {
      return;
    }

    const double final_distance = distanceTo(goal_x_, goal_y_, goal_z_);
    if (final_distance <= goal_tolerance_) {
      goal_reached_ = true;
      have_waypoint_ = false;
      RCLCPP_INFO(
        get_logger(),
        "FAR 已报告到达且距最终目标 %.3f m，虚拟机器狗完成本次导航。",
        final_distance);
      return;
    }

    // 当前运动由静态 A* 短前视点驱动。FAR 的 reach=true 只表示其诊断路径到达，
    // 不能再清除适配器航点，否则会在每个阶段制造一次无意义的启停。
    RCLCPP_DEBUG(
      get_logger(),
      "忽略 FAR 阶段到达信号：距静态全局终点仍有 %.3f m。",
      final_distance);
  }

  void onAutoMove(const std_msgs::msg::Bool::SharedPtr msg)
  {
    auto_move_ = msg->data;
    RCLCPP_INFO(get_logger(), "FAR 离线自动移动已%s。", auto_move_ ? "启用" : "暂停");
  }

  double distanceTo(double target_x, double target_y, double target_z) const
  {
    return std::sqrt(
      (target_x - x_) * (target_x - x_) +
      (target_y - y_) * (target_y - y_) +
      (target_z - z_) * (target_z - z_));
  }

  bool updateMotion(double dt)
  {
    if (!auto_move_ || !have_goal_ || !have_waypoint_ || goal_reached_) {
      return false;
    }

    const auto waypoint_age = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - last_waypoint_time_).count();
    if (waypoint_age > waypoint_timeout_sec_) {
      return false;
    }

    const double dx = waypoint_x_ - x_;
    const double dy = waypoint_y_ - y_;
    const double dz = waypoint_z_ - z_;
    const double distance_xy = std::hypot(dx, dy);
    bool moved = false;

    if (distance_xy > waypoint_tolerance_ && linear_speed_mps_ > 0.0) {
      const double step = std::min(distance_xy, linear_speed_mps_ * dt);
      x_ += dx / distance_xy * step;
      y_ += dy / distance_xy * step;
      moved = step > 0.0;

      const double desired_yaw = std::atan2(dy, dx) * 180.0 / kPi;
      const double yaw_error = normalizeAngleDeg(desired_yaw - yaw_deg_);
      const double yaw_step = std::clamp(
        yaw_error, -max_yaw_rate_degps_ * dt, max_yaw_rate_degps_ * dt);
      yaw_deg_ = normalizeAngleDeg(yaw_deg_ + yaw_step);
    }

    if (std::abs(dz) > waypoint_tolerance_ && vertical_speed_mps_ > 0.0) {
      const double z_step = std::min(std::abs(dz), vertical_speed_mps_ * dt);
      z_ += std::copysign(z_step, dz);
      moved = true;
    }

    if (have_goal_ && distanceTo(goal_x_, goal_y_, goal_z_) <= goal_tolerance_) {
      goal_reached_ = true;
      have_waypoint_ = false;
      RCLCPP_INFO(get_logger(), "虚拟机器狗已进入目标容差范围并停止。");
    }
    return moved;
  }

  void addTracePoint(bool force)
  {
    if (!force && !trace_.empty()) {
      const auto & last = trace_.back().pose.position;
      if (std::hypot(x_ - last.x, y_ - last.y) < trace_min_spacing_) {
        return;
      }
    }
    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = frame_id_;
    pose.pose.position.x = x_;
    pose.pose.position.y = y_;
    pose.pose.position.z = z_;
    trace_.push_back(pose);
    if (static_cast<int>(trace_.size()) > max_trace_points_) {
      trace_.erase(trace_.begin(), trace_.begin() + (trace_.size() - max_trace_points_));
    }
  }

  std::string currentStatus() const
  {
    if (!auto_move_) {
      return "PAUSED: 自动移动已暂停";
    }
    if (!have_goal_) {
      return "WAITING_FOR_GOAL: 请在 RViz 设置 Goalpoint";
    }
    if (goal_reached_) {
      return "GOAL_REACHED: 已到达目标";
    }
    if (!have_waypoint_) {
      return "WAITING_FOR_GUIDE_WAYPOINT: 静态 A* 尚未输出短前视点";
    }
    const double waypoint_age = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - last_waypoint_time_).count();
    if (waypoint_age > waypoint_timeout_sec_) {
      return "WAYPOINT_TIMEOUT: 全局路线短前视点超时，虚拟机器狗已停止";
    }
    if (distanceTo(waypoint_x_, waypoint_y_, waypoint_z_) <= waypoint_tolerance_) {
      return "WAITING_FOR_GUIDE_UPDATE: 已到当前短前视点，等待全局路线推进";
    }
    return "MOVING: 正在跟随静态 A* 短前视点；FAR 可见图同步用于诊断";
  }

  void onTimer()
  {
    const auto steady_now = std::chrono::steady_clock::now();
    const double dt = std::clamp(
      std::chrono::duration<double>(steady_now - last_update_time_).count(), 0.0, 0.25);
    last_update_time_ = steady_now;
    if (updateMotion(dt)) {
      addTracePoint(false);
    }

    const auto stamp = now();
    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, yaw_deg_ * kPi / 180.0);

    nav_msgs::msg::Odometry odom;
    odom.header.stamp = stamp;
    odom.header.frame_id = frame_id_;
    odom.child_frame_id = child_frame_id_;
    odom.pose.pose.position.x = x_;
    odom.pose.pose.position.y = y_;
    odom.pose.pose.position.z = z_;
    odom.pose.pose.orientation.x = q.x();
    odom.pose.pose.orientation.y = q.y();
    odom.pose.pose.orientation.z = q.z();
    odom.pose.pose.orientation.w = q.w();
    odom_pub_->publish(odom);

    geometry_msgs::msg::TransformStamped transform;
    transform.header = odom.header;
    transform.child_frame_id = child_frame_id_;
    transform.transform.translation.x = x_;
    transform.transform.translation.y = y_;
    transform.transform.translation.z = z_;
    transform.transform.rotation = odom.pose.pose.orientation;
    tf_broadcaster_->sendTransform(transform);

    nav_msgs::msg::Path path;
    path.header.frame_id = frame_id_;
    path.header.stamp = stamp;
    path.poses = trace_;
    for (auto & pose : path.poses) {
      pose.header = path.header;
    }
    trace_pub_->publish(path);

    if ((stamp - last_status_publish_time_).seconds() >= 0.5) {
      std_msgs::msg::String status;
      status.data = currentStatus();
      status_pub_->publish(status);
      last_status_publish_time_ = stamp;
    }
  }

  std::string frame_id_;
  std::string child_frame_id_;
  std::string final_goal_topic_;
  double x_{0.0};
  double y_{0.0};
  double z_{0.0};
  double yaw_deg_{0.0};
  double waypoint_x_{0.0};
  double waypoint_y_{0.0};
  double waypoint_z_{0.0};
  double goal_x_{0.0};
  double goal_y_{0.0};
  double goal_z_{0.0};
  bool auto_move_{true};
  bool have_goal_{false};
  bool have_waypoint_{false};
  bool goal_reached_{false};
  bool preserve_z_on_initialpose_{true};
  bool reset_graph_on_initialpose_{true};
  double update_rate_hz_{20.0};
  double linear_speed_mps_{0.60};
  double vertical_speed_mps_{0.25};
  double max_yaw_rate_degps_{120.0};
  double waypoint_tolerance_{0.12};
  double goal_tolerance_{0.30};
  double waypoint_timeout_sec_{2.0};
  double trace_min_spacing_{0.05};
  int max_trace_points_{20000};
  std::vector<geometry_msgs::msg::PoseStamped> trace_;
  std::chrono::steady_clock::time_point last_update_time_;
  std::chrono::steady_clock::time_point last_waypoint_time_;
  rclcpp::Time last_status_publish_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr trace_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr reset_graph_pub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initial_pose_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr waypoint_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr goal_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr reach_goal_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr auto_move_sub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<OfflinePoseSource>());
  rclcpp::shutdown();
  return 0;
}

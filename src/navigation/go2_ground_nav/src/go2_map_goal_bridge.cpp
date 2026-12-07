#include <geometry_msgs/msg/point_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>

#include <chrono>
#include <cmath>
#include <memory>
#include <string>

// RViz Publish Point reports the clicked floor Z. The prebuilt-map planner
// expects the MID-360 reference height instead. Only a fresh, localized map
// pose may provide that height; this bridge never publishes motion commands.
class Go2MapGoalBridge : public rclcpp::Node {
 public:
  Go2MapGoalBridge() : Node("go2_map_goal_bridge") {
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        "/state_estimation", rclcpp::SensorDataQoS(),
        [this](nav_msgs::msg::Odometry::SharedPtr msg) {
          if (normalize(msg->header.frame_id) != "map" ||
              !std::isfinite(msg->pose.pose.position.z)) return;
          pose_z_ = msg->pose.pose.position.z;
          odom_time_ = std::chrono::steady_clock::now();
          have_odom_ = true;
        });
    ready_sub_ = create_subscription<std_msgs::msg::Bool>(
        "/localization_ready", 10,
        [this](std_msgs::msg::Bool::SharedPtr msg) {
          ready_ = msg->data;
          ready_time_ = std::chrono::steady_clock::now();
        });
    terrain_status_sub_ = create_subscription<std_msgs::msg::String>(
        "/far_pcd_terrain_adapter/status", 10,
        [this](std_msgs::msg::String::SharedPtr msg) {
          // The global route cannot start without a PCD surface under the robot.
          // A previously failed click must not become a delayed motion request
          // when localization later moves to a different map layer.
          terrain_ready_ = msg->data.compare(0, 13, "TERRAIN_READY") == 0;
          terrain_time_ = std::chrono::steady_clock::now();
        });
    click_sub_ = create_subscription<geometry_msgs::msg::PointStamped>(
        "/go2_ground_nav/clicked_goal", 10,
        [this](geometry_msgs::msg::PointStamped::SharedPtr msg) { onClick(*msg); });
    goal_pub_ = create_publisher<geometry_msgs::msg::PointStamped>(
        "/far_pcd_terrain_adapter/raw_goal", 10);
    status_pub_ = create_publisher<std_msgs::msg::String>(
        "/go2_ground_nav/goal_click_status",
        rclcpp::QoS(1).reliable().transient_local());
  }

 private:
  using SteadyTime = std::chrono::steady_clock::time_point;
  static std::string normalize(std::string frame) {
    if (!frame.empty() && frame.front() == '/') frame.erase(0, 1);
    return frame;
  }
  static double age(SteadyTime time) {
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - time).count();
  }
  void report(const std::string& value) {
    std_msgs::msg::String status;
    status.data = value;
    status_pub_->publish(status);
    if (value.compare(0, 8, "REJECTED") == 0) {
      RCLCPP_WARN(get_logger(), "%s", value.c_str());
    } else {
      RCLCPP_INFO(get_logger(), "%s", value.c_str());
    }
  }
  void onClick(const geometry_msgs::msg::PointStamped& click) {
    if (normalize(click.header.frame_id) != "map" ||
        !std::isfinite(click.point.x) || !std::isfinite(click.point.y) ||
        !ready_ || age(ready_time_) > 0.75 || !have_odom_ || age(odom_time_) > 0.5) {
      report("REJECTED_NO_FRESH_MAP_LOCALIZATION");
      return;
    }
    if (!terrain_ready_ || age(terrain_time_) > 1.0) {
      report("REJECTED_STATIC_GROUND_NOT_READY: check PCD floor alignment and retry click");
      return;
    }
    geometry_msgs::msg::PointStamped goal;
    goal.header.frame_id = "map";
    goal.header.stamp = now();
    goal.point.x = click.point.x;
    goal.point.y = click.point.y;
    goal.point.z = pose_z_;
    goal_pub_->publish(goal);
    report("ACCEPTED_FOR_GLOBAL_ROUTE_VALIDATION x=" + std::to_string(goal.point.x) +
           " y=" + std::to_string(goal.point.y));
  }

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr ready_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr terrain_status_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr click_sub_;
  rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr goal_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  SteadyTime odom_time_{}, ready_time_{}, terrain_time_{};
  double pose_z_{0.0};
  bool have_odom_{false}, ready_{false}, terrain_ready_{false};
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Go2MapGoalBridge>());
  rclcpp::shutdown();
  return 0;
}

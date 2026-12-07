#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/int8.hpp>
#include <std_msgs/msg/string.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <chrono>
#include <sstream>
#include <string>

using namespace std::chrono_literals;

class NavigationChainMonitor : public rclcpp::Node
{
public:
  NavigationChainMonitor()
  : Node("navigation_chain_monitor")
  {
    declare_parameter<double>("timeout_sec", 2.0);
    declare_parameter<std::string>("status_topic", "/ndt_localizer/navigation_chain_status");
    get_parameter("timeout_sec", timeout_sec_);
    get_parameter("status_topic", status_topic_);

    goal_sub_ = create_subscription<geometry_msgs::msg::PointStamped>(
      "/goal_point", 10, [this](geometry_msgs::msg::PointStamped::SharedPtr) {mark(goal_);});
    waypoint_sub_ = create_subscription<geometry_msgs::msg::PointStamped>(
      "/way_point", 10, [this](geometry_msgs::msg::PointStamped::SharedPtr) {mark(waypoint_);});
    path_sub_ = create_subscription<nav_msgs::msg::Path>(
      "/path", 10, [this](nav_msgs::msg::Path::SharedPtr) {mark(path_);});
    free_paths_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      "/free_paths", rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::PointCloud2::SharedPtr) {mark(free_paths_);});
    cmd_raw_sub_ = create_subscription<geometry_msgs::msg::TwistStamped>(
      "/cmd_vel_raw", 10, [this](geometry_msgs::msg::TwistStamped::SharedPtr) {mark(cmd_raw_);});
    cmd_sub_ = create_subscription<geometry_msgs::msg::TwistStamped>(
      "/cmd_vel", 10, [this](geometry_msgs::msg::TwistStamped::SharedPtr) {mark(cmd_);});
    stop_sub_ = create_subscription<std_msgs::msg::Int8>(
      "/stop", 10, [this](std_msgs::msg::Int8::SharedPtr msg) {
        stop_value_ = msg->data;
        mark(stop_);
      });
    ready_sub_ = create_subscription<std_msgs::msg::Bool>(
      "/localization_ready", 10, [this](std_msgs::msg::Bool::SharedPtr msg) {
        localization_ready_ = msg->data;
        mark(ready_);
      });
    gate_status_sub_ = create_subscription<std_msgs::msg::String>(
      "/localization_gate/status", 10, [this](std_msgs::msg::String::SharedPtr msg) {
        gate_status_text_ = msg->data;
        mark(gate_status_);
      });
    viz_path_sub_ = create_subscription<visualization_msgs::msg::Marker>(
      "/viz_path_topic", 10, [this](visualization_msgs::msg::Marker::SharedPtr) {mark(viz_path_);});
    viz_graph_sub_ = create_subscription<visualization_msgs::msg::MarkerArray>(
      "/viz_graph_topic", 10, [this](visualization_msgs::msg::MarkerArray::SharedPtr) {mark(viz_graph_);});

    status_pub_ = create_publisher<std_msgs::msg::String>(status_topic_, 10);
    timer_ = create_wall_timer(1s, std::bind(&NavigationChainMonitor::timerCallback, this));
  }

private:
  struct TopicState
  {
    bool seen{false};
    rclcpp::Time last;
    rclcpp::Time previous;
    double hz{0.0};
  };

  void mark(TopicState & state)
  {
    const auto t = now();
    if (state.seen) {
      const double dt = (t - state.last).seconds();
      if (dt > 1e-6) {
        state.hz = 1.0 / dt;
      }
      state.previous = state.last;
    }
    state.last = t;
    state.seen = true;
  }

  bool fresh(const TopicState & state) const
  {
    return state.seen && (now() - state.last).seconds() <= timeout_sec_;
  }

  std::string statusText(const std::string & name, const TopicState & state) const
  {
    std::ostringstream ss;
    ss << name << ": ";
    if (!state.seen) {
      ss << "MISSING";
    } else if (fresh(state)) {
      ss << "OK, " << state.hz << "Hz";
    } else {
      ss << "STALE, age=" << (now() - state.last).seconds() << "s";
    }
    return ss.str();
  }

  std::string diagnosis() const
  {
    if (!localization_ready_) {
      return "blocked before localization: wait for /localization_ready=true";
    }
    if (!fresh(goal_)) {
      return "waiting for Goalpoint on /goal_point";
    }
    if (!fresh(waypoint_)) {
      return "goal_point present but /way_point missing: check FAR planner input /state_estimation and /ndt_localizer/planner_terrain_map";
    }
    if (!fresh(path_)) {
      return "way_point present but /path missing: check local planner inputs /state_estimation /registered_scan /terrain_map";
    }
    if (!fresh(cmd_raw_)) {
      return "path present but /cmd_vel_raw missing: check pathFollower autonomy mode, Resume Navigation, joystick state";
    }
    if (!fresh(cmd_)) {
      return "cmd_vel_raw present but /cmd_vel missing: command gate is blocking or not running";
    }
    if (stop_value_ == 15) {
      return "cmd_vel present but /stop=15: safety stop still active";
    }
    return "navigation chain looks connected";
  }

  void timerCallback()
  {
    std_msgs::msg::String out;
    std::ostringstream ss;
    ss << statusText("goal_point", goal_) << ", "
       << statusText("way_point", waypoint_) << ", "
       << statusText("viz_path", viz_path_) << ", "
       << statusText("viz_graph", viz_graph_) << ", "
       << statusText("path", path_) << ", "
       << statusText("free_paths", free_paths_) << ", "
       << statusText("cmd_vel_raw", cmd_raw_) << ", "
       << statusText("cmd_vel", cmd_) << ", "
       << statusText("stop", stop_) << ", stop_value=" << stop_value_
       << ", localization_ready=" << localization_ready_
       << ", gate_status=" << gate_status_text_
       << ", diagnosis: " << diagnosis();
    out.data = ss.str();
    status_pub_->publish(out);
  }

  double timeout_sec_{2.0};
  int stop_value_{0};
  bool localization_ready_{false};
  std::string status_topic_;
  std::string gate_status_text_{"UNKNOWN"};
  TopicState goal_;
  TopicState waypoint_;
  TopicState path_;
  TopicState free_paths_;
  TopicState cmd_raw_;
  TopicState cmd_;
  TopicState stop_;
  TopicState ready_;
  TopicState gate_status_;
  TopicState viz_path_;
  TopicState viz_graph_;

  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr goal_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr waypoint_sub_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr free_paths_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_raw_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_sub_;
  rclcpp::Subscription<std_msgs::msg::Int8>::SharedPtr stop_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr ready_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr gate_status_sub_;
  rclcpp::Subscription<visualization_msgs::msg::Marker>::SharedPtr viz_path_sub_;
  rclcpp::Subscription<visualization_msgs::msg::MarkerArray>::SharedPtr viz_graph_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<NavigationChainMonitor>());
  rclcpp::shutdown();
  return 0;
}

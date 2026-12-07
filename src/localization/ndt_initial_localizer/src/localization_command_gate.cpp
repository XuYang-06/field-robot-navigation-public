#include <geometry_msgs/msg/twist_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joy.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/int8.hpp>
#include <std_msgs/msg/string.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <string>

using namespace std::chrono_literals;

class LocalizationCommandGate : public rclcpp::Node
{
public:
  LocalizationCommandGate()
  : Node("localization_command_gate")
  {
    declare_parameter<std::string>("ready_topic", "/localization_ready");
    declare_parameter<std::string>("cmd_vel_in", "/cmd_vel_raw");
    declare_parameter<std::string>("cmd_vel_out", "/cmd_vel");
    declare_parameter<std::string>("stop_topic", "/stop");
    declare_parameter<double>("stop_publish_rate", 5.0);
    declare_parameter<bool>("gate.block_autonomous_before_localized", true);
    declare_parameter<bool>("gate.allow_manual_before_localized", false);
    declare_parameter<int>("gate.manual_joy_axis_linear", 4);
    declare_parameter<int>("gate.manual_joy_axis_angular", 3);
    declare_parameter<double>("gate.manual_joy_threshold", 0.05);
    declare_parameter<double>("gate.manual_joy_timeout", 0.5);
    // A continuously published health signal can use this timeout to make the
    // command gate fail closed when its publisher dies.  Zero preserves the
    // original latched-Bool behaviour used by the static-map localizer.
    declare_parameter<double>("gate.ready_timeout", 0.0);
    declare_parameter<std::string>("gate.status", "/localization_gate/status");

    get_parameter("ready_topic", ready_topic_);
    get_parameter("cmd_vel_in", cmd_vel_in_);
    get_parameter("cmd_vel_out", cmd_vel_out_);
    get_parameter("stop_topic", stop_topic_);
    get_parameter("stop_publish_rate", stop_publish_rate_);
    get_parameter("gate.block_autonomous_before_localized", block_autonomous_before_localized_);
    get_parameter("gate.allow_manual_before_localized", allow_manual_before_localized_);
    get_parameter("gate.manual_joy_axis_linear", manual_joy_axis_linear_);
    get_parameter("gate.manual_joy_axis_angular", manual_joy_axis_angular_);
    get_parameter("gate.manual_joy_threshold", manual_joy_threshold_);
    get_parameter("gate.manual_joy_timeout", manual_joy_timeout_);
    get_parameter("gate.ready_timeout", ready_timeout_);
    get_parameter("gate.status", status_topic_);

    ready_sub_ = create_subscription<std_msgs::msg::Bool>(
      ready_topic_, 10, std::bind(&LocalizationCommandGate::readyCallback, this, std::placeholders::_1));
    cmd_sub_ = create_subscription<geometry_msgs::msg::TwistStamped>(
      cmd_vel_in_, 10, std::bind(&LocalizationCommandGate::cmdCallback, this, std::placeholders::_1));
    joy_sub_ = create_subscription<sensor_msgs::msg::Joy>(
      "/joy", 10, std::bind(&LocalizationCommandGate::joyCallback, this, std::placeholders::_1));

    cmd_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>(cmd_vel_out_, 10);
    stop_pub_ = create_publisher<std_msgs::msg::Int8>(stop_topic_, 10);
    status_pub_ = create_publisher<std_msgs::msg::String>(status_topic_, 10);

    const auto period = std::chrono::milliseconds(
      static_cast<int>(1000.0 / std::max(0.5, stop_publish_rate_)));
    timer_ = create_wall_timer(period, std::bind(&LocalizationCommandGate::timerCallback, this));
    RCLCPP_INFO(
      get_logger(),
      "Command gate waiting for %s; block_before_localized=%d allow_manual_before_localized=%d",
      ready_topic_.c_str(), block_autonomous_before_localized_, allow_manual_before_localized_);
  }

private:
  void readyCallback(const std_msgs::msg::Bool::SharedPtr msg)
  {
    ready_ = msg->data;
    ready_received_ = true;
    last_ready_time_ = now();
  }

  void cmdCallback(const geometry_msgs::msg::TwistStamped::SharedPtr msg)
  {
    if (commandsAllowed()) {
      cmd_pub_->publish(*msg);
    }
  }

  void joyCallback(const sensor_msgs::msg::Joy::SharedPtr msg)
  {
    const bool linear_active =
      manual_joy_axis_linear_ >= 0 &&
      manual_joy_axis_linear_ < static_cast<int>(msg->axes.size()) &&
      std::abs(msg->axes[manual_joy_axis_linear_]) > manual_joy_threshold_;
    const bool angular_active =
      manual_joy_axis_angular_ >= 0 &&
      manual_joy_axis_angular_ < static_cast<int>(msg->axes.size()) &&
      std::abs(msg->axes[manual_joy_axis_angular_]) > manual_joy_threshold_;
    if (linear_active || angular_active) {
      last_manual_joy_time_ = now();
      have_manual_joy_ = true;
    }
  }

  bool manualActive()
  {
    if (!have_manual_joy_) {
      return false;
    }
    return (now() - last_manual_joy_time_).seconds() <= manual_joy_timeout_;
  }

  bool commandsAllowed()
  {
    if (readySignalFreshAndTrue()) {
      return true;
    }
    if (!block_autonomous_before_localized_) {
      return true;
    }
    return allow_manual_before_localized_ && manualActive();
  }

  bool readySignalFreshAndTrue() const
  {
    if (!ready_) {
      return false;
    }
    if (ready_timeout_ <= 0.0) {
      return true;
    }
    return ready_received_ &&
           (now() - last_ready_time_).seconds() <= ready_timeout_;
  }

  void timerCallback()
  {
    std_msgs::msg::Int8 safety_stop;
    safety_stop.data = commandsAllowed() ? 0 : 15;
    stop_pub_->publish(safety_stop);

    publishGateStatus();

    if (commandsAllowed()) {return;}

    geometry_msgs::msg::TwistStamped stop;
    stop.header.stamp = now();
    stop.header.frame_id = "vehicle";
    cmd_pub_->publish(stop);
  }

  void publishGateStatus()
  {
    std::string text;
    if (readySignalFreshAndTrue()) {
      text = "READY_PASSING_COMMANDS";
    } else if (ready_ && ready_timeout_ > 0.0) {
      text = "BLOCKED_READY_HEARTBEAT_TIMEOUT";
    } else if (commandsAllowed()) {
      text = "NOT_LOCALIZED_MANUAL_ALLOWED";
    } else {
      text = "BLOCKED_WAITING_FOR_LOCALIZATION";
    }
    if (text == last_status_) {
      return;
    }
    last_status_ = text;
    std_msgs::msg::String msg;
    msg.data = text;
    status_pub_->publish(msg);
    RCLCPP_INFO(get_logger(), "%s", text.c_str());
  }

  bool ready_{false};
  bool ready_received_{false};
  bool block_autonomous_before_localized_{true};
  bool allow_manual_before_localized_{false};
  bool have_manual_joy_{false};
  double stop_publish_rate_{5.0};
  double manual_joy_threshold_{0.05};
  double manual_joy_timeout_{0.5};
  double ready_timeout_{0.0};
  int manual_joy_axis_linear_{4};
  int manual_joy_axis_angular_{3};
  std::string ready_topic_;
  std::string cmd_vel_in_;
  std::string cmd_vel_out_;
  std::string stop_topic_;
  std::string status_topic_;
  std::string last_status_;
  rclcpp::Time last_manual_joy_time_;
  rclcpp::Time last_ready_time_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr ready_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_sub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::Int8>::SharedPtr stop_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LocalizationCommandGate>());
  rclcpp::shutdown();
  return 0;
}

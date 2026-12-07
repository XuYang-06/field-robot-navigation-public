#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/int8.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <unitree_api/msg/request.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <string>

// The upstream SportClient header sets #pragma pack(1) without restoring it.
// Keep that layout local to the header or rclcpp types get the wrong ABI.
#pragma pack(push)
#include <common/ros2_sport_client.h>
#pragma pack(pop)

using namespace std::chrono_literals;

class Go2SportCommandGate : public rclcpp::Node {
 public:
  Go2SportCommandGate() : Node("go2_sport_command_gate") {
    enable_motion_ = declare_parameter<bool>("enable_motion", false);
    expected_existing_sport_publishers_ =
        declare_parameter<int>("expected_existing_sport_publishers", -1);
    max_speed_ = declare_parameter<double>("max_speed", 0.20);
    max_yaw_rate_ = declare_parameter<double>("max_yaw_rate", 0.35);
    const double publish_rate_hz = declare_parameter<double>("publish_rate_hz", 10.0);
    if (!std::isfinite(max_speed_) || max_speed_ <= 0.0 || max_speed_ > 0.80 ||
        !std::isfinite(max_yaw_rate_) || max_yaw_rate_ <= 0.0 || max_yaw_rate_ > 1.00 ||
        !std::isfinite(publish_rate_hz) ||
        publish_rate_hz < 10.0 || publish_rate_hz > 100.0) {
      throw std::invalid_argument("unsafe Go2 speed limits");
    }
    if (enable_motion_ && expected_existing_sport_publishers_ < 0) {
      throw std::invalid_argument(
          "motion requires explicitly acknowledged existing Sport publisher count");
    }
    cmd_sub_ = create_subscription<geometry_msgs::msg::TwistStamped>(
        "/go2_ground_nav/cmd_vel_raw", 10,
        std::bind(&Go2SportCommandGate::onCommand, this, std::placeholders::_1));
    ready_sub_ = create_subscription<std_msgs::msg::Bool>(
        "/localization_ready", 10,
        std::bind(&Go2SportCommandGate::onReady, this, std::placeholders::_1));
    raw_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        "/utlidar/transformed_cloud", rclcpp::SensorDataQoS(),
        std::bind(&Go2SportCommandGate::onRaw, this, std::placeholders::_1));
    terrain_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        "/terrain_map", rclcpp::SensorDataQoS(),
        std::bind(&Go2SportCommandGate::onTerrain, this, std::placeholders::_1));
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        "/state_estimation", rclcpp::SensorDataQoS(),
        std::bind(&Go2SportCommandGate::onOdom, this, std::placeholders::_1));
    stop_sub_ = create_subscription<std_msgs::msg::Int8>(
        "/stop", 10, std::bind(&Go2SportCommandGate::onStop, this, std::placeholders::_1));
    reset_service_ = create_service<std_srvs::srv::Trigger>(
        "/go2_ground_nav/reset_stop_latch",
        std::bind(&Go2SportCommandGate::resetStop, this,
                  std::placeholders::_1, std::placeholders::_2));
    status_pub_ = create_publisher<std_msgs::msg::String>("/go2_ground_nav/gate_status", 5);
    // Never publish the generic /cmd_vel: an unrelated bridge could forward it
    // to Go2 and create a second, unmonitored motion path.
    final_cmd_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>(
        "/go2_ground_nav/cmd_vel_gated", 5);
    // Shadow mode must not even advertise a Go2 Sport publisher.
    if (enable_motion_) {
      sport_pub_ = create_publisher<unitree_api::msg::Request>("/api/sport/request", 10);
      RCLCPP_WARN(get_logger(),
                  "GO2 SPORT OUTPUT ENABLED; expecting %d pre-existing publishers plus this gate",
                  expected_existing_sport_publishers_);
    } else {
      RCLCPP_INFO(get_logger(), "Shadow mode: no /api/sport/request publisher created");
    }
    // The upstream pathFollower sends Sport at 50 Hz. Repeat a fresh, checked
    // command at the requested cadence; repeating it never refreshes its age.
    timer_ = create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::duration<double>(1.0 / publish_rate_hz)),
        std::bind(&Go2SportCommandGate::tick, this));
    RCLCPP_INFO(get_logger(), "Sport output cadence: %.1f Hz", publish_rate_hz);
  }

 private:
  using SteadyTime = std::chrono::steady_clock::time_point;
  static double age(SteadyTime then) {
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - then).count();
  }

  void onCommand(const geometry_msgs::msg::TwistStamped::SharedPtr msg) {
    if (msg->header.frame_id != "vehicle") return;
    const auto& t = msg->twist;
    if (!std::isfinite(t.linear.x) || !std::isfinite(t.linear.y) ||
        !std::isfinite(t.angular.z)) return;
    command_ = *msg;
    command_time_ = std::chrono::steady_clock::now();
    have_command_ = true;
  }

  void onReady(const std_msgs::msg::Bool::SharedPtr msg) {
    ready_ = msg->data;
    ready_time_ = std::chrono::steady_clock::now();
  }

  void onRaw(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
    if (msg->header.frame_id == "body" || msg->header.frame_id == "/body") {
      raw_time_ = std::chrono::steady_clock::now();
      have_raw_ = true;
    }
  }

  void onTerrain(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
    if (msg->header.frame_id == "map" || msg->header.frame_id == "/map") {
      terrain_time_ = std::chrono::steady_clock::now();
      have_terrain_ = true;
    }
  }

  void onOdom(const nav_msgs::msg::Odometry::SharedPtr msg) {
    if (msg->header.frame_id == "map" || msg->header.frame_id == "camera_init" ||
        msg->header.frame_id == "/map" || msg->header.frame_id == "/camera_init") {
      odom_time_ = std::chrono::steady_clock::now();
      have_odom_ = true;
    }
  }

  void onStop(const std_msgs::msg::Int8::SharedPtr msg) {
    if (msg->data != 0) {
      if (!stop_latched_) {
        RCLCPP_ERROR(get_logger(), "/stop asserted; latched until explicit reset service");
      }
      stop_latched_ = true;
    }
  }

  bool sourcesFresh() const {
    return ready_ && age(ready_time_) <= 0.75 &&
           have_raw_ && age(raw_time_) <= 0.5 &&
           have_terrain_ && age(terrain_time_) <= 1.2 &&
           have_odom_ && age(odom_time_) <= 0.5;
  }

  void resetStop(const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                 std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
    if (!sourcesFresh()) {
      response->success = false;
      response->message = "inputs not healthy; cannot reset stop latch";
      return;
    }
    stop_latched_ = false;
    response->success = true;
    response->message = "stop latch reset; motion still requires fresh valid command";
  }

  void tick() {
    std::string status = "STOP_SHADOW_MODE";
    bool moving_allowed = false;
    if (enable_motion_) {
      if (stop_latched_) status = "STOP_LATCHED";
      else if (!sourcesFresh()) status = "STOP_INPUT_STALE_OR_NOT_READY";
      else if (!have_command_ || age(command_time_) > 0.35) status = "STOP_COMMAND_STALE";
      else if (count_publishers(sport_pub_->get_topic_name()) !=
               static_cast<std::size_t>(expected_existing_sport_publishers_ + 1)) {
        status = "STOP_SPORT_PUBLISHER_COUNT_CHANGED";
      } else if (count_subscribers(sport_pub_->get_topic_name()) == 0) {
        status = "STOP_NO_GO2_SPORT_SUBSCRIBER";
      } else if (std::hypot(command_.twist.linear.x, command_.twist.linear.y) > max_speed_ + 1e-6 ||
               std::abs(command_.twist.angular.z) > max_yaw_rate_ + 1e-6) {
        status = "STOP_COMMAND_EXCEEDS_LIMIT";
      } else {
        status = "READY";
        moving_allowed = true;
      }
    }
    geometry_msgs::msg::TwistStamped output;
    output.header.stamp = now();
    output.header.frame_id = "vehicle";
    if (moving_allowed) output.twist = command_.twist;
    final_cmd_pub_->publish(output);
    if (sport_pub_) {
      unitree_api::msg::Request request;
      if (moving_allowed &&
          (std::abs(output.twist.linear.x) > 1e-4 ||
           std::abs(output.twist.linear.y) > 1e-4 ||
           std::abs(output.twist.angular.z) > 1e-4)) {
        sport_.Move(request, static_cast<float>(output.twist.linear.x),
                    static_cast<float>(output.twist.linear.y),
                    static_cast<float>(output.twist.angular.z));
      } else {
        sport_.StopMove(request);
        request.parameter.clear();
      }
      sport_pub_->publish(request);
    }
    if (status != last_status_ || age(status_time_) >= 1.0) {
      std_msgs::msg::String message;
      message.data = status;
      status_pub_->publish(message);
      if (status != last_status_) RCLCPP_INFO(get_logger(), "%s", status.c_str());
      last_status_ = status;
      status_time_ = std::chrono::steady_clock::now();
    }
  }

  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr ready_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr raw_sub_, terrain_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<std_msgs::msg::Int8>::SharedPtr stop_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_service_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr final_cmd_pub_;
  rclcpp::Publisher<unitree_api::msg::Request>::SharedPtr sport_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  SportClient sport_;
  geometry_msgs::msg::TwistStamped command_;
  SteadyTime command_time_{}, ready_time_{}, raw_time_{}, terrain_time_{}, odom_time_{};
  SteadyTime status_time_{};
  bool enable_motion_{false}, ready_{false}, stop_latched_{false};
  bool have_command_{false}, have_raw_{false}, have_terrain_{false}, have_odom_{false};
  int expected_existing_sport_publishers_{-1};
  double max_speed_{0.20}, max_yaw_rate_{0.35};
  std::string last_status_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<Go2SportCommandGate>());
  } catch (const std::exception& e) {
    RCLCPP_FATAL(rclcpp::get_logger("go2_sport_command_gate"), "Fatal: %s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}

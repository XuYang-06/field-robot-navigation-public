#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <sstream>
#include <string>

using namespace std::chrono_literals;

class LocalizationDriftMonitor : public rclcpp::Node
{
public:
  LocalizationDriftMonitor()
  : Node("localization_drift_monitor")
  {
    declare_parameter<std::string>("odometry_topic", "/state_estimation");
    declare_parameter<std::string>("report_path", "/tmp/go2_localization_drift.json");
    declare_parameter<double>("sample_window_sec", 5.0);
    declare_parameter<int>("minimum_samples", 10);
    declare_parameter<double>("minimum_path_step", 0.005);
    declare_parameter<double>("maximum_path_step", 0.50);

    get_parameter("odometry_topic", odometry_topic_);
    get_parameter("report_path", report_path_);
    get_parameter("sample_window_sec", sample_window_sec_);
    get_parameter("minimum_samples", minimum_samples_);
    get_parameter("minimum_path_step", minimum_path_step_);
    get_parameter("maximum_path_step", maximum_path_step_);

    sample_window_sec_ = std::max(1.0, sample_window_sec_);
    minimum_samples_ = std::max(2, minimum_samples_);
    minimum_path_step_ = std::max(0.0, minimum_path_step_);
    maximum_path_step_ = std::max(minimum_path_step_ + 1.0e-3, maximum_path_step_);

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      odometry_topic_, rclcpp::QoS(100).reliable(),
      std::bind(&LocalizationDriftMonitor::odometryCallback, this, std::placeholders::_1));

    status_pub_ = create_publisher<std_msgs::msg::String>(
      "/localization_drift/status", rclcpp::QoS(1).reliable().transient_local());

    start_service_ = create_service<std_srvs::srv::Trigger>(
      "/localization_drift/capture_start",
      std::bind(
        &LocalizationDriftMonitor::captureStart, this,
        std::placeholders::_1, std::placeholders::_2));
    end_service_ = create_service<std_srvs::srv::Trigger>(
      "/localization_drift/capture_end",
      std::bind(
        &LocalizationDriftMonitor::captureEnd, this,
        std::placeholders::_1, std::placeholders::_2));
    reset_service_ = create_service<std_srvs::srv::Trigger>(
      "/localization_drift/reset",
      std::bind(
        &LocalizationDriftMonitor::reset, this,
        std::placeholders::_1, std::placeholders::_2));

    timer_ = create_wall_timer(1s, std::bind(&LocalizationDriftMonitor::publishStatus, this));
    publishStatus();

    RCLCPP_INFO(
      get_logger(),
      "Localization drift monitor: odom=%s window=%.1fs min_samples=%d report=%s",
      odometry_topic_.c_str(), sample_window_sec_, minimum_samples_, report_path_.c_str());
  }

private:
  struct Sample
  {
    rclcpp::Time receive_time;
    rclcpp::Time measurement_time;
    double x;
    double y;
    double z;
    double yaw;
  };

  struct AveragePose
  {
    double x{0.0};
    double y{0.0};
    double z{0.0};
    double yaw{0.0};
    double position_stddev{0.0};
    double yaw_stddev_deg{0.0};
    std::size_t samples{0};
    rclcpp::Time measurement_time{0, 0, RCL_ROS_TIME};
  };

  static double wrapAngle(double angle)
  {
    return std::atan2(std::sin(angle), std::cos(angle));
  }

  static bool finitePose(const Sample & sample)
  {
    return std::isfinite(sample.x) && std::isfinite(sample.y) &&
           std::isfinite(sample.z) && std::isfinite(sample.yaw);
  }

  void odometryCallback(const nav_msgs::msg::Odometry::SharedPtr message)
  {
    tf2::Quaternion quaternion(
      message->pose.pose.orientation.x,
      message->pose.pose.orientation.y,
      message->pose.pose.orientation.z,
      message->pose.pose.orientation.w);
    if (quaternion.length2() < 1.0e-6) {
      return;
    }
    quaternion.normalize();
    double roll = 0.0;
    double pitch = 0.0;
    double yaw = 0.0;
    tf2::Matrix3x3(quaternion).getRPY(roll, pitch, yaw);

    const auto receive_time = now();
    const bool stamped =
      message->header.stamp.sec != 0 || message->header.stamp.nanosec != 0;
    Sample sample{
      receive_time,
      stamped ? rclcpp::Time(message->header.stamp, get_clock()->get_clock_type()) : receive_time,
      message->pose.pose.position.x,
      message->pose.pose.position.y,
      message->pose.pose.position.z,
      yaw};
    if (!finitePose(sample)) {
      return;
    }

    samples_.push_back(sample);
    while (!samples_.empty() &&
      (receive_time - samples_.front().receive_time).seconds() > sample_window_sec_)
    {
      samples_.pop_front();
    }

    if (tracking_) {
      if (have_previous_path_sample_) {
        const double dx = sample.x - previous_path_sample_.x;
        const double dy = sample.y - previous_path_sample_.y;
        const double step = std::hypot(dx, dy);
        if (step >= minimum_path_step_ && step <= maximum_path_step_) {
          path_length_ += step;
          ++accepted_path_steps_;
        } else if (step > maximum_path_step_) {
          ++rejected_path_jumps_;
        }
      }
      previous_path_sample_ = sample;
      have_previous_path_sample_ = true;
    }
  }

  bool averageRecent(AveragePose & average, std::string & error) const
  {
    if (samples_.size() < static_cast<std::size_t>(minimum_samples_)) {
      std::ostringstream stream;
      stream << "最近 " << sample_window_sec_ << " s 只有 " << samples_.size()
             << " 个里程计样本，至少需要 " << minimum_samples_ << " 个";
      error = stream.str();
      return false;
    }

    double sum_x = 0.0;
    double sum_y = 0.0;
    double sum_z = 0.0;
    double sum_sin = 0.0;
    double sum_cos = 0.0;
    for (const auto & sample : samples_) {
      sum_x += sample.x;
      sum_y += sample.y;
      sum_z += sample.z;
      sum_sin += std::sin(sample.yaw);
      sum_cos += std::cos(sample.yaw);
    }

    const double count = static_cast<double>(samples_.size());
    average.x = sum_x / count;
    average.y = sum_y / count;
    average.z = sum_z / count;
    average.yaw = std::atan2(sum_sin, sum_cos);
    average.samples = samples_.size();
    average.measurement_time = samples_.back().measurement_time;

    double position_variance = 0.0;
    double yaw_variance = 0.0;
    for (const auto & sample : samples_) {
      const double dx = sample.x - average.x;
      const double dy = sample.y - average.y;
      const double dz = sample.z - average.z;
      position_variance += dx * dx + dy * dy + dz * dz;
      const double dyaw = wrapAngle(sample.yaw - average.yaw);
      yaw_variance += dyaw * dyaw;
    }
    average.position_stddev = std::sqrt(position_variance / count);
    average.yaw_stddev_deg = std::sqrt(yaw_variance / count) * 180.0 / M_PI;
    return true;
  }

  void captureStart(
    const std::shared_ptr<std_srvs::srv::Trigger::Request>,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response)
  {
    std::string error;
    AveragePose average;
    if (!averageRecent(average, error)) {
      response->success = false;
      response->message = error;
      return;
    }

    start_pose_ = average;
    have_start_ = true;
    have_end_ = false;
    tracking_ = true;
    path_length_ = 0.0;
    accepted_path_steps_ = 0;
    rejected_path_jumps_ = 0;
    previous_path_sample_ = samples_.back();
    have_previous_path_sample_ = true;

    std::ostringstream stream;
    stream << std::fixed << std::setprecision(4)
           << "起点已记录：x=" << average.x << " y=" << average.y
           << " z=" << average.z << " yaw=" << average.yaw * 180.0 / M_PI
           << " deg，samples=" << average.samples
           << "，现在可开始绕行";
    response->success = true;
    response->message = stream.str();
    publishStatus();
  }

  void captureEnd(
    const std::shared_ptr<std_srvs::srv::Trigger::Request>,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response)
  {
    if (!have_start_) {
      response->success = false;
      response->message = "尚未记录起点，请先调用 /localization_drift/capture_start";
      return;
    }

    std::string error;
    AveragePose average;
    if (!averageRecent(average, error)) {
      response->success = false;
      response->message = error;
      return;
    }

    end_pose_ = average;
    have_end_ = true;
    tracking_ = false;
    have_previous_path_sample_ = false;

    const double dx = end_pose_.x - start_pose_.x;
    const double dy = end_pose_.y - start_pose_.y;
    const double dz = end_pose_.z - start_pose_.z;
    const double error_xy = std::hypot(dx, dy);
    const double error_xyz = std::sqrt(dx * dx + dy * dy + dz * dz);
    const double yaw_error_deg = wrapAngle(end_pose_.yaw - start_pose_.yaw) * 180.0 / M_PI;
    const double drift_percent = path_length_ > 1.0e-6 ? error_xy / path_length_ * 100.0 :
      std::numeric_limits<double>::quiet_NaN();

    std::string write_error;
    if (!writeReport(
        dx, dy, dz, error_xy, error_xyz, yaw_error_deg, drift_percent, write_error))
    {
      response->success = false;
      response->message = "终点已计算，但报告写入失败：" + write_error;
      publishStatus();
      return;
    }

    std::ostringstream stream;
    stream << std::fixed << std::setprecision(4)
           << "闭环误差：XY=" << error_xy << " m，XYZ=" << error_xyz
           << " m，yaw=" << yaw_error_deg << " deg，估计路程=" << path_length_ << " m";
    if (std::isfinite(drift_percent)) {
      stream << "，相对漂移=" << drift_percent << "%";
    }
    stream << "，报告=" << report_path_;
    response->success = true;
    response->message = stream.str();
    RCLCPP_INFO(get_logger(), "%s", response->message.c_str());
    publishStatus();
  }

  void reset(
    const std::shared_ptr<std_srvs::srv::Trigger::Request>,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response)
  {
    have_start_ = false;
    have_end_ = false;
    tracking_ = false;
    have_previous_path_sample_ = false;
    path_length_ = 0.0;
    accepted_path_steps_ = 0;
    rejected_path_jumps_ = 0;
    response->success = true;
    response->message = "测试状态已清除；里程计订阅保持运行";
    publishStatus();
  }

  bool writeReport(
    double dx, double dy, double dz, double error_xy, double error_xyz,
    double yaw_error_deg, double drift_percent, std::string & error) const
  {
    try {
      const std::filesystem::path path(report_path_);
      if (path.has_parent_path()) {
        std::filesystem::create_directories(path.parent_path());
      }
      std::ofstream output(path);
      if (!output) {
        error = "无法打开 " + report_path_;
        return false;
      }

      output << std::fixed << std::setprecision(9);
      output << "{\n";
      output << "  \"odometry_topic\": \"" << odometry_topic_ << "\",\n";
      output << "  \"sample_window_sec\": " << sample_window_sec_ << ",\n";
      output << "  \"start\": {\n";
      writePose(output, start_pose_);
      output << "  },\n";
      output << "  \"end\": {\n";
      writePose(output, end_pose_);
      output << "  },\n";
      output << "  \"delta\": {\n";
      output << "    \"x_m\": " << dx << ",\n";
      output << "    \"y_m\": " << dy << ",\n";
      output << "    \"z_m\": " << dz << ",\n";
      output << "    \"horizontal_error_m\": " << error_xy << ",\n";
      output << "    \"three_dimensional_error_m\": " << error_xyz << ",\n";
      output << "    \"yaw_error_deg\": " << yaw_error_deg << "\n";
      output << "  },\n";
      output << "  \"estimated_path_length_m\": " << path_length_ << ",\n";
      if (std::isfinite(drift_percent)) {
        output << "  \"horizontal_drift_percent\": " << drift_percent << ",\n";
      } else {
        output << "  \"horizontal_drift_percent\": null,\n";
      }
      output << "  \"accepted_path_steps\": " << accepted_path_steps_ << ",\n";
      output << "  \"rejected_path_jumps\": " << rejected_path_jumps_ << ",\n";
      output << "  \"path_step_limits_m\": [" << minimum_path_step_ << ", "
             << maximum_path_step_ << "]\n";
      output << "}\n";
      return true;
    } catch (const std::exception & exception) {
      error = exception.what();
      return false;
    }
  }

  static void writePose(std::ofstream & output, const AveragePose & pose)
  {
    output << "    \"x_m\": " << pose.x << ",\n";
    output << "    \"y_m\": " << pose.y << ",\n";
    output << "    \"z_m\": " << pose.z << ",\n";
    output << "    \"yaw_deg\": " << pose.yaw * 180.0 / M_PI << ",\n";
    output << "    \"position_stddev_m\": " << pose.position_stddev << ",\n";
    output << "    \"yaw_stddev_deg\": " << pose.yaw_stddev_deg << ",\n";
    output << "    \"samples\": " << pose.samples << ",\n";
    output << "    \"measurement_time_sec\": " << pose.measurement_time.seconds() << "\n";
  }

  void publishStatus()
  {
    std_msgs::msg::String message;
    std::ostringstream stream;
    stream << "state=";
    if (have_end_) {
      stream << "COMPLETE";
    } else if (tracking_) {
      stream << "TRACKING";
    } else if (have_start_) {
      stream << "START_CAPTURED";
    } else {
      stream << "WAITING_FOR_START";
    }
    stream << " recent_samples=" << samples_.size()
           << " path_length_m=" << std::fixed << std::setprecision(3) << path_length_
           << " rejected_jumps=" << rejected_path_jumps_;
    message.data = stream.str();
    status_pub_->publish(message);
  }

  std::string odometry_topic_;
  std::string report_path_;
  double sample_window_sec_{5.0};
  int minimum_samples_{10};
  double minimum_path_step_{0.005};
  double maximum_path_step_{0.50};

  std::deque<Sample> samples_;
  AveragePose start_pose_;
  AveragePose end_pose_;
  Sample previous_path_sample_{rclcpp::Time(0), rclcpp::Time(0), 0, 0, 0, 0};
  bool have_start_{false};
  bool have_end_{false};
  bool tracking_{false};
  bool have_previous_path_sample_{false};
  double path_length_{0.0};
  std::size_t accepted_path_steps_{0};
  std::size_t rejected_path_jumps_{0};

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr start_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr end_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_service_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LocalizationDriftMonitor>());
  rclcpp::shutdown();
  return 0;
}

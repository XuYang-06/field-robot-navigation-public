#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>

#include <algorithm>
#include <cmath>
#include <deque>
#include <iomanip>
#include <limits>
#include <sstream>
#include <string>

using namespace std::chrono_literals;

class OnlineMappingHealthMonitor : public rclcpp::Node
{
public:
  OnlineMappingHealthMonitor()
  : Node("online_mapping_health_monitor")
  {
    declare_parameter<std::string>("raw_cloud_topic", "/utlidar/transformed_cloud");
    declare_parameter<std::string>("imu_topic", "/utlidar/transformed_imu");
    declare_parameter<std::string>("registered_cloud_topic", "/registered_scan");
    declare_parameter<std::string>("odometry_topic", "/state_estimation");
    declare_parameter<std::string>("ready_topic", "/localization_ready");
    declare_parameter<std::string>("status_topic", "/online_mapping/health");
    declare_parameter<double>("publish_rate", 10.0);
    declare_parameter<double>("raw_cloud_timeout", 0.6);
    declare_parameter<double>("imu_timeout", 0.3);
    declare_parameter<double>("registered_cloud_timeout", 0.8);
    declare_parameter<double>("odometry_timeout", 0.5);
    declare_parameter<int>("minimum_raw_points", 100);
    declare_parameter<int>("minimum_registered_points", 100);
    declare_parameter<double>("maximum_stamp_skew", 0.15);
    declare_parameter<double>("maximum_pose_jump", 0.50);
    declare_parameter<double>("maximum_yaw_jump_deg", 45.0);
    declare_parameter<double>("maximum_linear_speed", 2.0);
    declare_parameter<double>("maximum_yaw_rate_deg", 180.0);
    declare_parameter<double>("maximum_roll_deg", 45.0);
    declare_parameter<double>("maximum_pitch_deg", 45.0);
    declare_parameter<double>("odometry_startup_grace_period", 5.0);
    declare_parameter<int>("consecutive_odometry_violations_to_latch", 3);
    declare_parameter<double>("stable_duration", 3.0);

    get_parameter("raw_cloud_topic", raw_cloud_topic_);
    get_parameter("imu_topic", imu_topic_);
    get_parameter("registered_cloud_topic", registered_cloud_topic_);
    get_parameter("odometry_topic", odometry_topic_);
    get_parameter("ready_topic", ready_topic_);
    get_parameter("status_topic", status_topic_);
    get_parameter("publish_rate", publish_rate_);
    get_parameter("raw_cloud_timeout", raw_cloud_timeout_);
    get_parameter("imu_timeout", imu_timeout_);
    get_parameter("registered_cloud_timeout", registered_cloud_timeout_);
    get_parameter("odometry_timeout", odometry_timeout_);
    get_parameter("minimum_raw_points", minimum_raw_points_);
    get_parameter("minimum_registered_points", minimum_registered_points_);
    get_parameter("maximum_stamp_skew", maximum_stamp_skew_);
    get_parameter("maximum_pose_jump", maximum_pose_jump_);
    get_parameter("maximum_yaw_jump_deg", maximum_yaw_jump_deg_);
    get_parameter("maximum_linear_speed", maximum_linear_speed_);
    get_parameter("maximum_yaw_rate_deg", maximum_yaw_rate_deg_);
    get_parameter("maximum_roll_deg", maximum_roll_deg_);
    get_parameter("maximum_pitch_deg", maximum_pitch_deg_);
    get_parameter("odometry_startup_grace_period", odometry_startup_grace_period_);
    get_parameter(
      "consecutive_odometry_violations_to_latch",
      consecutive_odometry_violations_to_latch_);
    get_parameter("stable_duration", stable_duration_);

    odometry_startup_grace_period_ = std::max(0.0, odometry_startup_grace_period_);
    consecutive_odometry_violations_to_latch_ =
      std::max(1, consecutive_odometry_violations_to_latch_);

    const auto sensor_qos = rclcpp::SensorDataQoS();
    raw_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      raw_cloud_topic_, sensor_qos,
      std::bind(&OnlineMappingHealthMonitor::rawCallback, this, std::placeholders::_1));
    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      imu_topic_, sensor_qos,
      std::bind(&OnlineMappingHealthMonitor::imuCallback, this, std::placeholders::_1));
    registered_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      registered_cloud_topic_, sensor_qos,
      std::bind(&OnlineMappingHealthMonitor::registeredCallback, this, std::placeholders::_1));
    odometry_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      odometry_topic_, rclcpp::QoS(20).reliable(),
      std::bind(&OnlineMappingHealthMonitor::odometryCallback, this, std::placeholders::_1));

    ready_pub_ = create_publisher<std_msgs::msg::Bool>(
      ready_topic_, rclcpp::QoS(1).reliable().transient_local());
    status_pub_ = create_publisher<std_msgs::msg::String>(
      status_topic_, rclcpp::QoS(1).reliable().transient_local());
    reset_service_ = create_service<std_srvs::srv::Trigger>(
      "/online_mapping/reset_health",
      std::bind(
        &OnlineMappingHealthMonitor::resetCallback, this,
        std::placeholders::_1, std::placeholders::_2));

    const double safe_rate = std::max(1.0, publish_rate_);
    timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::duration<double>(1.0 / safe_rate)),
      std::bind(&OnlineMappingHealthMonitor::timerCallback, this));
    RCLCPP_INFO(
      get_logger(),
      "Online mapping health monitor: raw=%s imu=%s registered=%s odom=%s "
      "odom_grace=%.1fs consecutive_violations=%d",
      raw_cloud_topic_.c_str(), imu_topic_.c_str(), registered_cloud_topic_.c_str(),
      odometry_topic_.c_str(), odometry_startup_grace_period_,
      consecutive_odometry_violations_to_latch_);
  }

private:
  static bool finite(double value) {return std::isfinite(value);}

  void rawCallback(const sensor_msgs::msg::PointCloud2::SharedPtr message)
  {
    last_raw_receive_ = now();
    have_raw_ = true;
    raw_points_ = message->width * message->height;
    if (message->header.stamp.sec != 0 || message->header.stamp.nanosec != 0) {
      last_raw_stamp_ = rclcpp::Time(message->header.stamp);
      have_raw_stamp_ = true;
    }
  }

  void imuCallback(const sensor_msgs::msg::Imu::SharedPtr message)
  {
    last_imu_receive_ = now();
    have_imu_ = true;
    if (message->header.stamp.sec != 0 || message->header.stamp.nanosec != 0) {
      last_imu_stamp_ = rclcpp::Time(message->header.stamp);
      have_imu_stamp_ = true;
      recent_imu_stamps_.push_back(last_imu_stamp_);
      // Keep several seconds of MID-360 IMU samples.  A cloud is published
      // after its scan interval, so its header stamp can legitimately trail
      // the newest IMU sample by one complete cloud period.
      constexpr std::size_t kMaximumImuStampHistory = 1000;
      while (recent_imu_stamps_.size() > kMaximumImuStampHistory) {
        recent_imu_stamps_.pop_front();
      }
    }
  }

  void registeredCallback(const sensor_msgs::msg::PointCloud2::SharedPtr message)
  {
    last_registered_receive_ = now();
    have_registered_ = true;
    registered_points_ = message->width * message->height;
  }

  void odometryCallback(const nav_msgs::msg::Odometry::SharedPtr message)
  {
    const rclcpp::Time receive_time = now();
    last_odom_receive_ = receive_time;
    have_odom_ = true;

    if (first_odom_receive_.nanoseconds() == 0) {
      first_odom_receive_ = receive_time;
    }

    const bool have_message_stamp =
      message->header.stamp.sec != 0 || message->header.stamp.nanosec != 0;
    // Point-LIO may deliver callbacks in bursts when the executor is busy.  Use
    // the sensor/estimator time for rate checks so callback scheduling jitter
    // cannot create an artificially small dt.  Keep receive time only as a
    // compatibility fallback for odometry publishers without timestamps.
    const rclcpp::Time measurement_time = have_message_stamp ?
      rclcpp::Time(message->header.stamp, get_clock()->get_clock_type()) : receive_time;
    using_odom_stamp_ = have_message_stamp;

    const auto & pose = message->pose.pose;
    const double q_norm = std::sqrt(
      pose.orientation.x * pose.orientation.x + pose.orientation.y * pose.orientation.y +
      pose.orientation.z * pose.orientation.z + pose.orientation.w * pose.orientation.w);
    const bool pose_finite = finite(pose.position.x) && finite(pose.position.y) &&
      finite(pose.position.z) && finite(q_norm) && q_norm > 0.5 && q_norm < 1.5;
    if (!pose_finite) {
      registerOdometryViolation("NONFINITE_OR_INVALID_ODOMETRY");
      have_previous_odom_ = false;
      return;
    }

    tf2::Quaternion q(
      pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w);
    q.normalize();
    double roll = 0.0, pitch = 0.0, yaw = 0.0;
    tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);
    if (std::abs(roll) > maximum_roll_deg_ * M_PI / 180.0 ||
      std::abs(pitch) > maximum_pitch_deg_ * M_PI / 180.0)
    {
      registerOdometryViolation("EXCESSIVE_ROLL_OR_PITCH");
      updatePreviousOdometry(pose, yaw, measurement_time);
      return;
    }

    const bool in_startup_grace =
      (receive_time - first_odom_receive_).seconds() < odometry_startup_grace_period_;
    bool odometry_violation = false;
    if (have_previous_odom_ && !in_startup_grace) {
      const double dt = (measurement_time - previous_odom_measurement_time_).seconds();
      const double dx = pose.position.x - previous_x_;
      const double dy = pose.position.y - previous_y_;
      const double dz = pose.position.z - previous_z_;
      const double distance = std::sqrt(dx * dx + dy * dy + dz * dz);
      const double yaw_delta = std::abs(shortestAngle(yaw - previous_yaw_));
      last_odom_dt_ = dt;
      last_odom_distance_ = distance;
      last_odom_yaw_delta_deg_ = yaw_delta * 180.0 / M_PI;
      // A long callback gap should not turn a valid first sample after a CPU
      // stall into a false jump.  The stale-input watchdog handles that gap.
      if (dt > 1.0e-3 && dt < 1.0) {
        if (distance > maximum_pose_jump_ || distance / dt > maximum_linear_speed_ ||
          yaw_delta > maximum_yaw_jump_deg_ * M_PI / 180.0 ||
          yaw_delta / dt > maximum_yaw_rate_deg_ * M_PI / 180.0)
        {
          odometry_violation = true;
        }
      }
    }

    if (odometry_violation) {
      registerOdometryViolation("ODOMETRY_JUMP_OR_RATE_LIMIT");
    } else {
      consecutive_odometry_violations_ = 0;
      odometry_sample_healthy_ = true;
    }
    updatePreviousOdometry(pose, yaw, measurement_time);
  }

  void registerOdometryViolation(const std::string & reason)
  {
    odometry_sample_healthy_ = false;
    ++consecutive_odometry_violations_;
    if (consecutive_odometry_violations_ >= consecutive_odometry_violations_to_latch_) {
      jump_latched_ = true;
      fault_reason_ = reason;
    }
  }

  void updatePreviousOdometry(
    const geometry_msgs::msg::Pose & pose, double yaw, const rclcpp::Time & measurement_time)
  {
    previous_x_ = pose.position.x;
    previous_y_ = pose.position.y;
    previous_z_ = pose.position.z;
    previous_yaw_ = yaw;
    previous_odom_measurement_time_ = measurement_time;
    have_previous_odom_ = true;
  }

  static double shortestAngle(double angle)
  {
    while (angle > M_PI) angle -= 2.0 * M_PI;
    while (angle < -M_PI) angle += 2.0 * M_PI;
    return angle;
  }

  bool fresh(const rclcpp::Time & last, bool have, double timeout) const
  {
    return have && (now() - last).seconds() <= timeout;
  }

  bool odometryGraceComplete() const
  {
    return first_odom_receive_.nanoseconds() != 0 &&
      (now() - first_odom_receive_).seconds() >= odometry_startup_grace_period_;
  }

  double currentStampSkew() const
  {
    if (!have_raw_stamp_ || !have_imu_stamp_ || recent_imu_stamps_.empty()) {
      return std::numeric_limits<double>::quiet_NaN();
    }

    // Do not compare the two independently newest samples.  At 5 Hz cloud
    // and 200 Hz IMU that value naturally approaches 0.2 s immediately
    // before the next cloud arrives.  Pair the newest cloud with the nearest
    // IMU sample from the recent history instead.
    double nearest = std::numeric_limits<double>::infinity();
    for (auto iterator = recent_imu_stamps_.rbegin();
      iterator != recent_imu_stamps_.rend(); ++iterator)
    {
      const double difference = std::abs((last_raw_stamp_ - *iterator).seconds());
      nearest = std::min(nearest, difference);
      if (iterator->seconds() < last_raw_stamp_.seconds() && difference > nearest) {
        break;
      }
    }
    return nearest;
  }

  bool inputsHealthy() const
  {
    const bool raw_ok = fresh(last_raw_receive_, have_raw_, raw_cloud_timeout_) &&
      raw_points_ >= minimum_raw_points_;
    const bool imu_ok = fresh(last_imu_receive_, have_imu_, imu_timeout_);
    const bool registered_ok = fresh(
      last_registered_receive_, have_registered_, registered_cloud_timeout_) &&
      registered_points_ >= minimum_registered_points_;
    const bool odom_ok = fresh(last_odom_receive_, have_odom_, odometry_timeout_);
    bool sync_ok = true;
    if (have_raw_stamp_ && have_imu_stamp_) {
      sync_ok = currentStampSkew() <= maximum_stamp_skew_;
    }
    return raw_ok && imu_ok && registered_ok && odom_ok && sync_ok &&
      odometryGraceComplete() &&
      odometry_sample_healthy_ && !jump_latched_;
  }

  void timerCallback()
  {
    const bool healthy = inputsHealthy();
    if (!healthy) {
      stable_since_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());
      ready_ = false;
    } else if (!ready_) {
      if (stable_since_.nanoseconds() == 0) {
        stable_since_ = now();
      }
      if ((now() - stable_since_).seconds() >= stable_duration_) {
        ready_ = true;
      }
    }

    std_msgs::msg::Bool ready_message;
    ready_message.data = ready_;
    ready_pub_->publish(ready_message);

    std::string state;
    if (jump_latched_) {
      state = "LOST_LATCHED_RESET_REQUIRED";
    } else if (ready_) {
      state = "READY";
    } else if (have_odom_ && !odometryGraceComplete()) {
      state = "INITIALIZING_ODOMETRY_GRACE";
    } else if (have_raw_ || have_imu_ || have_registered_ || have_odom_) {
      state = healthy ? "INITIALIZING_STABLE" : "DEGRADED_WAITING_FOR_INPUTS";
    } else {
      state = "INITIALIZING";
    }
    std::ostringstream report;
    const double stamp_skew = currentStampSkew();
    report << state
           << " raw_points=" << raw_points_
           << " registered_points=" << registered_points_
           << " stamp_skew=";
    if (finite(stamp_skew)) {
      report << std::fixed << std::setprecision(6) << stamp_skew;
    } else {
      report << "unavailable";
    }
    report
           << " odom_time=" << (using_odom_stamp_ ? "message_stamp" : "receive_fallback")
           << " odom_grace_complete=" << (odometryGraceComplete() ? "true" : "false")
           << " odom_violations=" << consecutive_odometry_violations_
           << "/" << consecutive_odometry_violations_to_latch_
           << " odom_dt=" << std::fixed << std::setprecision(6) << last_odom_dt_
           << " odom_delta_m=" << last_odom_distance_
           << " odom_delta_yaw_deg=" << last_odom_yaw_delta_deg_
           << " fault=" << (fault_reason_.empty() ? "none" : fault_reason_);
    std_msgs::msg::String status_message;
    status_message.data = report.str();
    status_pub_->publish(status_message);

    if (state != last_state_) {
      last_state_ = state;
      RCLCPP_INFO(get_logger(), "%s", status_message.data.c_str());
    }
  }

  void resetCallback(
    const std::shared_ptr<std_srvs::srv::Trigger::Request>,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response)
  {
    jump_latched_ = false;
    ready_ = false;
    have_previous_odom_ = false;
    odometry_sample_healthy_ = false;
    consecutive_odometry_violations_ = 0;
    first_odom_receive_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());
    stable_since_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());
    fault_reason_.clear();
    response->success = true;
    response->message = "health latch cleared; waiting for stable Point-LIO inputs";
    RCLCPP_WARN(get_logger(), "Health latch reset by operator");
  }

  std::string raw_cloud_topic_, imu_topic_, registered_cloud_topic_, odometry_topic_;
  std::string ready_topic_, status_topic_, last_state_;
  double publish_rate_{10.0}, raw_cloud_timeout_{0.6}, imu_timeout_{0.3};
  double registered_cloud_timeout_{0.8}, odometry_timeout_{0.5};
  double maximum_stamp_skew_{0.15}, maximum_pose_jump_{0.5};
  double maximum_yaw_jump_deg_{45.0}, maximum_linear_speed_{2.0};
  double maximum_yaw_rate_deg_{180.0}, maximum_roll_deg_{45.0};
  double maximum_pitch_deg_{45.0}, odometry_startup_grace_period_{5.0};
  double stable_duration_{3.0};
  int minimum_raw_points_{100}, minimum_registered_points_{100};
  int consecutive_odometry_violations_to_latch_{3};

  bool have_raw_{false}, have_imu_{false}, have_registered_{false}, have_odom_{false};
  bool have_raw_stamp_{false}, have_imu_stamp_{false}, have_previous_odom_{false};
  bool ready_{false}, jump_latched_{false}, odometry_sample_healthy_{false};
  bool using_odom_stamp_{false};
  int raw_points_{0}, registered_points_{0};
  int consecutive_odometry_violations_{0};
  double previous_x_{0.0}, previous_y_{0.0}, previous_z_{0.0}, previous_yaw_{0.0};
  double last_odom_dt_{0.0}, last_odom_distance_{0.0}, last_odom_yaw_delta_deg_{0.0};
  std::string fault_reason_;
  rclcpp::Time last_raw_receive_, last_imu_receive_, last_registered_receive_, last_odom_receive_;
  rclcpp::Time last_raw_stamp_, last_imu_stamp_, previous_odom_measurement_time_;
  rclcpp::Time first_odom_receive_, stable_since_;
  std::deque<rclcpp::Time> recent_imu_stamps_;

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr raw_sub_, registered_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odometry_sub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr ready_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_service_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<OnlineMappingHealthMonitor>());
  rclcpp::shutdown();
  return 0;
}

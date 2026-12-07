#include <atomic>
#include <chrono>
#include <memory>
#include <sstream>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include "mid360_native_adapter/conversion.hpp"

namespace mid360_native_adapter
{
class Adapter : public rclcpp::Node
{
public:
  Adapter() : Node("livox_mid360_adapter")
  {
    options_.frame=declare_parameter<std::string>("output_frame_id","body");
    const double roll=declare_parameter<double>("roll",0.0);
    const double pitch=declare_parameter<double>("pitch",0.0);
    const double yaw=declare_parameter<double>("yaw",0.0);
    set_rpy(options_,roll,pitch,yaw);
    options_.translation={{declare_parameter<double>("x",0.0),
      declare_parameter<double>("y",0.0),declare_parameter<double>("z",0.0)}};
    options_.acceleration_scale=declare_parameter<double>("imu_acceleration_scale",9.81);
    options_.time_scale_to_ms=declare_parameter<double>("timestamp_scale_to_ms",1e-6);
    options_.absolute_time=declare_parameter<bool>("timestamp_is_absolute",true);
    options_.identity_orientation=declare_parameter<bool>("identity_orientation_for_slam",true);
    options_.filter_tags=declare_parameter<bool>("filter_livox_tags",true);
    options_.filter_box=declare_parameter<bool>("filter_box_enabled",true);
    options_.box_min={{declare_parameter<double>("x_filter_min",-0.7),
      declare_parameter<double>("y_filter_min",-0.35),declare_parameter<double>("z_filter_min",-0.75)}};
    options_.box_max={{declare_parameter<double>("x_filter_max",0.2),
      declare_parameter<double>("y_filter_max",0.35),declare_parameter<double>("z_filter_max",0.25)}};
    const int cloud_depth=declare_parameter<int>("cloud_queue_depth",2);
    const int imu_depth=declare_parameter<int>("imu_queue_depth",512);
    const bool zero_acc=declare_parameter<bool>("zero_linear_acceleration_for_slam",false);
    if (zero_acc || !std::isfinite(options_.acceleration_scale) || options_.acceleration_scale<=0 ||
      !std::isfinite(options_.time_scale_to_ms) || options_.time_scale_to_ms<=0 || cloud_depth<1 || imu_depth<1)
    {
      throw std::runtime_error("invalid SI adapter parameters; acceleration must not be zeroed");
    }
    for (size_t k=0;k<3;++k) {
      if (!std::isfinite(options_.translation[k]) || !std::isfinite(options_.box_min[k]) ||
        !std::isfinite(options_.box_max[k]) || options_.box_min[k]>=options_.box_max[k])
      {throw std::runtime_error("invalid extrinsic translation or self-filter bounds");}
    }
    if (!std::isfinite(roll) || !std::isfinite(pitch) || !std::isfinite(yaw)) {
      throw std::runtime_error("non-finite extrinsic rotation");
    }
    const auto cloud_in=declare_parameter<std::string>("input_cloud_topic","/livox/lidar");
    const auto imu_in=declare_parameter<std::string>("input_imu_topic","/livox/imu");
    const auto cloud_out=declare_parameter<std::string>("output_cloud_topic","/utlidar/transformed_cloud");
    const auto imu_out=declare_parameter<std::string>("output_imu_topic","/utlidar/transformed_imu");
    const auto raw_out=declare_parameter<std::string>("output_raw_imu_topic","/utlidar/transformed_raw_imu");
    if (imu_in==imu_out || imu_in==raw_out || cloud_in==cloud_out || imu_out==raw_out) {
      throw std::runtime_error("input/output topics must not form a feedback loop");
    }
    cloud_pub_=create_publisher<sensor_msgs::msg::PointCloud2>(cloud_out,rclcpp::QoS(cloud_depth).reliable());
    imu_pub_=create_publisher<sensor_msgs::msg::Imu>(imu_out,rclcpp::QoS(imu_depth).reliable());
    raw_pub_=create_publisher<sensor_msgs::msg::Imu>(raw_out,rclcpp::QoS(imu_depth).reliable());
    // Distinct mutually-exclusive groups preserve ordering within each stream,
    // while two executor threads keep cloud conversion off the IMU callback path.
    cloud_group_=create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    imu_group_=create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    rclcpp::SubscriptionOptions cloud_sub_options,imu_sub_options;
    cloud_sub_options.callback_group=cloud_group_;
    imu_sub_options.callback_group=imu_group_;
    cloud_sub_=create_subscription<sensor_msgs::msg::PointCloud2>(cloud_in,
      rclcpp::QoS(cloud_depth).reliable(),
      [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
        ++cloud_in_;
        sensor_msgs::msg::PointCloud2 out;
        try {
          convert_cloud(*msg,out,options_);
          cloud_age_ms_.store((now()-rclcpp::Time(msg->header.stamp)).seconds()*1000.0);
          cloud_pub_->publish(std::move(out)); ++cloud_out_;
        } catch (const std::exception & e) {
          ++cloud_dropped_;
          RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),2000,"cloud rejected: %s",e.what());
        }
      },cloud_sub_options);
    imu_sub_=create_subscription<sensor_msgs::msg::Imu>(imu_in,
      rclcpp::QoS(imu_depth).reliable(),
      [this](sensor_msgs::msg::Imu::ConstSharedPtr msg) {
        ++imu_in_;
        sensor_msgs::msg::Imu raw,slam;
        try {
          convert_imu(*msg,raw,slam,options_);
          const auto & a=slam.linear_acceleration;
          imu_norm_.store(std::sqrt(a.x*a.x+a.y*a.y+a.z*a.z));
          imu_age_ms_.store((now()-rclcpp::Time(msg->header.stamp)).seconds()*1000.0);
          raw_pub_->publish(raw); imu_pub_->publish(slam); ++imu_out_;
        } catch (const std::exception & e) {
          ++imu_dropped_;
          RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),2000,"IMU rejected: %s",e.what());
        }
      },imu_sub_options);
    status_pub_=create_publisher<std_msgs::msg::String>("/mid360_native_adapter/status",10);
    previous_time_=std::chrono::steady_clock::now();
    status_timer_=create_wall_timer(std::chrono::seconds(2),[this]() {status();});
    RCLCPP_INFO(get_logger(),"Native SI adapter: acceleration scale=%.8f; independent cloud/IMU groups; 2 threads",
      options_.acceleration_scale);
  }

private:
  void status()
  {
    const auto time=std::chrono::steady_clock::now();
    const double dt=std::chrono::duration<double>(time-previous_time_).count();
    const uint64_t ci=cloud_in_.load(),co=cloud_out_.load(),ii=imu_in_.load(),io=imu_out_.load();
    std::ostringstream text;
    text << "{\"acceleration_unit\":\"m/s^2\",\"imu_in_hz\":" << (ii-previous_ii_)/dt
      << ",\"imu_out_hz\":" << (io-previous_io_)/dt
      << ",\"cloud_in_hz\":" << (ci-previous_ci_)/dt << ",\"cloud_out_hz\":" << (co-previous_co_)/dt
      << ",\"imu_header_age_ms\":" << imu_age_ms_.load()
      << ",\"cloud_header_age_ms\":" << cloud_age_ms_.load()
      << ",\"imu_norm\":" << imu_norm_.load() << ",\"imu_rejected\":" << imu_dropped_.load()
      << ",\"cloud_rejected\":" << cloud_dropped_.load() << "}";
    std_msgs::msg::String msg;msg.data=text.str();status_pub_->publish(msg);
    previous_time_=time;previous_ci_=ci;previous_co_=co;previous_ii_=ii;previous_io_=io;
  }
  Options options_;
  rclcpp::CallbackGroup::SharedPtr cloud_group_,imu_group_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_,raw_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::TimerBase::SharedPtr status_timer_;
  std::atomic<uint64_t> cloud_in_{0},cloud_out_{0},imu_in_{0},imu_out_{0},cloud_dropped_{0},imu_dropped_{0};
  std::atomic<double> imu_age_ms_{0},cloud_age_ms_{0},imu_norm_{0};
  uint64_t previous_ci_=0,previous_co_=0,previous_ii_=0,previous_io_=0;
  std::chrono::steady_clock::time_point previous_time_;
};
}  // namespace mid360_native_adapter

int main(int argc,char ** argv)
{
  rclcpp::init(argc,argv);
  try {
    auto node=std::make_shared<mid360_native_adapter::Adapter>();
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(),2);
    executor.add_node(node);executor.spin();
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("mid360_native_adapter"),"%s",e.what());
    rclcpp::shutdown();return 1;
  }
  rclcpp::shutdown();return 0;
}

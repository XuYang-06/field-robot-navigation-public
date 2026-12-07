#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/io/pcd_io.h>
#include <pcl_conversions/pcl_conversions.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <limits>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

struct VoxelKey
{
  std::int64_t x{0}, y{0}, z{0};
  bool operator==(const VoxelKey & other) const
  {
    return x == other.x && y == other.y && z == other.z;
  }
};

struct VoxelKeyHash
{
  std::size_t operator()(const VoxelKey & key) const
  {
    std::size_t seed = std::hash<std::int64_t>{}(key.x);
    seed ^= std::hash<std::int64_t>{}(key.y) + 0x9e3779b97f4a7c15ULL +
      (seed << 6U) + (seed >> 2U);
    seed ^= std::hash<std::int64_t>{}(key.z) + 0x9e3779b97f4a7c15ULL +
      (seed << 6U) + (seed >> 2U);
    return seed;
  }
};

class OnlineMapRecorder : public rclcpp::Node
{
public:
  OnlineMapRecorder()
  : Node("online_map_recorder")
  {
    declare_parameter<std::string>("input_topic", "/registered_scan");
    declare_parameter<std::string>("output_topic", "/overall_map");
    declare_parameter<std::string>("status_topic", "/online_map/status");
    declare_parameter<std::string>("save_service", "/online_map/save");
    declare_parameter<std::string>("clear_service", "/online_map/clear");
    declare_parameter<std::string>("output_file", "/tmp/go2_online_map_latest.pcd");
    declare_parameter<double>("voxel_size", 0.15);
    declare_parameter<double>("publish_rate", 0.5);
    declare_parameter<int>("preview_max_points", 350000);
    declare_parameter<int>("max_voxels", 2000000);

    get_parameter("input_topic", input_topic_);
    get_parameter("output_topic", output_topic_);
    get_parameter("status_topic", status_topic_);
    get_parameter("save_service", save_service_name_);
    get_parameter("clear_service", clear_service_name_);
    get_parameter("output_file", output_file_);
    get_parameter("voxel_size", voxel_size_);
    get_parameter("publish_rate", publish_rate_);
    get_parameter("preview_max_points", preview_max_points_);
    get_parameter("max_voxels", max_voxels_);
    voxel_size_ = std::max(0.02, voxel_size_);
    preview_max_points_ = std::max(1, preview_max_points_);
    max_voxels_ = std::max(1000, max_voxels_);
    voxels_.reserve(static_cast<std::size_t>(std::min(max_voxels_, 500000)));

    cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      input_topic_, rclcpp::SensorDataQoS(),
      std::bind(&OnlineMapRecorder::cloudCallback, this, std::placeholders::_1));
    map_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      output_topic_, rclcpp::QoS(1).reliable());
    status_pub_ = create_publisher<std_msgs::msg::String>(
      status_topic_, rclcpp::QoS(1).reliable().transient_local());
    save_service_ = create_service<std_srvs::srv::Trigger>(
      save_service_name_, std::bind(
        &OnlineMapRecorder::saveCallback, this, std::placeholders::_1, std::placeholders::_2));
    clear_service_ = create_service<std_srvs::srv::Trigger>(
      clear_service_name_, std::bind(
        &OnlineMapRecorder::clearCallback, this, std::placeholders::_1, std::placeholders::_2));

    const double safe_rate = std::max(0.05, publish_rate_);
    timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::duration<double>(1.0 / safe_rate)),
      std::bind(&OnlineMapRecorder::publishCallback, this));
    RCLCPP_INFO(get_logger(), "Online map recorder: %s -> %s, voxel=%.3fm",
      input_topic_.c_str(), output_topic_.c_str(), voxel_size_);
  }

private:
  void cloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr message)
  {
    pcl::PointCloud<pcl::PointXYZI> cloud;
    pcl::fromROSMsg(*message, cloud);
    std::lock_guard<std::mutex> lock(mutex_);
    if (!frame_id_.empty() && frame_id_ != message->header.frame_id) {
      ++wrong_frame_count_;
      return;
    }
    frame_id_ = message->header.frame_id;
    for (const auto & point : cloud.points) {
      if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
        continue;
      }
      const VoxelKey key{
        static_cast<std::int64_t>(std::floor(point.x / voxel_size_)),
        static_cast<std::int64_t>(std::floor(point.y / voxel_size_)),
        static_cast<std::int64_t>(std::floor(point.z / voxel_size_))};
      if (voxels_.find(key) == voxels_.end()) {
        if (static_cast<int>(voxels_.size()) >= max_voxels_) {
          capacity_reached_ = true;
          continue;
        }
        voxels_.emplace(key, point);
      } else {
        // This is a visualization/recording map, not a safety map. Keeping
        // the newest return avoids an expensive full-map centroid pass. A
        // moving object can still leave a historical voxel behind; consumers
        // must use terrain_analysis/FAR for time-decayed obstacle decisions.
        voxels_[key] = point;
      }
    }
    ++scan_count_;
  }

  pcl::PointCloud<pcl::PointXYZI>::Ptr snapshotLocked() const
  {
    // This Foxy/PCL build uses boost::shared_ptr for pcl::PointCloud::Ptr;
    // std::make_shared is not implicitly convertible to that alias.
    pcl::PointCloud<pcl::PointXYZI>::Ptr cloud(
      new pcl::PointCloud<pcl::PointXYZI>());
    cloud->reserve(voxels_.size());
    for (const auto & item : voxels_) {
      cloud->push_back(item.second);
    }
    return cloud;
  }

  void publishCallback()
  {
    pcl::PointCloud<pcl::PointXYZI>::Ptr cloud;
    std::string frame;
    std::size_t count = 0;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      cloud = snapshotLocked();
      frame = frame_id_.empty() ? "camera_init" : frame_id_;
      count = voxels_.size();
    }
    if (cloud->empty()) {
      publishStatus(count);
      return;
    }
    if (static_cast<int>(cloud->size()) > preview_max_points_) {
      const std::size_t stride =
        (cloud->size() + static_cast<std::size_t>(preview_max_points_) - 1U) /
        static_cast<std::size_t>(preview_max_points_);
      pcl::PointCloud<pcl::PointXYZI>::Ptr sampled(
        new pcl::PointCloud<pcl::PointXYZI>());
      sampled->reserve(preview_max_points_);
      for (std::size_t index = 0; index < cloud->size(); index += stride) {
        sampled->push_back(cloud->points[index]);
      }
      cloud = sampled;
    }
    sensor_msgs::msg::PointCloud2 message;
    pcl::toROSMsg(*cloud, message);
    message.header.stamp = now();
    message.header.frame_id = frame;
    map_pub_->publish(message);
    publishStatus(count);
  }

  bool writeMap(const std::string & path, std::string & error)
  {
    pcl::PointCloud<pcl::PointXYZI>::Ptr cloud;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      cloud = snapshotLocked();
    }
    if (cloud->empty()) {
      error = "online map is empty";
      return false;
    }
    try {
      const std::filesystem::path output(path);
      if (output.has_parent_path()) {
        std::filesystem::create_directories(output.parent_path());
      }
      pcl::PCDWriter writer;
      // A failed periodic checkpoint must leave the previous complete map intact.
      const std::string temporary = path + ".tmp";
      if (writer.writeBinary(temporary, *cloud) != 0) {
        error = "PCD writer returned an error";
        return false;
      }
      std::filesystem::rename(temporary, output);
    } catch (const std::exception & exception) {
      error = exception.what();
      return false;
    }
    error = "saved " + std::to_string(cloud->size()) + " voxels to " + path;
    return true;
  }

  void saveCallback(
    const std::shared_ptr<std_srvs::srv::Trigger::Request>,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response)
  {
    std::string message;
    response->success = writeMap(output_file_, message);
    response->message = message;
    if (response->success) {
      RCLCPP_INFO(get_logger(), "%s", message.c_str());
    } else {
      RCLCPP_WARN(get_logger(), "%s", message.c_str());
    }
  }

  void clearCallback(
    const std::shared_ptr<std_srvs::srv::Trigger::Request>,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    voxels_.clear();
    capacity_reached_ = false;
    scan_count_ = 0;
    response->success = true;
    response->message = "online map cleared";
    RCLCPP_WARN(get_logger(), "Online map cleared by operator");
  }

  void publishStatus(std::size_t count)
  {
    std_msgs::msg::String message;
    message.data = "voxels=" + std::to_string(count) +
      " scans=" + std::to_string(scan_count_) +
      " capacity=" + (capacity_reached_ ? "reached" : "available") +
      " wrong_frame=" + std::to_string(wrong_frame_count_);
    status_pub_->publish(message);
  }

  std::string input_topic_, output_topic_, status_topic_, output_file_;
  std::string save_service_name_, clear_service_name_;
  double voxel_size_{0.15}, publish_rate_{0.5};
  int preview_max_points_{350000}, max_voxels_{2000000};
  mutable std::mutex mutex_;
  std::unordered_map<VoxelKey, pcl::PointXYZI, VoxelKeyHash> voxels_;
  std::string frame_id_;
  std::size_t scan_count_{0}, wrong_frame_count_{0};
  bool capacity_reached_{false};
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr map_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr save_service_, clear_service_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<OnlineMapRecorder>());
  rclcpp::shutdown();
  return 0;
}

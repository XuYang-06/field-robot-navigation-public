#include <pcl/common/point_tests.h>
#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl_conversions/pcl_conversions.h>

#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include <Eigen/Core>

#include <chrono>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>

using namespace std::chrono_literals;

namespace
{
using PointT = pcl::PointXYZI;
using CloudT = pcl::PointCloud<PointT>;

Eigen::Matrix4f planarTransform(double x, double y, double z, double yaw_deg)
{
  const double yaw = yaw_deg * M_PI / 180.0;
  Eigen::Matrix4f transform = Eigen::Matrix4f::Identity();
  transform(0, 0) = std::cos(yaw);
  transform(0, 1) = -std::sin(yaw);
  transform(1, 0) = std::sin(yaw);
  transform(1, 1) = std::cos(yaw);
  transform(0, 3) = x;
  transform(1, 3) = y;
  transform(2, 3) = z;
  return transform;
}
}  // namespace

class SyntheticLocalizationFeeder : public rclcpp::Node
{
public:
  SyntheticLocalizationFeeder()
  : Node("synthetic_localization_feeder")
  {
    declare_parameter<std::string>(
      "pcd_path",
      "/home/irl/migration_from_old/home/workspace/22/autonomy_stack_go2/"
      "src/slam/point_lio_unilidar/PCD/scans.pcd");
    declare_parameter<double>("true_x", -1.5);
    declare_parameter<double>("true_y", 0.0);
    declare_parameter<double>("true_z", 0.0);
    declare_parameter<double>("true_yaw_deg", 25.0);
    declare_parameter<double>("guess_error_x", 0.8);
    declare_parameter<double>("guess_error_y", -0.6);
    declare_parameter<double>("guess_error_yaw_deg", 3.0);
    declare_parameter<double>("crop_radius", 6.0);
    declare_parameter<double>("source_voxel_size", 0.25);

    get_parameter("pcd_path", pcd_path_);
    get_parameter("true_x", true_x_);
    get_parameter("true_y", true_y_);
    get_parameter("true_z", true_z_);
    get_parameter("true_yaw_deg", true_yaw_deg_);
    get_parameter("guess_error_x", guess_error_x_);
    get_parameter("guess_error_y", guess_error_y_);
    get_parameter("guess_error_yaw_deg", guess_error_yaw_deg_);
    get_parameter("crop_radius", crop_radius_);
    get_parameter("source_voxel_size", source_voxel_size_);

    buildSourceCloud();
    cloud_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      "/registered_scan_local", rclcpp::SensorDataQoS());
    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>(
      "/state_estimation_local", rclcpp::SensorDataQoS());
    initial_pose_pub_ = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "/initialpose", 5);
    timer_ = create_wall_timer(100ms, std::bind(&SyntheticLocalizationFeeder::publishData, this));
  }

private:
  void buildSourceCloud()
  {
    CloudT::Ptr map(new CloudT);
    if (pcl::io::loadPCDFile<PointT>(pcd_path_, *map) != 0) {
      throw std::runtime_error("failed to load PCD: " + pcd_path_);
    }

    CloudT::Ptr map_crop(new CloudT);
    const double radius_sq = crop_radius_ * crop_radius_;
    for (const auto & point : map->points) {
      if (!pcl::isFinite(point)) {
        continue;
      }
      const double dx = point.x - true_x_;
      const double dy = point.y - true_y_;
      if (dx * dx + dy * dy <= radius_sq) {
        map_crop->points.push_back(point);
      }
    }
    map_crop->width = static_cast<uint32_t>(map_crop->size());
    map_crop->height = 1;

    CloudT::Ptr downsampled(new CloudT);
    pcl::VoxelGrid<PointT> voxel;
    voxel.setLeafSize(source_voxel_size_, source_voxel_size_, source_voxel_size_);
    voxel.setInputCloud(map_crop);
    voxel.filter(*downsampled);

    const Eigen::Matrix4f map_T_camera = planarTransform(
      true_x_, true_y_, true_z_, true_yaw_deg_);
    source_cloud_.reset(new CloudT);
    pcl::transformPointCloud(*downsampled, *source_cloud_, map_T_camera.inverse());
    source_cloud_->width = static_cast<uint32_t>(source_cloud_->size());
    source_cloud_->height = 1;
    source_cloud_->is_dense = false;
    if (source_cloud_->empty()) {
      throw std::runtime_error("synthetic source cloud is empty");
    }
    RCLCPP_INFO(
      get_logger(),
      "Synthetic source ready points=%zu true=(%.3f, %.3f, %.3f, %.3fdeg) guess_error=(%.3f, %.3f, %.3fdeg)",
      source_cloud_->size(), true_x_, true_y_, true_z_, true_yaw_deg_,
      guess_error_x_, guess_error_y_, guess_error_yaw_deg_);
  }

  void publishData()
  {
    ++publish_ticks_;
    const auto stamp = now();
    nav_msgs::msg::Odometry odom;
    odom.header.stamp = stamp;
    odom.header.frame_id = "camera_init";
    odom.child_frame_id = "aft_mapped";
    odom.pose.pose.orientation.w = 1.0;
    odom_pub_->publish(odom);

    sensor_msgs::msg::PointCloud2 cloud_msg;
    pcl::toROSMsg(*source_cloud_, cloud_msg);
    cloud_msg.header.stamp = stamp;
    cloud_msg.header.frame_id = "camera_init";
    cloud_pub_->publish(cloud_msg);

    if (!initial_pose_sent_ && publish_ticks_ >= 20) {
      geometry_msgs::msg::PoseWithCovarianceStamped initial;
      initial.header.stamp = stamp;
      initial.header.frame_id = "map";
      initial.pose.pose.position.x = true_x_ + guess_error_x_;
      initial.pose.pose.position.y = true_y_ + guess_error_y_;
      initial.pose.pose.position.z = true_z_;
      const double yaw = (true_yaw_deg_ + guess_error_yaw_deg_) * M_PI / 180.0;
      initial.pose.pose.orientation.z = std::sin(0.5 * yaw);
      initial.pose.pose.orientation.w = std::cos(0.5 * yaw);
      initial_pose_pub_->publish(initial);
      initial_pose_sent_ = true;
      RCLCPP_INFO(get_logger(), "Published synthetic /initialpose");
    }
  }

  std::string pcd_path_;
  double true_x_{-1.5};
  double true_y_{0.0};
  double true_z_{0.0};
  double true_yaw_deg_{25.0};
  double guess_error_x_{0.8};
  double guess_error_y_{-0.6};
  double guess_error_yaw_deg_{3.0};
  double crop_radius_{6.0};
  double source_voxel_size_{0.25};
  bool initial_pose_sent_{false};
  int publish_ticks_{0};
  CloudT::Ptr source_cloud_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initial_pose_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SyntheticLocalizationFeeder>());
  rclcpp::shutdown();
  return 0;
}

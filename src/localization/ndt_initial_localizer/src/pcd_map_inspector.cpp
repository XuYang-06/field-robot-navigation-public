#include <pcl/common/point_tests.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <Eigen/Core>
#include <Eigen/Eigenvalues>

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <string>

int main(int argc, char ** argv)
{
  if (argc != 2) {
    std::cerr << "usage: pcd_map_inspector /absolute/path/map.pcd\n";
    return 2;
  }

  const std::string path(argv[1]);
  pcl::PointCloud<pcl::PointXYZI> cloud;
  if (pcl::io::loadPCDFile(path, cloud) != 0) {
    std::cerr << "failed_to_load path=" << path << "\n";
    return 1;
  }

  Eigen::Vector3d min = Eigen::Vector3d::Constant(std::numeric_limits<double>::infinity());
  Eigen::Vector3d max = Eigen::Vector3d::Constant(-std::numeric_limits<double>::infinity());
  Eigen::Vector3d mean = Eigen::Vector3d::Zero();
  std::size_t finite_points = 0;
  for (const auto & point : cloud.points) {
    if (!pcl::isFinite(point)) {
      continue;
    }
    const Eigen::Vector3d p(point.x, point.y, point.z);
    min = min.cwiseMin(p);
    max = max.cwiseMax(p);
    mean += p;
    ++finite_points;
  }
  if (finite_points == 0) {
    std::cerr << "empty_cloud path=" << path << "\n";
    return 1;
  }
  mean /= static_cast<double>(finite_points);

  Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
  for (const auto & point : cloud.points) {
    if (!pcl::isFinite(point)) {
      continue;
    }
    const Eigen::Vector3d centered = Eigen::Vector3d(point.x, point.y, point.z) - mean;
    covariance += centered * centered.transpose();
  }
  covariance /= static_cast<double>(finite_points);
  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(covariance);
  const Eigen::Vector3d span = max - min;

  std::cout << std::fixed << std::setprecision(6)
            << "path=" << path << "\n"
            << "stored_points=" << cloud.size() << "\n"
            << "finite_points=" << finite_points << "\n"
            << "min_xyz=" << min.transpose() << "\n"
            << "max_xyz=" << max.transpose() << "\n"
            << "span_xyz=" << span.transpose() << "\n"
            << "span_diagonal=" << span.norm() << "\n"
            << "centroid_xyz=" << mean.transpose() << "\n"
            << "covariance_eigenvalues=" << solver.eigenvalues().transpose() << "\n";
  return 0;
}

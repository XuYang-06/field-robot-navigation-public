#include "ndt_initial_localizer/robot_ground_support.hpp"

#include <iostream>
#include <limits>
#include <vector>

struct Point {double x, y, z;};

int main()
{
  using ndt_initial_localizer::checkRobotGroundSupport;
  ndt_initial_localizer::RobotGroundSupportConfig config;
  config.min_sensor_gap = 0.77;
  config.max_sensor_gap = 0.93;
  int failures = 0;
  auto require = [&](bool condition, const char * description) {
      if (!condition) {
        std::cerr << "FAIL: " << description << '\n';
        ++failures;
      }
    };
  const std::vector<Point> floor{{-.15, -.15, -.61}, {.15, -.15, -.61},
    {-.15, .15, -.61}, {.15, .15, -.61}};
  auto valid = checkRobotGroundSupport(floor, 0., 0., .24, config);
  require(valid.passed && valid.support_points == 4U &&
    std::abs(valid.sensor_gap - .85) < 1e-12, "correct installed height has supported floor");

  // Regression: source-frame ground height can be valid while the accepted
  // map-frame sensor is about 20 cm too low, as in the wheel migration failure.
  auto low_pose = checkRobotGroundSupport(floor, 0., 0., .034484, config);
  require(!low_pose.passed && low_pose.nearby_points == 4U &&
    low_pose.reason == "NO_MAP_POINTS_AT_SENSOR_GAP" &&
    std::abs(low_pose.nearest_sensor_gap - .644484) < 1e-12,
    "accepted transform with wrong map-frame ground gap must fail");
  require(!checkRobotGroundSupport(floor, 1.5, 0., .24, config).passed,
    "farther visible floor cannot support the robot's current map position");
  require(!checkRobotGroundSupport(floor, 0., 0., 1.24, config).passed,
    "floor one metre below installed height cannot pass");

  const std::vector<Point> line{{-.2, -.2, -.61}, {0., 0., -.61}, {.2, .2, -.61}};
  require(!checkRobotGroundSupport(line, 0., 0., .24, config).passed,
    "wall edge or diagonal line is not two-dimensional support");
  const std::vector<Point> duplicates(100U, Point{0., 0., -.61});
  require(!checkRobotGroundSupport(duplicates, 0., 0., .24, config).passed,
    "many duplicate returns cannot fabricate spatial support");
  const std::vector<Point> pair{{-.15, -.15, -.61}, {.15, .15, -.61}};
  require(!checkRobotGroundSupport(pair, 0., 0., .24, config).passed,
    "two map points do not satisfy minimum support");
  const std::vector<Point> different_levels{{-.15, -.15, -.90}, {.15, -.15, -.85},
    {-.15, .15, -.80}};
  require(!checkRobotGroundSupport(different_levels, 0., 0., 0., config).passed,
    "different height layers cannot pool into a single supported floor");

  auto finite_floor = floor;
  finite_floor.push_back({0., 0., std::numeric_limits<double>::quiet_NaN()});
  finite_floor.push_back({std::numeric_limits<double>::infinity(), 0., -.61});
  require(checkRobotGroundSupport(finite_floor, 0., 0., .24, config).passed,
    "nonfinite map points are ignored while finite support remains usable");
  require(!checkRobotGroundSupport(floor,
    std::numeric_limits<double>::quiet_NaN(), 0., .24, config).passed,
    "nonfinite candidate position fails closed");

  const std::vector<Point> three_noncollinear{{0., 0., -.85}, {.1, 0., -.85}, {0., .1, -.85}};
  require(checkRobotGroundSupport(three_noncollinear, 0., 0., 0., config).passed,
    "three non-collinear 10 cm map voxels can support a candidate");
  auto invalid_config = config;
  invalid_config.min_points = 2;
  require(!checkRobotGroundSupport(floor, 0., 0., .24, invalid_config).passed,
    "invalid relaxed minimum-point configuration fails closed");

  // This necessary check deliberately does not claim full localization:
  // a wrong XY match on another continuous floor can still satisfy support.
  const std::vector<Point> translated_floor{{1.85, -.15, -.61}, {2.15, -.15, -.61},
    {1.85, .15, -.61}, {2.15, .15, -.61}};
  require(checkRobotGroundSupport(translated_floor, 2., 0., .24, config).passed,
    "ground support alone cannot establish unique localization");
  if (failures == 0) {
    std::cout << "13 robot-ground-support checks passed\n";
  }
  return failures == 0 ? 0 : 1;
}

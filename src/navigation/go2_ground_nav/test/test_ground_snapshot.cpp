#include "go2_ground_nav/ground_grid.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
struct TerrainPoint { double x, y, z, height; };
struct PlanResult {
  std::size_t cells;
  bool exact;
  bool clearance;
  double endpoint_distance;
  double length;
};

PlanResult evaluate(const go2_ground_nav::GroundGrid& grid, double robot_x,
                    double robot_y, double target_x, double target_y) {
  int sx, sy, gx, gy;
  if (!grid.worldToCell(robot_x, robot_y, sx, sy) ||
      !grid.worldToCell(target_x, target_y, gx, gy)) throw std::runtime_error("pose/target outside grid");
  const auto path = grid.plan(sx, sy, gx, gy, true, .1, .3);
  PlanResult result{path.size(), !path.empty() && path.back() == gy * grid.width() + gx,
                    true, 0., 0.};
  double previous_x = robot_x, previous_y = robot_y;
  for (const int id : path) {
    double x, y;
    grid.cellToWorld(id % grid.width(), id / grid.width(), x, y);
    result.clearance = result.clearance &&
        grid.segmentHasClearance(previous_x, previous_y, x, y, .25);
    result.length += std::hypot(x - previous_x, y - previous_y);
    previous_x = x;
    previous_y = y;
  }
  result.endpoint_distance = std::hypot(previous_x - robot_x, previous_y - robot_y);
  return result;
}

void printPlan(const PlanResult& result) {
  std::cout << "{\"cells\":" << result.cells << ",\"exact\":" << result.exact
            << ",\"continuous_clearance\":" << result.clearance
            << ",\"endpoint_distance_m\":" << result.endpoint_distance
            << ",\"length_m\":" << result.length << "}";
}
}  // namespace

// Offline reproduction of the four-box FAR/local-grid stall. CSV rows are:
// pose,body_x,body_y,yaw,goal_x,goal_y
// static|live,x,y,z,relative_height
// Optional target coordinates also validate the exact recorded FAR carrot.
// No ROS publishers, live process changes, or absolute data paths are used.
int main(int argc, char** argv) {
  try {
    if (argc != 2 && argc != 4)
      throw std::runtime_error("usage: test_ground_snapshot terrain_snapshot.csv [target_x target_y]");
    std::ifstream input(argv[1]);
    if (!input) throw std::runtime_error("cannot open terrain snapshot");
    std::vector<TerrainPoint> points;
    double robot_x = 0., robot_y = 0., goal_x = 0., goal_y = 0.;
    bool have_pose = false;
    std::string line;
    while (std::getline(input, line)) {
      std::replace(line.begin(), line.end(), ',', ' ');
      std::istringstream row(line);
      std::string kind;
      row >> kind;
      if (kind == "pose") {
        double yaw;
        if (!(row >> robot_x >> robot_y >> yaw >> goal_x >> goal_y))
          throw std::runtime_error("malformed pose row");
        have_pose = true;
      } else if (kind == "static" || kind == "live") {
        TerrainPoint point;
        if (!(row >> point.x >> point.y >> point.z >> point.height))
          throw std::runtime_error("malformed terrain row");
        points.push_back(point);
      } else {
        throw std::runtime_error("unknown snapshot row type");
      }
    }
    if (!have_pose || points.empty() || !std::isfinite(robot_x) || !std::isfinite(robot_y) ||
        !std::isfinite(goal_x) || !std::isfinite(goal_y))
      throw std::runtime_error("missing or invalid pose/terrain");
    go2_ground_nav::GroundGrid old_grid(161, 161, .1, robot_x - 8.05, robot_y - 8.05);
    go2_ground_nav::GroundGrid new_grid(161, 161, .1, robot_x - 8.05, robot_y - 8.05);
    for (const auto& point : points) {
      old_grid.addPoint(point.x, point.y, point.z, point.height, .1, .3);
      new_grid.addPoint(point.x, point.y, point.z, point.height, .1, .3);
    }
    const auto begin_old = std::chrono::steady_clock::now();
    old_grid.finalize(1, 2, .25, true, 1, .05);
    const auto begin_new = std::chrono::steady_clock::now();
    new_grid.finalize(1, 2, .25, true, 2, .05);
    const auto end = std::chrono::steady_clock::now();
    const double old_ms = std::chrono::duration<double, std::milli>(begin_new - begin_old).count();
    const double new_ms = std::chrono::duration<double, std::milli>(end - begin_new).count();
    std::size_t occupancy_changes = 0, raw_height_changes = 0;
    for (int y = 0; y < 161; ++y) for (int x = 0; x < 161; ++x) {
      occupancy_changes += old_grid.state(x, y) != new_grid.state(x, y);
      raw_height_changes += old_grid.groundZ(x, y) != new_grid.groundZ(x, y);
    }
    const auto old_goal = evaluate(old_grid, robot_x, robot_y, goal_x, goal_y);
    const auto new_goal = evaluate(new_grid, robot_x, robot_y, goal_x, goal_y);
    bool passed = !old_goal.exact && old_goal.cells >= 2 && old_goal.endpoint_distance < 1. &&
        new_goal.exact && new_goal.clearance && !occupancy_changes && !raw_height_changes;
    std::cout << std::boolalpha << std::setprecision(10)
              << "{\"terrain_points\":" << points.size()
              << ",\"occupancy_changes\":" << occupancy_changes
              << ",\"raw_height_changes\":" << raw_height_changes
              << ",\"old_finalize_ms\":" << old_ms << ",\"new_finalize_ms\":" << new_ms
              << ",\"old_goal\":";
    printPlan(old_goal);
    std::cout << ",\"new_goal\":";
    printPlan(new_goal);
    if (argc == 4) {
      const double x = std::stod(argv[2]), y = std::stod(argv[3]);
      const auto old_target = evaluate(old_grid, robot_x, robot_y, x, y);
      const auto new_target = evaluate(new_grid, robot_x, robot_y, x, y);
      passed = passed && !old_target.exact && old_target.endpoint_distance < 1. &&
          new_target.exact && new_target.clearance;
      std::cout << ",\"old_target\":";
      printPlan(old_target);
      std::cout << ",\"new_target\":";
      printPlan(new_target);
    }
    std::cout << ",\"passed\":" << passed << "}\n";
    return passed ? 0 : 1;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 2;
  }
}

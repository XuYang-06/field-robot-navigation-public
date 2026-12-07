// Offline geometry diagnostic. Never links ROS or sends robot commands.
#include "go2_ground_nav/ground_grid.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iostream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

struct Point {
  std::string source;
  double x, y, z, height;
};

int main(int argc, char** argv) {
  try {
    if (argc != 2) throw std::runtime_error("usage: analyze_grid_snapshot snapshot.csv");
    std::ifstream input(argv[1]);
    if (!input) throw std::runtime_error("cannot read snapshot");
    std::string line, kind;
    if (!std::getline(input, line)) throw std::runtime_error("empty snapshot");
    std::replace(line.begin(), line.end(), ',', ' ');
    std::istringstream pose(line);
    double bx, by, yaw, gx, gy;
    if (!(pose >> kind >> bx >> by >> yaw >> gx >> gy) || kind != "pose")
      throw std::runtime_error("invalid snapshot pose");
    const double cosine = std::cos(yaw), sine = std::sin(yaw);
    std::vector<Point> points;
    while (std::getline(input, line)) {
      std::replace(line.begin(), line.end(), ',', ' ');
      std::istringstream stream(line);
      Point point;
      if (!(stream >> point.source >> point.x >> point.y >> point.z >> point.height) ||
          (point.source != "static" && point.source != "live") ||
          !std::isfinite(point.x) || !std::isfinite(point.y) ||
          !std::isfinite(point.z) || !std::isfinite(point.height))
        throw std::runtime_error("invalid terrain point");
      points.push_back(point);
    }
    struct Mode { const char* name; double resolution, radius; bool drop_rear; };
    const std::vector<Mode> modes = {
      {"baseline_15cm_grid", .15, .35, false},
      {"fine_10cm_grid", .10, .35, false},
      {"UNSAFE_GEOMETRY_ONLY_10cm_radius", .10, .10, false},
      {"UNSAFE_GEOMETRY_ONLY_10cm_radius_drop_rear", .10, .10, true},
    };
    std::cout << "[";
    bool first = true;
    for (const auto& mode : modes) {
      const auto start = std::chrono::steady_clock::now();
      int size = static_cast<int>(std::ceil(16.0 / mode.resolution));
      if (size % 2 == 0) ++size;
      go2_ground_nav::GroundGrid grid(size, size, mode.resolution,
          bx - size * mode.resolution / 2., by - size * mode.resolution / 2.);
      int dropped = 0, static_near = 0, live_near = 0;
      for (const auto& point : points) {
        const double dx = point.x - bx, dy = point.y - by;
        const double forward = dx * cosine + dy * sine;
        if (mode.drop_rear && forward < 0. && point.height >= .30) {
          ++dropped;
          continue;
        }
        if (point.height >= .30 && std::hypot(dx, dy) <= .35) {
          if (point.source == "static") ++static_near; else ++live_near;
        }
        grid.addPoint(point.x, point.y, point.z, point.height, .10, .30);
      }
      grid.finalize(1, 2, mode.radius, true, 1, .05);
      int sx, sy, tx, ty;
      grid.worldToCell(bx, by, sx, sy);
      grid.worldToCell(gx, gy, tx, ty);
      const auto route = grid.plan(sx, sy, tx, ty, false, .10, .30);
      double original_sample_clearance = std::numeric_limits<double>::infinity();
      double from_x = bx, from_y = by;
      for (const int id : route) {
        double to_x, to_y;
        grid.cellToWorld(id % size, id / size, to_x, to_y);
        const double dx = to_x - from_x, dy = to_y - from_y;
        const double length_squared = dx * dx + dy * dy;
        for (const auto& point : points) {
          if (point.height < .30) continue;
          const double ratio = length_squared > 1e-12 ? std::max(0., std::min(1.,
              ((point.x - from_x) * dx + (point.y - from_y) * dy) / length_squared)) : 0.;
          original_sample_clearance = std::min(original_sample_clearance,
              std::hypot(point.x - from_x - ratio * dx, point.y - from_y - ratio * dy));
        }
        from_x = to_x; from_y = to_y;
      }
      int unknown = 0, free = 0, occupied = 0;
      for (int y = 0; y < size; ++y) for (int x = 0; x < size; ++x) {
        const auto state = grid.state(x, y);
        if (state == 0) ++unknown; else if (state == 1) ++free; else ++occupied;
      }
      const double ms = std::chrono::duration<double, std::milli>(
          std::chrono::steady_clock::now() - start).count();
      if (!first) std::cout << ',';
      first = false;
      std::cout << "{\"case\":\"" << mode.name << "\",\"resolution_m\":" << mode.resolution
                << ",\"radius_m\":" << mode.radius
                << ",\"drop_rear\":" << (mode.drop_rear ? "true" : "false")
                << ",\"start_state\":" << static_cast<int>(grid.state(sx, sy))
                << ",\"path_nodes\":" << route.size()
                << ",\"dropped_rear_obstacle_samples\":" << dropped
                << ",\"near_static_samples\":" << static_near
                << ",\"near_live_samples\":" << live_near
                << ",\"free_cells\":" << free << ",\"occupied_cells\":" << occupied
                << ",\"unknown_cells\":" << unknown << ",\"elapsed_ms\":" << ms
                << ",\"minimum_path_distance_to_original_obstacle_samples_m\":";
      if (std::isfinite(original_sample_clearance)) std::cout << original_sample_clearance;
      else std::cout << "null";
      std::cout << ",\"motion_output\":false}";
    }
    std::cout << "]\n";
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}

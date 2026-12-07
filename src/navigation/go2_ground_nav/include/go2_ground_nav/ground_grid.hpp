#pragma once

#include <cstdint>
#include <utility>
#include <vector>

namespace go2_ground_nav {

struct Cell {
  std::uint16_t ground_hits = 0;
  std::uint16_t obstacle_hits = 0;
  float ground_z_sum = 0.0f;
  float ground_z = 0.0f;
  float slope_ground_z = 0.0f;
  std::uint8_t state = 0;  // 0 unknown, 1 free, 2 occupied.
  std::uint8_t raw_state = 0;  // Same evidence before obstacle inflation.
};

class GroundGrid {
 public:
  GroundGrid(int width, int height, double resolution, double origin_x, double origin_y);
  int width() const { return width_; }
  int height() const { return height_; }
  double resolution() const { return resolution_; }
  double originX() const { return origin_x_; }
  double originY() const { return origin_y_; }
  bool worldToCell(double x, double y, int& ix, int& iy) const;
  void cellToWorld(int ix, int iy, double& x, double& y) const;
  void addPoint(double x, double y, double z, double relative_height,
                double free_height, double obstacle_height);
  // Cells that so far hold ground evidence and no obstacle evidence. Taken
  // after the static PCD layer, this marks surveyed floor.
  std::vector<std::uint8_t> floorOnlyMask() const;
  bool maskedFloor(const std::vector<std::uint8_t>& mask, double x, double y) const;
  // Slope filter: 0 raw, 1 legacy 3x3 median-gated mean, 2 robust 5x5 plane.
  // Only the slope estimate changes; raw step height and occupancy are retained.
  void finalize(int minimum_ground_hits, int minimum_obstacle_hits, double inflation_radius,
                bool precise_inflation = false, int slope_filter_radius = 0,
                double slope_filter_tolerance = 0.05);
  // Overlay already pair-confirmed raw returns onto a finalized terrain grid.
  // This adds occupied space only; it never creates ground or clears terrain.
  void overlayConfirmedObstacles(const std::vector<std::pair<double, double>>& points,
                                 double inflation_radius);
  bool canTraverse(int from_x, int from_y, int to_x, int to_y,
                   double max_step_height, double max_slope) const;
  bool segmentHasClearance(double from_x, double from_y, double to_x, double to_y,
                           double clearance) const;
  // Distance to the nearest confirmed obstacle point, or +inf beyond max_distance.
  double nearestObstacleDistance(double x, double y, double max_distance) const;
  const std::vector<std::pair<double, double>>& confirmedObstaclePoints() const { return confirmed_obstacles_; }
  bool traversable(int ix, int iy) const;
  std::uint8_t state(int ix, int iy) const;
  float groundZ(int ix, int iy) const;
  bool nearbyTraversableTarget(double target_x, double target_y, double max_distance,
                               int& cell_x, int& cell_y) const;
  bool directlySupported(int ix, int iy) const;
  bool departureTransition(int from_x, int from_y, int to_x, int to_y,
                           double max_step_height, double max_slope) const;
  bool frontIntrusionOnly(double x, double y, double yaw, double clearance) const;
  bool turningEnvelopeClear(double x, double y, double yaw, double half_width) const;
  bool departureHasClearance(double from_x, double from_y, double to_x, double to_y,
                             double clearance) const;
  std::vector<int> plan(int start_x, int start_y, int goal_x, int goal_y,
                        bool allow_partial, double max_step_height, double max_slope) const;

 private:
  int index(int ix, int iy) const { return iy * width_ + ix; }
  bool inside(int ix, int iy) const {
    return ix >= 0 && iy >= 0 && ix < width_ && iy < height_;
  }
  int width_;
  int height_;
  double resolution_;
  double origin_x_;
  double origin_y_;
  std::vector<Cell> cells_;
  std::vector<std::pair<double, double>> obstacle_samples_, confirmed_obstacles_;
};

}  // namespace go2_ground_nav

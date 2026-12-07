#include "go2_ground_nav/ground_grid.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <queue>
#include <stdexcept>

namespace go2_ground_nav {

namespace {
struct SlopeSample {
  double x;
  double y;
  double z;
  double weight;
};

// Predict the centre height of a robust local plane. Coordinates are expressed
// in cell units around the centre to keep the small normal equation conditioned.
// Unlike a neighbourhood mean, a fitted plane preserves a genuine affine slope
// even when obstacles leave the support asymmetric. No raw height is replaced.
bool robustPlaneCentre(std::array<SlopeSample, 25>& samples, std::size_t count,
                       double huber_knee, double& height) {
  if (count < 6 || !std::isfinite(huber_knee) || huber_knee <= 0.) return false;
  double coefficients[3]{};
  for (int iteration = 0; iteration < 5; ++iteration) {
    double matrix[3][4]{};
    for (std::size_t index = 0; index < count; ++index) {
      const auto& sample = samples[index];
      const double basis[3] = {sample.x, sample.y, 1.};
      for (int row = 0; row < 3; ++row) {
        for (int column = 0; column < 3; ++column)
          matrix[row][column] += sample.weight * basis[row] * basis[column];
        matrix[row][3] += sample.weight * basis[row] * sample.z;
      }
    }
    // Pivoted elimination rejects collinear/singular support. A failed fit
    // leaves the caller's original cell height as the slope estimate.
    for (int column = 0; column < 3; ++column) {
      int pivot = column;
      for (int row = column + 1; row < 3; ++row)
        if (std::abs(matrix[row][column]) > std::abs(matrix[pivot][column])) pivot = row;
      if (!std::isfinite(matrix[pivot][column]) ||
          std::abs(matrix[pivot][column]) < 1e-9) return false;
      for (int entry = column; entry < 4; ++entry)
        std::swap(matrix[column][entry], matrix[pivot][entry]);
      const double divisor = matrix[column][column];
      for (int entry = column; entry < 4; ++entry) matrix[column][entry] /= divisor;
      for (int row = 0; row < 3; ++row) {
        if (row == column) continue;
        const double multiplier = matrix[row][column];
        for (int entry = column; entry < 4; ++entry)
          matrix[row][entry] -= multiplier * matrix[column][entry];
      }
    }
    for (int index = 0; index < 3; ++index) {
      coefficients[index] = matrix[index][3];
      if (!std::isfinite(coefficients[index])) return false;
    }
    bool weights_changed = false;
    for (std::size_t index = 0; index < count; ++index) {
      auto& sample = samples[index];
      const double residual = std::abs(sample.z - (coefficients[0] * sample.x +
                                      coefficients[1] * sample.y + coefficients[2]));
      const double weight = residual <= huber_knee ? 1. : huber_knee / residual;
      weights_changed = weights_changed || std::abs(weight - sample.weight) > 1e-7;
      sample.weight = weight;
    }
    // Flat/affine support already has unit weights: avoid four redundant fits
    // in the common case, while mixed-height support retains the robust loop.
    if (!weights_changed) break;
  }
  height = coefficients[2];
  return true;
}
}  // namespace

GroundGrid::GroundGrid(int width, int height, double resolution, double origin_x, double origin_y)
    : width_(width), height_(height), resolution_(resolution),
      origin_x_(origin_x), origin_y_(origin_y) {
  if (width <= 0 || height <= 0 || !std::isfinite(resolution) || resolution <= 0.0 ||
      !std::isfinite(origin_x) || !std::isfinite(origin_y)) {
    throw std::invalid_argument("invalid grid geometry");
  }
  cells_.resize(static_cast<std::size_t>(width_) * static_cast<std::size_t>(height_));
}

bool GroundGrid::worldToCell(double x, double y, int& ix, int& iy) const {
  if (!std::isfinite(x) || !std::isfinite(y)) return false;
  ix = static_cast<int>(std::floor((x - origin_x_) / resolution_));
  iy = static_cast<int>(std::floor((y - origin_y_) / resolution_));
  return inside(ix, iy);
}

void GroundGrid::cellToWorld(int ix, int iy, double& x, double& y) const {
  x = origin_x_ + (ix + 0.5) * resolution_;
  y = origin_y_ + (iy + 0.5) * resolution_;
}

void GroundGrid::addPoint(double x, double y, double z, double relative_height,
                          double free_height, double obstacle_height) {
  int ix = 0, iy = 0;
  if (!worldToCell(x, y, ix, iy) || !std::isfinite(z) || !std::isfinite(relative_height)) return;
  Cell& cell = cells_[index(ix, iy)];
  if (relative_height >= 0.0 && relative_height <= free_height) {
    if (cell.ground_hits != std::numeric_limits<std::uint16_t>::max()) {
      ++cell.ground_hits;
      cell.ground_z_sum += static_cast<float>(z - relative_height);
    }
  } else if (relative_height >= obstacle_height) {
    if (cell.obstacle_hits != std::numeric_limits<std::uint16_t>::max()) ++cell.obstacle_hits;
    obstacle_samples_.emplace_back(x, y);
  }
}

std::vector<std::uint8_t> GroundGrid::floorOnlyMask() const {
  std::vector<std::uint8_t> mask(cells_.size(), 0U);
  for (std::size_t i = 0; i < cells_.size(); ++i)
    mask[i] = cells_[i].ground_hits > 0 && cells_[i].obstacle_hits == 0;
  return mask;
}

bool GroundGrid::maskedFloor(const std::vector<std::uint8_t>& mask, double x, double y) const {
  int ix = 0, iy = 0;
  if (mask.size() != cells_.size() || !worldToCell(x, y, ix, iy)) return false;
  return mask[index(ix, iy)] != 0U;
}

void GroundGrid::overlayConfirmedObstacles(
    const std::vector<std::pair<double, double>>& points, double inflation_radius) {
  if (!std::isfinite(inflation_radius) || inflation_radius < 0.)
    throw std::invalid_argument("invalid dynamic obstacle inflation");
  const int radius = static_cast<int>(std::ceil(inflation_radius / resolution_)) + 1;
  for (const auto& point : points) {
    int ix = 0, iy = 0;
    if (!worldToCell(point.first, point.second, ix, iy)) continue;
    confirmed_obstacles_.push_back(point);
    cells_[index(ix, iy)].state = cells_[index(ix, iy)].raw_state = 2;
    for (int dy = -radius; dy <= radius; ++dy) for (int dx = -radius; dx <= radius; ++dx) {
      if (!inside(ix + dx, iy + dy)) continue;
      const int destination = index(ix + dx, iy + dy);
      // Occupancy is a union. Static inflation and earlier overlapping returns
      // already cover this cell; keep every exact point above for continuous
      // collision checks, but avoid repeating its raster distance calculation.
      if (cells_[destination].state == 2) continue;
      double wx = 0., wy = 0.;
      cellToWorld(ix + dx, iy + dy, wx, wy);
      if (std::hypot(wx-point.first, wy-point.second) <= inflation_radius + 1e-9)
        cells_[destination].state = 2;
    }
  }
}

void GroundGrid::finalize(int minimum_ground_hits, int minimum_obstacle_hits,
                          double inflation_radius, bool precise_inflation,
                          int slope_filter_radius, double slope_filter_tolerance) {
  if (slope_filter_radius < 0 || slope_filter_radius > 2 ||
      !std::isfinite(slope_filter_tolerance) || slope_filter_tolerance < 0.0 ||
      slope_filter_tolerance > 0.05) throw std::invalid_argument("invalid slope filter");
  confirmed_obstacles_.clear();
  for (Cell& cell : cells_) {
    cell.state = 0;
    if (cell.ground_hits >= minimum_ground_hits) {
      cell.state = 1;
      cell.ground_z = cell.ground_z_sum / cell.ground_hits;
      cell.slope_ground_z = cell.ground_z;
    }
    if (cell.obstacle_hits >= minimum_obstacle_hits) cell.state = 2;
    cell.raw_state = cell.state;
  }
  if (slope_filter_radius == 1) {
    // Denoise only the slope estimate, never the raw step height or occupancy.
    // A median-gated local mean suppresses 5 cm PCD layer quantization without
    // averaging across a larger height discontinuity. Never fill unknown cells.
    for (int y = 0; y < height_; ++y) for (int x = 0; x < width_; ++x) {
      Cell& cell = cells_[index(x, y)];
      if (cell.state != 1) continue;
      // A 3x3 stencil has at most nine values. Avoid thousands of tiny heap
      // allocations every time the rolling grid is rebuilt.
      std::array<float, 9> heights;
      std::size_t height_count = 0;
      for (int dy = -1; dy <= 1; ++dy) for (int dx = -1; dx <= 1; ++dx) {
        if (!inside(x + dx, y + dy)) continue;
        const Cell& neighbor = cells_[index(x + dx, y + dy)];
        if (neighbor.state == 1) heights[height_count++] = neighbor.ground_z;
      }
      if (height_count < 3) continue;
      std::sort(heights.begin(), heights.begin() + height_count);
      const float median = heights[height_count / 2];
      double sum = 0.0;
      int count = 0;
      for (std::size_t i = 0; i < height_count; ++i) {
        const float height = heights[i];
        if (std::abs(height - median) <= slope_filter_tolerance + 1e-6) {
          sum += height;
          ++count;
        }
      }
      if (count >= 3) cell.slope_ground_z = static_cast<float>(sum / count);
    }
  }
  if (slope_filter_radius == 2) {
    for (int y = 0; y < height_; ++y) for (int x = 0; x < width_; ++x) {
      Cell& cell = cells_[index(x, y)];
      if (cell.raw_state != 1) continue;
      std::array<SlopeSample, 25> samples;
      std::size_t count = 0;
      for (int dy = -2; dy <= 2; ++dy) for (int dx = -2; dx <= 2; ++dx) {
        if (!inside(x + dx, y + dy)) continue;
        const Cell& neighbor = cells_[index(x + dx, y + dy)];
        if (neighbor.raw_state != 1 || !std::isfinite(neighbor.ground_z)) continue;
        samples[count++] = {static_cast<double>(dx), static_cast<double>(dy),
                            neighbor.ground_z, 1.};
      }
      double fitted_height = cell.ground_z;
      if (robustPlaneCentre(samples, count, slope_filter_tolerance * .5, fitted_height))
        cell.slope_ground_z = static_cast<float>(fitted_height);
    }
  }
  if (precise_inflation) {
    // Rasterize from actual returns, not a rounded obstacle-cell centre.
    // Keep original occupied cells occupied, and require the same hit evidence.
    std::vector<std::uint8_t> inflated(cells_.size(), 0);
    const int radius = static_cast<int>(std::ceil(std::max(0.0, inflation_radius) /
                                               resolution_)) + 1;
    for (const auto& point : obstacle_samples_) {
      int ix = 0, iy = 0;
      if (!worldToCell(point.first, point.second, ix, iy) ||
          cells_[index(ix, iy)].obstacle_hits < minimum_obstacle_hits) continue;
      confirmed_obstacles_.push_back(point);
      for (int dy = -radius; dy <= radius; ++dy) {
        for (int dx = -radius; dx <= radius; ++dx) {
          if (!inside(ix + dx, iy + dy)) continue;
          const int destination = index(ix + dx, iy + dy);
          // Stacked returns and fused static/live points repeatedly cover the
          // same disk. Occupancy is a union; an already covered cell needs no
          // further distance evaluation. Keep every confirmed return for the
          // continuous collision checks below.
          if (inflated[destination]) continue;
          double wx = 0.0, wy = 0.0;
          cellToWorld(ix + dx, iy + dy, wx, wy);
          if (std::hypot(wx - point.first, wy - point.second) <= inflation_radius + 1e-9)
            inflated[destination] = 1;
        }
      }
    }
    for (std::size_t i = 0; i < cells_.size(); ++i) {
      if (inflated[i]) cells_[i].state = 2;
    }
    return;
  }
  const int radius = static_cast<int>(std::ceil(std::max(0.0, inflation_radius) / resolution_));
  if (radius == 0) return;
  std::vector<std::uint8_t> inflated(cells_.size(), 0);
  for (int y = 0; y < height_; ++y) {
    for (int x = 0; x < width_; ++x) {
      if (cells_[index(x, y)].state != 2) continue;
      for (int dy = -radius; dy <= radius; ++dy) {
        for (int dx = -radius; dx <= radius; ++dx) {
          if (!inside(x + dx, y + dy)) continue;
          if (inflated[index(x + dx, y + dy)]) continue;
          if (std::hypot(dx * resolution_, dy * resolution_) <= inflation_radius + 1e-9)
            inflated[index(x + dx, y + dy)] = 1;
        }
      }
    }
  }
  for (std::size_t i = 0; i < cells_.size(); ++i) {
    if (inflated[i]) cells_[i].state = 2;
  }
}

bool GroundGrid::segmentHasClearance(double from_x, double from_y, double to_x, double to_y,
                                     double clearance) const {
  if (!std::isfinite(from_x) || !std::isfinite(from_y) || !std::isfinite(to_x) ||
      !std::isfinite(to_y) || !std::isfinite(clearance) || clearance < 0.0) return false;
  const double dx = to_x - from_x, dy = to_y - from_y;
  const double length_squared = dx * dx + dy * dy;
  const double radius = clearance + 1e-9;
  const double min_x = std::min(from_x, to_x) - radius;
  const double max_x = std::max(from_x, to_x) + radius;
  const double min_y = std::min(from_y, to_y) - radius;
  const double max_y = std::max(from_y, to_y) + radius;
  for (const auto& point : confirmed_obstacles_) {
    // Exact broad-phase rejection before the original capsule distance test.
    // This does not discard or downsample any in-range obstacle evidence.
    if (point.first < min_x || point.first > max_x ||
        point.second < min_y || point.second > max_y) continue;
    const double ratio = length_squared > 0.0 ? std::max(0.0, std::min(1.0,
        ((point.first - from_x) * dx + (point.second - from_y) * dy) / length_squared)) : 0.0;
    if (std::hypot(point.first - from_x - ratio * dx,
                   point.second - from_y - ratio * dy) <= clearance + 1e-9) return false;
  }
  return true;
}

double GroundGrid::nearestObstacleDistance(double x, double y, double max_distance) const {
  double best = std::numeric_limits<double>::infinity();
  if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(max_distance)) return best;
  for (const auto& point : confirmed_obstacles_) {
    if (std::abs(point.first - x) > max_distance || std::abs(point.second - y) > max_distance) continue;
    const double distance = std::hypot(point.first - x, point.second - y);
    if (distance <= max_distance) best = std::min(best, distance);
  }
  return best;
}

bool GroundGrid::traversable(int ix, int iy) const {
  return inside(ix, iy) && cells_[index(ix, iy)].state == 1;
}

std::uint8_t GroundGrid::state(int ix, int iy) const {
  return inside(ix, iy) ? cells_[index(ix, iy)].state : 0;
}

float GroundGrid::groundZ(int ix, int iy) const {
  return inside(ix, iy) ? cells_[index(ix, iy)].ground_z : 0.0f;
}

bool GroundGrid::nearbyTraversableTarget(double target_x, double target_y,
                                         double max_distance,
                                         int& cell_x, int& cell_y) const {
  int gx = 0, gy = 0;
  if (!std::isfinite(max_distance) || max_distance < 0.0 ||
      !worldToCell(target_x, target_y, gx, gy)) return false;
  const int range = static_cast<int>(std::ceil(max_distance / resolution_)) + 1;
  double best = max_distance + 1e-9;
  bool found = false;
  for (int dy = -range; dy <= range; ++dy) for (int dx = -range; dx <= range; ++dx) {
    const int x = gx + dx, y = gy + dy;
    if (!traversable(x, y)) continue;
    double wx = 0., wy = 0.;
    cellToWorld(x, y, wx, wy);
    const double distance = std::hypot(wx - target_x, wy - target_y);
    if (distance <= best) {
      best = distance;
      cell_x = x; cell_y = y;
      found = true;
    }
  }
  return found;
}

bool GroundGrid::canTraverse(int from_x, int from_y, int to_x, int to_y,
                             double max_step_height, double max_slope) const {
  if (!traversable(from_x, from_y) || !traversable(to_x, to_y)) return false;
  const int dx = to_x - from_x, dy = to_y - from_y;
  if (std::abs(dx) > 1 || std::abs(dy) > 1) return false;
  if (dx == 0 && dy == 0) return true;
  if (dx && dy && (!traversable(to_x, from_y) || !traversable(from_x, to_y))) return false;
  const Cell& from = cells_[index(from_x, from_y)];
  const Cell& to = cells_[index(to_x, to_y)];
  const double distance = resolution_ * std::hypot(dx, dy);
  return std::abs(to.ground_z - from.ground_z) <= max_step_height &&
         std::abs(to.slope_ground_z - from.slope_ground_z) <= max_slope * distance;
}

bool GroundGrid::directlySupported(int ix, int iy) const {
  return inside(ix, iy) && cells_[index(ix, iy)].raw_state == 1;
}

bool GroundGrid::departureTransition(int from_x, int from_y, int to_x, int to_y,
                                     double max_step_height, double max_slope) const {
  if (!directlySupported(from_x, from_y) || !directlySupported(to_x, to_y)) return false;
  const int dx = to_x - from_x, dy = to_y - from_y;
  if (std::abs(dx) > 1 || std::abs(dy) > 1) return false;
  if (dx == 0 && dy == 0) return true;
  if (dx && dy && (!directlySupported(to_x, from_y) ||
                   !directlySupported(from_x, to_y))) return false;
  const Cell& from = cells_[index(from_x, from_y)];
  const Cell& to = cells_[index(to_x, to_y)];
  const double distance = resolution_ * std::hypot(dx, dy);
  return std::abs(to.ground_z - from.ground_z) <= max_step_height &&
      std::abs(to.slope_ground_z - from.slope_ground_z) <= max_slope * distance;
}

bool GroundGrid::frontIntrusionOnly(double x, double y, double yaw, double clearance) const {
  if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(yaw) ||
      !std::isfinite(clearance) || clearance < 0.) return false;
  bool intrusion = false;
  const double radius = clearance + 1e-9;
  const double cos_yaw = std::cos(yaw), sin_yaw = std::sin(yaw);
  for (const auto& point : confirmed_obstacles_) {
    const double dx = point.first - x, dy = point.second - y;
    if (std::abs(dx) > radius || std::abs(dy) > radius) continue;
    if (std::hypot(dx, dy) > clearance + 1e-9) continue;
    intrusion = true;
    if (dx * cos_yaw + dy * sin_yaw <= .02) return false;
  }
  return intrusion;
}

bool GroundGrid::turningEnvelopeClear(double x, double y, double yaw, double half_width) const {
  if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(yaw) ||
      !std::isfinite(half_width) || half_width < 0.) return false;
  const double cos_yaw = std::cos(yaw), sin_yaw = std::sin(yaw);
  for (const auto& point : confirmed_obstacles_) {
    const double dx = point.first - x, dy = point.second - y;
    const double forward = dx * cos_yaw + dy * sin_yaw;
    const double lateral = -dx * sin_yaw + dy * cos_yaw;
    // A 2 cm forward buffer beyond the existing raw close-body zone. Static
    // returns remain visible even when the sensor-centred minimum range hides
    // the initial front obstacle from the raw callback.
    if (forward > -.43 && forward < .45 && std::abs(lateral) < half_width) return false;
  }
  return true;
}

bool GroundGrid::departureHasClearance(double from_x, double from_y, double to_x, double to_y,
                                       double clearance) const {
  if (!std::isfinite(from_x) || !std::isfinite(from_y) || !std::isfinite(to_x) ||
      !std::isfinite(to_y) || !std::isfinite(clearance) || clearance < 0.) return false;
  const double dx = to_x - from_x, dy = to_y - from_y;
  const double length_squared = dx * dx + dy * dy;
  const double radius = clearance + 1e-9;
  const double min_x = std::min(from_x, to_x) - radius;
  const double max_x = std::max(from_x, to_x) + radius;
  const double min_y = std::min(from_y, to_y) - radius;
  const double max_y = std::max(from_y, to_y) + radius;
  for (const auto& point : confirmed_obstacles_) {
    // This same box also contains the full initial intrusion circle, so the
    // monotonic-separation rule is still checked for every initial intrusion.
    if (point.first < min_x || point.first > max_x ||
        point.second < min_y || point.second > max_y) continue;
    const double px = point.first - from_x, py = point.second - from_y;
    const double initial = std::hypot(px, py);
    const double dot = px * dx + py * dy;
    if (initial <= clearance + 1e-9) {
      // Every initial intrusion must move monotonically farther away. A
      // better minimum distance does NOT excuse approaching a different one.
      if (dot > 1e-12) return false;
    } else {
      const double ratio = length_squared > 0. ? std::max(0., std::min(1.,
          dot / length_squared)) : 0.;
      if (std::hypot(px - ratio * dx, py - ratio * dy) <= clearance + 1e-9) return false;
    }
  }
  return true;
}

std::vector<int> GroundGrid::plan(int start_x, int start_y, int goal_x, int goal_y,
                                  bool allow_partial, double max_step_height,
                                  double max_slope) const {
  if (!traversable(start_x, start_y)) return {};
  const int start = index(start_x, start_y);
  const int goal = inside(goal_x, goal_y) ? index(goal_x, goal_y) : -1;
  const auto heuristic = [&](int id) {
    return std::hypot((id % width_ - goal_x) * resolution_,
                      (id / width_ - goal_y) * resolution_);
  };
  using QueueItem = std::pair<double, int>;
  std::priority_queue<QueueItem, std::vector<QueueItem>, std::greater<QueueItem>> queue;
  std::vector<double> g(cells_.size(), std::numeric_limits<double>::infinity());
  std::vector<int> parent(cells_.size(), -1);
  std::vector<std::uint8_t> closed(cells_.size(), 0);
  g[start] = 0.0;
  queue.push({heuristic(start), start});
  int best = start;
  double best_h = heuristic(start);
  int destination = -1;
  while (!queue.empty()) {
    const int current = queue.top().second;
    queue.pop();
    if (closed[current]) continue;
    closed[current] = 1;
    const double h = heuristic(current);
    if (h < best_h) { best_h = h; best = current; }
    if (current == goal) { destination = current; break; }
    const int x = current % width_, y = current / width_;
    for (int dy = -1; dy <= 1; ++dy) {
      for (int dx = -1; dx <= 1; ++dx) {
        if (dx == 0 && dy == 0) continue;
        const int nx = x + dx, ny = y + dy;
        if (!canTraverse(x, y, nx, ny, max_step_height, max_slope)) continue;
        const double length = resolution_ * std::hypot(dx, dy);
        const int next = index(nx, ny);
        const double tentative = g[current] + length;
        if (tentative < g[next]) {
          g[next] = tentative;
          parent[next] = current;
          queue.push({tentative + heuristic(next), next});
        }
      }
    }
  }
  if (destination < 0 && allow_partial && best != start) destination = best;
  if (destination < 0) return {};
  std::vector<int> path;
  for (int id = destination; id >= 0; id = parent[id]) path.push_back(id);
  std::reverse(path.begin(), path.end());
  return path;
}

}  // namespace go2_ground_nav

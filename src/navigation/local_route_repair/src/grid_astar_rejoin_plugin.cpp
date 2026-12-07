#include "local_route_repair/grid_astar_rejoin_plugin.hpp"

#include <pluginlib/class_list_macros.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <queue>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace local_route_repair
{
namespace
{

constexpr double kEpsilon = 1.0e-9;
constexpr double kPi = 3.14159265358979323846;

bool finitePoint(const Point3D & point)
{
  return std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z);
}

double distance2D(const Point3D & a, const Point3D & b)
{
  return std::hypot(a.x - b.x, a.y - b.y);
}

double pathLength(const std::vector<Point3D> & path)
{
  double length = 0.0;
  for (std::size_t i = 1; i < path.size(); ++i) {
    length += distance2D(path[i - 1], path[i]);
  }
  return length;
}

double normalizedAngle(double angle)
{
  while (angle > kPi) {
    angle -= 2.0 * kPi;
  }
  while (angle < -kPi) {
    angle += 2.0 * kPi;
  }
  return angle;
}

struct PathGeometry
{
  std::vector<double> cumulative;
  double total_length{0.0};
};

PathGeometry buildPathGeometry(const std::vector<Point3D> & path)
{
  PathGeometry geometry;
  geometry.cumulative.resize(path.size(), 0.0);
  for (std::size_t i = 1; i < path.size(); ++i) {
    geometry.cumulative[i] =
      geometry.cumulative[i - 1] + distance2D(path[i - 1], path[i]);
  }
  if (!geometry.cumulative.empty()) {
    geometry.total_length = geometry.cumulative.back();
  }
  return geometry;
}

Point3D pointAtS(
  const std::vector<Point3D> & path, const PathGeometry & geometry, const double requested_s)
{
  if (path.empty()) {
    return {};
  }
  if (path.size() == 1 || geometry.total_length <= kEpsilon) {
    return path.front();
  }

  const double s = std::max(0.0, std::min(requested_s, geometry.total_length));
  const auto upper = std::upper_bound(geometry.cumulative.begin(), geometry.cumulative.end(), s);
  if (upper == geometry.cumulative.begin()) {
    return path.front();
  }
  if (upper == geometry.cumulative.end()) {
    return path.back();
  }

  const std::size_t next = static_cast<std::size_t>(upper - geometry.cumulative.begin());
  const std::size_t previous = next - 1;
  const double segment_length = geometry.cumulative[next] - geometry.cumulative[previous];
  if (segment_length <= kEpsilon) {
    return path[next];
  }
  const double ratio = (s - geometry.cumulative[previous]) / segment_length;
  return Point3D{
    path[previous].x + ratio * (path[next].x - path[previous].x),
    path[previous].y + ratio * (path[next].y - path[previous].y),
    path[previous].z + ratio * (path[next].z - path[previous].z)};
}

double tangentAtS(
  const std::vector<Point3D> & path, const PathGeometry & geometry, const double requested_s)
{
  if (path.size() < 2) {
    return 0.0;
  }
  const double sample = std::max(0.02, std::min(0.10, geometry.total_length * 0.05));
  const Point3D before = pointAtS(path, geometry, requested_s - sample);
  const Point3D after = pointAtS(path, geometry, requested_s + sample);
  return std::atan2(after.y - before.y, after.x - before.x);
}

double projectProgress(
  const std::vector<Point3D> & path, const PathGeometry & geometry, const Point3D & robot,
  const double previous_progress, const double backtrack_window)
{
  if (path.size() < 2) {
    return 0.0;
  }

  const double search_min = std::max(0.0, previous_progress - backtrack_window);
  double best_distance_square = std::numeric_limits<double>::infinity();
  double best_s = std::min(previous_progress, geometry.total_length);

  for (std::size_t i = 0; i + 1 < path.size(); ++i) {
    if (geometry.cumulative[i + 1] + kEpsilon < search_min) {
      continue;
    }
    const double dx = path[i + 1].x - path[i].x;
    const double dy = path[i + 1].y - path[i].y;
    const double denominator = dx * dx + dy * dy;
    if (denominator <= kEpsilon) {
      continue;
    }
    const double raw_t = ((robot.x - path[i].x) * dx + (robot.y - path[i].y) * dy) /
      denominator;
    const double t = std::max(0.0, std::min(1.0, raw_t));
    const double projected_x = path[i].x + t * dx;
    const double projected_y = path[i].y + t * dy;
    const double distance_square =
      (robot.x - projected_x) * (robot.x - projected_x) +
      (robot.y - projected_y) * (robot.y - projected_y);
    const double candidate_s = geometry.cumulative[i] + t * std::sqrt(denominator);
    if (candidate_s + kEpsilon < search_min) {
      continue;
    }
    if (distance_square < best_distance_square) {
      best_distance_square = distance_square;
      best_s = candidate_s;
    }
  }

  return std::max(
    std::min(previous_progress, geometry.total_length),
    std::min(best_s, geometry.total_length));
}

std::vector<Point3D> remainingPath(
  const std::vector<Point3D> & path, const PathGeometry & geometry, const double progress)
{
  std::vector<Point3D> remaining;
  if (path.empty()) {
    return remaining;
  }
  remaining.push_back(pointAtS(path, geometry, progress));
  for (std::size_t i = 0; i < path.size(); ++i) {
    if (geometry.cumulative[i] > progress + 1.0e-4) {
      if (distance2D(remaining.back(), path[i]) > 1.0e-4) {
        remaining.push_back(path[i]);
      }
    }
  }
  return remaining;
}

class LocalGrid
{
public:
  LocalGrid(const Point3D & center, const RepairParameters & parameters)
  : resolution_(parameters.grid_resolution), radius_(parameters.local_radius), center_(center)
  {
    const int half_cells = static_cast<int>(std::ceil(radius_ / resolution_));
    width_ = 2 * half_cells + 1;
    height_ = width_;
    min_x_ = center_.x - static_cast<double>(half_cells) * resolution_;
    min_y_ = center_.y - static_cast<double>(half_cells) * resolution_;
    counts_.assign(cellCount(), 0);
    source_obstacle_.assign(cellCount(), false);
    occupied_.assign(cellCount(), false);
    obstacle_distance_.assign(cellCount(), std::numeric_limits<double>::infinity());
  }

  void build(const std::vector<Point3D> & obstacles, const RepairParameters & parameters)
  {
    for (const auto & point : obstacles) {
      if (!finitePoint(point) || distance2D(point, center_) > radius_) {
        continue;
      }
      int x = 0;
      int y = 0;
      if (worldToCell(point.x, point.y, x, y)) {
        counts_[index(x, y)]++;
      }
    }

    for (std::size_t i = 0; i < counts_.size(); ++i) {
      if (counts_[i] >= parameters.min_points_per_obstacle_cell) {
        source_obstacle_[i] = true;
        ++source_obstacle_count_;
      }
    }

    computeObstacleDistance();

    const double inflation = parameters.footprint_radius + parameters.safety_margin;
    const int inflation_cells = static_cast<int>(std::ceil(inflation / resolution_));
    const double inflation_square = inflation * inflation;
    for (int y = 0; y < height_; ++y) {
      for (int x = 0; x < width_; ++x) {
        if (!source_obstacle_[index(x, y)]) {
          continue;
        }
        const Point3D obstacle_center = cellCenter(x, y);
        for (int offset_y = -inflation_cells; offset_y <= inflation_cells; ++offset_y) {
          for (int offset_x = -inflation_cells; offset_x <= inflation_cells; ++offset_x) {
            const int target_x = x + offset_x;
            const int target_y = y + offset_y;
            if (!inRange(target_x, target_y)) {
              continue;
            }
            const Point3D target_center = cellCenter(target_x, target_y);
            const double dx = target_center.x - obstacle_center.x;
            const double dy = target_center.y - obstacle_center.y;
            if (dx * dx + dy * dy <= inflation_square + kEpsilon) {
              occupied_[index(target_x, target_y)] = true;
            }
          }
        }
      }
    }

    const double usable_radius = std::max(0.0, radius_ - parameters.safety_margin);
    for (int y = 0; y < height_; ++y) {
      for (int x = 0; x < width_; ++x) {
        if (distance2D(cellCenter(x, y), center_) > usable_radius) {
          occupied_[index(x, y)] = true;
        }
      }
    }
  }

  bool worldToCell(const double world_x, const double world_y, int & x, int & y) const
  {
    x = static_cast<int>(std::floor((world_x - min_x_) / resolution_ + 0.5));
    y = static_cast<int>(std::floor((world_y - min_y_) / resolution_ + 0.5));
    return inRange(x, y);
  }

  Point3D cellCenter(const int x, const int y) const
  {
    return Point3D{min_x_ + static_cast<double>(x) * resolution_,
      min_y_ + static_cast<double>(y) * resolution_, center_.z};
  }

  bool occupiedCell(const int x, const int y) const
  {
    return !inRange(x, y) || occupied_[index(x, y)];
  }

  bool occupiedWorld(const Point3D & point) const
  {
    int x = 0;
    int y = 0;
    return !worldToCell(point.x, point.y, x, y) || occupiedCell(x, y);
  }

  double obstacleDistance(const int x, const int y) const
  {
    if (!inRange(x, y)) {
      return 0.0;
    }
    return obstacle_distance_[index(x, y)];
  }

  bool lineFree(const Point3D & start, const Point3D & end) const
  {
    const double length = distance2D(start, end);
    const double step = std::max(0.01, resolution_ * 0.35);
    const int samples = std::max(1, static_cast<int>(std::ceil(length / step)));
    for (int i = 0; i <= samples; ++i) {
      const double ratio = static_cast<double>(i) / static_cast<double>(samples);
      const Point3D sample{
        start.x + ratio * (end.x - start.x),
        start.y + ratio * (end.y - start.y),
        start.z + ratio * (end.z - start.z)};
      if (occupiedWorld(sample)) {
        return false;
      }
    }
    return true;
  }

  int width() const {return width_;}
  int height() const {return height_;}
  std::size_t sourceObstacleCount() const {return source_obstacle_count_;}

private:
  struct DistanceNode
  {
    double distance;
    int cell_index;
  };

  struct GreaterDistance
  {
    bool operator()(const DistanceNode & left, const DistanceNode & right) const
    {
      return left.distance > right.distance;
    }
  };

  bool inRange(const int x, const int y) const
  {
    return x >= 0 && x < width_ && y >= 0 && y < height_;
  }

  std::size_t cellCount() const
  {
    return static_cast<std::size_t>(width_) * static_cast<std::size_t>(height_);
  }

  int index(const int x, const int y) const
  {
    return y * width_ + x;
  }

  void computeObstacleDistance()
  {
    std::priority_queue<DistanceNode, std::vector<DistanceNode>, GreaterDistance> open;
    for (std::size_t i = 0; i < source_obstacle_.size(); ++i) {
      if (source_obstacle_[i]) {
        obstacle_distance_[i] = 0.0;
        open.push(DistanceNode{0.0, static_cast<int>(i)});
      }
    }

    constexpr std::array<int, 8> dx{{1, 1, 0, -1, -1, -1, 0, 1}};
    constexpr std::array<int, 8> dy{{0, 1, 1, 1, 0, -1, -1, -1}};
    while (!open.empty()) {
      const DistanceNode current = open.top();
      open.pop();
      if (current.distance > obstacle_distance_[current.cell_index] + kEpsilon) {
        continue;
      }
      const int current_x = current.cell_index % width_;
      const int current_y = current.cell_index / width_;
      for (std::size_t direction = 0; direction < dx.size(); ++direction) {
        const int next_x = current_x + dx[direction];
        const int next_y = current_y + dy[direction];
        if (!inRange(next_x, next_y)) {
          continue;
        }
        const int next_index = index(next_x, next_y);
        const double step = (dx[direction] != 0 && dy[direction] != 0) ?
          resolution_ * std::sqrt(2.0) : resolution_;
        const double candidate = current.distance + step;
        if (candidate + kEpsilon < obstacle_distance_[next_index]) {
          obstacle_distance_[next_index] = candidate;
          open.push(DistanceNode{candidate, next_index});
        }
      }
    }
  }

  double resolution_;
  double radius_;
  Point3D center_;
  int width_{0};
  int height_{0};
  double min_x_{0.0};
  double min_y_{0.0};
  std::vector<int> counts_;
  std::vector<bool> source_obstacle_;
  std::vector<bool> occupied_;
  std::vector<double> obstacle_distance_;
  std::size_t source_obstacle_count_{0};
};

struct CollisionScan
{
  bool blocked{false};
  double first_s{std::numeric_limits<double>::quiet_NaN()};
  double last_s{std::numeric_limits<double>::quiet_NaN()};
  double visible_end_s{0.0};
};

CollisionScan scanPath(
  const std::vector<Point3D> & path, const PathGeometry & geometry, const Point3D & robot,
  const double begin_s, const LocalGrid & grid, const RepairParameters & parameters)
{
  CollisionScan scan;
  scan.visible_end_s = begin_s;
  const double maximum_end = std::min(
    geometry.total_length, begin_s + parameters.local_radius * 1.25);
  const double step = std::max(0.01, parameters.collision_sample_step);
  // 给世界坐标到栅格中心的量化误差预留一个栅格，否则视野圆边缘的自由路径点
  // 可能落入已经封闭的边界单元，被误判成真实障碍物。
  const double visible_radius = std::max(
    0.0,
    parameters.local_radius - parameters.safety_margin - parameters.grid_resolution);

  for (double s = begin_s; s <= maximum_end + kEpsilon; s += step) {
    const double clamped_s = std::min(s, maximum_end);
    const Point3D point = pointAtS(path, geometry, clamped_s);
    if (distance2D(point, robot) > visible_radius) {
      break;
    }
    scan.visible_end_s = clamped_s;
    if (grid.occupiedWorld(point)) {
      if (!scan.blocked) {
        scan.blocked = true;
        scan.first_s = clamped_s;
      }
      scan.last_s = clamped_s;
    }
    if (clamped_s >= maximum_end - kEpsilon) {
      break;
    }
  }
  return scan;
}

bool pathRangeFree(
  const std::vector<Point3D> & path, const PathGeometry & geometry, const LocalGrid & grid,
  const double begin_s, const double end_s, const double sample_step)
{
  if (end_s + kEpsilon < begin_s) {
    return false;
  }
  const double step = std::max(0.01, sample_step);
  for (double s = begin_s; s <= end_s + kEpsilon; s += step) {
    if (grid.occupiedWorld(pointAtS(path, geometry, std::min(s, end_s)))) {
      return false;
    }
  }
  return true;
}

struct AStarResult
{
  bool success{false};
  std::vector<Point3D> path;
  double cost{std::numeric_limits<double>::infinity()};
  double minimum_clearance{std::numeric_limits<double>::infinity()};
  std::size_t expanded_nodes{0};
};

AStarResult planAStar(
  const LocalGrid & grid, const Point3D & start, const Point3D & goal,
  const RepairParameters & parameters)
{
  AStarResult result;
  int start_x = 0;
  int start_y = 0;
  int goal_x = 0;
  int goal_y = 0;
  if (!grid.worldToCell(start.x, start.y, start_x, start_y) ||
    !grid.worldToCell(goal.x, goal.y, goal_x, goal_y) ||
    grid.occupiedCell(start_x, start_y) || grid.occupiedCell(goal_x, goal_y))
  {
    return result;
  }

  const int width = grid.width();
  const int height = grid.height();
  const int cell_count = width * height;
  const int start_index = start_y * width + start_x;
  const int goal_index = goal_y * width + goal_x;

  struct OpenNode
  {
    double f;
    int index;
  };
  struct GreaterF
  {
    bool operator()(const OpenNode & left, const OpenNode & right) const
    {
      return left.f > right.f;
    }
  };

  std::priority_queue<OpenNode, std::vector<OpenNode>, GreaterF> open;
  std::vector<double> g(static_cast<std::size_t>(cell_count),
    std::numeric_limits<double>::infinity());
  std::vector<int> parent(static_cast<std::size_t>(cell_count), -1);
  std::vector<bool> closed(static_cast<std::size_t>(cell_count), false);

  auto heuristic = [&](const int x, const int y) {
      return std::hypot(static_cast<double>(goal_x - x), static_cast<double>(goal_y - y)) *
             parameters.grid_resolution;
    };

  g[start_index] = 0.0;
  open.push(OpenNode{heuristic(start_x, start_y), start_index});

  constexpr std::array<int, 8> dx{{1, 1, 0, -1, -1, -1, 0, 1}};
  constexpr std::array<int, 8> dy{{0, 1, 1, 1, 0, -1, -1, -1}};

  while (!open.empty()) {
    const OpenNode current = open.top();
    open.pop();
    if (closed[current.index]) {
      continue;
    }
    closed[current.index] = true;
    ++result.expanded_nodes;
    if (current.index == goal_index) {
      break;
    }

    const int current_x = current.index % width;
    const int current_y = current.index / width;
    for (std::size_t direction = 0; direction < dx.size(); ++direction) {
      const int next_x = current_x + dx[direction];
      const int next_y = current_y + dy[direction];
      if (next_x < 0 || next_x >= width || next_y < 0 || next_y >= height ||
        grid.occupiedCell(next_x, next_y))
      {
        continue;
      }
      if (dx[direction] != 0 && dy[direction] != 0 &&
        (grid.occupiedCell(current_x + dx[direction], current_y) ||
        grid.occupiedCell(current_x, current_y + dy[direction])))
      {
        continue;
      }

      const int next_index = next_y * width + next_x;
      if (closed[next_index]) {
        continue;
      }
      const double step = (dx[direction] != 0 && dy[direction] != 0) ?
        parameters.grid_resolution * std::sqrt(2.0) : parameters.grid_resolution;
      const double clearance = grid.obstacleDistance(next_x, next_y);
      double clearance_ratio = 0.0;
      if (std::isfinite(clearance) && parameters.preferred_clearance > kEpsilon) {
        clearance_ratio = std::max(
          0.0, (parameters.preferred_clearance - clearance) / parameters.preferred_clearance);
      }
      const double step_cost = step *
        (1.0 + parameters.clearance_cost_weight * clearance_ratio * clearance_ratio);
      const double candidate_g = g[current.index] + step_cost;
      if (candidate_g + kEpsilon < g[next_index]) {
        g[next_index] = candidate_g;
        parent[next_index] = current.index;
        open.push(OpenNode{candidate_g + heuristic(next_x, next_y), next_index});
      }
    }
  }

  if (!closed[goal_index]) {
    return result;
  }

  std::vector<int> reversed_indices;
  for (int current = goal_index; current >= 0; current = parent[current]) {
    reversed_indices.push_back(current);
    if (current == start_index) {
      break;
    }
  }
  if (reversed_indices.empty() || reversed_indices.back() != start_index) {
    return result;
  }
  std::reverse(reversed_indices.begin(), reversed_indices.end());

  std::vector<Point3D> raw_path;
  raw_path.reserve(reversed_indices.size());
  for (const int index : reversed_indices) {
    const int x = index % width;
    const int y = index / width;
    raw_path.push_back(grid.cellCenter(x, y));
    result.minimum_clearance = std::min(
      result.minimum_clearance,
      std::max(0.0, grid.obstacleDistance(x, y) - parameters.footprint_radius));
  }
  raw_path.front() = start;
  raw_path.back() = goal;

  std::vector<Point3D> simplified;
  simplified.push_back(raw_path.front());
  std::size_t anchor = 0;
  while (anchor + 1 < raw_path.size()) {
    std::size_t farthest = anchor + 1;
    for (std::size_t candidate = raw_path.size() - 1; candidate > anchor + 1; --candidate) {
      if (grid.lineFree(raw_path[anchor], raw_path[candidate])) {
        farthest = candidate;
        break;
      }
    }
    simplified.push_back(raw_path[farthest]);
    anchor = farthest;
  }

  const double planar_length = pathLength(simplified);
  double accumulated = 0.0;
  for (std::size_t i = 0; i < simplified.size(); ++i) {
    if (i > 0) {
      accumulated += distance2D(simplified[i - 1], simplified[i]);
    }
    const double ratio = planar_length > kEpsilon ? accumulated / planar_length : 1.0;
    simplified[i].z = start.z + ratio * (goal.z - start.z);
  }

  result.success = true;
  result.cost = g[goal_index];
  result.path = std::move(simplified);
  return result;
}

void appendGlobalRemainder(
  std::vector<Point3D> & active_path, const std::vector<Point3D> & global_path,
  const PathGeometry & geometry, const double rejoin_s)
{
  const std::vector<Point3D> remainder = remainingPath(global_path, geometry, rejoin_s);
  for (const auto & point : remainder) {
    if (active_path.empty() || distance2D(active_path.back(), point) > 1.0e-4) {
      active_path.push_back(point);
    }
  }
}

}  // namespace

class GridAStarRejoinPlugin::Impl
{
public:
  void configure(const RepairParameters & parameters)
  {
    if (parameters.grid_resolution <= 0.0 || parameters.local_radius <= 0.0 ||
      parameters.footprint_radius < 0.0 || parameters.safety_margin < 0.0 ||
      parameters.local_radius <= parameters.footprint_radius + parameters.safety_margin ||
      parameters.min_points_per_obstacle_cell <= 0 ||
      parameters.block_confirm_frames <= 0 || parameters.clear_confirm_frames <= 0 ||
      parameters.rejoin_candidate_spacing <= 0.0 || parameters.maximum_rejoin_candidates <= 0)
    {
      throw std::invalid_argument("local_route_repair parameters are outside their valid range");
    }
    parameters_ = parameters;
    configured_ = true;
    reset();
  }

  void reset()
  {
    route_version_ = 0;
    blocked_frames_ = 0;
    clear_frames_ = 0;
    last_state_ = RepairState::IDLE;
    last_active_path_.clear();
    last_detour_path_.clear();
    last_rejoin_s_ = std::numeric_limits<double>::quiet_NaN();
  }

  RepairResult repair(const RepairRequest & request)
  {
    RepairResult result;
    if (!configured_) {
      result.state = RepairState::INVALID_INPUT;
      result.reason = "plugin is not configured";
      return result;
    }
    if (request.global_path.size() < 2 || !finitePoint(request.robot)) {
      result.state = RepairState::INVALID_INPUT;
      result.reason = "global path needs at least two finite points and robot pose must be finite";
      return result;
    }
    for (const auto & point : request.global_path) {
      if (!finitePoint(point)) {
        result.state = RepairState::INVALID_INPUT;
        result.reason = "global path contains a non-finite point";
        return result;
      }
    }

    if (route_version_ != request.route_version) {
      reset();
      route_version_ = request.route_version;
    }

    const PathGeometry geometry = buildPathGeometry(request.global_path);
    if (geometry.total_length <= kEpsilon) {
      result.state = RepairState::INVALID_INPUT;
      result.reason = "global path has zero planar length";
      return result;
    }
    result.progress = projectProgress(
      request.global_path, geometry, request.robot,
      std::max(0.0, request.previous_progress), parameters_.projection_backtrack_window);

    LocalGrid grid(request.robot, parameters_);
    grid.build(request.obstacle_points, parameters_);
    result.obstacle_cells = grid.sourceObstacleCount();

    if (grid.occupiedWorld(request.robot)) {
      blocked_frames_ = parameters_.block_confirm_frames;
      clear_frames_ = 0;
      last_state_ = RepairState::ROBOT_IN_COLLISION;
      last_active_path_.clear();
      last_detour_path_.clear();
      result.state = RepairState::ROBOT_IN_COLLISION;
      result.reason = "robot center is inside the inflated local obstacle map";
      return result;
    }

    const CollisionScan collision = scanPath(
      request.global_path, geometry, request.robot, result.progress, grid, parameters_);
    result.block_begin_s = collision.first_s;
    result.block_end_s = collision.last_s;

    if (!collision.blocked) {
      blocked_frames_ = 0;
      ++clear_frames_;

      if (last_state_ == RepairState::LOCAL_DETOUR &&
        clear_frames_ < parameters_.clear_confirm_frames && last_active_path_.size() >= 2)
      {
        const PathGeometry previous_geometry = buildPathGeometry(last_active_path_);
        const double previous_progress = projectProgress(
          last_active_path_, previous_geometry, request.robot, 0.0,
          parameters_.projection_backtrack_window);
        const CollisionScan previous_collision = scanPath(
          last_active_path_, previous_geometry, request.robot, previous_progress, grid,
          parameters_);
        if (!previous_collision.blocked) {
          result.state = RepairState::LOCAL_DETOUR;
          result.path_valid = true;
          result.reason = "waiting for consecutive clear frames before returning to global route";
          result.active_path = remainingPath(
            last_active_path_, previous_geometry, previous_progress);
          if (last_detour_path_.size() >= 2) {
            const PathGeometry detour_geometry = buildPathGeometry(last_detour_path_);
            const double detour_progress = projectProgress(
              last_detour_path_, detour_geometry, request.robot, 0.0,
              parameters_.projection_backtrack_window);
            result.detour_path = remainingPath(
              last_detour_path_, detour_geometry, detour_progress);
          }
          result.rejoin_s = last_rejoin_s_;
          return result;
        }
      }

      result.state = RepairState::TRACKING_GLOBAL;
      result.path_valid = true;
      result.reason = "global reference corridor is clear in the local observed window";
      result.active_path = remainingPath(request.global_path, geometry, result.progress);
      last_state_ = result.state;
      last_active_path_ = result.active_path;
      last_detour_path_.clear();
      last_rejoin_s_ = std::numeric_limits<double>::quiet_NaN();
      return result;
    }

    clear_frames_ = 0;
    ++blocked_frames_;
    if (blocked_frames_ < parameters_.block_confirm_frames) {
      result.state = RepairState::BLOCKED_CONFIRMING;
      result.reason = "global corridor is blocked but obstacle persistence is not confirmed";
      result.path_valid = false;
      last_state_ = result.state;
      last_active_path_.clear();
      last_detour_path_.clear();
      return result;
    }

    const double first_candidate_s = collision.last_s + parameters_.minimum_rejoin_advance;
    bool had_geometric_candidate = false;
    bool had_reachable_candidate = false;
    double best_score = std::numeric_limits<double>::infinity();
    AStarResult best_plan;
    double best_rejoin_s = std::numeric_limits<double>::quiet_NaN();

    int tested_candidates = 0;
    for (double candidate_s = first_candidate_s;
      candidate_s <= collision.visible_end_s + kEpsilon &&
      tested_candidates < parameters_.maximum_rejoin_candidates;
      candidate_s += parameters_.rejoin_candidate_spacing, ++tested_candidates)
    {
      const Point3D candidate = pointAtS(request.global_path, geometry, candidate_s);
      if (distance2D(candidate, request.robot) >
        parameters_.local_radius - parameters_.safety_margin - parameters_.grid_resolution)
      {
        continue;
      }
      const double clear_end = std::min(
        collision.visible_end_s, candidate_s + parameters_.rejoin_clear_ahead);
      const double available_clear_ahead = clear_end - candidate_s;
      if (available_clear_ahead + kEpsilon < parameters_.rejoin_clear_ahead &&
        clear_end + kEpsilon < geometry.total_length)
      {
        continue;
      }
      if (!pathRangeFree(
          request.global_path, geometry, grid, candidate_s, clear_end,
          parameters_.collision_sample_step))
      {
        continue;
      }
      had_geometric_candidate = true;

      AStarResult plan = planAStar(grid, request.robot, candidate, parameters_);
      result.expanded_nodes += plan.expanded_nodes;
      if (!plan.success || plan.path.size() < 2) {
        continue;
      }
      had_reachable_candidate = true;
      const Point3D & before_goal = plan.path[plan.path.size() - 2];
      const double detour_heading = std::atan2(
        candidate.y - before_goal.y, candidate.x - before_goal.x);
      const double global_heading = tangentAtS(request.global_path, geometry, candidate_s);
      const double heading_error = std::abs(normalizedAngle(detour_heading - global_heading));
      const double score = plan.cost + parameters_.heading_cost_weight * heading_error;
      if (score < best_score) {
        best_score = score;
        best_plan = std::move(plan);
        best_rejoin_s = candidate_s;
      }
    }

    if (!had_geometric_candidate) {
      result.state = RepairState::NO_VISIBLE_REJOIN;
      result.reason =
        "no obstacle-free rejoin point exists after the blockage inside the observed window";
      result.path_valid = false;
    } else if (!had_reachable_candidate || !std::isfinite(best_rejoin_s)) {
      result.state = RepairState::NO_SAFE_DETOUR;
      result.reason = "rejoin candidates exist but local A* found no footprint-safe path";
      result.path_valid = false;
    } else {
      result.state = RepairState::LOCAL_DETOUR;
      result.path_valid = true;
      result.reason =
        "local obstacle confirmed; following a safe detour to the global reference route";
      result.detour_path = best_plan.path;
      result.active_path = best_plan.path;
      result.minimum_clearance = best_plan.minimum_clearance;
      result.rejoin_s = best_rejoin_s;
      appendGlobalRemainder(result.active_path, request.global_path, geometry, best_rejoin_s);
    }

    last_state_ = result.state;
    last_active_path_ = result.active_path;
    last_detour_path_ = result.detour_path;
    last_rejoin_s_ = result.rejoin_s;
    return result;
  }

private:
  RepairParameters parameters_;
  bool configured_{false};
  std::uint64_t route_version_{0};
  int blocked_frames_{0};
  int clear_frames_{0};
  RepairState last_state_{RepairState::IDLE};
  std::vector<Point3D> last_active_path_;
  std::vector<Point3D> last_detour_path_;
  double last_rejoin_s_{std::numeric_limits<double>::quiet_NaN()};
};

GridAStarRejoinPlugin::GridAStarRejoinPlugin()
: impl_(std::make_unique<Impl>())
{
}

GridAStarRejoinPlugin::~GridAStarRejoinPlugin() = default;

std::uint32_t GridAStarRejoinPlugin::apiVersion() const noexcept
{
  return 1U;
}

void GridAStarRejoinPlugin::configure(const RepairParameters & parameters)
{
  impl_->configure(parameters);
}

void GridAStarRejoinPlugin::reset()
{
  impl_->reset();
}

RepairResult GridAStarRejoinPlugin::repair(const RepairRequest & request)
{
  return impl_->repair(request);
}

}  // namespace local_route_repair

PLUGINLIB_EXPORT_CLASS(
  local_route_repair::GridAStarRejoinPlugin,
  local_route_repair::LocalRouteRepairPlugin)

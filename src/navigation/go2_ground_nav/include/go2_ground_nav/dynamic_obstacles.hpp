#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>
#include <stdexcept>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace go2_ground_nav {

struct DynamicObstaclePoint {
  double x{0.}, y{0.}, z{0.};
};

// Full map_T_sensor pose. The caller must associate it with the cloud's
// source time and the same sensor/body convention used by localization.
struct DynamicObstaclePose {
  double x{0.}, y{0.}, z{0.};
  double qx{0.}, qy{0.}, qz{0.}, qw{1.};
};

struct DynamicObstacleOptions {
  double support_radius{.12};
  // Used only to bound occupied spatial buckets. Actual points are retained:
  // no voxel centre, centroid, or rounded coordinate replaces their geometry.
  double voxel_size{.10};
  double hold_seconds{.35};
  double window_half_width{8.};
  double corroboration_radius{.12};
  std::size_t max_input_points{65536};
  std::size_t max_points{65536};
  std::size_t max_cells{32768};
};

struct DynamicObstacleObservation {
  std::size_t supported_points{0};
  std::size_t updated_points{0};
  std::size_t active_points{0};
  std::size_t corroborated_points{0};
  bool overflow{false};
  bool invalid_transform{false};
  bool invalid_time{false};
  bool invalid_input{false};

  bool ok() const {
    return !overflow && !invalid_transform && !invalid_time && !invalid_input;
  }
};

namespace dynamic_obstacle_detail {
inline bool finite(const DynamicObstaclePoint& point) {
  return std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z);
}

struct CellKey {
  std::int64_t x, y;
  bool operator==(const CellKey& other) const { return x == other.x && y == other.y; }
};

struct CellHash {
  std::size_t operator()(const CellKey& key) const {
    const auto a = std::hash<std::int64_t>{}(key.x);
    const auto b = std::hash<std::int64_t>{}(key.y);
    return a ^ (b + static_cast<std::size_t>(0x9e3779b9U) + (a << 6U) + (a >> 2U));
  }
};

inline bool cellKey(double x, double y, double resolution, CellKey& key) {
  const double sx = std::floor(x / resolution), sy = std::floor(y / resolution);
  // Leave room for +/-1 neighbour access. Avoid undefined float-to-int casts.
  const double limit = static_cast<double>(std::numeric_limits<std::int64_t>::max()) / 2.;
  if (!std::isfinite(sx) || !std::isfinite(sy) ||
      std::abs(sx) > limit || std::abs(sy) > limit) return false;
  key = {static_cast<std::int64_t>(sx), static_cast<std::int64_t>(sy)};
  return true;
}

struct PointKey {
  double x, y, z;
  bool operator==(const PointKey& other) const {
    return x == other.x && y == other.y && z == other.z;
  }
};

struct PointHash {
  std::size_t operator()(const PointKey& point) const {
    std::size_t seed = std::hash<double>{}(point.x);
    for (double value : {point.y, point.z}) {
      seed ^= std::hash<double>{}(value) + static_cast<std::size_t>(0x9e3779b9U) +
              (seed << 6U) + (seed >> 2U);
    }
    return seed;
  }
};

struct SpatialKey {
  std::int64_t x, y, z;
  bool operator==(const SpatialKey& other) const {
    return x == other.x && y == other.y && z == other.z;
  }
};

struct SpatialHash {
  std::size_t operator()(const SpatialKey& key) const {
    std::size_t seed = std::hash<std::int64_t>{}(key.x);
    for (const auto value : {key.y, key.z}) {
      seed ^= std::hash<std::int64_t>{}(value) + static_cast<std::size_t>(0x9e3779b9U) +
              (seed << 6U) + (seed >> 2U);
    }
    return seed;
  }
};

inline bool spatialKey(const DynamicObstaclePoint& point, double resolution, SpatialKey& key) {
  CellKey xy, z;
  if (!cellKey(point.x, point.y, resolution, xy) ||
      !cellKey(point.z, 0., resolution, z)) return false;
  key = {xy.x, xy.y, z.x};
  return true;
}

struct Transform {
  std::array<double, 9> rotation;
  DynamicObstaclePoint translation;
};

inline bool makeTransform(const DynamicObstaclePose& pose, Transform& transform) {
  if (!std::isfinite(pose.x) || !std::isfinite(pose.y) || !std::isfinite(pose.z) ||
      !std::isfinite(pose.qx) || !std::isfinite(pose.qy) ||
      !std::isfinite(pose.qz) || !std::isfinite(pose.qw)) return false;
  const double scale = std::max({std::abs(pose.qx), std::abs(pose.qy),
                                  std::abs(pose.qz), std::abs(pose.qw)});
  if (scale < 1e-12) return false;
  double x = pose.qx / scale, y = pose.qy / scale;
  double z = pose.qz / scale, w = pose.qw / scale;
  const double norm = std::sqrt(x*x + y*y + z*z + w*w);
  x /= norm; y /= norm; z /= norm; w /= norm;
  transform.rotation = {{1.-2.*(y*y+z*z), 2.*(x*y-z*w), 2.*(x*z+y*w),
                         2.*(x*y+z*w), 1.-2.*(x*x+z*z), 2.*(y*z-x*w),
                         2.*(x*z-y*w), 2.*(y*z+x*w), 1.-2.*(x*x+y*y)}};
  transform.translation = {pose.x, pose.y, pose.z};
  return true;
}

inline DynamicObstaclePoint apply(const Transform& transform, const DynamicObstaclePoint& point) {
  const auto& r = transform.rotation;
  return {r[0]*point.x+r[1]*point.y+r[2]*point.z+transform.translation.x,
          r[3]*point.x+r[4]*point.y+r[5]*point.z+transform.translation.y,
          r[6]*point.x+r[7]*point.y+r[8]*point.z+transform.translation.z};
}

inline Transform compose(const Transform& parent, const Transform& child) {
  Transform result;
  for (int row = 0; row < 3; ++row) {
    for (int col = 0; col < 3; ++col) {
      result.rotation[3*row+col] = 0.;
      for (int k = 0; k < 3; ++k)
        result.rotation[3*row+col] += parent.rotation[3*row+k]*child.rotation[3*k+col];
    }
  }
  result.translation = apply(parent, child.translation);
  return result;
}

inline bool inverse(const Transform& transform, Transform& result) {
  const auto& r = transform.rotation;
  const double determinant = r[0]*(r[4]*r[8]-r[5]*r[7]) -
      r[1]*(r[3]*r[8]-r[5]*r[6]) + r[2]*(r[3]*r[7]-r[4]*r[6]);
  if (!std::isfinite(determinant) || std::abs(determinant) < 1e-12 ||
      !finite(transform.translation)) return false;
  // Use the matrix inverse, not a transpose: configured extrinsics are
  // currently validated for finite entries, not exact orthonormality.
  result.rotation = {{(r[4]*r[8]-r[5]*r[7])/determinant,
      (r[2]*r[7]-r[1]*r[8])/determinant, (r[1]*r[5]-r[2]*r[4])/determinant,
      (r[5]*r[6]-r[3]*r[8])/determinant, (r[0]*r[8]-r[2]*r[6])/determinant,
      (r[2]*r[3]-r[0]*r[5])/determinant, (r[3]*r[7]-r[4]*r[6])/determinant,
      (r[1]*r[6]-r[0]*r[7])/determinant, (r[0]*r[4]-r[1]*r[3])/determinant}};
  result.translation = {0., 0., 0.};
  const auto& t = transform.translation;
  result.translation = apply(result, {-t.x, -t.y, -t.z});
  return finite(result.translation) && std::all_of(result.rotation.begin(), result.rotation.end(),
      [](double value) { return std::isfinite(value); });
}
}  // namespace dynamic_obstacle_detail

// Confirm support in the original raw sensor XY coordinates, before any
// per-return pose/deskew transform. Returns original input indices, not copies.
// Callers must fail closed on false. Non-finite returns are ignored exactly as
// in the existing raw predicate; overflow or unindexable finite data fails the
// whole operation so no partial obstacle set can be treated as complete.
inline bool supportedDynamicObstacleIndices(
    const std::vector<DynamicObstaclePoint>& sensor_points, double radius,
    std::vector<std::size_t>& indices, std::size_t max_input_points = 65536) {
  using namespace dynamic_obstacle_detail;
  indices.clear();
  if (!std::isfinite(radius) || radius <= 0. ||
      !max_input_points || sensor_points.size() > max_input_points) return false;
  std::vector<CellKey> keys(sensor_points.size());
  std::vector<bool> valid(sensor_points.size(), false);
  std::unordered_map<CellKey, std::vector<std::size_t>, CellHash> buckets;
  for (std::size_t i = 0; i < sensor_points.size(); ++i) {
    if (!finite(sensor_points[i])) continue;
    if (!cellKey(sensor_points[i].x, sensor_points[i].y, radius, keys[i])) return false;
    valid[i] = true;
    buckets[keys[i]].push_back(i);
  }
  for (std::size_t i = 0; i < sensor_points.size(); ++i) {
    if (!valid[i]) continue;
    const auto& point = sensor_points[i];
    const auto key = keys[i];
    bool supported = false;
    for (int dy = -1; dy <= 1 && !supported; ++dy) {
      for (int dx = -1; dx <= 1 && !supported; ++dx) {
        const auto found = buckets.find({key.x + dx, key.y + dy});
        if (found == buckets.end()) continue;
        for (const auto j : found->second) {
          if (j != i && std::hypot(point.x-sensor_points[j].x,
                                   point.y-sensor_points[j].y) < radius) {
            supported = true;
            break;
          }
        }
      }
    }
    if (supported) indices.push_back(i);
  }
  return true;
}

inline bool transformDynamicObstaclePoint(const DynamicObstaclePoint& sensor,
                                         const DynamicObstaclePose& map_T_sensor,
                                         DynamicObstaclePoint& map) {
  dynamic_obstacle_detail::Transform transform;
  if (!dynamic_obstacle_detail::finite(sensor) ||
      !dynamic_obstacle_detail::makeTransform(map_T_sensor, transform)) return false;
  map = dynamic_obstacle_detail::apply(transform, sensor);
  return dynamic_obstacle_detail::finite(map);
}

// This layer only adds obstacle evidence. The caller supplies points already
// filtered by its EXISTING raw height/range/near-field regions and keeps its
// independent immediate brake. No ground/free-space inference is made here.
class DynamicObstacleLayer {
 public:
  explicit DynamicObstacleLayer(DynamicObstacleOptions options = {}) : options_(options) {
    if (!std::isfinite(options_.support_radius) || options_.support_radius <= 0. ||
        !std::isfinite(options_.voxel_size) || options_.voxel_size <= 0. ||
        !std::isfinite(options_.hold_seconds) || options_.hold_seconds <= 0. ||
        !std::isfinite(options_.window_half_width) || options_.window_half_width <= 0. ||
        !std::isfinite(options_.corroboration_radius) || options_.corroboration_radius <= 0. ||
        !options_.max_input_points || !options_.max_points || !options_.max_cells) {
      throw std::invalid_argument("invalid dynamic obstacle layer limits");
    }
  }

  DynamicObstacleObservation observe(const std::vector<DynamicObstaclePoint>& sensor_points,
                                    const DynamicObstaclePose& map_T_sensor,
                                    double now_sec, double robot_x, double robot_y) {
    using namespace dynamic_obstacle_detail;
    DynamicObstacleObservation result;
    Transform transform;
    if (!validTime(now_sec)) result.invalid_time = true;
    if (!std::isfinite(robot_x) || !std::isfinite(robot_y) ||
        !makeTransform(map_T_sensor, transform)) result.invalid_transform = true;
    if (sensor_points.size() > options_.max_input_points) result.overflow = true;
    if (!result.ok()) return failed(result);

    std::vector<std::size_t> indices;
    if (!supportedDynamicObstacleIndices(sensor_points, options_.support_radius,
                                          indices, options_.max_input_points)) {
      result.invalid_input = true;
      return failed(result);
    }
    std::vector<DynamicObstaclePoint> supported_map;
    supported_map.reserve(indices.size());
    for (const auto index : indices) {
      const auto mapped = apply(transform, sensor_points[index]);
      if (!finite(mapped)) {
        result.invalid_transform = true;
        return failed(result);
      }
      supported_map.push_back(mapped);
    }
    return observeConfirmed(supported_map, now_sec, robot_x, robot_y);
  }

  // Already-supported map points after source-time association/deskew. Do not
  // re-test map XY support: roll/pitch and per-point poses may change that
  // distance, while the independently applied raw brake used SENSOR XY.
  DynamicObstacleObservation observeConfirmed(
      const std::vector<DynamicObstaclePoint>& map_points,
      double now_sec, double robot_x, double robot_y,
      const std::vector<DynamicObstaclePoint>& corroborating_map_points = {},
      const std::function<bool(const DynamicObstaclePoint&)>& currently_in_direct_region = {}) {
    using namespace dynamic_obstacle_detail;
    DynamicObstacleObservation result;
    if (!validTime(now_sec)) result.invalid_time = true;
    if (!std::isfinite(robot_x) || !std::isfinite(robot_y)) result.invalid_transform = true;
    if (map_points.size() > options_.max_input_points ||
        corroborating_map_points.size() > options_.max_input_points -
            std::min(map_points.size(), options_.max_input_points)) result.overflow = true;
    if (!result.ok()) return failed(result);
    std::vector<DynamicObstaclePoint> supported_map;
    supported_map.reserve(map_points.size());
    for (const auto& point : map_points) {
      if (!finite(point)) {
        result.invalid_input = true;
        return failed(result);
      }
      if (inside(point, robot_x, robot_y)) supported_map.push_back(point);
    }
    result.supported_points = map_points.size();

    // Wide-ROI points may only corroborate an existing, still-live obstacle.
    // They never create or move geometry, so an adjacent sequence of new
    // returns cannot grow an obstacle beyond its original confirmed points.
    using ObservationBuckets =
        std::unordered_map<SpatialKey, std::vector<const DynamicObstaclePoint*>, SpatialHash>;
    ObservationBuckets observations, direct_observations;
    for (const auto& point : corroborating_map_points) {
      SpatialKey key;
      if (!finite(point) || !spatialKey(point, options_.corroboration_radius, key)) {
        result.invalid_input = true;
        return failed(result);
      }
      observations[key].push_back(&point);
    }
    if (currently_in_direct_region && !observations.empty()) {
      for (const auto& point : supported_map) {
        SpatialKey key;
        if (!spatialKey(point, options_.corroboration_radius, key)) {
          result.invalid_input = true;
          return failed(result);
        }
        direct_observations[key].push_back(&point);
      }
    }
    const auto nearby = [this](const ObservationBuckets& buckets,
                              const DynamicObstaclePoint& old, const SpatialKey& key) {
      if (buckets.empty()) return false;
      for (int dz = -1; dz <= 1; ++dz) {
        for (int dy = -1; dy <= 1; ++dy) {
          for (int dx = -1; dx <= 1; ++dx) {
            const auto found = buckets.find({key.x+dx, key.y+dy, key.z+dz});
            if (found == buckets.end()) continue;
            for (const auto* point : found->second) {
              if (std::hypot(std::hypot(point->x-old.x, point->y-old.y),
                             point->z-old.z) <= options_.corroboration_radius) return true;
            }
          }
        }
      }
      return false;
    };
    std::vector<PointKey> refresh_keys;

    // Transactional limits: an overflowing scan must never be partly fused
    // and reported healthy. Preserve the old, still-live evidence on failure.
    std::unordered_set<PointKey, PointHash> new_keys;
    std::unordered_set<CellKey, CellHash> cells;
    std::size_t retained = 0;
    for (const auto& item : points_) {
      if (!live(item.second, now_sec, robot_x, robot_y)) continue;
      ++retained;
      CellKey key;
      if (!cellKey(item.second.point.x-robot_x, item.second.point.y-robot_y,
                   options_.voxel_size, key)) {
        result.invalid_input = true;
        return failed(result);
      }
      cells.insert(key);
      if (observations.empty()) continue;
      SpatialKey observation_key;
      if (!spatialKey(item.second.point, options_.corroboration_radius, observation_key)) {
        result.invalid_input = true;
        return failed(result);
      }
      // Fresh direct returns own the near-field history. Do not let a wide
      // observation across the ROI boundary renew every noisy old XYZ forever.
      // Keep the old point for its full normal TTL; exact direct duplicates
      // still refresh below. A genuinely side-only point remains renewable,
      // even when a distinct direct point is within corroboration_radius.
      if (currently_in_direct_region && !direct_observations.empty() &&
          currently_in_direct_region(item.second.point) &&
          nearby(direct_observations, item.second.point, observation_key)) continue;
      if (nearby(observations, item.second.point, observation_key)) refresh_keys.push_back(item.first);
    }
    for (const auto& point : supported_map) {
      const PointKey key{point.x, point.y, point.z};
      const auto existing = points_.find(key);
      if (existing == points_.end() || !live(existing->second, now_sec, robot_x, robot_y))
        new_keys.insert(key);
      CellKey cell;
      if (!cellKey(point.x-robot_x, point.y-robot_y, options_.voxel_size, cell)) {
        result.invalid_input = true;
        return failed(result);
      }
      cells.insert(cell);
    }
    if (retained + new_keys.size() > options_.max_points || cells.size() > options_.max_cells) {
      result.overflow = true;
      return failed(result);
    }
    prune(now_sec, robot_x, robot_y);
    for (const auto& key : refresh_keys) points_.at(key).last_seen = now_sec;
    for (const auto& point : supported_map) {
      points_[{point.x, point.y, point.z}] = {point, now_sec};
    }
    result.updated_points = supported_map.size();
    result.corroborated_points = refresh_keys.size();
    result.active_points = points_.size();
    last_time_ = now_sec;
    have_time_ = true;
    healthy_ = true;
    return result;
  }

  std::vector<DynamicObstaclePoint> active(double now_sec, double robot_x, double robot_y) {
    if (!validTime(now_sec) || !std::isfinite(robot_x) || !std::isfinite(robot_y)) {
      healthy_ = false;
      return {};
    }
    prune(now_sec, robot_x, robot_y);
    last_time_ = now_sec;
    have_time_ = true;
    std::vector<DynamicObstaclePoint> result;
    result.reserve(points_.size());
    for (const auto& item : points_) result.push_back(item.second.point);
    return result;
  }

  void clear() {
    points_.clear();
    have_time_ = false;
    last_time_ = 0.;
    healthy_ = false;
  }
  bool healthy() const { return healthy_; }
  std::size_t size() const { return points_.size(); }

 private:
  struct TimedPoint { DynamicObstaclePoint point; double last_seen; };
  using PointKey = dynamic_obstacle_detail::PointKey;
  using PointHash = dynamic_obstacle_detail::PointHash;

  bool validTime(double now_sec) const {
    return std::isfinite(now_sec) && (!have_time_ || now_sec >= last_time_);
  }
  bool inside(const DynamicObstaclePoint& point, double robot_x, double robot_y) const {
    return std::abs(point.x-robot_x) <= options_.window_half_width &&
           std::abs(point.y-robot_y) <= options_.window_half_width;
  }
  bool live(const TimedPoint& item, double now_sec, double robot_x, double robot_y) const {
    return now_sec >= item.last_seen && now_sec-item.last_seen < options_.hold_seconds &&
           inside(item.point, robot_x, robot_y);
  }
  void prune(double now_sec, double robot_x, double robot_y) {
    for (auto it = points_.begin(); it != points_.end();) {
      if (!live(it->second, now_sec, robot_x, robot_y)) it = points_.erase(it);
      else ++it;
    }
  }
  DynamicObstacleObservation failed(DynamicObstacleObservation result) {
    healthy_ = false;
    result.active_points = points_.size();
    return result;
  }

  DynamicObstacleOptions options_;
  std::unordered_map<PointKey, TimedPoint, PointHash> points_;
  double last_time_{0.};
  bool have_time_{false}, healthy_{false};
};

}  // namespace go2_ground_nav

#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <string>
#include <vector>

namespace ndt_initial_localizer
{
struct RobotGroundSupportConfig
{
  double radius{0.40};
  int min_points{3};
  double min_sensor_gap{0.25};
  double max_sensor_gap{0.90};
  double max_height_band{0.06};
  double min_xy_spread{0.025};

  bool valid() const
  {
    return std::isfinite(radius) && radius > 0.0 && min_points >= 3 &&
           std::isfinite(min_sensor_gap) && min_sensor_gap > 0.0 &&
           std::isfinite(max_sensor_gap) && max_sensor_gap >= min_sensor_gap &&
           std::isfinite(max_height_band) && max_height_band > 0.0 &&
           std::isfinite(min_xy_spread) && min_xy_spread > 0.0 &&
           min_xy_spread < radius;
  }
};

struct RobotGroundSupportResult
{
  bool passed{false};
  std::size_t nearby_points{0};
  std::size_t support_points{0};
  double sensor_gap{std::numeric_limits<double>::quiet_NaN()};
  double nearest_sensor_gap{std::numeric_limits<double>::quiet_NaN()};
  double xy_spread{0.0};
  std::string reason{"NO_MAP_POINTS_NEAR_BASE"};
};

// This is a necessary map-support check, not a terrain/traversability classifier.
// The caller supplies the candidate's map base XY and SENSOR Z, matching the
// terrain adapter's planar-offset convention. Only nearby points at the actual
// installed sensor-to-floor distance can support a candidate.
template<typename Points>
RobotGroundSupportResult checkRobotGroundSupport(
  const Points & points, double base_x, double base_y, double sensor_z,
  const RobotGroundSupportConfig & config)
{
  RobotGroundSupportResult result;
  if (!config.valid() || !std::isfinite(base_x) || !std::isfinite(base_y) ||
    !std::isfinite(sensor_z))
  {
    result.reason = "INVALID_INPUT";
    return result;
  }
  struct Sample {double x, y, z;};
  std::vector<Sample> eligible;
  const double expected_gap = 0.5 * (config.min_sensor_gap + config.max_sensor_gap);
  double nearest_error = std::numeric_limits<double>::infinity();
  for (const auto & point : points) {
    if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
      continue;
    }
    const double dx = point.x - base_x, dy = point.y - base_y;
    if (dx * dx + dy * dy > config.radius * config.radius) {
      continue;
    }
    ++result.nearby_points;
    const double gap = sensor_z - point.z;
    if (std::abs(gap - expected_gap) < nearest_error) {
      nearest_error = std::abs(gap - expected_gap);
      result.nearest_sensor_gap = gap;
    }
    if (gap >= config.min_sensor_gap && gap <= config.max_sensor_gap) {
      eligible.push_back({dx, dy, static_cast<double>(point.z)});
    }
  }
  if (result.nearby_points == 0U) {
    return result;
  }
  result.reason = "NO_MAP_POINTS_AT_SENSOR_GAP";
  if (eligible.empty()) {
    return result;
  }
  std::sort(eligible.begin(), eligible.end(), [](const Sample & a, const Sample & b) {
    return a.z < b.z;
  });
  result.reason = "INSUFFICIENT_SPATIAL_GROUND_SUPPORT";
  // Evaluate coherent height bands separately: points on distinct shelves or
  // noisy vertical structures must not combine into an artificial floor.
  for (std::size_t begin = 0, end = 0; begin < eligible.size(); ++begin) {
    end = std::max(end, begin);
    while (end < eligible.size() &&
      eligible[end].z - eligible[begin].z <= config.max_height_band)
    {
      ++end;
    }
    const auto count = end - begin;
    double sx = 0.0, sy = 0.0, sxx = 0.0, syy = 0.0, sxy = 0.0;
    for (auto index = begin; index < end; ++index) {
      const auto & p = eligible[index];
      sx += p.x; sy += p.y; sxx += p.x * p.x; syy += p.y * p.y; sxy += p.x * p.y;
    }
    const double n = static_cast<double>(count);
    const double xx = std::max(0.0, sxx / n - sx * sx / (n * n));
    const double yy = std::max(0.0, syy / n - sy * sy / (n * n));
    const double xy = sxy / n - sx * sy / (n * n);
    const double spread = std::sqrt(std::max(0.0,
      0.5 * (xx + yy - std::hypot(xx - yy, 2.0 * xy))));
    if (count > result.support_points ||
      (count == result.support_points && spread > result.xy_spread))
    {
      result.support_points = count;
      result.xy_spread = spread;
      const auto middle = begin + count / 2;
      const double ground_z = count % 2 == 0 ?
        0.5 * (eligible[middle - 1].z + eligible[middle].z) : eligible[middle].z;
      result.sensor_gap = sensor_z - ground_z;
    }
    if (count >= static_cast<std::size_t>(config.min_points) &&
      spread >= config.min_xy_spread)
    {
      result.passed = true;
      result.support_points = count;
      result.xy_spread = spread;
      const auto middle = begin + count / 2;
      const double ground_z = count % 2 == 0 ?
        0.5 * (eligible[middle - 1].z + eligible[middle].z) : eligible[middle].z;
      result.sensor_gap = sensor_z - ground_z;
      result.reason = "SUPPORTED";
      return result;
    }
  }
  return result;
}
}  // namespace ndt_initial_localizer

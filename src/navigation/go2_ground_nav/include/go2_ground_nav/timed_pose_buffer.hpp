#pragma once

#include "go2_ground_nav/dynamic_obstacles.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <deque>
#include <iterator>

namespace go2_ground_nav {

// Match a sensor timestamp to map-frame odometry. Missing historical poses
// must not be replaced by the latest pose, even when that pose is available.
class TimedPoseBuffer {
 public:
  using Pose = DynamicObstaclePose;

  bool add(double stamp, const Pose& pose) {
    Pose normalized = pose;
    if (!validStamp(stamp) || !normalizePose(normalized) ||
        (!samples_.empty() && stamp <= samples_.back().stamp)) return false;
    samples_.push_back(Sample{stamp, normalized});
    while (!samples_.empty() && samples_.front().stamp < stamp - historySeconds())
      samples_.pop_front();
    while (samples_.size() > maximumSamples()) samples_.pop_front();
    return true;
  }

  bool lookup(double stamp, Pose& pose) const {
    if (!validStamp(stamp) || samples_.empty() ||
        stamp < samples_.back().stamp - historySeconds()) return false;
    const auto upper = std::lower_bound(samples_.begin(), samples_.end(), stamp,
        [](const Sample& sample, double value) { return sample.stamp < value; });
    if (upper != samples_.end() && upper->stamp == stamp) {
      pose = upper->pose;
      return true;
    }
    if (upper == samples_.begin()) {
      // Comparing timestamps directly preserves the exact boundary at epoch
      // timestamps, where subtracting two doubles can round a .02 s gap up.
      if (stamp < upper->stamp - endpointToleranceSeconds()) return false;
      pose = upper->pose;
      return true;
    }
    if (upper == samples_.end()) {
      if (stamp > samples_.back().stamp + endpointToleranceSeconds()) return false;
      pose = samples_.back().pose;
      return true;
    }
    const auto lower = std::prev(upper);
    if (upper->stamp > lower->stamp + maximumInterpolationGapSeconds()) return false;
    const double fraction = (stamp - lower->stamp) / (upper->stamp - lower->stamp);
    Pose result;
    // This convex form avoids overflowing b-a for large finite positions.
    result.x = (1. - fraction) * lower->pose.x + fraction * upper->pose.x;
    result.y = (1. - fraction) * lower->pose.y + fraction * upper->pose.y;
    result.z = (1. - fraction) * lower->pose.z + fraction * upper->pose.z;

    double bx = upper->pose.qx, by = upper->pose.qy;
    double bz = upper->pose.qz, bw = upper->pose.qw;
    const Pose& a = lower->pose;
    double dot = a.qx * bx + a.qy * by + a.qz * bz + a.qw * bw;
    // q and -q represent the same rotation. Select the shorter arc before
    // interpolating, including the antipodal representation of one rotation.
    if (dot < 0.) {
      bx = -bx; by = -by; bz = -bz; bw = -bw;
      dot = -dot;
    }
    dot = std::max(0., std::min(1., dot));
    double first = 1. - fraction, second = fraction;
    if (dot < .9995) {
      const double angle = std::acos(dot);
      const double denominator = std::sin(angle);
      first = std::sin((1. - fraction) * angle) / denominator;
      second = std::sin(fraction * angle) / denominator;
    }
    result.qx = first * a.qx + second * bx;
    result.qy = first * a.qy + second * by;
    result.qz = first * a.qz + second * bz;
    result.qw = first * a.qw + second * bw;
    if (!normalizePose(result)) return false;
    pose = result;
    return true;
  }

  void clear() { samples_.clear(); }

 private:
  struct Sample {
    double stamp;
    Pose pose;
  };

  static constexpr double historySeconds() { return 2.; }
  static constexpr std::size_t maximumSamples() { return 2048; }
  static constexpr double maximumInterpolationGapSeconds() { return .15; }
  static constexpr double endpointToleranceSeconds() { return .02; }

  static bool validStamp(double stamp) { return std::isfinite(stamp) && stamp >= 0.; }

  static bool normalizePose(Pose& pose) {
    if (!std::isfinite(pose.x) || !std::isfinite(pose.y) || !std::isfinite(pose.z) ||
        !std::isfinite(pose.qx) || !std::isfinite(pose.qy) ||
        !std::isfinite(pose.qz) || !std::isfinite(pose.qw)) return false;
    const double norm = std::hypot(std::hypot(pose.qx, pose.qy),
                                   std::hypot(pose.qz, pose.qw));
    // Small numerical drift is normalized; malformed odometry is rejected
    // rather than silently turning an arbitrary quaternion into a pose.
    if (!std::isfinite(norm) || norm <= 0. || std::abs(norm - 1.) > 1e-3) return false;
    pose.qx /= norm; pose.qy /= norm; pose.qz /= norm; pose.qw /= norm;
    return true;
  }

  std::deque<Sample> samples_;
};

}  // namespace go2_ground_nav

#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <deque>
#include <limits>

namespace terrain_analysis {

struct BodyPrismConfig {
  bool enabled{false};
  // The same open bounds as the adapter, in the aligned LiDAR-origin frame.
  // They already contain the body-centre offset and mounting height.
  std::array<double, 3> minimum{{0., 0., 0.}};
  std::array<double, 3> maximum{{0., 0., 0.}};
  double max_pose_skew_sec{.02};
  double max_source_age_sec{.25};

  bool valid() const {
    if (!enabled) return true;
    for (std::size_t i = 0; i < 3; ++i)
      if (!std::isfinite(minimum[i]) || !std::isfinite(maximum[i]) ||
          minimum[i] >= maximum[i]) return false;
    return std::isfinite(max_pose_skew_sec) && max_pose_skew_sec > 0. &&
        max_pose_skew_sec <= .05 && std::isfinite(max_source_age_sec) &&
        max_source_age_sec > 0. && max_source_age_sec <= .5;
  }
};

struct StampedSensorPose {
  double stamp{0.}, received{0.};
  std::array<double, 3> translation{{0., 0., 0.}};
  std::array<double, 4> quaternion{{0., 0., 0., 0.}};  // x, y, z, w

  bool valid() const {
    if (!std::isfinite(stamp) || stamp <= 0. || !std::isfinite(received)) return false;
    for (double value : translation) if (!std::isfinite(value)) return false;
    double norm2 = 0.;
    for (double value : quaternion) {
      if (!std::isfinite(value)) return false;
      norm2 += value * value;
    }
    return std::isfinite(norm2) && norm2 > 1e-12;
  }
};

class BodyPrismFilter {
 public:
  BodyPrismFilter() = default;

  BodyPrismFilter(const BodyPrismConfig& config, const StampedSensorPose& pose)
      : config_(config), translation_(pose.translation) {
    if (!config.enabled || !config.valid() || !pose.valid()) return;
    const auto& q = pose.quaternion;
    const double norm = std::sqrt(q[0]*q[0] + q[1]*q[1] + q[2]*q[2] + q[3]*q[3]);
    const double x=q[0]/norm, y=q[1]/norm, z=q[2]/norm, w=q[3]/norm;
    // map -> aligned sensor: transpose the full sensor -> map rotation.
    inverse_ = {{{1.-2.*(y*y+z*z), 2.*(x*y+z*w), 2.*(x*z-y*w)},
                 {2.*(x*y-z*w), 1.-2.*(x*x+z*z), 2.*(y*z+x*w)},
                 {2.*(x*z+y*w), 2.*(y*z-x*w), 1.-2.*(x*x+y*y)}}};
    active_ = true;
  }

  bool active() const { return active_; }

  bool contains(double x, double y, double z) const {
    if (!active_ || !std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z))
      return false;
    const std::array<double, 3> delta{{x-translation_[0], y-translation_[1],
                                       z-translation_[2]}};
    for (std::size_t i = 0; i < 3; ++i) {
      const double coordinate = inverse_[i][0]*delta[0] + inverse_[i][1]*delta[1] +
                                inverse_[i][2]*delta[2];
      // Open bounds match the adapter; no planning radius, margin or surface
      // voxel mask is used here. In particular, outside points stay unchanged.
      if (!(coordinate > config_.minimum[i] && coordinate < config_.maximum[i]))
        return false;
    }
    return true;
  }

 private:
  bool active_{false};
  BodyPrismConfig config_;
  std::array<double, 3> translation_{{0., 0., 0.}};
  std::array<std::array<double, 3>, 3> inverse_{};
};

// Cloud and odometry arrive independently. Retaining a short pose history
// avoids accidentally using the next 10 Hz frame's pose for the current cloud.
class BodyPrismPoseHistory {
 public:
  void observe(const StampedSensorPose& pose) {
    if (!pose.valid()) return;
    if (!poses_.empty() && pose.stamp < poses_.back().stamp) poses_.clear();
    poses_.push_back(pose);
    while (poses_.size() > 32) poses_.pop_front();
  }

  BodyPrismFilter forCloud(const BodyPrismConfig& config, double cloud_stamp,
                          double ros_now, double steady_now) const {
    if (!config.enabled || !config.valid() || !std::isfinite(cloud_stamp) ||
        cloud_stamp <= 0. || !std::isfinite(ros_now) || !std::isfinite(steady_now) ||
        ros_now-cloud_stamp < -config.max_pose_skew_sec ||
        ros_now-cloud_stamp > config.max_source_age_sec) return {};
    const StampedSensorPose* nearest = nullptr;
    double best_skew = std::numeric_limits<double>::infinity();
    for (const auto& pose : poses_) {
      const double source_age=ros_now-pose.stamp, receipt_age=steady_now-pose.received;
      if (source_age < -config.max_pose_skew_sec || source_age > config.max_source_age_sec ||
          receipt_age < 0. || receipt_age > config.max_source_age_sec) continue;
      const double skew = std::abs(cloud_stamp-pose.stamp);
      if (skew <= config.max_pose_skew_sec && skew < best_skew) {
        nearest = &pose;
        best_skew = skew;
      }
    }
    return nearest ? BodyPrismFilter(config, *nearest) : BodyPrismFilter{};
  }

 private:
  std::deque<StampedSensorPose> poses_;
};

template <class PointVector>
std::size_t removeBodyPrismPoints(PointVector& points, const BodyPrismFilter& filter) {
  if (!filter.active()) return 0;
  const auto original_size = points.size();
  points.erase(std::remove_if(points.begin(), points.end(), [&filter](const auto& point) {
    return filter.contains(point.x, point.y, point.z);
  }), points.end());
  return original_size-points.size();
}

}  // namespace terrain_analysis

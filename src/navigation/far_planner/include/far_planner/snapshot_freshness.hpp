#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <stdexcept>

namespace far_planner {

// Freshness for complete snapshots only. An unhealthy event fences older
// in-flight healthy snapshots without clearing the environment into free space.
class SnapshotFreshness {
 public:
  // tolerate_unhealthy keeps the last accepted snapshot until its own age
  // limit when a single unhealthy/late event arrives. Such events still fence
  // older in-flight snapshots and never refresh freshness themselves.
  explicit SnapshotFreshness(double max_age = .5, bool tolerate_unhealthy = false)
      : max_age_(max_age), tolerate_unhealthy_(tolerate_unhealthy) {
    if (!std::isfinite(max_age_) || max_age_ <= 0. || max_age_ > 1.)
      throw std::invalid_argument("snapshot max age must be within (0,1] seconds");
    max_age_ns_ = static_cast<std::int64_t>(max_age_ * 1e9);
  }

  void reset(std::int64_t minimum_stamp = 0) {
    valid_ = false;
    last_event_stamp_ = std::max(last_event_stamp_, minimum_stamp);
  }

  bool observe(std::int64_t stamp_ns, std::int64_t now_ns, double steady_now,
               bool healthy_snapshot) {
    if (!tolerate_unhealthy_) valid_ = false;
    if (stamp_ns <= 0 || now_ns <= 0 || !std::isfinite(steady_now)) return false;
    const auto source_age = now_ns - stamp_ns;
    if (source_age < -50000000LL || source_age > max_age_ns_ ||
        stamp_ns <= last_event_stamp_) return false;
    last_event_stamp_ = stamp_ns;
    if (!healthy_snapshot) return false;
    source_stamp_ = stamp_ns;
    received_at_ = steady_now;
    valid_ = true;
    return true;
  }

  bool holding() const { return valid_; }

  bool fresh(std::int64_t now_ns, double steady_now) {
    if (!valid_ || now_ns <= 0 || !std::isfinite(steady_now)) {
      valid_ = false;
      return false;
    }
    const auto source_age = now_ns - source_stamp_;
    const double receipt_age = steady_now - received_at_;
    if (source_age < -50000000LL || source_age > max_age_ns_ ||
        receipt_age < 0. || receipt_age > max_age_) valid_ = false;
    return valid_;
  }

 private:
  double max_age_;
  bool tolerate_unhealthy_{false};
  std::int64_t max_age_ns_;
  std::int64_t last_event_stamp_{0}, source_stamp_{0};
  double received_at_{0.};
  bool valid_{false};
};

}  // namespace far_planner

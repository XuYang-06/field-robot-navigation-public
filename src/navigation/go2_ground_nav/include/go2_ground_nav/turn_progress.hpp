#pragma once

#include <algorithm>
#include <cmath>

namespace go2_ground_nav {

// Measures exposure to commands actually forwarded by the motion gate, rather
// than time spent asking for a turn that a later safety check may veto.
class TurnProgressWatchdog {
 public:
  void reset() {
    failed_ = false;
    effective_seconds_ = 0.;
    requested_direction_ = 0;
    request_time_ = 0.;
    have_request_ = false;
    last_source_stamp_ = 0.;
    pause();
  }

  // Pausing never grants a fresh failure budget or clears an existing latch.
  // A new measurement baseline excludes yaw changes during the pause.
  void pause() {
    have_feedback_ = false;
    have_yaw_baseline_ = false;
  }

  // Call only after all command filters and collision vetoes. Repeated same-
  // direction requests are heartbeats, not proof of applied motion.
  void request(double steady_now, double final_yaw_rate, bool eligible) {
    if (!std::isfinite(steady_now) || !std::isfinite(final_yaw_rate) ||
        (have_request_ && steady_now < request_time_)) {
      have_request_ = false;
      pause();
      return;
    }
    const int direction = eligible ? sign(final_yaw_rate) : 0;
    if (!have_request_ || direction != requested_direction_ || direction == 0 ||
        steady_now - request_time_ > kRequestMaxAge) pause();
    requested_direction_ = direction;
    request_time_ = steady_now;
    have_request_ = true;
  }

  // Both endpoint feedback messages must be valid and fresh. Charge the
  // PREVIOUS applied command over the interval, never the new command over
  // time that elapsed before it was forwarded. A zero endpoint closes the
  // previous segment, then pauses; a missing/invalid endpoint cannot backfill.
  bool observeApplied(double steady_now, double source_stamp, double source_age,
                      double applied_yaw_rate, double robot_yaw,
                      bool valid_feedback = true) {
    const bool valid = valid_feedback && std::isfinite(steady_now) &&
        std::isfinite(source_stamp) && source_stamp > 0. &&
        source_stamp > last_source_stamp_ && std::isfinite(source_age) &&
        source_age >= -.05 && source_age <= kFeedbackMaxGap &&
        std::isfinite(applied_yaw_rate) && std::isfinite(robot_yaw);
    if (!valid) { pause(); return failed_; }
    const double source_gap = last_source_stamp_ == 0. ? 0. : source_stamp - last_source_stamp_;
    last_source_stamp_ = source_stamp;
    if (!have_request_ || requested_direction_ == 0 ||
        steady_now < request_time_ || steady_now - request_time_ > kRequestMaxAge) {
      pause();
      return failed_;
    }

    const double dt = have_feedback_ ? steady_now - feedback_time_ : 0.;
    const bool continuous = have_feedback_ && dt > 0. && dt <= kFeedbackMaxGap &&
        source_gap > 0. && source_gap <= kFeedbackMaxGap;
    if (have_feedback_ && !continuous) pause();
    if (continuous && have_yaw_baseline_) {
      const double progress = requested_direction_ *
          std::atan2(std::sin(robot_yaw - baseline_yaw_),
                     std::cos(robot_yaw - baseline_yaw_));
      if (progress >= .05) {
        effective_seconds_ = 0.;
        baseline_yaw_ = robot_yaw;
      } else {
        // The clearing controller asks for >= .35 rad/s. Smaller values from
        // its acceleration ramp consume a proportional part of the budget.
        // A delayed DDS delivery must not turn .02 s of gate output into
        // .19 s of exposure merely because its receipt was delayed.
        effective_seconds_ += std::min(dt, source_gap) *
            std::min(1., std::abs(feedback_yaw_rate_) / .35);
        if (effective_seconds_ >= 2. - 1e-9) failed_ = true;
      }
    }

    if (sign(applied_yaw_rate) != requested_direction_) {
      pause();
      return failed_;
    }
    if (!have_yaw_baseline_) {
      baseline_yaw_ = robot_yaw;
      have_yaw_baseline_ = true;
    }
    feedback_time_ = steady_now;
    feedback_yaw_rate_ = applied_yaw_rate;
    have_feedback_ = true;
    return failed_;
  }

  bool failed() const { return failed_; }
  double effectiveSeconds() const { return effective_seconds_; }

 private:
  static int sign(double value) { return value > 1e-4 ? 1 : value < -1e-4 ? -1 : 0; }
  static constexpr double kFeedbackMaxGap = .20;
  static constexpr double kRequestMaxAge = .25;
  bool failed_{false}, have_request_{false}, have_feedback_{false}, have_yaw_baseline_{false};
  int requested_direction_{0};
  double effective_seconds_{0.}, request_time_{0.}, last_source_stamp_{0.};
  double feedback_time_{0.}, feedback_yaw_rate_{0.}, baseline_yaw_{0.};
};

}  // namespace go2_ground_nav

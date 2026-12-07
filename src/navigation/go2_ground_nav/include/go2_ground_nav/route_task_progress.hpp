#pragma once

#include <algorithm>
#include <cmath>

namespace go2_ground_nav {

// Stops chasing changing headings after more than one plausible turnaround
// has actually been forwarded without advancing the route or the body.
class RouteTaskProgressGuard {
 public:
  void reset() { angle_=0.; failed_=false; have_request_=false; source_=0.; pause(true); }
  void pause(bool reset_position=false) {
    have_feedback_=false;
    if (reset_position) have_position_=false;
  }
  void request(double now,double yaw_rate,bool eligible) {
    if (!std::isfinite(now) || !std::isfinite(yaw_rate) ||
        (have_request_ && now<request_time_)) { have_request_=false; pause(true); return; }
    if (!eligible || std::abs(yaw_rate)<=1e-4 ||
        (have_request_ && now-request_time_>.25)) pause();
    eligible_=eligible && std::abs(yaw_rate)>1e-4; request_time_=now; have_request_=true;
  }
  bool observeApplied(double now,double stamp,double source_age,double applied_yaw,
                      double x,double y,double route_progress,bool valid=true) {
    if (!valid || !std::isfinite(now) || !std::isfinite(stamp) || stamp<=0. || stamp<=source_ ||
        !std::isfinite(source_age) || source_age<-.05 || source_age>.2 ||
        !std::isfinite(applied_yaw) || !std::isfinite(x) || !std::isfinite(y) ||
        !std::isfinite(route_progress)) { pause(true); return failed_; }
    const double source_gap=source_>0. ? stamp-source_ : 0.; source_=stamp;
    if (!have_request_ || !eligible_ || now<request_time_ || now-request_time_>.25) {
      pause(); return failed_;
    }
    const double dt=have_feedback_ ? now-feedback_time_ : 0.;
    const bool continuous=have_feedback_ && dt>0. && dt<=.2 && source_gap>0. && source_gap<=.2;
    if (have_feedback_ && !continuous) pause(true);
    if (continuous && have_position_) {
      if (std::hypot(x-base_x_,y-base_y_)>=.20 || route_progress-base_progress_>=.20) {
        angle_=0.; base_x_=x; base_y_=y; base_progress_=route_progress;
      } else {
        angle_+=std::abs(previous_yaw_)*std::min(dt,source_gap);
        if (angle_>std::acos(-1.)+.60) failed_=true;
      }
    }
    if (std::abs(applied_yaw)<=1e-4) { pause(); return failed_; }
    if (!have_position_) { base_x_=x; base_y_=y; base_progress_=route_progress; have_position_=true; }
    feedback_time_=now; previous_yaw_=applied_yaw; have_feedback_=true;
    return failed_;
  }
  bool failed() const { return failed_; }
  double commandedAngleWithoutProgress() const { return angle_; }
 private:
  bool failed_{false},have_request_{false},eligible_{false},have_feedback_{false},have_position_{false};
  double angle_{0.},source_{0.},request_time_{0.},feedback_time_{0.},previous_yaw_{0.};
  double base_x_{0.},base_y_{0.},base_progress_{0.};
};

}  // namespace go2_ground_nav

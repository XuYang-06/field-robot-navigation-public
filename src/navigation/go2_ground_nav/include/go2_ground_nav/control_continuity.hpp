#pragma once

#include "go2_ground_nav/bidirectional_tracking.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace go2_ground_nav {

// Smooth normal tracking only. The caller must immediately stop on every
// safety veto and collision-check the resulting command before publishing it.
class ControlContinuity {
 public:
  explicit ControlContinuity(double linear_acceleration = .6,
                             double yaw_acceleration = 1.5)
      : linear_acceleration_(linear_acceleration), yaw_acceleration_(yaw_acceleration) {
    if (!std::isfinite(linear_acceleration_) || linear_acceleration_ <= 0. ||
        !std::isfinite(yaw_acceleration_) || yaw_acceleration_ <= 0.) {
      throw std::invalid_argument("invalid control continuity acceleration");
    }
  }

  void reset() { command_ = TrackingCommand{}; }
  void stopTranslation() { command_.speed = 0.; }
  void stopRotation() { command_.yaw_rate = 0.; }
  // Wheel route reversal: emit a zero-yaw sample now, then ramp the new
  // direction on the next update. Ramping down the obsolete sign can keep
  // steering away from a newly selected route for several control periods.
  bool brakeRotationReversal(double desired_yaw_rate) {
    if ((command_.yaw_rate > 0. && desired_yaw_rate < 0.) ||
        (command_.yaw_rate < 0. && desired_yaw_rate > 0.)) {
      stopRotation();
      return true;
    }
    return false;
  }
  // Record a collision-checked speed reduction as the actually applied state.
  // This operation can only reduce magnitude, never accelerate or reverse.
  void limitTranslation(double maximum_magnitude) {
    if (!std::isfinite(maximum_magnitude) || maximum_magnitude < 0.) { reset(); return; }
    command_.speed = std::copysign(std::min(std::abs(command_.speed), maximum_magnitude), command_.speed);
  }

  const TrackingCommand& command() const { return command_; }

  // A hardware deadband may require a checked executable floor. Record the
  // actual published command so the next ramp starts there, not at a value
  // the robot never received. Only call after the final collision vetoes.
  void acceptCollisionChecked(const TrackingCommand& applied) {
    if (!std::isfinite(applied.speed) || !std::isfinite(applied.yaw_rate)) reset();
    else command_=applied;
  }

  TrackingCommand update(double desired_speed, double desired_yaw_rate,
                         double dt_seconds, bool emergency_stop = false) {
    // A missing/non-monotonic clock step cannot authorize retained motion.
    // Safety stops bypass all acceleration limits and clear recovery history.
    if (emergency_stop || !std::isfinite(desired_speed) ||
        !std::isfinite(desired_yaw_rate) || !std::isfinite(dt_seconds) || dt_seconds <= 0.) {
      reset();
      return command_;
    }
    // Delayed callbacks must not release a large accumulated velocity step.
    const double dt = std::min(dt_seconds, .1);
    command_.speed = approach(command_.speed, desired_speed, linear_acceleration_ * dt);
    command_.yaw_rate = approach(command_.yaw_rate, desired_yaw_rate, yaw_acceleration_ * dt);
    return command_;
  }

 private:
  static double approach(double previous, double desired, double maximum_step) {
    // Always emit an exact zero before reversing either axis. In particular,
    // a small positive command must not jump straight to a negative command.
    if ((previous > 0. && desired < 0.) || (previous < 0. && desired > 0.)) desired = 0.;
    const double delta = desired - previous;
    if (std::abs(delta) <= maximum_step) return desired;
    return previous + std::copysign(maximum_step, delta);
  }

  double linear_acceleration_;
  double yaw_acceleration_;
  TrackingCommand command_;
};

}  // namespace go2_ground_nav

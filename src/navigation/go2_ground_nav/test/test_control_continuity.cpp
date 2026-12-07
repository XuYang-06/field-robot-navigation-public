#include "go2_ground_nav/control_continuity.hpp"

#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

namespace {
void require(bool condition, const char* reason) {
  if (!condition) throw std::runtime_error(reason);
}

bool close(double actual, double expected) { return std::abs(actual - expected) < 1e-12; }

void requireStopped(const go2_ground_nav::TrackingCommand& command, const char* reason) {
  require(command.speed == 0. && command.yaw_rate == 0., reason);
}
}  // namespace

int main() {
  using go2_ground_nav::ControlContinuity;
  try {
    ControlContinuity controller;
    requireStopped(controller.command(), "new controller retained motion");
    auto command = controller.update(.8, 1., .1);
    require(close(command.speed, .06) && close(command.yaw_rate, .15),
            "first tracking sample jumped directly to desired speed");
    command = controller.update(.8, 1., .05);
    require(close(command.speed, .09) && close(command.yaw_rate, .225),
            "acceleration did not scale with the elapsed control period");
    for (int i = 0; i < 30; ++i) {
      const auto previous = controller.command();
      command = controller.update(.8, 1., .1);
      require(command.speed >= previous.speed && command.speed <= .8 &&
              command.speed - previous.speed <= .06 + 1e-12,
              "linear acceleration overshot or exceeded its step bound");
      require(command.yaw_rate >= previous.yaw_rate && command.yaw_rate <= 1. &&
              command.yaw_rate - previous.yaw_rate <= .15 + 1e-12,
              "yaw acceleration overshot or exceeded its step bound");
    }
    require(close(command.speed, .8) && close(command.yaw_rate, 1.),
            "steady tracking never reached its desired command");

    bool linear_zero_seen = false, yaw_zero_seen = false;
    for (int i = 0; i < 35; ++i) {
      const auto previous = controller.command();
      command = controller.update(-.8, -1., .1);
      if (command.speed == 0.) linear_zero_seen = true;
      if (command.yaw_rate == 0.) yaw_zero_seen = true;
      require(command.speed >= 0. || linear_zero_seen,
              "linear sign reversed without emitting zero");
      require(command.yaw_rate >= 0. || yaw_zero_seen,
              "yaw sign reversed without emitting zero");
      require(std::abs(command.speed - previous.speed) <= .06 + 1e-12 &&
              std::abs(command.yaw_rate - previous.yaw_rate) <= .15 + 1e-12,
              "direction change exceeded an acceleration bound");
    }
    require(linear_zero_seen && yaw_zero_seen && close(command.speed, -.8) &&
            close(command.yaw_rate, -1.), "negative tracking did not recover after zero");

    // Replay the wheel trial's +/-0.30 route reversal at 0.50 rad/s^2:
    // an obsolete sign must not linger for the former ~0.6 s ramp-down.
    for (double previous_yaw : {-.30, .30}) {
      ControlContinuity wheel(.25, .50);
      wheel.acceptCollisionChecked({.20, previous_yaw});
      const double desired_yaw=-previous_yaw;
      const bool braking=wheel.brakeRotationReversal(desired_yaw);
      command=wheel.update(.20,braking ? 0. : desired_yaw,.1);
      require(braking && command.yaw_rate==0. && close(command.speed,.20),
              "wheel reversal retained obsolete yaw or disturbed translation");
      require(!wheel.brakeRotationReversal(desired_yaw),
              "wheel reversal repeatedly stopped the new direction");
      command=wheel.update(.20,desired_yaw,.1);
      require(close(command.yaw_rate,std::copysign(.05,desired_yaw)),
              "wheel new direction skipped its acceleration ramp");
      require(!wheel.brakeRotationReversal(desired_yaw),
              "same-direction tracking triggered reversal braking");
      requireStopped(wheel.update(.20,desired_yaw,.1,true),
                     "wheel reversal weakened emergency stopping");
    }

    // Even a tiny previous value must stop at zero rather than cross it within
    // one permitted step; the axes can independently change direction.
    controller.reset();
    command = controller.update(.01, -.02, .1);
    require(close(command.speed, .01) && close(command.yaw_rate, -.02),
            "small target was not retained exactly");
    requireStopped(controller.update(-.01, .02, .1), "small sign reversal skipped zero");
    command = controller.update(-.01, .02, .1);
    require(close(command.speed, -.01) && close(command.yaw_rate, .02),
            "opposite direction could not start after zero");

    requireStopped(controller.update(.8, 1., .1, true),
                   "safety stop ramped instead of stopping immediately");
    requireStopped(controller.command(), "safety stop left a previous command in memory");
    command = controller.update(.8, 1., .1);
    require(close(command.speed, .06) && close(command.yaw_rate, .15),
            "recovery reused motion from before a safety stop");
    controller.reset();
    command = controller.update(.8, 1., 30.);
    require(close(command.speed, .06) && close(command.yaw_rate, .15),
            "delayed control step accumulated a large speed jump");

    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();
    for (double invalid_dt : {0., -.1, nan, inf, -inf}) {
      controller.update(.8, 1., .1);
      requireStopped(controller.update(.8, 1., invalid_dt),
                     "invalid time step retained or released motion");
      command = controller.update(.8, 1., .1);
      require(close(command.speed, .06) && close(command.yaw_rate, .15),
              "invalid time step failed to reset acceleration history");
    }
    for (double invalid_target : {nan, inf, -inf}) {
      requireStopped(controller.update(invalid_target, 1., .1),
                     "invalid linear target did not stop both axes");
      controller.update(.8, 1., .1);
      requireStopped(controller.update(.8, invalid_target, .1),
                     "invalid yaw target did not stop both axes");
    }
    controller.update(.8, 1., .1);
    controller.reset();
    requireStopped(controller.command(), "explicit reset did not clear both axes");
    requireStopped(controller.update(nan, nan, nan, true),
                   "emergency stop depended on valid desired motion or timing");

    ControlContinuity configured(.4, 2.);
    controller.update(.8, 1., .1);
    controller.limitTranslation(.02);
    require(close(controller.command().speed, .02), "applied speed reduction not recorded");
    controller.limitTranslation(.8);
    require(close(controller.command().speed, .02), "speed cap accelerated motion");
    command=controller.update(.8,1.,.1);
    require(close(command.speed,.08), "recovery used unapplied previous speed");
    controller.stopTranslation();
    require(close(controller.command().speed,0.) && controller.command().yaw_rate>0.,
            "translation stop lost safe turning or retained translation");
    controller.stopRotation();
    requireStopped(controller.command(), "rotation stop retained yaw");
    controller.limitTranslation(nan);
    requireStopped(controller.command(), "invalid speed cap did not stop");
    command = configured.update(.8, 1., .1);
    require(close(command.speed, .04) && close(command.yaw_rate, .2),
            "configured acceleration limits were ignored");
    bool rejected = false;
    try { ControlContinuity invalid(nan, 1.5); } catch (const std::invalid_argument&) { rejected = true; }
    require(rejected, "non-finite acceleration configuration accepted");
    rejected = false;
    try { ControlContinuity invalid(.6, 0.); } catch (const std::invalid_argument&) { rejected = true; }
    require(rejected, "zero yaw acceleration configuration accepted");
    std::cout << "PASS: tracking continuity, zero-before-reversal, immediate safety stop and invalid-input reset\n";
    return 0;
  } catch (const std::exception& exception) {
    std::cerr << exception.what() << '\n';
    return 1;
  }
}

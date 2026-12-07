#include "go2_ground_nav/turn_progress.hpp"

#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

namespace {
void require(bool ok, const char* reason) { if (!ok) throw std::runtime_error(reason); }
bool close(double a, double b) { return std::abs(a - b) < 1e-6; }
using go2_ground_nav::TurnProgressWatchdog;
void sample(TurnProgressWatchdog& guard, double t, double rate, double yaw = 0.,
            bool eligible = true) {
  guard.request(t, rate, eligible);
  guard.observeApplied(t, 1792147000. + t, 0., rate, yaw);
}
}

int main() {
  try {
    TurnProgressWatchdog guard;
    // Reproduce the recorded 1.7 s veto, then just .4 s of real turn output.
    for (int i = 0; i < 18; ++i) sample(guard, i * .1, 0.);
    const double rates[] = {.15, .30, .45, .60, .60};
    for (int i = 0; i < 5; ++i) sample(guard, 1.8 + i * .1, rates[i]);
    require(!guard.failed() && guard.effectiveSeconds() < .34,
            "zero-output wait or acceleration ramp consumed turn budget");

    guard.reset();
    for (int i = 0; i <= 21; ++i) sample(guard, i * .1, .35);
    require(guard.failed(), "continuous gated turn without yaw did not stop");
    guard.request(3., 0., false);
    guard.observeApplied(3., 1792147003., 0., 0., 1.);
    guard.pause();
    require(guard.failed(), "zero feedback or pause cleared real failure latch");
    guard.reset();
    require(!guard.failed() && guard.effectiveSeconds() == 0., "explicit reset failed");

    // A newly received rate cannot be charged to the preceding interval.
    sample(guard, 0., .07);
    sample(guard, .1, .7);
    require(close(guard.effectiveSeconds(), .02), "new rate was backdated");

    guard.reset();
    guard.request(0., .35, true);
    guard.observeApplied(0., 1792147000., 0., .35, 0.);
    guard.request(.19, .35, true);
    guard.observeApplied(.19, 1792147000.02, .17, 0., 0.);
    require(guard.effectiveSeconds() <= .020001 && guard.effectiveSeconds() >= .019999,
            "DDS receipt delay was counted as applied turn exposure");

    guard.reset();
    for (int i = 0; i < 80; ++i) {
      guard.request(i * .1, .35, true);
      guard.observeApplied(i * .1, 1792147000. + i * .1, 0., 0., 0.);
    }
    require(!guard.failed() && guard.effectiveSeconds() == 0., "gate stop consumed budget");
    for (int i = 80; i < 160; ++i) guard.request(i * .1, .35, true);
    require(!guard.failed() && guard.effectiveSeconds() == 0., "missing feedback consumed budget");

    guard.reset();
    sample(guard, 0., .35);
    sample(guard, .1, .35);
    sample(guard, 4., .35, 1.);
    require(close(guard.effectiveSeconds(), .1), "feedback gap was counted or pause yaw gave progress");
    sample(guard, 4.1, .35, 1.);
    require(close(guard.effectiveSeconds(), .2), "fresh feedback did not resume measurement");
    // Disable due to stale inputs, then resume without charging the gap or
    // accepting yaw changed while the command was not eligible.
    guard.request(4.2, .35, false);
    guard.observeApplied(4.2, 1792147004.2, 0., .35, 1.3);
    sample(guard, 7., .35, 1.5);
    require(close(guard.effectiveSeconds(), .2), "invalid-input pause charged time or yaw");

    guard.reset();
    for (int i = 0; i < 11; ++i) sample(guard, i * .1, .35);
    const double used = guard.effectiveSeconds();
    sample(guard, 1.1, -.35);
    require(close(guard.effectiveSeconds(), used), "direction change granted a new budget");
    for (int i = 12; i <= 22; ++i) sample(guard, i * .1, -.35);
    require(guard.failed(), "alternating direction evaded no-progress stop");

    guard.reset();
    // Correctly signed progress wraps across +pi/-pi and renews the budget.
    sample(guard, 0., .35, 3.12);
    sample(guard, .1, .35, -3.10);
    require(close(guard.effectiveSeconds(), 0.), "wrapped forward progress was missed");
    sample(guard, .2, .35, -3.12);
    require(close(guard.effectiveSeconds(), .1), "wrong-way yaw counted as progress");
    for (int i = 3; i <= 22; ++i) sample(guard, i * .1, .35, -3.12);
    require(guard.failed(), "wrong-way motion evaded protection");

    guard.reset();
    sample(guard, 0., .35);
    const double nan = std::numeric_limits<double>::quiet_NaN();
    for (int i = 1; i <= 4; ++i) {
      const double t = i * .1;
      guard.request(t, .35, true);
      guard.observeApplied(t, 1792147000. + t, i == 1 ? .3 : 0.,
                           i == 2 ? nan : .35, 0., i != 3);
    }
    require(!guard.failed() && guard.effectiveSeconds() == 0., "invalid feedback consumed time");
    guard.observeApplied(.5, 0., 0., .35, 0.);
    guard.observeApplied(.6, 1792147000.4, 0., .35, 0.);
    guard.observeApplied(.7, 1792147000.5, -.1, .35, 0.);
    require(guard.effectiveSeconds() == 0., "invalid source stamp consumed time");
    guard.request(.8, .35, true);
    guard.observeApplied(.8, 1792147000.8, 0., .35, 0.);
    guard.observeApplied(1.2, 1792147001.2, 0., .35, 0.);
    require(guard.effectiveSeconds() == 0., "stale request or feedback gap consumed time");
    guard.request(nan, .35, true);
    require(!guard.failed(), "invalid request created a failure");
    std::cout << "PASS: gated turn exposure, pauses, ramp, direction, yaw progress and latched failure\n";
    return 0;
  } catch (const std::exception& e) { std::cerr << e.what() << '\n'; return 1; }
}

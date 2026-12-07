#include "go2_ground_nav/raw_near_field.hpp"

#include <iostream>
#include <limits>
#include <stdexcept>

void require(bool condition, const char* reason) {
  if (!condition) throw std::runtime_error(reason);
}

int main() {
  try {
    go2_ground_nav::RawNearFieldBounds original;
    go2_ground_nav::RawNearFieldBounds narrowed;
    narrowed.forward_half_width = 0.30;
    narrowed.turning_half_width = 0.28;
    require(original.contains(0.80756, 0.35626), "original side-wall case missing");
    require(!narrowed.contains(0.80756, 0.35626), "side wall still vetoes path");
    require(!narrowed.contains(0.36, 0.35239), "near side wall still vetoes path");
    require(narrowed.contains(0.83, 0.29), "front reach was shortened");
    require(narrowed.contains(0.26, -0.29), "right front obstacle ignored");
    require(narrowed.contains(-0.42, 0.27), "rear turning obstacle ignored");
    require(narrowed.contains(0.0, -0.27), "right turning obstacle ignored");
    require(!narrowed.contains(-0.42, 0.31), "turning zone was not narrowed");
    go2_ground_nav::RawNearFieldBounds shortened = narrowed;
    shortened.forward_max_x = 0.70;
    require(narrowed.contains(0.84686, -0.28566), "observed distant corner not reproduced");
    require(!shortened.contains(0.84686, -0.28566), "distant side corner still vetoes path");
    require(shortened.contains(0.69, -0.28566), "nearer frontal obstacle ignored");
    require(shortened.contains(0.50, 0.0), "central frontal obstacle ignored");
    require(shortened.containsForward(0.60, 0.0), "forward brake missing");
    require(!shortened.containsTurning(0.60, 0.0), "distant forward obstacle vetoes in-place turn");
    require(shortened.containsTurning(-0.30, 0.20), "close rear protection missing");
    require(!shortened.containsForward(-0.30, 0.20), "rear classified as forward brake");
    require(shortened.containsRear(-.30, .20), "rear travel failed to protect a close rear return");
    require(shortened.containsRear(-.69, .20), "rear brake lost the configured lookahead distance");
    require(!shortened.containsRear(.30, .20), "front return incorrectly vetoes reverse travel");
    require(!shortened.containsRear(-.30, .31), "side wall incorrectly vetoes straight reverse");
    auto far_sim = shortened;
    far_sim.forward_max_x = .40;
    require(!far_sim.containsForward(.5764, -.1617),
            "FAR near-goal historical brake deadlock not removed");
    require(far_sim.containsForward(.39, 0.), "FAR close frontal obstacle ignored");
    require(far_sim.containsTurning(-.30, .20), "FAR turning envelope changed");
    require(far_sim.containsRear(-.59, .10), "FAR rear travel envelope lost");
    require(go2_ground_nav::competitionStraightDeparture(true, true, false, .05, .1),
            "explicit competition straight departure rejected");
    require(!go2_ground_nav::competitionStraightDeparture(false, true, false, .05, .1),
            "competition departure leaked into ordinary mode");
    require(!go2_ground_nav::competitionStraightDeparture(true, true, true, .05, .1),
            "forward brake bypassed by competition departure");
    require(go2_ground_nav::competitionStraightDeparture(true, true, false, -.475, .05),
            "supported positive-approach departure rejected by obsolete small-angle gate");
    require(go2_ground_nav::competitionStraightDeparture(true, true, false, 1., .05),
            "oblique positive-approach candidate rejected because normal tracker rotates");
    require(!go2_ground_nav::competitionStraightDeparture(true, true, false,
            std::acos(-1.) / 2., .05),
            "competition departure accepted perpendicular goal without progress");
    require(!go2_ground_nav::competitionStraightDeparture(true, true, false,
            std::acos(-1.), .05),
            "competition departure accepted goal behind robot");
    require(go2_ground_nav::competitionStraightDeparture(true, true, false,
            std::acos(.11), .05),
            "positive approach component above threshold rejected");
    require(!go2_ground_nav::competitionStraightDeparture(true, true, false,
            std::acos(.09), .05),
            "negligible approach component accepted");
    require(!go2_ground_nav::competitionStraightDeparture(true, false, false, .05, .05),
            "competition departure policy applied without a turning block");
    require(!go2_ground_nav::competitionStraightDeparture(true, true, false, .05, -.1),
            "competition departure accepted reverse");
    require(!go2_ground_nav::competitionStraightDeparture(true, true, false, .05, 0.),
            "competition departure invented forward speed");
    require(!go2_ground_nav::competitionStraightDeparture(true, true, false,
            std::numeric_limits<double>::quiet_NaN(), .1),
            "competition departure accepted non-finite heading");
    require(!go2_ground_nav::competitionStraightDeparture(true, true, false, .05,
            std::numeric_limits<double>::infinity()),
            "competition departure accepted non-finite forward speed");
    require(shortened.contains(-0.42, 0.27), "shortening changed rear protection");
    require(!go2_ground_nav::supportedRawObstacle({}, 0.12), "empty cloud blocked");
    require(!go2_ground_nav::supportedRawObstacle({{0.5f, 0.0f}}, 0.12),
            "isolated return blocked");
    require(!go2_ground_nav::supportedRawObstacle({{0.4f, 0.0f}, {0.7f, 0.0f}}, 0.12),
            "separated returns blocked");
    require(go2_ground_nav::supportedRawObstacle({{0.5f, 0.0f}, {0.51f, 0.01f}}, 0.12),
            "supported frontal obstacle ignored");
    std::cout << "All raw-near-field regression tests passed\n";
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
  return 0;
}

#include "go2_ground_nav/ground_grid.hpp"

#include <cmath>
#include <iostream>
#include <stdexcept>

namespace {

using go2_ground_nav::GroundGrid;
constexpr double kResolution = 0.10;
constexpr double kStepLimit = 0.10;
constexpr double kSlopeLimit = 0.30;

void require(bool condition, const char* reason) {
  if (!condition) throw std::runtime_error(reason);
}

void ground(GroundGrid& grid, int x, int y, double z) {
  double wx = 0.0, wy = 0.0;
  grid.cellToWorld(x, y, wx, wy);
  for (int hit = 0; hit < 2; ++hit) grid.addPoint(wx, wy, z, 0.0, 0.10, 0.30);
}

void obstacle(GroundGrid& grid, int x, int y) {
  double wx = 0.0, wy = 0.0;
  grid.cellToWorld(x, y, wx, wy);
  for (int hit = 0; hit < 2; ++hit) grid.addPoint(wx, wy, 0.4, 0.4, 0.10, 0.30);
}

void finalize(GroundGrid& grid, int radius, double inflation = 0.0,
              double tolerance = 0.05) {
  grid.finalize(2, 2, inflation, true, radius, tolerance);
}

bool transition(const GroundGrid& grid, int x, int y, int next_x, int next_y) {
  return grid.canTraverse(x, y, next_x, next_y, kStepLimit, kSlopeLimit);
}

void unchangedEvidence(const GroundGrid& before, const GroundGrid& after) {
  for (int y = 0; y < before.height(); ++y) for (int x = 0; x < before.width(); ++x) {
    require(before.state(x, y) == after.state(x, y), "slope filter changed occupancy");
    require(before.directlySupported(x, y) == after.directlySupported(x, y),
            "slope filter changed raw ground support");
    require(before.groundZ(x, y) == after.groundZ(x, y),
            "slope filter changed raw step-height evidence");
  }
}

void noisyFlatFloor() {
  // Adjacent 5 cm PCD height bins on an otherwise supported floor. The legacy
  // median-gated mean introduces a >0.30 slope between the middle bins, so a
  // straight controller sweep fails even though both cells are occupied-free.
  GroundGrid legacy(17, 9, kResolution, 0.0, 0.0);
  for (int y = 0; y < legacy.height(); ++y) for (int x = 0; x < legacy.width(); ++x) {
    const double height = -0.625 + (x < 8 ? -0.05 : (x == 8 ? 0.0 : 0.05));
    ground(legacy, x, y, height);
  }
  GroundGrid robust = legacy;
  finalize(legacy, 1);
  finalize(robust, 2);
  require(legacy.traversable(7, 4) && legacy.traversable(8, 4),
          "quantized floor unexpectedly occupied");
  require(!transition(legacy, 7, 4, 8, 4),
          "fixture no longer reproduces the legacy false slope stop");
  for (int x = 1; x < robust.width() - 2; ++x) {
    require(transition(robust, x, 4, x + 1, 4),
            "supported quantized floor still blocks a straight sweep");
    require(robust.departureTransition(x, 4, x + 1, 4, kStepLimit, kSlopeLimit),
            "departure uses an inconsistent slope estimate");
  }
  require(!robust.plan(1, 4, 15, 4, false, kStepLimit, kSlopeLimit).empty(),
          "supported quantized floor lacks a route");
  unchangedEvidence(legacy, robust);
}

void sustainedRamp() {
  GroundGrid ramp(17, 9, kResolution, 0.0, 0.0);
  for (int y = 0; y < ramp.height(); ++y) for (int x = 0; x < ramp.width(); ++x)
    ground(ramp, x, y, -0.625 + 0.50 * kResolution * x);
  finalize(ramp, 2);
  // Check both centered windows and truncated boundary windows: averaging a
  // clipped window would flatten its boundary, while fitting a plane should
  // retain the true 0.50 m/m gradient at every supported transition.
  for (int y : {0, 4, 8}) for (int x = 0; x < ramp.width() - 1; ++x) {
    require(!transition(ramp, x, y, x + 1, y), "real ramp was flattened");
    require(!ramp.departureTransition(x, y, x + 1, y, kStepLimit, kSlopeLimit),
            "recovery ignored a real ramp");
  }
  require(ramp.plan(0, 4, 16, 4, false, kStepLimit, kSlopeLimit).empty(),
          "planner traversed a sustained over-limit ramp");
}

void asymmetricRampSupport() {
  GroundGrid ramp(15, 11, kResolution, 0.0, 0.0);
  // A slanted observation boundary and missing returns create asymmetric
  // fitting windows without changing the actual floor plane.
  for (int y = 0; y < ramp.height(); ++y) for (int x = 0; x < ramp.width(); ++x) {
    if (y < 3 + (x % 3) || (y == 8 && x % 4 == 0)) continue;
    ground(ramp, x, y, -0.625 + 0.50 * kResolution * x);
  }
  finalize(ramp, 2);
  for (int x = 1; x < ramp.width() - 2; ++x)
    require(!transition(ramp, x, 6, x + 1, 6),
            "asymmetric support hid a sustained ramp");
  require(ramp.state(4, 0) == 0 && !ramp.directlySupported(4, 0),
          "plane fit filled missing ground");
}

void actualStep() {
  for (double signed_step : {-0.12, 0.12}) {
    GroundGrid step(17, 9, kResolution, 0.0, 0.0);
    for (int y = 0; y < step.height(); ++y) for (int x = 0; x < step.width(); ++x)
      ground(step, x, y, -0.625 + (x >= 8 ? signed_step : 0.0));
    finalize(step, 2);
    require(std::abs(step.groundZ(8, 4) - step.groundZ(7, 4)) > kStepLimit,
            "raw step evidence was smoothed");
    require(!transition(step, 7, 4, 8, 4) && !transition(step, 8, 4, 7, 4),
            "real step or drop was admitted");
    require(!step.departureTransition(7, 4, 8, 4, kStepLimit, kSlopeLimit),
            "departure admitted a real step or drop");
    require(step.plan(1, 4, 15, 4, false, kStepLimit, kSlopeLimit).empty(),
            "planner crossed a real step or drop");
  }
}

void occupancyAndUnknown() {
  GroundGrid original(23, 13, kResolution, 0.0, 0.0);
  for (int y = 0; y < original.height(); ++y) for (int x = 0; x < original.width(); ++x) {
    if (x == 6) continue;  // Entire strip lacks direct ground support.
    ground(original, x, y, -0.625);
  }
  for (int y = 0; y < original.height(); ++y) obstacle(original, 16, y);
  GroundGrid robust = original;
  finalize(original, 0, 0.25);
  finalize(robust, 2, 0.25);
  unchangedEvidence(original, robust);
  require(robust.state(6, 6) == 0 && !robust.directlySupported(6, 6),
          "filter created support in an unknown strip");
  require(robust.state(16, 6) == 2 && robust.state(15, 6) == 2,
          "filter removed an obstacle or its inflation");
  require(robust.plan(2, 6, 10, 6, false, kStepLimit, kSlopeLimit).empty(),
          "planner crossed unknown ground after slope filtering");
  require(robust.plan(10, 6, 21, 6, false, kStepLimit, kSlopeLimit).empty(),
          "planner crossed an inflated obstacle after slope filtering");
  require(!robust.segmentHasClearance(1.2, 0.65, 2.1, 0.65, 0.25),
          "filter altered continuous obstacle clearance");

  GroundGrid corner(7, 7, kResolution, 0.0, 0.0);
  for (int y = 0; y < 7; ++y) for (int x = 0; x < 7; ++x) {
    if ((x == 3 && y == 2) || (x == 2 && y == 3)) continue;
    ground(corner, x, y, -0.625);
  }
  finalize(corner, 2);
  require(!transition(corner, 2, 2, 3, 3), "filter allowed an unknown diagonal cut");
}

void unsupportedFitFallback() {
  // A one-cell-wide observation line supplies at most five distinct cells in
  // the fitting window, insufficient to infer a 2D plane. Retain raw height.
  GroundGrid line(15, 3, kResolution, 0.0, 0.0);
  for (int x = 0; x < line.width(); ++x)
    ground(line, x, 1, -0.625 + (x % 2 ? 0.05 : 0.0));
  GroundGrid raw_line = line;
  finalize(raw_line, 0);
  finalize(line, 2);
  unchangedEvidence(raw_line, line);
  for (int x = 0; x < line.width() - 1; ++x)
    require(transition(raw_line, x, 1, x + 1, 1) == transition(line, x, 1, x + 1, 1),
            "insufficient support invented a plane");

  GroundGrid zero_tolerance(9, 9, kResolution, 0.0, 0.0);
  for (int y = 0; y < 9; ++y) for (int x = 0; x < 9; ++x)
    ground(zero_tolerance, x, y, -0.625 + (x % 2 ? 0.05 : 0.0));
  GroundGrid raw_zero = zero_tolerance;
  finalize(raw_zero, 0);
  finalize(zero_tolerance, 2, 0.0, 0.0);
  unchangedEvidence(raw_zero, zero_tolerance);
  for (int x = 0; x < 8; ++x)
    require(transition(raw_zero, x, 4, x + 1, 4) ==
                transition(zero_tolerance, x, 4, x + 1, 4),
            "zero tolerance did not preserve raw slope behavior");
}

}  // namespace

int main() {
  try {
    noisyFlatFloor();
    sustainedRamp();
    asymmetricRampSupport();
    actualStep();
    occupancyAndUnknown();
    unsupportedFitFallback();
    std::cout << "slope support: 6 regression groups passed\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << "slope support regression failed: " << error.what() << '\n';
    return 1;
  }
}

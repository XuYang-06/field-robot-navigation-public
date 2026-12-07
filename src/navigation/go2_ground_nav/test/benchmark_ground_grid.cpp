// Standalone offline geometry/performance comparison. No ROS or robot output.
// Build against either ground_grid implementation with the same -O3 flags.
#include "go2_ground_nav/ground_grid.hpp"

#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <random>

namespace {
using Clock = std::chrono::steady_clock;
std::uint64_t checksum = 1469598103934665603ULL;
void mix(std::uint64_t value) {
  checksum ^= value;
  checksum *= 1099511628211ULL;
}
double elapsed(Clock::time_point start) {
  return std::chrono::duration<double, std::milli>(Clock::now() - start).count();
}

void verifyGeometry() {
  std::mt19937 generator(713401U);
  std::uniform_real_distribution<double> coordinate(-6.4, 6.4);
  for (int scenario = 0; scenario < 24; ++scenario) {
    go2_ground_nav::GroundGrid grid(121, 121, .1, -6.05, -6.05);
    for (int y = 0; y < grid.height(); ++y) for (int x = 0; x < grid.width(); ++x) {
      if ((x + y + scenario) % 29 == 0) continue;
      double wx, wy;
      grid.cellToWorld(x, y, wx, wy);
      const double z = .025 * ((x + scenario) % 3) + (y > 70 ? .15 : 0.);
      grid.addPoint(wx, wy, z, 0., .1, .3);
      grid.addPoint(wx, wy, z, 0., .1, .3);
    }
    for (int i = 0; i < 4000; ++i) {
      const double x = coordinate(generator), y = coordinate(generator);
      grid.addPoint(x, y, .4, .4, .1, .3);
      if (i % 3) grid.addPoint(x, y, .5, .5, .1, .3);
    }
    // Exact radius-boundary returns and repeated finalize are intentional.
    for (double x : {-.350000001, -.25, 0., .25, .350000001}) {
      grid.addPoint(x, .01, .4, .4, .1, .3);
      grid.addPoint(x, .01, .5, .5, .1, .3);
    }
    for (int pass = 0; pass < 2; ++pass) {
      grid.finalize(2, 2, pass ? .35 : .25, scenario % 2 == 0, 1, .05);
      for (int y = 0; y < grid.height(); ++y) for (int x = 0; x < grid.width(); ++x) {
        mix(grid.state(x, y));
        mix(grid.directlySupported(x, y));
        const float height = grid.groundZ(x, y);
        std::uint32_t bits;
        std::memcpy(&bits, &height, sizeof(bits));
        mix(bits);
        mix(grid.canTraverse(x, y, x + 1, y + 1, .1, .3));
      }
      for (int q = 0; q < 300; ++q) {
        const double x = coordinate(generator), y = coordinate(generator);
        const double tx = coordinate(generator), ty = coordinate(generator);
        const double radius = (q % 13) * .05;
        mix(grid.segmentHasClearance(x, y, tx, ty, radius));
        mix(grid.segmentHasClearance(x, y, x, y, radius));
        mix(grid.departureHasClearance(x, y, tx, ty, radius));
        mix(grid.frontIntrusionOnly(x, y, q * .13, radius));
        mix(grid.turningEnvelopeClear(x, y, q * .13, radius));
      }
      for (int id : grid.plan(60, 60, 110, 60, true, .1, .3)) mix(id);
    }
  }
}

void timeWork() {
  go2_ground_nav::GroundGrid grid(121, 121, .1, -6.05, -6.05);
  for (int y = 0; y < grid.height(); ++y) for (int x = 0; x < grid.width(); ++x) {
    double wx, wy;
    grid.cellToWorld(x, y, wx, wy);
    grid.addPoint(wx, wy, 0., 0., .1, .3);
    grid.addPoint(wx, wy, 0., 0., .1, .3);
  }
  int obstacles = 0;
  for (int i = -110; i <= 110; ++i) for (int layer = 0; layer < 12; ++layer) {
    for (double wall : {-3., 3.}) {
      grid.addPoint(i * .05, wall, .4 + .05 * layer, .4, .1, .3);
      grid.addPoint(wall, i * .05, .4 + .05 * layer, .4, .1, .3);
      obstacles += 2;
    }
  }
  auto start = Clock::now();
  for (int iteration = 0; iteration < 40; ++iteration)
    grid.finalize(2, 2, .25, true, 1, .05);
  const double finalize_ms = elapsed(start) / 40.;
  start = Clock::now();
  for (int iteration = 0; iteration < 10000; ++iteration) {
    const double x = .0001 * (iteration % 100);
    mix(grid.segmentHasClearance(x, 0., x + .01, .001, .25));
    mix(grid.departureHasClearance(x, 0., x - .01, 0., .25));
  }
  const double query_ms = elapsed(start);
  std::cout << std::fixed << std::setprecision(4)
            << "obstacle_samples=" << obstacles << " finalize_mean_ms=" << finalize_ms
            << " query_20000_total_ms=" << query_ms << '\n';
}
}  // namespace

int main() {
  verifyGeometry();
  std::cout << "geometry_checksum=" << checksum << '\n';
  timeWork();
  std::cout << "work_checksum=" << checksum << '\n';
}

#include "go2_ground_nav/ground_grid.hpp"

#include <iostream>
#include <stdexcept>

namespace {
void require(bool condition, const char* message) {
  if (!condition) throw std::runtime_error(message);
}
}

int main() {
  try {
    go2_ground_nav::GroundGrid grid(10, 10, 0.1, 0.0, 0.0);
    grid.addPoint(0.15, 0.15, 0.0, 0.02, 0.10, 0.10);  // surveyed floor
    grid.addPoint(0.35, 0.15, 0.0, 0.02, 0.10, 0.10);  // floor beside a static box
    grid.addPoint(0.35, 0.15, 0.3, 0.30, 0.10, 0.10);
    const auto mask = grid.floorOnlyMask();
    require(grid.maskedFloor(mask, 0.15, 0.15), "surveyed floor cell not marked");
    require(!grid.maskedFloor(mask, 0.35, 0.15), "static obstacle cell marked as floor");
    require(!grid.maskedFloor(mask, 0.55, 0.55), "unsurveyed cell marked as floor");
    require(!grid.maskedFloor(mask, 5.0, 5.0), "outside cell marked as floor");
    // Later live evidence must not change the mask taken after the static pass.
    grid.addPoint(0.55, 0.55, 0.0, 0.02, 0.10, 0.10);
    require(!grid.maskedFloor(mask, 0.55, 0.55), "mask followed later evidence");
    require(!grid.maskedFloor(std::vector<std::uint8_t>(3, 1U), 0.15, 0.15), "wrong-size mask accepted");
    std::cout << "PASS: static floor mask for live terrain noise filtering\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}

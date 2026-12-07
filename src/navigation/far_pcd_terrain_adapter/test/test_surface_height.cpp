#include <cassert>
#include <cmath>
#include <vector>

#include "far_pcd_terrain_adapter/surface_height.hpp"

int main()
{
  using far_pcd_terrain_adapter::heightDifferenceWithin;
  using far_pcd_terrain_adapter::measuredHeightInBin;
  const std::vector<float> left{-0.6011F, -0.601F, -0.6009F};
  const std::vector<float> right{-0.5991F, -0.599F, -0.5989F};
  const auto a = measuredHeightInBin(left, -13, 0.05);
  const auto b = measuredHeightInBin(right, -12, 0.05);
  assert(std::abs(a + 0.601) < 1e-6);
  assert(std::abs(b + 0.599) < 1e-6);
  assert(heightDifferenceWithin(a, b, 0.04));
  assert(!heightDifferenceWithin(-0.625F, -0.575F, 0.04));
  assert(!heightDifferenceWithin(a, -0.551F, 0.04));
  assert(heightDifferenceWithin(a, -0.561F, 0.04));
  assert(!heightDifferenceWithin(a, -0.5609F, 0.04));
  const std::vector<float> mixed{-0.66F, -0.602F, -0.6001F, -0.599F};
  assert(std::abs(measuredHeightInBin(mixed, -13, 0.05) + 0.60105) < 1e-6);
  bool missing_bin_rejected = false;
  try {
    measuredHeightInBin(left, 0, 0.05);
  } catch (const std::logic_error &) {
    missing_bin_rejected = true;
  }
  assert(missing_bin_rejected);
}

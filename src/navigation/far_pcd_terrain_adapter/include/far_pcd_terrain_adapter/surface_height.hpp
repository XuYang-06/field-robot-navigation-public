#pragma once

#include <cmath>
#include <stdexcept>
#include <vector>

namespace far_pcd_terrain_adapter
{

// Bins index support; their centres are not measured floor heights.
inline float measuredHeightInBin(
  const std::vector<float> & sorted_heights, int bin, double resolution)
{
  std::size_t first = 0;
  while (first < sorted_heights.size() &&
    std::floor(static_cast<double>(sorted_heights[first]) / resolution) < bin)
  {
    ++first;
  }
  std::size_t last = first;
  while (last < sorted_heights.size() &&
    std::floor(static_cast<double>(sorted_heights[last]) / resolution) == bin)
  {
    ++last;
  }
  if (first == last) {
    throw std::logic_error("supported height bin has no source points");
  }
  const std::size_t middle = first + (last - first) / 2;
  return (last - first) % 2 == 0 ?
         static_cast<float>((static_cast<double>(sorted_heights[middle - 1]) +
         sorted_heights[middle]) * 0.5) : sorted_heights[middle];
}

inline bool heightDifferenceWithin(double from, double to, double limit)
{
  // Only float storage roundoff, never a fraction of the map voxel size.
  return std::abs(to - from) <= limit + 1e-6;
}

}  // namespace far_pcd_terrain_adapter

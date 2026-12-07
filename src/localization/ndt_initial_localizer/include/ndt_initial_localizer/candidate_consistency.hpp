#pragma once

#include <cmath>

namespace ndt_initial_localizer
{
// Both candidates map the same local frame into the same map frame. Compare
// their map translations directly. The translation of current * previous^-1
// also contains (I - R_delta) * previous.translation, which turns a small
// rotation disagreement into a map-origin-dependent apparent displacement.
// Kept independent of Eigen/ROS so the coordinate-invariance regression can
// run with the same helper on hosts that do not have the robotics toolchain.
template<typename Matrix>
double candidateTranslationDistance(const Matrix & current, const Matrix & previous)
{
  const double dx = static_cast<double>(current(0, 3)) - previous(0, 3);
  const double dy = static_cast<double>(current(1, 3)) - previous(1, 3);
  const double dz = static_cast<double>(current(2, 3)) - previous(2, 3);
  return std::hypot(std::hypot(dx, dy), dz);
}
}  // namespace ndt_initial_localizer

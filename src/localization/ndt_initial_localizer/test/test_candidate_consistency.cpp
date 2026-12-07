#include "ndt_initial_localizer/candidate_consistency.hpp"

#include <array>
#include <cmath>
#include <iostream>
#include <stdexcept>

struct Matrix
{
  std::array<double, 16> values{};
  double operator()(int row, int column) const {return values[row * 4 + column];}
  double & operator()(int row, int column) {return values[row * 4 + column];}
};

Matrix pose(double x, double y, double z, double yaw)
{
  Matrix result;
  result(0, 0) = result(1, 1) = std::cos(yaw);
  result(0, 1) = -std::sin(yaw);
  result(1, 0) = std::sin(yaw);
  result(2, 2) = result(3, 3) = 1.0;
  result(0, 3) = x; result(1, 3) = y; result(2, 3) = z;
  return result;
}

Matrix changeMapCoordinates(const Matrix & source, double tx, double ty, double yaw)
{
  Matrix result = source;
  const double c = std::cos(yaw), s = std::sin(yaw);
  for (int column = 0; column < 4; ++column) {
    result(0, column) = c * source(0, column) - s * source(1, column);
    result(1, column) = s * source(0, column) + c * source(1, column);
  }
  result(0, 3) += tx; result(1, 3) += ty;
  return result;
}

void require(bool condition, const char * message)
{
  if (!condition) {
    throw std::runtime_error(message);
  }
}

int main()
{
  using ndt_initial_localizer::candidateTranslationDistance;
  const double degree = std::acos(-1.) / 180.;
  const double threshold = .20;
  const Matrix previous = pose(12., 6., .24, 0.);
  const Matrix rotated = pose(12., 6., .24, degree);
  // Reproduce the prior failure: identical positions with only 1 degree yaw
  // disagreement produced about .234 m and failed the unchanged .20 m limit.
  const double old_dx = 12. - (12. * std::cos(degree) - 6. * std::sin(degree));
  const double old_dy = 6. - (12. * std::sin(degree) + 6. * std::cos(degree));
  require(std::hypot(old_dx, old_dy) > threshold, "regression fixture must expose old false rejection");
  require(candidateTranslationDistance(rotated, previous) == 0.,
    "rotation disagreement alone must not count as position disagreement");

  for (double displacement : {.15, .25}) {
    const Matrix current = pose(12. + displacement, 6., .24, degree);
    const bool expected_pass = displacement <= threshold;
    for (const auto & origin : std::array<std::array<double, 2>, 3>{{
        {{0., 0.}}, {{100., -60.}}, {{-120., 80.}}}})
    {
      for (double map_yaw : {0., 37. * degree, -91. * degree}) {
        const Matrix a = changeMapCoordinates(current, origin[0], origin[1], map_yaw);
        const Matrix b = changeMapCoordinates(previous, origin[0], origin[1], map_yaw);
        const double distance = candidateTranslationDistance(a, b);
        require(std::abs(distance - displacement) < 1e-12,
          "common map-origin translation/rotation must not change candidate distance");
        require((distance <= threshold) == expected_pass,
          "genuine .15/.25 metre displacements must preserve .20 metre threshold behavior");
      }
    }
  }
  require(candidateTranslationDistance(pose(12., 6., .49, degree), previous) > threshold,
    "genuine vertical displacement still participates in the 3D consistency check");
  require(std::abs(candidateTranslationDistance(pose(12.12, 6.09, .24, 0.), previous) - .15) < 1e-12,
    "combined XY displacement must use Euclidean distance");
  require(candidateTranslationDistance(pose(.20, 0., 0., degree), pose(0., 0., 0., 0.)) <= threshold,
    "unchanged .20 metre boundary remains inclusive");
  std::cout << "Candidate consistency origin-invariance regression passed\n";
  return 0;
}

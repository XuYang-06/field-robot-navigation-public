#include "far_planner/initial_heading_cost.hpp"

#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

namespace {
void require(bool condition, const char* message) {
  if (!condition) throw std::runtime_error(message);
}
bool close(double a, double b) { return std::abs(a-b) < 1.e-9; }
}

int main() {
  using far_planner::InitialHeadingCost;
  try {
    const double pi = std::acos(-1.);
    require(close(InitialHeadingCost(1., 0., 1., 0., .5, 1.), 0.), "forward penalized");
    require(close(InitialHeadingCost(0., 1., 1., 0., .5, 1.), pi/4.), "quarter turn cost wrong");
    require(close(InitialHeadingCost(0., -1., 1., 0., .5, 1.), pi/4.), "left/right asymmetry");
    require(close(InitialHeadingCost(-1., 0., 1., 0., .5, 1.), 1.), "turn cap ignored");
    require(close(InitialHeadingCost(-1., 0., 1., 0., 0., 1.), 0.), "default changes legacy ranking");
    require(close(InitialHeadingCost(-1., 0., 1., 0., .5, 0.), 0.), "zero cap must disable");
    require(close(InitialHeadingCost(0., 0., 1., 0., .5, 1.), 0.), "zero edge penalized");
    require(close(InitialHeadingCost(1., 0., 0., 0., .5, 1.), 0.), "uninitialized heading penalized");
    require(close(InitialHeadingCost(10., 0., 7., 0., .5, 1.), 0.), "vector magnitude changes angle");
    require(close(InitialHeadingCost(-1., -.001, -1., .001, .5, 1.), std::atan(.001)), "angle wrap crosses pi incorrectly");
    require(close(InitialHeadingCost(std::numeric_limits<double>::quiet_NaN(), 1., 1., 0., .5, 1.), 0.), "NaN contaminates cost");
    // Two already collision-checked graph branches: slightly longer forward
    // wins; a sufficiently shorter backward branch remains possible.
    const double forward = 2.4 + InitialHeadingCost(1., 0., 1., 0., .5, 1.);
    const double backward = 2.0 + InitialHeadingCost(-1., 0., 1., 0., .5, 1.);
    require(forward < backward, "shorter reverse branch still beats modest forward detour");
    require(1.0 + InitialHeadingCost(-1., 0., 1., 0., .5, 1.) < 3.1,
            "bounded cost made backward escape impossible");
    // Invalid/colliding branches are filtered by the caller before this cost.
    // Cost never changes their validity; no heading-independent state is used
    // for intermediate turn costs.
    std::cout << "PASS: bounded initial heading cost, wrap, defaults and branch ordering\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}

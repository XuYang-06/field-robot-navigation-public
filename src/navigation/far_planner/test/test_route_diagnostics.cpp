#include "far_planner/route_diagnostics.hpp"

#include <iostream>
#include <stdexcept>

namespace {
void require(bool condition, const char* message) {
  if (!condition) throw std::runtime_error(message);
}
}

int main() {
  using far_planner::NativeDecisionCategory;
  using far_planner::NativeDecisionLogLimiter;
  try {
    const auto a = NativeDecisionCategory("CLEARANCE segment=2 measured=0.251 obstacle=1,2");
    const auto b = NativeDecisionCategory("CLEARANCE segment=2 measured=0.257 obstacle=1.1,2.1");
    require(a == b && a == "CLEARANCE segment=2", "moving obstacle changes categorical key");
    require(NativeDecisionCategory("CLEARANCE segment=3") != a, "new blocked segment hidden");
    require(NativeDecisionCategory("POLYGON segment=2") != a, "new rejection cause hidden");
    require(NativeDecisionCategory("").empty(), "empty diagnostic malformed");
    NativeDecisionLogLimiter limiter;
    require(limiter.shouldLog("goal=1 OK", false, 0.), "initial state missing");
    require(!limiter.shouldLog("goal=1 OK", false, 6.), "healthy heartbeat spams logs");
    require(limiter.shouldLog("goal=1 " + a, true, 6.1), "new fault not immediate");
    require(!limiter.shouldLog("goal=1 " + b, true, 6.2), "coordinate noise spams logs");
    require(!limiter.shouldLog("goal=1 " + b, true, 11.09), "fault refresh too early");
    require(limiter.shouldLog("goal=1 " + b, true, 11.1), "continuing fault not refreshed");
    require(limiter.shouldLog("goal=1 OK", false, 11.2), "recovery hidden");
    require(limiter.shouldLog("goal=2 OK", false, 11.3), "new goal hidden");
    std::cout << "PASS: native decision category, transitions and fault throttling\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}

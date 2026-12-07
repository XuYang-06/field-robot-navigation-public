#pragma once

#include <cmath>
#include <string>

namespace far_planner {

inline std::string NativeDecisionCategory(const std::string& detail) {
  std::string key = detail.substr(0, detail.find(' '));
  const auto segment = detail.find("segment=");
  if (segment != std::string::npos) {
    const auto end = detail.find(' ', segment);
    key += " " + detail.substr(segment, end == std::string::npos ? end : end-segment);
  }
  return key;
}

// The key contains discrete state, goal identity and rejection category, never
// moving coordinates. A new state is immediate; a continuing fault refreshes
// its quantitative details every five seconds. Stable success stays quiet.
class NativeDecisionLogLimiter {
public:
  bool shouldLog(const std::string& key, bool noteworthy, double steady_now) {
    if (!std::isfinite(steady_now)) return false;
    if (initialized_ && key == key_ && steady_now >= last_ &&
        (!noteworthy || steady_now-last_ < 5.)) return false;
    initialized_ = true;
    key_ = key;
    last_ = steady_now;
    return true;
  }
private:
  bool initialized_{false};
  std::string key_;
  double last_{0.};
};

}  // namespace far_planner

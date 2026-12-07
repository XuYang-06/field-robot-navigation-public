#include "far_planner/snapshot_freshness.hpp"

#include <iostream>
#include <limits>
#include <stdexcept>

namespace {
void require(bool condition, const char* message) {
  if (!condition) throw std::runtime_error(message);
}
}

int main() {
  using far_planner::SnapshotFreshness;
  const std::int64_t stamp = 200000000000LL;
  try {
    SnapshotFreshness guard;
    require(!guard.fresh(stamp, 10.), "uninitialized snapshot treated as fresh");
    require(guard.observe(stamp, stamp, 10., true), "healthy snapshot rejected");
    require(guard.fresh(stamp + 500000000LL, 10.5), "freshness boundary rejected early");
    require(!guard.fresh(stamp + 500000001LL, 10.500001), "stale snapshot remained usable");
    require(!guard.fresh(stamp, 10.), "expired snapshot revived without a new observation");

    require(guard.observe(stamp + 1, stamp + 1, 11., true), "new snapshot did not recover");
    require(!guard.observe(stamp + 2, stamp + 2, 11.1, false), "unhealthy heartbeat became clear data");
    require(!guard.fresh(stamp + 2, 11.1), "unhealthy source kept old route input fresh");
    require(!guard.observe(stamp + 1, stamp + 3, 11.2, true), "in-flight old snapshot crossed unhealthy fence");
    require(guard.observe(stamp + 3, stamp + 3, 11.3, true), "fresh post-fault snapshot rejected");
    require(!guard.observe(stamp + 3, stamp + 4, 11.4, true), "duplicate source renewed freshness");

    require(!guard.observe(stamp + 50000001LL, stamp, 12., true), "future snapshot accepted");
    require(guard.observe(stamp + 4, stamp + 4, 12.1, true), "bad future stamp poisoned recovery");
    require(!guard.fresh(stamp + 4, 12.600001), "receipt timeout ignored with frozen source clock");
    require(!guard.observe(stamp + 5, stamp + 500000006LL, 13., true), "old source accepted at fresh receipt time");
    require(!guard.observe(0, stamp, 13., true), "zero source stamp accepted");
    require(!guard.observe(stamp + 5, stamp + 5,
        std::numeric_limits<double>::quiet_NaN(), true), "invalid receipt clock accepted");

    guard.reset(stamp + 100);
    require(!guard.observe(stamp + 50, stamp + 101, 14., true), "reset admitted an old map-frame snapshot");
    require(guard.observe(stamp + 101, stamp + 101, 14.1, true), "post-reset source did not recover");
    require(!guard.fresh(stamp + 101, 14.), "backward steady time retained snapshot health");
    SnapshotFreshness tolerant(1.0, true);
    require(tolerant.observe(stamp, stamp, 20., true), "tolerant healthy snapshot rejected");
    require(!tolerant.observe(stamp + 1, stamp + 1, 20.1, false), "tolerant heartbeat accepted as data");
    require(tolerant.holding() && tolerant.fresh(stamp + 300000000LL, 20.3),
            "single unhealthy heartbeat revoked tolerant snapshot");
    require(!tolerant.observe(stamp, stamp + 2, 20.35, true), "tolerant mode crossed heartbeat fence");
    require(tolerant.fresh(stamp + 1000000000LL, 21.), "tolerant boundary rejected early");
    require(!tolerant.fresh(stamp + 1000000001LL, 21.000001), "tolerant snapshot outlived max age");
    require(tolerant.observe(stamp + 3, stamp + 3, 21.1, true), "tolerant recovery rejected");
    tolerant.reset(stamp + 10);
    require(!tolerant.holding(), "explicit reset kept tolerant snapshot");
    bool rejected = false;
    try { SnapshotFreshness too_old(1.01); } catch (const std::invalid_argument&) { rejected = true; }
    require(rejected, "max age above 1 s accepted");
    std::cout << "PASS: snapshot health, source/receipt freshness, replay fence and recovery\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}

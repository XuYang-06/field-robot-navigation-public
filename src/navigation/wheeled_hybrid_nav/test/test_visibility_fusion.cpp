#include "wheeled_hybrid_nav/visibility_fusion.hpp"
#include <cassert>
#include <chrono>
#include <iostream>
#include <limits>
#include <random>

namespace wh = wheeled_hybrid_nav;

static void confirm(wh::VisibilityFusion& fusion, const std::vector<wh::Ray>& rays,
    double start = 1) {
  fusion.observe(rays, start);
  fusion.observe(rays, start + .1);
  fusion.observe(rays, start + .2);
}

int main() {
  const wh::Ray through{{0, 0, 0}, {4, 0, 0}};
  {
    wh::VisibilityFusion f;
    assert(f.setObstacles({{2, 0, 0}}));
    assert(!f.observe({through}, 1));
    assert(!f.observe({through}, 1.1));
    assert(f.observe({through}, 1.2));
    assert(f.suppressed(0) && f.suppressedCount() == 1);
    assert(!f.observe({}, 2));
    assert(f.suppressed(0));
    assert(!f.expire(61.19));
    assert(f.expire(61.2));
    assert(!f.suppressed(0) && f.suppressedCount() == 0);
  }
  {
    // Empty/missing returns do not prove that a static obstacle is absent.
    wh::VisibilityFusion f;
    f.setObstacles({{2, 0, 0}});
    confirm(f, {});
    assert(!f.suppressed(0));
    f.observe({through}, 2);
    assert(!f.observe({through}, 2));
    assert(!f.observe({through}, 1.9));
    f.observe({through}, 2.1);
    assert(!f.suppressed(0));
    assert(f.observe({through}, 2.2));
  }
  {
    wh::VisibilityFusion f;
    f.setObstacles({{2, 0, 0}});
    f.observe({through, through, through}, 1);
    f.observe({through}, 1.01);
    f.observe({through}, 1.02);
    assert(!f.suppressed(0)); // Three scans still need temporal separation.
    assert(f.observe({through}, 1.2));
    f.reset();
    assert(f.suppressedCount() == 0);
    f.observe({through}, 1);
    f.observe({through}, 1.5);
    f.observe({through}, 2.1);
    assert(!f.suppressed(0)); // The first vote has left the window.
    assert(f.observe({through}, 2.2));
  }
  {
    // A floor return below a tabletop is not evidence against the tabletop.
    wh::VisibilityFusion f;
    f.setObstacles({{2, 0, .9}, {2, 0, .5}, {2, .07, .5}});
    confirm(f, {{{0, 0, 1}, {4, 0, 0}}});
    assert(!f.suppressed(0));
    assert(f.suppressed(1));
    assert(!f.suppressed(2));
  }
  {
    // A return cannot clear its endpoint, the guard band, or points behind it.
    wh::VisibilityFusion f;
    f.setObstacles({{1.8, 0, 0}, {1.9, 0, 0}, {2, 0, 0}, {3, 0, 0}});
    confirm(f, {{{0, 0, 0}, {2, 0, 0}}});
    assert(f.suppressed(0));
    assert(!f.suppressed(1) && !f.suppressed(2) && !f.suppressed(3));
  }
  {
    // Multiple/nearby returns must use the nearest occluder, independent of order.
    for (bool reverse : {false, true}) {
      wh::VisibilityFusion f;
      f.setObstacles({{1, 0, 0}, {3, 0, 0}});
      std::vector<wh::Ray> rays{{{0, 0, 0}, {5, 0, 0}}, {{0, 0, 0}, {2, 0, 0}}};
      if (reverse) std::reverse(rays.begin(), rays.end());
      confirm(f, rays);
      assert(f.suppressed(0) && !f.suppressed(1));
    }
  }
  {
    // The blind-range limit excludes clearing, not an observed near occluder.
    wh::VisibilityFusion f;
    f.setObstacles({{2, 0, 0}});
    confirm(f, {through, {{0, 0, 0}, {.2, 0, 0}}});
    assert(!f.suppressed(0));
    confirm(f, {through}, 2);
    assert(f.suppressed(0));
    // A real hit restores the point even after the sensor has moved beyond 6 m.
    assert(f.observe({{{-5, 0, 0}, {2, 0, 0}}}, 3));
    assert(!f.suppressed(0));
  }
  {
    for (bool reverse : {false, true}) {
      wh::VisibilityFusion f;
      f.setObstacles({{2, 0, 0}});
      confirm(f, {through});
      assert(f.suppressed(0));
      std::vector<wh::Ray> rays{through, {{2, -1, 0}, {2, 0, 0}}};
      if (reverse) std::reverse(rays.begin(), rays.end());
      assert(f.observe(rays, 2));
      assert(!f.suppressed(0));
      f.observe({through}, 2.1);
      f.observe({through}, 2.2);
      assert(!f.suppressed(0)); // A hit also discards prior free votes.
      assert(f.observe({through}, 2.3));
    }
  }
  {
    wh::VisibilityFusion f;
    f.setObstacles({{2, 0, 0}});
    confirm(f, {through});
    assert(!f.observe({through}, 30));
    assert(!f.expire(89.99));
    assert(f.expire(90));
    assert(!f.expire(91));
    confirm(f, {through}, 92);
    assert(f.observe({}, 153)); // Even an empty scan can expire an old lease.
    assert(!f.suppressed(0));
  }
  {
    // Session mode remembers local free evidence until a new hit or explicit reset.
    wh::VisibilityFusionOptions options;options.clear_ttl=0.;
    wh::VisibilityFusion f(options);
    f.setObstacles({{2, 0, 0}});
    confirm(f, {through});
    assert(!f.expire(3600.) && f.suppressedCount()==1);
    assert(!f.observe({},3601.) && f.suppressed(0));
    assert(f.setObstacles({{3, 0, 0},{2, 0, 0}}));
    assert(!f.suppressed(0) && f.suppressed(1));
    assert(f.observe({{{0,0,0},{2,0,0}}},3602.));
    assert(f.suppressedCount()==0);
    confirm(f,{through},3603.);
    assert(f.suppressedCount()==2);
    f.reset();
    assert(f.suppressedCount()==0);
  }
  {
    wh::VisibilityFusion f;
    f.setObstacles({{2, 0, 0}});
    f.observe({through}, 1);
    f.observe({through}, 1.1);
    assert(f.setObstacles({{3, 0, 0}, {2, 0, 0}}));
    assert(f.observe({through}, 1.2));
    assert(!f.suppressed(0) && f.suppressed(1));
    assert(!f.setObstacles({{3, 0, 0}, {2, 0, 0}}));
    assert(f.setObstacles({{2, 0, 0}, {2, 0, 0}, {2, 0, .0000001}}));
    assert(f.suppressed(0) && f.suppressed(1) && !f.suppressed(2));
    assert(f.suppressedCount() == 2);
    assert(f.setObstacles({}));
    assert(f.size() == 0 && f.suppressedCount() == 0);
    assert(!f.observe({through}, 2));
  }
  {
    wh::VisibilityFusion f;
    f.setObstacles({{.34, 0, 0}, {.36, 0, 0}, {5.99, 0, 0}, {6.01, 0, 0}});
    confirm(f, {{{0, 0, 0}, {8, 0, 0}}});
    assert(!f.suppressed(0) && f.suppressed(1));
    assert(f.suppressed(2) && !f.suppressed(3));
  }
  {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    wh::VisibilityFusion f;
    f.setObstacles({{2, 0, 0}});
    confirm(f, {{{0, 0, 0}, {nan, 0, 0}}, {{0, 0, 0}, {0, 0, 0}}});
    assert(!f.suppressed(0));
    assert(!f.observe({through}, nan));
    assert(!f.expire(nan));
    bool rejected = false;
    try { f.setObstacles({{nan, 0, 0}}); } catch (const std::invalid_argument&) { rejected = true; }
    assert(rejected && f.size() == 1);
    rejected = false;
    try {
      wh::VisibilityFusionOptions options; options.confirmation_window = -.1;
      wh::VisibilityFusion invalid(options);
    } catch (const std::invalid_argument&) { rejected = true; }
    assert(rejected);
    rejected = false;
    try {
      wh::VisibilityFusionOptions options;options.clear_ttl=-1.;
      wh::VisibilityFusion invalid(options);
    } catch (const std::invalid_argument&) { rejected = true; }
    assert(rejected);
  }
  {
    // Room-sized deterministic load: 5k static points and 20k measured returns.
    std::mt19937 random(42);
    std::uniform_real_distribution<double> coordinate(-1, 1), distance(.5, 6);
    std::vector<wh::Point3> obstacles;
    std::vector<wh::Ray> rays;
    for (int i=0; i<20000; ++i) {
      wh::Point3 endpoint{coordinate(random), coordinate(random), coordinate(random)};
      const double norm=std::sqrt(endpoint.x*endpoint.x+endpoint.y*endpoint.y+endpoint.z*endpoint.z);
      const double length=distance(random);
      endpoint.x*=length/norm; endpoint.y*=length/norm; endpoint.z*=length/norm;
      rays.push_back({{0, 0, 0}, endpoint});
      if (i<5000) obstacles.push_back({coordinate(random)*4, coordinate(random)*4, coordinate(random)*2});
    }
    wh::VisibilityFusion f;
    f.setObstacles(obstacles);
    const auto begin=std::chrono::steady_clock::now();
    confirm(f, rays);
    const double ms=std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now()-begin).count()/3;
    std::cout << "visibility 5000 static / 20000 returns mean_ms=" << ms
      << " cleared=" << f.suppressedCount() << '\n';
    assert(ms < 3000); // A loose CI bound; report the actual platform timing above.
  }
  std::cout << "visibility fusion tests passed\n";
}

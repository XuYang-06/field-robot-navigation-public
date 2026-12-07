#include "go2_ground_nav/dynamic_obstacles.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <iostream>
#include <limits>
#include <random>
#include <vector>

using namespace go2_ground_nav;

namespace {
bool near(double a, double b) { return std::abs(a-b) < 1e-9; }
bool contains(const std::vector<DynamicObstaclePoint>& points, const DynamicObstaclePoint& value) {
  return std::any_of(points.begin(), points.end(), [&](const DynamicObstaclePoint& point) {
    return near(point.x, value.x) && near(point.y, value.y) && near(point.z, value.z);
  });
}

void supportAndRealGeometry() {
  DynamicObstacleLayer layer;
  const DynamicObstaclePose identity;
  // A support pair straddles a spatial bucket boundary; a third point is isolated.
  const std::vector<DynamicObstaclePoint> points{{.119, .03, -.3}, {.121, .031, .2}, {1., 1., -.1}};
  std::vector<std::size_t> indices;
  assert(supportedDynamicObstacleIndices(points, .12, indices));
  assert(indices == std::vector<std::size_t>({0, 1}));
  const auto result = layer.observe(points, identity, 10., 0., 0.);
  assert(result.ok() && result.supported_points == 2 && result.active_points == 2);
  const auto active = layer.active(10., 0., 0.);
  assert(contains(active, points[0]) && contains(active, points[1]));
  // Exact coordinates, not a .1m voxel centre, must reach collision checking.
  assert(active.size() == 2 && !contains(active, {.15, .05, 0.}));
  // Two distinct returns with equal XY are support even if their Z differs.
  layer.clear();
  assert(layer.observe({{.4, .1, -.3}, {.4, .1, .2}}, identity, 11., 0., 0.).supported_points == 2);
  assert(layer.active(11., 0., 0.).size() == 2);
  // Equality to the support radius is excluded, matching supportedRawObstacle.
  layer.clear();
  assert(layer.observe({{0., 0., 0.}, {.12, 0., 0.}}, identity, 12., 0., 0.).supported_points == 0);
  layer.clear();
  assert(layer.observe({{0., 0., 0.}, {.119999, 0., 0.}}, identity, 13., 0., 0.).supported_points == 2);
}

void transformAndWindow() {
  const double root_half = std::sqrt(.5);
  DynamicObstaclePoint mapped;
  // 90-degree roll uses Z in world Y; a yaw-only projection fails this case.
  DynamicObstaclePose roll{3., 4., 5., root_half, 0., 0., root_half};
  assert(transformDynamicObstaclePoint({1., 2., 3.}, roll, mapped));
  assert(near(mapped.x, 4.) && near(mapped.y, 1.) && near(mapped.z, 7.));
  DynamicObstaclePose yaw{10., -3., .4, 0., 0., 2.*root_half, 2.*root_half};
  assert(transformDynamicObstaclePoint({1., 0., .2}, yaw, mapped));
  assert(near(mapped.x, 10.) && near(mapped.y, -2.) && near(mapped.z, .6));

  DynamicObstacleOptions options;
  options.window_half_width = 1.;
  DynamicObstacleLayer layer(options);
  assert(layer.observe({{.99, 0., 0.}, {1.01, 0., 0.}}, {}, 1., 0., 0.).ok());
  // Support outside the insertion window can confirm the inside return.
  assert(layer.active(1., 0., 0.).size() == 1);
  assert(layer.active(1., -3., 0.).empty());
  assert(!transformDynamicObstaclePoint({0., 0., 0.}, {0., 0., 0., 0., 0., 0., 0.}, mapped));
}

void sensorSupportSurvivesDeskew() {
  const double root_half = std::sqrt(.5);
  const std::vector<DynamicObstaclePoint> sensor{{.4, 0., -.3}, {.41, 0., .2}};
  std::vector<std::size_t> indices;
  assert(supportedDynamicObstacleIndices(sensor, .12, indices) && indices.size() == 2);
  // Roll turns their Z separation into map Y separation > support_radius.
  const DynamicObstaclePose pose{0., 0., 0., root_half, 0., 0., root_half};
  std::vector<DynamicObstaclePoint> mapped;
  for (const auto index : indices) {
    DynamicObstaclePoint point;
    assert(transformDynamicObstaclePoint(sensor[index], pose, point));
    mapped.push_back(point);
  }
  assert(std::hypot(mapped[0].x-mapped[1].x, mapped[0].y-mapped[1].y) > .12);
  DynamicObstacleLayer layer;
  const auto result = layer.observeConfirmed(mapped, 1., 0., 0.);
  assert(result.ok() && result.supported_points == 2 && layer.active(1., 0., 0.).size() == 2);
  DynamicObstacleLayer direct;
  assert(direct.observe(sensor, pose, 1., 0., 0.).active_points == 2);
  const double nan = std::numeric_limits<double>::quiet_NaN();
  assert(layer.observeConfirmed({{nan, 0., 0.}}, 1.1, 0., 0.).invalid_input);
  assert(!layer.healthy() && layer.active(1.1, 0., 0.).size() == 2);
}

void holdAndFailureSemantics() {
  DynamicObstacleLayer layer;
  const std::vector<DynamicObstaclePoint> points{{.5, 0., -.1}, {.51, 0., -.1}};
  assert(!layer.healthy());
  assert(layer.observe(points, {}, 0., 0., 0.).ok() && layer.healthy());
  assert(layer.observe({}, {}, .1, 0., 0.).ok());
  // Empty/isolated fresh scans do not immediately erase a prior supported obstacle.
  assert(layer.active(.349, 0., 0.).size() == 2);
  assert(layer.active(.35, 0., 0.).empty());
  assert(layer.observe(points, {}, 1., 0., 0.).ok());
  assert(layer.observe(points, {}, 1.3, 0., 0.).ok());
  assert(layer.active(1.4, 0., 0.).size() == 2);  // Exact duplicates refresh their hold.
  assert(layer.size() == 2);
  assert(!layer.observe(points, {}, 1.2, 0., 0.).ok());
  assert(!layer.healthy() && layer.active(1.4, 0., 0.).size() == 2);
  assert(!layer.observe(points, {0., 0., 0., 0., 0., 0., 0.}, 1.4, 0., 0.).ok());
  assert(!layer.healthy() && layer.active(1.4, 0., 0.).size() == 2);
  assert(layer.observe({}, {}, 1.5, 0., 0.).ok() && layer.healthy());
  assert(layer.active(1.6, 0., 0.).size() == 2);
  assert(layer.observe({}, {}, 1.55, 0., 0.).invalid_time);  // A read advances the monotonic clock too.
  layer.clear();
  assert(!layer.healthy() && layer.size() == 0);
}

void capsAreTransactional() {
  DynamicObstacleOptions options;
  options.max_points = 2;
  DynamicObstacleLayer layer(options);
  assert(layer.observe({{.4, 0., 0.}, {.41, 0., 0.}}, {}, 1., 0., 0.).ok());
  auto result = layer.observe({{.8, 0., 0.}, {.81, 0., 0.}}, {}, 1.1, 0., 0.);
  assert(result.overflow && !result.ok() && !layer.healthy());
  auto active = layer.active(1.1, 0., 0.);
  assert(active.size() == 2 && contains(active, {.4, 0., 0.}) && !contains(active, {.8, 0., 0.}));
  assert(layer.observe({{.8, 0., 0.}, {.81, 0., 0.}}, {}, 1.4, 0., 0.).ok());

  options.max_input_points = 1;
  DynamicObstacleLayer input_limit(options);
  assert(input_limit.observe({{.4, 0., 0.}, {.41, 0., 0.}}, {}, 1., 0., 0.).overflow);
  options.max_input_points = 10;
  options.max_points = 10;
  options.max_cells = 1;
  options.voxel_size = .01;
  DynamicObstacleLayer cell_limit(options);
  assert(cell_limit.observe({{.4, 0., 0.}, {.42, 0., 0.}}, {}, 1., 0., 0.).overflow);
  assert(cell_limit.size() == 0 && !cell_limit.healthy());
}

void finiteAndBoundaryValues() {
  DynamicObstacleLayer layer;
  const double nan = std::numeric_limits<double>::quiet_NaN();
  auto result = layer.observe({{nan, 0., 0.}, {.4, 0., 0.}, {.41, 0., 0.}}, {}, 1., 0., 0.);
  assert(result.ok() && result.supported_points == 2);
  assert(layer.observe({}, {}, nan, 0., 0.).invalid_time);
  assert(layer.observe({}, {}, 2., nan, 0.).invalid_transform);
  assert(layer.observe({{1e100, 0., 0.}}, {}, 2., 0., 0.).invalid_input);
  std::vector<std::size_t> indices{123};
  assert(!supportedDynamicObstacleIndices({{1e100, 0., 0.}}, .12, indices) && indices.empty());
  assert(!supportedDynamicObstacleIndices({{0., 0., 0.}, {.01, 0., 0.}}, .12, indices, 1));
  assert(indices.empty());
  assert(supportedDynamicObstacleIndices({{nan, 0., 0.}, {.4, 0., 0.}, {.41, 0., 0.}}, .12, indices));
  assert(indices == std::vector<std::size_t>({1, 2}));
  bool threw = false;
  try { DynamicObstacleOptions options; options.hold_seconds = 0.; DynamicObstacleLayer invalid(options); }
  catch (const std::invalid_argument&) { threw = true; }
  assert(threw);
}

void sideObservationKeepsOnlyConfirmedGeometry() {
  DynamicObstacleLayer layer;
  const std::vector<DynamicObstaclePoint> confirmed{{.7, .03, -.2}, {.72, .04, -.18}};
  assert(layer.observeConfirmed(confirmed, 10., 0., 0.).ok());
  // The box has moved out of the brake ROI as the body turns. World-frame
  // side observations remain near the SAME confirmed box for over two seconds.
  const std::vector<DynamicObstaclePoint> side{{.71, .04, -.19}, {.73, .05, -.18}};
  for (int i = 1; i <= 25; ++i) {
    const double now = 10. + i*.1;
    const auto observation = layer.observeConfirmed({}, now, 0., 0., side);
    assert(observation.ok() && observation.corroborated_points == 2 && observation.active_points == 2);
    const auto active = layer.active(now, 0., 0.);
    assert(contains(active, confirmed[0]) && contains(active, confirmed[1]));
    assert(!contains(active, side[0]) && !contains(active, side[1]));
  }
  assert(layer.observeConfirmed({}, 12.6, 0., 0.).ok());
  assert(layer.active(12.849, 0., 0.).size() == 2);
  assert(layer.active(12.851, 0., 0.).empty());

  // Even supported wide points cannot create a brand new obstacle.
  DynamicObstacleLayer wide_only;
  assert(wide_only.observeConfirmed({}, 1., 0., 0., side).ok());
  assert(wide_only.active(1., 0., 0.).empty());
  assert(layer.observeConfirmed({}, 13., 0., 0., side).ok());
  assert(layer.active(13., 0., 0.).empty());  // Expired anchors cannot be revived.
}

void corroborationDoesNotPropagateAndUsesXYZ() {
  DynamicObstacleOptions options;
  options.corroboration_radius = .1;
  DynamicObstacleLayer layer(options);
  assert(layer.observeConfirmed({{0., 0., 0.}}, 1., 0., 0.).ok());
  // Each sample is close to its predecessor, but eventually far from the
  // ORIGINAL anchor. Refreshing stored geometry may not follow this chain.
  for (int i = 1; i <= 8; ++i) {
    const double now = 1. + i*.1;
    assert(layer.observeConfirmed({}, now, 0., 0., {{i*.08, 0., 0.}}).ok());
    for (const auto& point : layer.active(now, 0., 0.))
      assert(near(point.x, 0.) && near(point.y, 0.) && near(point.z, 0.));
  }
  assert(layer.active(1.8, 0., 0.).empty());
  assert(layer.observeConfirmed({{-.01, -.01, -.01}}, 2., 0., 0.).ok());
  auto result = layer.observeConfirmed({}, 2.1, 0., 0., {{-.01, -.01, .11}});
  assert(result.ok() && result.corroborated_points == 0);  // Close XY, different surface.
  result = layer.observeConfirmed({}, 2.2, 0., 0., {{.01, .01, .01}});
  assert(result.ok() && result.corroborated_points == 1);  // Crosses negative hash boundaries.
}

void corroborationFailureIsTransactional() {
  DynamicObstacleOptions options;
  options.max_points = 1;
  options.max_input_points = 3;
  DynamicObstacleLayer layer(options);
  assert(layer.observeConfirmed({{0., 0., 0.}}, 1., 0., 0.).ok());
  // A scan containing both a matching wide point and overflowing new geometry
  // must neither partly add the new obstacle nor extend the old point's TTL.
  auto result = layer.observeConfirmed({{1., 0., 0.}}, 1.2, 0., 0., {{.01, 0., 0.}});
  assert(result.overflow && !layer.healthy());
  assert(layer.active(1.3, 0., 0.).size() == 1);
  assert(layer.active(1.351, 0., 0.).empty());

  assert(layer.observeConfirmed({{0., 0., 0.}}, 2., 0., 0.).ok());
  result = layer.observeConfirmed({}, 1.9, 0., 0., {{.01, 0., 0.}});
  assert(result.invalid_time && layer.active(2.1, 0., 0.).size() == 1);
  const double nan = std::numeric_limits<double>::quiet_NaN();
  result = layer.observeConfirmed({}, 2.2, 0., 0., {{.01, 0., 0.}, {nan, 0., 0.}});
  assert(result.invalid_input && !layer.healthy());
  assert(layer.active(2.351, 0., 0.).empty());

  assert(layer.observeConfirmed({{0., 0., 0.}}, 3., 0., 0.).ok());
  result = layer.observeConfirmed({{1., 0., 0.}, {1.01, 0., 0.}}, 3.1, 0., 0.,
                                  {{.01, 0., 0.}, {.02, 0., 0.}});
  assert(result.overflow && layer.active(3.2, 0., 0.).size() == 1);
}

void directEvidenceBoundsNoisyBoundaryHistory() {
  DynamicObstacleLayer layer;
  const auto in_direct = [](const DynamicObstaclePoint& p) { return p.y < .38; };
  // This original point was confirmed before a turn moved it just outside
  // the current brake ROI. Nearby direct evidence must NOT retire its extent.
  const DynamicObstaclePoint side_anchor{.6, .43, -.1};
  const std::vector<DynamicObstaclePoint> wide{{.6, .40, -.1}, side_anchor};
  assert(layer.observeConfirmed({side_anchor}, 1., 0., 0.).ok());
  std::size_t peak = 0;
  DynamicObstaclePoint first;
  for (int frame = 0; frame <= 1000; ++frame) {
    const double now = 1. + frame*.1;
    std::vector<DynamicObstaclePoint> direct;
    for (int i = 0; i < 256; ++i) {
      // 256,256 distinct original XYZ over 100 seconds, well beyond the
      // unchanged 65,536 cap if wide neighbours renew old near-field noise.
      direct.push_back({.6 + i*.0001 + frame*1e-8,
                        .35 + (i%16)*.0001, -.1 + (i/16)*.0001});
    }
    if (!frame) first = direct.front();
    const auto result = layer.observeConfirmed(direct, now, 0., 0., wide, in_direct);
    assert(result.ok() && result.updated_points == direct.size());
    const auto active = layer.active(now, 0., 0.);
    peak = std::max(peak, active.size());
    assert(active.size() <= 4*256+1);  // Full .35s hold at 10Hz, plus side anchor.
    assert(contains(active, side_anchor));
    std::unordered_set<dynamic_obstacle_detail::PointKey, dynamic_obstacle_detail::PointHash> exact;
    for (const auto& p : active) exact.insert({p.x, p.y, p.z});
    for (const auto& p : direct) assert(exact.count({p.x, p.y, p.z}) == 1);
    if (frame == 3) assert(contains(active, first));
    if (frame == 4) assert(!contains(active, first));
  }
  assert(peak == 1025);
  // Stopping both sources expires all original geometry normally; wide
  // samples cannot resurrect an expired side anchor or insert new geometry.
  assert(layer.active(101.349, 0., 0.).size() == 257);
  assert(layer.active(101.351, 0., 0.).empty());
  assert(layer.observeConfirmed({}, 101.4, 0., 0., wide, in_direct).active_points == 0);
}

void directPriorityUsesFullPoseAndOriginalTTL() {
  using namespace dynamic_obstacle_detail;
  const double h = std::sqrt(.5);
  Transform map_from_imu, imu_from_raw, raw_from_map;
  assert(makeTransform({2., -3., 1., 0., 0., h, h}, map_from_imu));
  assert(makeTransform({.2, -.1, .3, h, 0., 0., h}, imu_from_raw));
  const auto map_from_raw = compose(map_from_imu, imu_from_raw);
  assert(inverse(map_from_raw, raw_from_map));
  const auto in_direct = [raw_from_map](const DynamicObstaclePoint& map) {
    const auto raw = apply(raw_from_map, map);
    return raw.x > 0. && raw.x < .85 && std::abs(raw.y) < .38 &&
        raw.z >= -.42 && raw.z <= .25 && std::hypot(raw.x, raw.y) >= .25;
  };
  const auto inside = apply(map_from_raw, {.6, .35, -.1});
  const auto outside = apply(map_from_raw, {.6, .43, -.1});
  const auto current = apply(map_from_raw, {.601, .351, -.1});
  const auto wide = apply(map_from_raw, {.6, .40, -.1});
  assert(in_direct(inside) && !in_direct(outside));
  const auto roundtrip = apply(raw_from_map, inside);
  assert(near(roundtrip.x, .6) && near(roundtrip.y, .35) && near(roundtrip.z, -.1));
  assert(!in_direct(apply(map_from_raw, {.6, 0., .251})));
  assert(!in_direct(apply(map_from_raw, {.1, 0., 0.})));
  DynamicObstacleLayer layer;
  assert(layer.observeConfirmed({inside, outside}, 1., 2., -3.).ok());
  for (int i = 1; i <= 3; ++i)
    assert(layer.observeConfirmed({current}, 1.+i*.1, 2., -3., {wide}, in_direct).ok());
  assert(contains(layer.active(1.349, 2., -3.), inside));
  const auto after_ttl = layer.active(1.351, 2., -3.);
  assert(!contains(after_ttl, inside) && contains(after_ttl, outside) && contains(after_ttl, current));

  // Suppression uses full XYZ support, not just XY proximity to a different
  // height surface. Negative buckets still find a genuinely nearby return.
  DynamicObstacleLayer xyz;
  const auto all_direct = [](const DynamicObstaclePoint&) { return true; };
  assert(xyz.observeConfirmed({{-.01, -.01, -.01}}, 1., 0., 0.).ok());
  auto result = xyz.observeConfirmed({{-.01, -.01, .2}}, 1.1, 0., 0.,
                                    {{.01, .01, .01}}, all_direct);
  assert(result.ok() && result.corroborated_points == 1);
  result = xyz.observeConfirmed({{.01, .01, .01}}, 1.2, 0., 0.,
                                {{.01, .01, .01}}, all_direct);
  assert(result.ok() && result.corroborated_points == 0);
  assert(contains(xyz.active(1.449, 0., 0.), {-.01, -.01, -.01}));
  assert(!contains(xyz.active(1.451, 0., 0.), {-.01, -.01, -.01}));

  // A singular configured transform must never invent a region association.
  Transform singular{{{0., 0., 0., 0., 0., 0., 0., 0., 0.}}, {0., 0., 0.}};
  assert(!inverse(singular, raw_from_map));
}

void hashedSupportMatchesAllPairs() {
  // Randomized equivalence to the original XY support predicate, including
  // negative bucket coordinates. This detects missed cross-bucket support.
  std::mt19937 engine(20261016);
  std::uniform_real_distribution<double> coordinate(-2., 2.);
  for (int trial = 0; trial < 30; ++trial) {
    std::vector<DynamicObstaclePoint> input;
    for (int i = 0; i < 150; ++i) input.push_back({coordinate(engine), coordinate(engine), coordinate(engine)});
    std::vector<DynamicObstaclePoint> expected;
    for (std::size_t i = 0; i < input.size(); ++i) {
      for (std::size_t j = 0; j < input.size(); ++j) {
        if (i != j && std::hypot(input[i].x-input[j].x, input[i].y-input[j].y) < .12) {
          expected.push_back(input[i]);
          break;
        }
      }
    }
    DynamicObstacleLayer layer;
    const auto result = layer.observe(input, {}, 1., 0., 0.);
    const auto active = layer.active(1., 0., 0.);
    assert(result.ok() && result.supported_points == expected.size() && active.size() == expected.size());
    for (const auto& point : expected) assert(contains(active, point));
  }
}
}  // namespace

int main() {
  supportAndRealGeometry();
  transformAndWindow();
  sensorSupportSurvivesDeskew();
  holdAndFailureSemantics();
  capsAreTransactional();
  finiteAndBoundaryValues();
  sideObservationKeepsOnlyConfirmedGeometry();
  corroborationDoesNotPropagateAndUsesXYZ();
  corroborationFailureIsTransactional();
  directEvidenceBoundsNoisyBoundaryHistory();
  directPriorityUsesFullPoseAndOriginalTTL();
  hashedSupportMatchesAllPairs();
  std::cout << "dynamic obstacle support, full pose, geometry, TTL and fail-closed caps passed\n";
}

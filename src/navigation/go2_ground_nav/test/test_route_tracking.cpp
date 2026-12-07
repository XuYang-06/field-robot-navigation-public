#include "go2_ground_nav/route_tracking.hpp"
#include "go2_ground_nav/bidirectional_tracking.hpp"

#include <iostream>
#include <stdexcept>

void require(bool condition, const char* reason) {
  if (!condition) throw std::runtime_error(reason);
}

int main() {
  if (!(go2_ground_nav::minimumCarrotDistance(.10) < .10) ||
      !(go2_ground_nav::minimumCarrotDistance(.10) > .01) ||
      std::abs(go2_ground_nav::minimumCarrotDistance(.20) - .12) > 1e-9) {
    std::cerr << "minimum carrot distance does not scale with the fine grid\n";
    return 1;
  }
  using namespace go2_ground_nav;
  try {
    std::vector<RoutePoint> route;
    for (int i = 0; i <= 30; ++i) route.emplace_back(i * .20, 0.);
    RoutePoint target;
    require(routeLookahead(route, 1.15, 0., 1.2, 1.5, 7., target), "route lookahead failed");
    require(std::abs(target.first - 2.35) < 1e-6, "carrot anchored to old start");
    require(routeLookahead(route, 3., .20, 1.2, 1.5, 7., target), "robot beyond old start rejected");
    require(std::abs(target.first - 4.20) < 1e-6, "forward progress lost");
    require(!routeLookahead(route, 0., 1.6, 1.2, 1.5, 7., target), "far route accepted");
    const std::vector<RoutePoint> trimmed(route.begin() + 5, route.end());
    require(sameRouteOrTrimmedPrefix(route, trimmed), "prefix trim interrupts controller");
    auto changed = trimmed;
    changed[2].second += .01;
    require(!sameRouteOrTrimmedPrefix(route, changed), "new route not invalidated");
    require(!sameRouteOrTrimmedPrefix(route, {}), "cancellation treated as heartbeat");
    const auto densify = [](const std::vector<RoutePoint>& corners, double spacing) {
      std::vector<RoutePoint> points{corners.front()};
      for (std::size_t i = 1; i < corners.size(); ++i) {
        const auto& a = corners[i-1];
        const auto& b = corners[i];
        const int count = std::max(1, static_cast<int>(std::ceil(
            std::hypot(b.first-a.first, b.second-a.second)/spacing)));
        for (int j = 1; j <= count; ++j) {
          const double t = static_cast<double>(j)/count;
          points.emplace_back(a.first+t*(b.first-a.first), a.second+t*(b.second-a.second));
        }
      }
      return points;
    };
    const auto far_old = densify({{0., 0.}, {1., 0.}, {1., 1.}, {3., 1.}}, .15);
    const auto far_phase = densify({{.06, 0.}, {1., 0.}, {1., 1.}, {3., 1.}}, .15);
    require(!sameRouteOrTrimmedPrefix(far_old, far_phase), "fixture did not change densification phase");
    require(resampledRouteEquivalent(far_old, far_phase), "moving FAR prefix flushes valid local path");
    require(resampledRouteEquivalent(far_old, densify({{.15, 0.}, {1., 0.}, {1., 1.}, {3., 1.}}, .10)),
            "resampling plus prefix trim loses the same polyline");
    require(resampledRouteEquivalent(far_old, densify({{.04, .02}, {1., 0.}, {1., 1.}, {3., 1.}}, .12)),
            "small tracking offset on same FAR corridor creates stop-go motion");
    require(!resampledRouteEquivalent(far_old, densify({{.06, 0.}, {1., 0.}, {1., 1.}, {3.1, 1.}}, .15)),
            "new destination mistaken for a same-route heartbeat");
    require(!resampledRouteEquivalent(far_old, densify({{.06, 0.}, {1., 0.}, {1., -1.}, {3., 1.}}, .15)),
            "different side of obstacle retained old local path");
    require(!resampledRouteEquivalent(densify({{0., 0.}, {2., 0.}, {2., .2}, {0., .2}}, .15),
                                      densify({{0., .02}, {0., .2}}, .10)),
            "U-shaped route was shortcut across its interior");
    require(!resampledRouteEquivalent(densify({{0., 0.}, {.4, 0.}, {.4, .04}, {0., .04}, {-1., .04}}, .10),
                                      densify({{0., .03}, {-1., .04}}, .10)),
            "nearby return branch falsely dropped a long untravelled loop");
    require(!resampledRouteEquivalent(far_old, {}), "empty route treated as equivalent heartbeat");
    require(!routeLookahead({{0., 0.}, {3., 0.}, {3.2, 0.}}, 0., 0., 1.2, 1.5, 7., target),
            "discontinuous route jumped");
    require(routeLookahead({{0., 0.}, {.2, 0.}, {.2, .2}, {.2, .4}},
                           .2, .05, .2, 1.5, 7., target), "corner route failed");
    require(std::abs(target.first - .2) < 1e-6 && std::abs(target.second - .25) < 1e-6,
            "corner lookahead cuts route arc");
    // Live FAR v20 route: the 1.2 m arc returns within 6 cm of the body after
    // an outward corner. The old radial threshold froze a still-active 6 m trip.
    const RoutePoint stopped{4.833017349243164, -.9860672354698181};
    const RoutePoint retained_corner{5.308334827423096, -.6503641605377197};
    const auto near_return = densify({stopped, retained_corner,
        {4.7382049560546875, -.9952179789543152}, {3.1530096530914307, -1.222381830215454},
        {2.0568459033966064, -2.0446383953094482}, {-.5528279542922974, -1.909972071647644}}, .15);
    RouteLookaheadReason target_reason = RouteLookaheadReason::OK;
    require(routeLookahead(near_return, stopped.first, stopped.second, 1.2, 1.5, 7., target, &target_reason),
            "valid near-return global route was rejected as short/misaligned");
    require(target_reason == RouteLookaheadReason::LOOKAHEAD_RETURNS_NEAR_BODY,
            "near-return progress recovery was not diagnosed");
    require(std::hypot(target.first-retained_corner.first, target.second-retained_corner.second) < 1e-6,
            "near-return recovery skipped the required first corner");
    require(!routeLookahead(densify({{0., 0.}, {.05, 0.}, {0., .05}}, .025),
                            0., 0., 1.2, 1.5, 7., target, &target_reason),
            "truly short route incorrectly authorizes progress");
    require(target_reason == RouteLookaheadReason::TOO_SHORT, "short route diagnostic is ambiguous");
    require(!routeLookahead({{0., 0.}, {.5, 0.}}, 0., 1.6, 1.2, 1.5, 7., target, &target_reason) &&
            target_reason == RouteLookaheadReason::START_MISMATCH, "mismatch diagnostic is ambiguous");
    require(!routeLookahead({{0., 0.}, {3., 0.}, {3., 1.}}, 0., 0., 1.2, 1.5, 7., target),
            "near-return recovery bypassed a discontinuous segment");

    const double pi = std::acos(-1.);
    require(!selectReverseTracking(false, false, pi), "reverse leaked into legacy mode");
    require(!selectReverseTracking(false, true, pi), "disabled mode retained reverse latch");
    require(selectReverseTracking(true, false, pi), "return goal still requires a 180 degree turn");
    require(!selectReverseTracking(true, false, 95. * pi / 180.), "forward hysteresis lost");
    require(selectReverseTracking(true, true, 85. * pi / 180.), "reverse hysteresis lost");
    require(!selectReverseTracking(true, true, 79. * pi / 180.), "forward recovery remained latched reverse");
    require(selectReverseTracking(true, false, -170. * pi / 180.), "negative heading return rejected");
    require(std::abs(remainingRouteLength({{0., 0.}, {1., 0.}, {2., 0.}}, .5, 0.)-1.5) < 1e-9,
            "remaining length included a travelled straight prefix");
    require(remainingRouteLength({{0., 0.}, {2., 0.}, {2., .04}, {0., .04}, {-1., .04}},
                                 .05, .03) > 4.8,
            "nearby hairpin return branch made the long route short");
    require(std::abs(remainingRouteLength({{0., 0.}, {-.65, 0.}}, 0., 0.)-.65) < 1e-9,
            "short rear route length changed");
    ForwardTurnLatch turn;
    require(!turn.update(false, true, pi), "forward turn leaked into legacy mode");
    require(!turn.update(true, false, pi), "short reverse incorrectly starts turnaround");
    require(turn.update(true, true, pi-.01), "long rear route did not latch turnaround");
    require(turn.update(true, true, -pi+.01) && turn.heading(-pi+.01) > 0.,
            "rear heading wrap flipped chosen turn side");
    require(turn.update(true, false, .50), "distance threshold jitter dropped active turn");
    require(!turn.update(true, false, .34), "aligned turn did not release forward tracking");
    require(!turn.update(true, true, 0.), "already-forward long route starts turnaround");
    require(turn.update(true, true, -pi+.01) && turn.heading(pi-.01) < 0.,
            "negative-side turnaround was not retained");
    turn.reset();
    require(!turn.update(true, false, -pi+.01), "new task retained previous turn latch");
    const auto backwards = directionalTrackingCommand(directionalHeading(pi, true), true, .6, 2., .1, .2);
    require(backwards.speed < -.099 && std::abs(backwards.yaw_rate) < 1e-9,
            "rear goal does not produce a straight negative body velocity");
    const auto capped = directionalTrackingCommand(0., true, .6, 2., .06, .2);
    require(std::abs(capped.speed + .06) < 1e-9, "reverse speed limit ignored");
    const auto old_turn = directionalTrackingCommand(pi, false, .6, 2., .1, .2);
    require(old_turn.speed == 0. && std::abs(old_turn.yaw_rate - .2) < 1e-9,
            "disabled reverse changed ordinary turn-in-place behavior");
    for (double body_heading : {170. * pi / 180., -170. * pi / 180.}) {
      const auto command = directionalTrackingCommand(
          directionalHeading(body_heading, true), true, .6, 2., .1, .2);
      require(command.speed < 0., "oblique rear carrot produced forward velocity");
      require(command.yaw_rate * body_heading < 0., "reverse curvature sign inverted");
      double last_x = 0., last_y = 0.;
      int swept_segments = 0;
      require(sweptMotionSafe(0., 0., 0., command.speed, command.yaw_rate,
          [&](double, double, double nx, double ny) {
            last_x = nx; last_y = ny; ++swept_segments; return true;
          }), "clear reverse sweep rejected");
      require(swept_segments == 12 && last_x < -.1 && last_y * body_heading > 0.,
              "reverse arc swept wrong side or skipped its horizon");
      require(std::hypot(.6 * std::cos(body_heading) - last_x,
                         .6 * std::sin(body_heading) - last_y) < .6,
              "reverse arc fails to approach its carrot");
    }
    require(!sweptMotionSafe(0., 0., 0., -.1, 0.,
        [](double, double, double nx, double) { return nx > -.075; }),
        "reverse sweep ignored a blocked segment behind the robot");
    require(sweptMotionSafe(0., 0., 0., .1, 0.,
        [](double, double, double nx, double) { return nx > -.075; }),
        "rear-only blocked segment incorrectly vetoed forward motion");
    std::cout << "All route-tracking regression tests passed\n";
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
  return 0;
}

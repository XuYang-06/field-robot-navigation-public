#include "go2_ground_nav/ground_grid.hpp"
#include "go2_ground_nav/bidirectional_tracking.hpp"

#include <cmath>
#include <iostream>
#include <stdexcept>

using go2_ground_nav::GroundGrid;

void require(bool condition, const char* reason) {
  if (!condition) throw std::runtime_error(reason);
}

void ground(GroundGrid& grid, int x, int y, double z = 0.0) {
  double wx = 0.0, wy = 0.0;
  grid.cellToWorld(x, y, wx, wy);
  grid.addPoint(wx, wy, z, 0.0, 0.10, 0.30);
  grid.addPoint(wx, wy, z, 0.0, 0.10, 0.30);
}

void obstacle(GroundGrid& grid, int x, int y) {
  double wx = 0.0, wy = 0.0;
  grid.cellToWorld(x, y, wx, wy);
  grid.addPoint(wx, wy, 0.4, 0.4, 0.10, 0.30);
  grid.addPoint(wx, wy, 0.4, 0.4, 0.10, 0.30);
}

int main() {
  try {
    GroundGrid open(20, 20, 0.2, 0.0, 0.0);
    for (int y = 0; y < 20; ++y) for (int x = 0; x < 20; ++x) ground(open, x, y);
    open.finalize(2, 2, 0.0);
    auto route = open.plan(1, 1, 18, 18, false, 0.1, 0.3);
    require(!route.empty() && route.back() == 18 * 20 + 18, "open space route failed");
    require(open.plan(1, 1, 25, 18, false, 0.1, 0.3).empty(),
            "outside goal must not be exact");
    require(!open.plan(1, 1, 25, 18, true, 0.1, 0.3).empty(),
            "outside goal should produce supported partial path");

    GroundGrid wall(20, 20, 0.2, 0.0, 0.0);
    for (int y = 0; y < 20; ++y) for (int x = 0; x < 20; ++x) ground(wall, x, y);
    for (int y = 0; y < 20; ++y) obstacle(wall, 10, y);
    wall.finalize(2, 2, 0.0);
    require(wall.plan(2, 10, 18, 10, false, 0.1, 0.3).empty(),
            "path crossed a solid wall");
    route = wall.plan(2, 10, 18, 10, true, 0.1, 0.3);
    require(!route.empty() && route.back() % 20 < 10,
            "partial path crossed a solid wall");

    GroundGrid corner(3, 3, 0.2, 0.0, 0.0);
    ground(corner, 0, 0); ground(corner, 1, 1);
    corner.finalize(2, 2, 0.0);
    require(corner.plan(0, 0, 1, 1, false, 0.1, 0.3).empty(),
            "diagonal cut through unknown corner");

    GroundGrid slope(6, 1, 0.2, 0.0, 0.0);
    for (int x = 0; x < 6; ++x) ground(slope, x, 0, x < 3 ? 0.0 : 0.3);
    slope.finalize(2, 2, 0.0);
    require(slope.plan(0, 0, 5, 0, false, 0.10, 0.30).empty(),
            "path crossed a high step");

    GroundGrid inflated(7, 7, 0.2, 0.0, 0.0);
    for (int y = 0; y < 7; ++y) for (int x = 0; x < 7; ++x) ground(inflated, x, y);
    obstacle(inflated, 3, 3);
    inflated.finalize(2, 2, 0.25);
    require(!inflated.traversable(3, 2) && inflated.traversable(3, 1),
            "obstacle inflation incorrect");

    // A return 36 cm from the robot must not be rounded into a 30 cm obstacle.
    GroundGrid precise(21, 21, 0.15, -1.575, -1.575);
    for (int y = 0; y < 21; ++y) for (int x = 0; x < 21; ++x) ground(precise, x, y);
    precise.addPoint(0.04, 0.36, 0.5, 0.5, 0.10, 0.30);
    precise.addPoint(0.045, 0.365, 0.5, 0.5, 0.10, 0.30);
    precise.finalize(2, 2, 0.35, true);
    require(precise.traversable(10, 10), "rounding spuriously blocked actual robot centre");
    require(precise.segmentHasClearance(0.0, 0.0, 0.6, 0.0, 0.35),
            "safe parallel passage rejected");
    require(!precise.segmentHasClearance(0.0, 0.0, 0.6, 0.10, 0.35),
            "segment cut inside actual obstacle clearance");
    require(!precise.segmentHasClearance(0.04, 0.36, 0.04, 0.36, 0.35),
            "zero-length segment on obstacle accepted");
    int px = 0, py = 0;
    precise.worldToCell(0.04, 0.36, px, py);
    require(!precise.traversable(px, py), "original obstacle cell lost");
    precise.finalize(2, 2, 0.42, true);
    require(!precise.traversable(10, 10), "original 42 cm clearance not enforced");
    GroundGrid close(21, 21, 0.15, -1.575, -1.575);
    ground(close, 10, 10);
    close.addPoint(0.0, 0.34, 0.5, 0.5, 0.10, 0.30);
    close.addPoint(0.01, 0.34, 0.5, 0.5, 0.10, 0.30);
    close.finalize(2, 2, 0.35, true);
    require(!close.traversable(10, 10), "obstacle within 35 cm did not stop");
    require(!close.traversable(0, 0), "unknown ground became free");

    // Dense dynamic returns overlap an already inflated static obstacle. The
    // raster must equal the full disk union, and every original return must
    // remain available to continuous geometry even when its cell was occupied.
    GroundGrid dense_overlay(31, 31, .10, -1.55, -1.55);
    for (int y = 4; y <= 26; ++y) for (int x = 4; x <= 26; ++x)
      ground(dense_overlay, x, y);
    obstacle(dense_overlay, 15, 15);
    dense_overlay.finalize(2, 2, .30, true);
    std::vector<std::uint8_t> reference_states;
    for (int y = 0; y < 31; ++y) for (int x = 0; x < 31; ++x)
      reference_states.push_back(dense_overlay.state(x, y));
    std::vector<std::pair<double, double>> dense_points;
    for (int y = 0; y < 40; ++y) for (int x = 0; x < 40; ++x)
      dense_points.emplace_back(.11 + x * .003, -.08 + y * .003);
    dense_points.emplace_back(4., 4.);  // Out-of-window returns remain ignored.
    for (int y = 0; y < 31; ++y) for (int x = 0; x < 31; ++x) {
      double wx = 0., wy = 0.;
      dense_overlay.cellToWorld(x, y, wx, wy);
      for (const auto& point : dense_points) {
        int ix = 0, iy = 0;
        if (!dense_overlay.worldToCell(point.first, point.second, ix, iy)) continue;
        if ((x == ix && y == iy) ||
            std::hypot(wx - point.first, wy - point.second) <= .30 + 1e-9)
          reference_states[static_cast<std::size_t>(y * 31 + x)] = 2;
      }
    }
    dense_overlay.overlayConfirmedObstacles(dense_points, .30);
    for (int y = 0; y < 31; ++y) for (int x = 0; x < 31; ++x)
      require(dense_overlay.state(x, y) == reference_states[static_cast<std::size_t>(y * 31 + x)],
              "overlapping dynamic inflation differs from the full reference disk union");
    for (const auto& point : dense_points) {
      int ix = 0, iy = 0;
      if (!dense_overlay.worldToCell(point.first, point.second, ix, iy)) continue;
      require(!dense_overlay.segmentHasClearance(point.first, point.second,
                  point.first, point.second, 0.),
              "an already occupied cell caused exact dynamic geometry to be discarded");
    }
    require(dense_overlay.segmentHasClearance(4., 4., 4., 4., 0.),
            "out-of-window dynamic geometry should remain excluded");
    require(dense_overlay.segmentHasClearance(.54, -.1, .54, .1, .30),
            "dense overlay falsely expanded continuous clearance");
    require(!dense_overlay.segmentHasClearance(.52, -.1, .52, .1, .30),
            "dense overlay lost the continuous outer clearance boundary");

    // Finer PCD grid: preserve the real collision radius and unknown cells.
    GroundGrid fine(31, 31, 0.10, -1.55, -1.55);
    for (int y = 12; y <= 18; ++y) for (int x = 12; x <= 26; ++x)
      ground(fine, x, y);
    fine.addPoint(0.0, 0.36, 0.5, 0.5, 0.10, 0.30);
    fine.addPoint(0.01, 0.365, 0.5, 0.5, 0.10, 0.30);
    fine.finalize(1, 2, 0.35, true, 1, 0.05);
    require(fine.traversable(15, 15), "fine grid falsely blocked 36 cm side clearance");
    require(!fine.plan(15, 15, 25, 15, false, 0.1, 0.3).empty(),
            "fine grid did not preserve a supported forward route");
    require(!fine.traversable(0, 0), "fine grid filled unknown cells");
    fine.addPoint(0.0, 0.34, 0.5, 0.5, 0.10, 0.30);
    fine.addPoint(0.01, 0.34, 0.5, 0.5, 0.10, 0.30);
    fine.finalize(1, 2, 0.35, true, 1, 0.05);
    require(!fine.traversable(15, 15), "fine grid lost the real near obstacle");

    // Explicit competition geometry: 25 cm centre circle, not a full-body
    // footprint. Ordinary 35 cm geometry above remains unchanged.
    GroundGrid competition(61, 61, 0.10, -3.05, -3.05);
    for (int y = 0; y < 61; ++y) for (int x = 0; x < 61; ++x)
      ground(competition, x, y);
    for (int i = -20; i <= 30; ++i) for (double side : {-0.30, 0.30}) {
      competition.addPoint(i * .05, side, .4, .4, .1, .3);
      competition.addPoint(i * .05, side, .5, .5, .1, .3);
    }
    competition.finalize(1, 2, .25, true, 1, .05);
    require(competition.traversable(30, 30), "competition narrow corridor start blocked");
    require(!competition.plan(30, 30, 45, 30, false, .1, .3).empty(),
            "competition supported narrow corridor route failed");
    require(competition.segmentHasClearance(0., 0., 1.5, 0., .25),
            "competition centre clearance rejected straight corridor");
    require(!competition.segmentHasClearance(0., 0., 1.5, .10, .25),
            "competition clearance accepted departure toward corridor wall");
    int target_x = -1, target_y = -1;
    require(competition.nearbyTraversableTarget(1.5, -.0500001, .10, target_x, target_y),
            "quantized corridor boundary could not find supported centre target");
    require(competition.traversable(target_x, target_y) && target_y == 30,
            "competition snapped target to occupied side of corridor");
    require(!competition.nearbyTraversableTarget(1.5, -.25, .10, target_x, target_y),
            "competition target moved farther than one grid cell");
    require(!competition.nearbyTraversableTarget(20., 0., .10, target_x, target_y),
            "outside goal snapped into window");

    GroundGrid competition_close(31, 31, .1, -1.55, -1.55);
    ground(competition_close, 15, 15);
    competition_close.addPoint(.20, 0., .4, .4, .1, .3);
    competition_close.addPoint(.205, 0., .5, .5, .1, .3);
    competition_close.finalize(1, 2, .25, true);
    require(!competition_close.traversable(15, 15),
            "competition ignored obstacle inside its hard clearance");
    require(!competition_close.traversable(0, 0),
            "competition filled unknown ground");
    require(!competition_close.nearbyTraversableTarget(-1.4, -1.4, .1, target_x, target_y),
            "competition snapped target to unsupported ground");

    GroundGrid recovery(41, 41, .10, -2.05, -2.05);
    for (int y = 0; y < 41; ++y) for (int x = 0; x < 41; ++x) ground(recovery, x, y);
    recovery.addPoint(.16, .01, .4, .4, .1, .3);
    recovery.addPoint(.17, .01, .5, .5, .1, .3);
    recovery.finalize(1, 2, .25, true, 1, .05);
    require(!recovery.traversable(20, 20) && recovery.directlySupported(20, 20),
            "initial inflation not distinguished from unsupported/occupied ground");
    require(recovery.frontIntrusionOnly(0., 0., 0., .25),
            "confirmed frontal intrusion missing");
    require(recovery.departureHasClearance(0., 0., -.10, 0., .25),
            "monotonically separating reverse rejected");
    require(!recovery.departureHasClearance(0., 0., .10, 0., .25),
            "recovery approached an initial intrusion");
    require(!recovery.turningEnvelopeClear(-.10, 0., 0., .28),
            "circle exit incorrectly implied turning envelope clear");
    require(recovery.turningEnvelopeClear(-.31, 0., 0., .28),
            "separated frontal point failed to clear turning envelope");
    const double turn_sweep_radius = std::hypot(.45, .28) + .005;
    require(!recovery.segmentHasClearance(-.31, 0., -.31, 0., turn_sweep_radius),
            "aligned clear box mistaken for all-yaw turning clearance");
    require(recovery.segmentHasClearance(-.39, 0., -.39, 0., turn_sweep_radius),
            "bounded reverse could not clear the turning sweep");
    require(recovery.departureTransition(20, 20, 19, 20, .1, .3),
            "direct supported backward transition rejected");
    int obstacle_x = 0, obstacle_y = 0;
    recovery.worldToCell(.16, .01, obstacle_x, obstacle_y);
    require(!recovery.directlySupported(obstacle_x, obstacle_y),
            "actual obstacle cell became supported recovery ground");
    recovery.addPoint(-.35, 0., .4, .4, .1, .3);
    recovery.addPoint(-.36, 0., .5, .5, .1, .3);
    recovery.finalize(1, 2, .25, true, 1, .05);
    require(!recovery.departureHasClearance(0., 0., -.15, 0., .25),
            "reverse entered a new obstacle circle behind the robot");
    recovery.addPoint(-.16, 0., .4, .4, .1, .3);
    recovery.addPoint(-.17, 0., .5, .5, .1, .3);
    recovery.finalize(1, 2, .25, true, 1, .05);
    require(!recovery.frontIntrusionOnly(0., 0., 0., .25),
            "front-and-rear intrusions accepted as frontal only");
    require(!recovery.departureHasClearance(0., 0., -.02, 0., .25),
            "better front distance excused worsening rear intrusion");
    require(!corner.departureTransition(0, 0, 1, 1, .1, .3),
            "recovery cut an unknown diagonal corner");

    GroundGrid quantized(9, 1, 0.15, 0.0, 0.0);
    for (int y = 0; y < 1; ++y) for (int x = 0; x < 9; ++x)
      ground(quantized, x, y, x % 2 ? 0.05 : 0.0);
    quantized.finalize(2, 2, 0.0);
    require(quantized.plan(0, 0, 8, 0, false, 0.1, 0.3).empty(),
            "quantized-flat regression does not reproduce false slope");
    quantized.finalize(2, 2, 0.0, false, 1, 0.05);
    require(!quantized.plan(0, 0, 8, 0, false, 0.1, 0.3).empty(),
            "quantized flat floor was not recovered");
    GroundGrid real_step(9, 5, 0.15, 0.0, 0.0);
    GroundGrid real_ramp(9, 5, 0.15, 0.0, 0.0);
    for (int y = 0; y < 5; ++y) for (int x = 0; x < 9; ++x) {
      ground(real_step, x, y, x < 4 ? 0.0 : 0.12);
      ground(real_ramp, x, y, 0.09 * x);
    }
    real_step.finalize(2, 2, 0.0, false, 1, 0.05);
    real_ramp.finalize(2, 2, 0.0, false, 1, 0.05);
    require(real_step.plan(0, 2, 8, 2, false, 0.1, 0.3).empty(),
            "slope smoothing erased real step limit");
    require(!real_step.canTraverse(3, 2, 4, 2, 0.1, 0.3),
            "controller transition crossed real step");
    require(real_ramp.plan(0, 2, 8, 2, false, 0.1, 0.3).empty(),
            "slope smoothing erased real ramp limit");
    require(!corner.canTraverse(0, 0, 1, 1, 0.1, 0.3),
            "controller transition crossed unknown diagonal corner");
    require(!real_step.departureTransition(3, 2, 4, 2, .1, .3),
            "recovery crossed an actual step");

    // Ordinary return tracking uses the same continuous circle sweep and
    // supported-ground transition checks with negative, not absolute, speed.
    const auto swept_grid = [](const GroundGrid& grid, double speed) {
      return go2_ground_nav::sweptMotionSafe(0., 0., 0., speed, 0.,
          [&grid](double x, double y, double nx, double ny) {
            int ix, iy, jx, jy;
            return grid.segmentHasClearance(x, y, nx, ny, .25) &&
                grid.worldToCell(x, y, ix, iy) && grid.worldToCell(nx, ny, jx, jy) &&
                grid.canTraverse(ix, iy, jx, jy, .1, .3);
          });
    };
    GroundGrid rear_block(41, 41, .1, -2.05, -2.05);
    GroundGrid front_block(41, 41, .1, -2.05, -2.05);
    GroundGrid rear_unknown(41, 41, .1, -2.05, -2.05);
    GroundGrid rear_step(41, 41, .1, -2.05, -2.05);
    for (int y = 0; y < 41; ++y) for (int x = 0; x < 41; ++x) {
      ground(rear_block, x, y); ground(front_block, x, y);
      if (x >= 20) ground(rear_unknown, x, y);
      ground(rear_step, x, y, x < 20 ? .20 : 0.);
    }
    rear_block.addPoint(-.36, 0., .4, .4, .1, .3);
    rear_block.addPoint(-.37, 0., .5, .5, .1, .3);
    front_block.addPoint(.36, 0., .4, .4, .1, .3);
    front_block.addPoint(.37, 0., .5, .5, .1, .3);
    for (GroundGrid* grid : {&rear_block, &front_block, &rear_unknown, &rear_step})
      grid->finalize(1, 2, .25, true);
    require(!swept_grid(rear_block, -.1), "reverse sweep entered the rear obstacle circle");
    require(swept_grid(rear_block, .1), "rear-only obstacle blocked a supported forward departure");
    require(swept_grid(front_block, -.1), "front-only obstacle vetoed a supported return behind");
    require(!swept_grid(front_block, .1), "forward sweep entered the front obstacle circle");
    require(!swept_grid(rear_unknown, -.1), "return mode crossed unknown ground");
    require(!swept_grid(rear_step, -.1), "return mode crossed an unsupported rear step");

    GroundGrid near_front(41, 41, .1, -2.05, -2.05);
    for (int y = 0; y < 41; ++y) for (int x = 0; x < 41; ++x) ground(near_front, x, y);
    near_front.addPoint(.36, .23, .4, .4, .1, .3);
    near_front.addPoint(.37, .24, .5, .5, .1, .3);
    near_front.finalize(1, 2, .25, true);
    require(!near_front.frontIntrusionOnly(0., 0., 0., .25),
            "near-front fixture unexpectedly enters the smaller collision circle");
    require(near_front.frontIntrusionOnly(0., 0., 0., turn_sweep_radius),
            "front-only turn envelope intrusion not detected before circle collision");
    require(near_front.departureHasClearance(0., 0., -.20, 0., .25),
            "bounded reverse from a clear circle toward supported rear ground rejected");
    require(near_front.segmentHasClearance(-.20, 0., -.20, 0., turn_sweep_radius),
            "near-front escape did not clear the turn envelope within its 40cm budget");
    near_front.addPoint(-.36, .23, .4, .4, .1, .3);
    near_front.addPoint(-.37, .24, .5, .5, .1, .3);
    near_front.finalize(1, 2, .25, true);
    require(!near_front.frontIntrusionOnly(0., 0., 0., turn_sweep_radius),
            "front-and-rear envelope evidence incorrectly triggers front-only recovery");
    require(!near_front.departureHasClearance(0., 0., -.30, 0., .25),
            "near-front recovery crossed a real rear obstacle");

    std::cout << "All ground-grid safety tests passed\n";
  } catch (const std::exception& e) {
    std::cerr << "Ground-grid test failure: " << e.what() << '\n';
    return 1;
  }
  return 0;
}

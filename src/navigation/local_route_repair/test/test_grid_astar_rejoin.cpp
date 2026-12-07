#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <vector>

#include "local_route_repair/grid_astar_rejoin_plugin.hpp"
#include "local_route_repair/types.hpp"

namespace
{

using local_route_repair::GridAStarRejoinPlugin;
using local_route_repair::Point3D;
using local_route_repair::RepairParameters;
using local_route_repair::RepairRequest;
using local_route_repair::RepairState;

std::vector<Point3D> straightPath(const double length, const double step)
{
  std::vector<Point3D> path;
  for (double x = 0.0; x <= length + 1.0e-9; x += step) {
    path.push_back(Point3D{x, 0.0, 0.0});
  }
  return path;
}

void addObstacleCluster(std::vector<Point3D> & points, const double x, const double y)
{
  points.push_back(Point3D{x - 0.01, y - 0.01, 0.2});
  points.push_back(Point3D{x + 0.01, y + 0.01, 0.2});
}

RepairParameters testParameters()
{
  RepairParameters parameters;
  parameters.grid_resolution = 0.05;
  parameters.local_radius = 3.0;
  parameters.footprint_radius = 0.20;
  parameters.safety_margin = 0.05;
  parameters.min_points_per_obstacle_cell = 2;
  parameters.block_confirm_frames = 1;
  parameters.clear_confirm_frames = 1;
  parameters.minimum_rejoin_advance = 0.25;
  parameters.rejoin_candidate_spacing = 0.15;
  parameters.rejoin_clear_ahead = 0.20;
  parameters.maximum_rejoin_candidates = 16;
  parameters.preferred_clearance = 0.40;
  return parameters;
}

TEST(GridAStarRejoin, ClearReferencePathIsPassedThrough)
{
  GridAStarRejoinPlugin plugin;
  plugin.configure(testParameters());

  RepairRequest request;
  request.route_version = 1;
  request.robot = Point3D{0.0, 0.0, 0.0};
  request.global_path = straightPath(5.0, 0.1);

  const auto result = plugin.repair(request);
  EXPECT_EQ(result.state, RepairState::TRACKING_GLOBAL);
  EXPECT_TRUE(result.path_valid) << result.reason;
  ASSERT_GE(result.active_path.size(), 2U);
  EXPECT_NEAR(result.active_path.front().x, 0.0, 0.05);
  EXPECT_NEAR(result.active_path.back().x, 5.0, 0.05);
  EXPECT_TRUE(result.detour_path.empty());
}

TEST(GridAStarRejoin, SixtyCentimeterStraightCorridorRemainsTraversable)
{
  GridAStarRejoinPlugin plugin;
  plugin.configure(testParameters());

  RepairRequest request;
  request.route_version = 6;
  request.robot = Point3D{0.0, 0.0, 0.0};
  request.global_path = straightPath(2.5, 0.1);
  for (double x = 0.0; x <= 2.5 + 1.0e-9; x += 0.05) {
    addObstacleCluster(request.obstacle_points, x, -0.30);
    addObstacleCluster(request.obstacle_points, x, 0.30);
  }

  const auto result = plugin.repair(request);
  EXPECT_EQ(result.state, RepairState::TRACKING_GLOBAL) << result.reason;
  EXPECT_TRUE(result.path_valid) << result.reason;
  ASSERT_GE(result.active_path.size(), 2U);
  EXPECT_NEAR(result.active_path.back().x, 2.5, 0.05);
}

TEST(GridAStarRejoin, ObstacleAcrossReferenceCreatesDetourAndRejoin)
{
  GridAStarRejoinPlugin plugin;
  plugin.configure(testParameters());

  RepairRequest request;
  request.route_version = 2;
  request.robot = Point3D{0.0, 0.0, 0.0};
  request.global_path = straightPath(5.0, 0.1);
  for (double y = -0.35; y <= 0.35 + 1.0e-9; y += 0.05) {
    addObstacleCluster(request.obstacle_points, 1.0, y);
  }

  const auto result = plugin.repair(request);
  EXPECT_EQ(result.state, RepairState::LOCAL_DETOUR) << result.reason;
  EXPECT_TRUE(result.path_valid);
  ASSERT_GE(result.detour_path.size(), 3U);
  EXPECT_GT(result.rejoin_s, 1.0);
  EXPECT_NEAR(result.active_path.back().x, 5.0, 0.05);
  bool left_reference_line = false;
  for (const auto & point : result.detour_path) {
    left_reference_line = left_reference_line || std::abs(point.y) > 0.35;
  }
  EXPECT_TRUE(left_reference_line);
}

TEST(GridAStarRejoin, WallWithoutVisibleExitFailsClosed)
{
  GridAStarRejoinPlugin plugin;
  RepairParameters parameters = testParameters();
  parameters.local_radius = 2.0;
  plugin.configure(parameters);

  RepairRequest request;
  request.route_version = 3;
  request.robot = Point3D{0.0, 0.0, 0.0};
  request.global_path = straightPath(5.0, 0.1);
  for (double y = -2.0; y <= 2.0 + 1.0e-9; y += 0.05) {
    addObstacleCluster(request.obstacle_points, 0.9, y);
  }

  const auto result = plugin.repair(request);
  EXPECT_TRUE(
    result.state == RepairState::NO_SAFE_DETOUR ||
    result.state == RepairState::NO_VISIBLE_REJOIN);
  EXPECT_FALSE(result.path_valid);
  EXPECT_TRUE(result.active_path.empty());
}

TEST(GridAStarRejoin, SinglePrefilteredObstaclePointIsNotDiscarded)
{
  GridAStarRejoinPlugin plugin;
  RepairParameters parameters = testParameters();
  parameters.min_points_per_obstacle_cell = 1;
  plugin.configure(parameters);

  RepairRequest request;
  request.route_version = 4;
  request.robot = Point3D{0.0, 0.0, 0.0};
  request.global_path = straightPath(5.0, 0.1);
  request.obstacle_points.push_back(Point3D{1.0, 0.0, 0.2});

  const auto result = plugin.repair(request);
  EXPECT_EQ(result.obstacle_cells, 1U);
  EXPECT_EQ(result.state, RepairState::LOCAL_DETOUR) << result.reason;
  EXPECT_TRUE(result.path_valid) << result.reason;
}

TEST(GridAStarRejoin, RouteProgressNeverMovesBackward)
{
  GridAStarRejoinPlugin plugin;
  plugin.configure(testParameters());

  RepairRequest request;
  request.route_version = 5;
  request.robot = Point3D{1.8, 0.1, 0.0};
  request.global_path = straightPath(5.0, 0.1);
  request.previous_progress = 2.0;

  const auto result = plugin.repair(request);
  EXPECT_TRUE(result.path_valid) << result.reason;
  EXPECT_GE(result.progress, 2.0);
}

}  // namespace

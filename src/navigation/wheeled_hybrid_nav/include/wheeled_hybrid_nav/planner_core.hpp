#pragma once
#include <memory>
#include <string>
#include <cstdint>
#include <unordered_map>
#include <vector>
#include "nav2_costmap_2d/costmap_2d.hpp"

namespace wheeled_hybrid_nav {
struct Pose { double x{0}, y{0}, yaw{0}; };
struct TerrainPoint { double x{0}, y{0}, z{0}, height{0}; };
constexpr double negative_obstacle = -2.0;  // -1 is unknown, not a hazard label.
inline bool terrainObstacle(const TerrainPoint& p,double threshold) {
  return p.height==negative_obstacle || p.height>=threshold;
}
// Keep the original collision geometry together with the raster. Copying or
// cloning this type preserves both; copying it into Costmap2D would slice it.
class CollisionCostmap : public nav2_costmap_2d::Costmap2D {
public:
  using nav2_costmap_2d::Costmap2D::Costmap2D;
  CollisionCostmap() = default;
  CollisionCostmap(const CollisionCostmap&) = default;
  CollisionCostmap& operator=(const CollisionCostmap&) = default;
  std::unique_ptr<CollisionCostmap> clone() const {
    return std::make_unique<CollisionCostmap>(*this);
  }
  // Capture observed ground before obstacle inflation overwrites its cells.
  void freezeSupport();
  bool hasFrozenSupport() const { return !support_.empty(); }
  bool supportedCell(unsigned int x,unsigned int y) const;
  void rememberObstacle(const TerrainPoint& point,double radius);
  bool rawPointFree(double x,double y) const;
  bool rawSegmentFree(double ax,double ay,double bx,double by) const;
  size_t rawObstacleCount() const { return raw_obstacle_count_; }
private:
  struct RawObstacle { double x,y,radius; };
  static uint64_t bucketKey(int x,int y) {
    return (static_cast<uint64_t>(static_cast<uint32_t>(x))<<32)|static_cast<uint32_t>(y);
  }
  std::unordered_map<uint64_t,std::vector<RawObstacle>> raw_obstacles_;
  std::vector<unsigned char> support_;
  double maximum_radius_{0};
  size_t raw_obstacle_count_{0};
};
struct GridOptions {
  double resolution{0.1}, radius{0.30}, support_fill{0.15};
  double free_height{0.04}, obstacle_height{0.10}, soft_distance{0.20};
  double negative_support_radius{0.42};
  size_t max_cells{4000000};
};
struct SearchOptions {
  double turning_radius{0.6}, tolerance{0.15};
  double non_straight_penalty{1.15}, change_penalty{0.20}, cost_penalty{1.5};
  double reverse_penalty{2.0}, spin_penalty{2.0};
  bool allow_reverse{true}, allow_spin{true};
  int angle_bins{72}, max_iterations{250000}, approach_iterations{1000};
};
struct PlanResult {
  std::vector<Pose> path;
  std::string reason;
  int iterations{0};
  double milliseconds{0};
};
double normalizeYaw(double yaw);
std::unique_ptr<CollisionCostmap> buildCostmap(
  const std::vector<TerrainPoint>& terrain,
  const std::vector<TerrainPoint>& obstacles, const GridOptions& options);
// Uses the same raw-point-to-cell-centre inflation as buildCostmap. The point's
// containing cell stays lethal even for a radius smaller than half a grid cell.
void addObstacles(nav2_costmap_2d::Costmap2D& map,
  const std::vector<TerrainPoint>& obstacles,const GridOptions& options);
void addObstacles(CollisionCostmap& map,
  const std::vector<TerrainPoint>& obstacles,const GridOptions& options);
bool isFree(const nav2_costmap_2d::Costmap2D& map, double x, double y);
bool isFree(const CollisionCostmap& map, double x, double y);
bool segmentFree(const nav2_costmap_2d::Costmap2D& map, const Pose& a, const Pose& b);
bool segmentFree(const CollisionCostmap& map, const Pose& a, const Pose& b);
bool pathFree(const nav2_costmap_2d::Costmap2D& map, const std::vector<Pose>& path,
  size_t begin = 0);
bool pathFree(const CollisionCostmap& map, const std::vector<Pose>& path,
  size_t begin = 0);
PlanResult planHybrid(nav2_costmap_2d::Costmap2D& map, const Pose& start,
  const Pose& goal, const SearchOptions& options);
PlanResult planHybrid(CollisionCostmap& map, const Pose& start,
  const Pose& goal, const SearchOptions& options);
// Position-only 8-neighbour search for a base that can turn in place. The
// returned forward SE(2) path keeps the actual start and ignores final yaw.
PlanResult planAStar2D(CollisionCostmap& map, const Pose& start,
  const Pose& goal, const SearchOptions& options);
double pathLength(const std::vector<Pose>& path);
double pathCost(const std::vector<Pose>& path,const SearchOptions& options);
double pathCost(const CollisionCostmap& map,const std::vector<Pose>& path,
  const SearchOptions& options);
}  // namespace wheeled_hybrid_nav

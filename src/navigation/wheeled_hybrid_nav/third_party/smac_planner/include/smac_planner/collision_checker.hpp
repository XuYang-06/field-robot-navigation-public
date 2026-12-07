// Copyright (c) 2020, Samsung Research America
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License. Reserved.

#include "nav2_costmap_2d/footprint_collision_checker.hpp"
#include "smac_planner/constants.hpp"
#include <algorithm>
#include <cmath>
#include <functional>
#include <utility>

#ifndef SMAC_PLANNER__COLLISION_CHECKER_HPP_
#define SMAC_PLANNER__COLLISION_CHECKER_HPP_

namespace smac_planner
{

/**
 * @class smac_planner::GridCollisionChecker
 * @brief A costmap grid collision checker
 */
class GridCollisionChecker
  : public nav2_costmap_2d::FootprintCollisionChecker<nav2_costmap_2d::Costmap2D *>
{
public:
  using WorldPointCollision = std::function<bool(double, double)>;
  using WorldSegmentCollision = std::function<bool(double, double, double, double)>;
  // Optional adapter-owned exact geometry checks. Install after createGraph;
  // returning true rejects an edge inside search, leaving alternatives open.
  void setWorldCollisionCallbacks(WorldPointCollision point, WorldSegmentCollision segment)
  {
    world_point_collision_ = std::move(point);
    world_segment_collision_ = std::move(segment);
  }
  // Search edges cross multiple cells even when both endpoint poses are valid.
  // Check the same short chord emitted in the returned discrete path.
  bool segmentInCollision(float ax, float ay, float bx, float by, float theta, bool unknown)
  {
    if (world_segment_collision_) {
      const double r = costmap_->getResolution();
      const double ox = costmap_->getOriginX(), oy = costmap_->getOriginY();
      const bool collision = world_segment_collision_(ox+(ax+0.5)*r, oy+(ay+0.5)*r,
        ox+(bx+0.5)*r, oy+(by+0.5)*r);
      if (collision) footprint_cost_ = OCCUPIED;
      return collision;
    }
    const int samples = std::max(1, static_cast<int>(std::ceil(std::hypot(bx-ax, by-ay) / 0.4)));
    for (int i=0; i<=samples; ++i) {
      const float ratio = static_cast<float>(i) / samples;
      if (inCollision(ax+ratio*(bx-ax), ay+ratio*(by-ay), theta, unknown)) return true;
    }
    return false;
  }
  /**
   * @brief A constructor for smac_planner::GridCollisionChecker
   * @param costmap The costmap to collision check against
   */
  GridCollisionChecker(
    nav2_costmap_2d::Costmap2D * costmap)
  : FootprintCollisionChecker(costmap)
  {
  }

  /**
   * @brief Set the footprint to use with collision checker
   * @param footprint The footprint to collision check against
   * @param radius Whether or not the footprint is a circle and use radius collision checking
   */
  void setFootprint(const nav2_costmap_2d::Footprint & footprint, const bool & radius)
  {
    unoriented_footprint_ = footprint;
    footprint_is_radius_ = radius;
  }

  /**
   * @brief Check if in collision with costmap and footprint at pose
   * @param x X coordinate of pose to check against
   * @param y Y coordinate of pose to check against
   * @param theta Angle of pose to check against
   * @param traverse_unknown Whether or not to traverse in unknown space
   * @return boolean if in collision or not.
   */
  bool inCollision(
    const float & x,
    const float & y,
    const float & theta,
    const bool & traverse_unknown)
  {
    // Assumes setFootprint already set
    double wx, wy;
    wx = costmap_->getOriginX() + (static_cast<double>(x) + 0.5) * costmap_->getResolution();
    wy = costmap_->getOriginY() + (static_cast<double>(y) + 0.5) * costmap_->getResolution();
    unsigned int mx, my;
    if (!costmap_->worldToMap(wx, wy, mx, my)) {
      footprint_cost_ = OCCUPIED;
      return true;
    }
    if (world_point_collision_) {
      const bool collision = world_point_collision_(wx, wy);
      // Exact geometry owns collision; the inflated cell centre only supplies cost.
      footprint_cost_ = collision ? OCCUPIED :
        std::min<float>(costmap_->getCost(mx, my), INSCRIBED - 1);
      return collision;
    }

    if (!footprint_is_radius_) {
      // if footprint, then we check for the footprint's points
      footprint_cost_ = footprintCostAtPose(
        wx, wy, static_cast<double>(theta), unoriented_footprint_);
      if (footprint_cost_ == UNKNOWN && traverse_unknown) {
        return false;
      }

      // if occupied or unknown and not to traverse unknown space
      return footprint_cost_ >= OCCUPIED;
    } else {
      // if radius, then we can check the center of the cost assuming inflation is used
      footprint_cost_ = costmap_->getCost(mx, my);

      if (footprint_cost_ == UNKNOWN && traverse_unknown) {
        return false;
      }

      // if occupied or unknown and not to traverse unknown space
      return footprint_cost_ >= INSCRIBED;
    }
  }

  /**
   * @brief Get cost at footprint pose in costmap
   * @return the cost at the pose in costmap
   */
  float getCost()
  {
    // Assumes inCollision called prior
    return static_cast<float>(footprint_cost_);
  }

protected:
  WorldPointCollision world_point_collision_;
  WorldSegmentCollision world_segment_collision_;
  nav2_costmap_2d::Footprint unoriented_footprint_;
  double footprint_cost_;
  bool footprint_is_radius_;
};

}  // namespace smac_planner

#endif  // SMAC_PLANNER__COLLISION_CHECKER_HPP_

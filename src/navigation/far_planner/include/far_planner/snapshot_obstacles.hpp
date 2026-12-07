#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace far_planner {

// The caller has validated the map-frame FLOAT32 xyzi snapshot envelope.
// Preserve every classified obstacle coordinate before any voxel centroid is
// formed; averaging a voxel can move its outermost obstacle inside the body.
template <typename Visit>
bool VisitSnapshotObstacles(const std::uint8_t* data, std::size_t size,
                            float cx, float cy, float cz,
                            float xy_range, float z_range, float obstacle_class,
                            Visit visit) {
  if (size % (4U*sizeof(float)) != 0U || (size != 0U && data == nullptr)) return false;
  const float xmin=cx-xy_range, xmax=cx+xy_range;
  const float ymin=cy-xy_range, ymax=cy+xy_range;
  const float zmin=cz-z_range, zmax=cz+z_range;
  for (std::size_t offset=0U; offset<size; offset+=4U*sizeof(float)) {
    float point[4];
    std::memcpy(point,data+offset,sizeof(point));
    for (const float value : point) if (!std::isfinite(value)) return false;
    if (point[3] < obstacle_class || point[0]<xmin || point[0]>xmax ||
        point[1]<ymin || point[1]>ymax || point[2]<zmin || point[2]>zmax) continue;
    visit(point[0],point[1],point[2]);
  }
  return true;
}

}  // namespace far_planner

#ifndef LOCAL_ROUTE_REPAIR__TYPES_HPP_
#define LOCAL_ROUTE_REPAIR__TYPES_HPP_

#include <cstdint>
#include <limits>
#include <string>
#include <vector>

namespace local_route_repair
{

struct Point3D
{
  double x{0.0};
  double y{0.0};
  double z{0.0};
};

enum class RepairState : std::uint8_t
{
  IDLE = 0,
  TRACKING_GLOBAL = 1,
  BLOCKED_CONFIRMING = 2,
  LOCAL_DETOUR = 3,
  NO_VISIBLE_REJOIN = 4,
  NO_SAFE_DETOUR = 5,
  ROBOT_IN_COLLISION = 6,
  INVALID_INPUT = 7
};

inline const char * stateName(const RepairState state)
{
  switch (state) {
    case RepairState::IDLE:
      return "IDLE";
    case RepairState::TRACKING_GLOBAL:
      return "TRACKING_GLOBAL";
    case RepairState::BLOCKED_CONFIRMING:
      return "BLOCKED_CONFIRMING";
    case RepairState::LOCAL_DETOUR:
      return "LOCAL_DETOUR";
    case RepairState::NO_VISIBLE_REJOIN:
      return "NO_VISIBLE_REJOIN";
    case RepairState::NO_SAFE_DETOUR:
      return "NO_SAFE_DETOUR";
    case RepairState::ROBOT_IN_COLLISION:
      return "ROBOT_IN_COLLISION";
    case RepairState::INVALID_INPUT:
      return "INVALID_INPUT";
    default:
      return "UNKNOWN";
  }
}

struct RepairParameters
{
  // 局部二维栅格分辨率，单位 m。
  double grid_resolution{0.05};
  // 以机器人为中心的局部点云有效半径，单位 m。
  double local_radius{2.5};
  // 局部引导线的横向等效半径；完整有向足迹由下游局部规划器复核。
  double footprint_radius{0.20};
  // 在车体半径外增加的独立静态安全余量，单位 m。
  double safety_margin{0.05};
  // 一个栅格至少包含多少个点才确认为障碍；预过滤 terrain_map 默认保留单点障碍。
  int min_points_per_obstacle_cell{1};
  // 全局路线碰撞检测的弧长采样间距，单位 m。
  double collision_sample_step{0.025};
  // 障碍确认帧数；确认前输出无效路径以保持 fail-closed。
  int block_confirm_frames{2};
  // 障碍消失后恢复全局线所需连续清除帧数。
  int clear_confirm_frames{3};
  // 回归点必须位于最后阻挡位置之后的最小弧长，单位 m。
  double minimum_rejoin_advance{0.40};
  // 沿全局路线生成回归候选的弧长间距，单位 m。
  double rejoin_candidate_spacing{0.20};
  // 回归点之后必须继续保持无碰撞的路线长度，单位 m。
  double rejoin_clear_ahead{0.35};
  // 单次最多测试的回归候选数量。
  int maximum_rejoin_candidates{12};
  // 允许机器人投影进度回退的范围；当前核心保持单调，仅用于搜索窗口，单位 m。
  double projection_backtrack_window{0.20};
  // 低净空代价权重。
  double clearance_cost_weight{0.40};
  // 希望路径中心保持的障碍净空，单位 m。
  double preferred_clearance{0.40};
  // 回归时路径方向与全局路线方向差的代价权重。
  double heading_cost_weight{0.25};
};

struct RepairRequest
{
  std::uint64_t route_version{0};
  Point3D robot;
  std::vector<Point3D> global_path;
  std::vector<Point3D> obstacle_points;
  double previous_progress{0.0};
};

struct RepairResult
{
  RepairState state{RepairState::IDLE};
  bool path_valid{false};
  std::string reason;
  std::vector<Point3D> detour_path;
  std::vector<Point3D> active_path;
  double progress{0.0};
  double block_begin_s{std::numeric_limits<double>::quiet_NaN()};
  double block_end_s{std::numeric_limits<double>::quiet_NaN()};
  double rejoin_s{std::numeric_limits<double>::quiet_NaN()};
  double minimum_clearance{std::numeric_limits<double>::infinity()};
  std::size_t obstacle_cells{0};
  std::size_t expanded_nodes{0};
};

}  // namespace local_route_repair

#endif  // LOCAL_ROUTE_REPAIR__TYPES_HPP_

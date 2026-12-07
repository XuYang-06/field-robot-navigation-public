#!/usr/bin/env bash
# Existing PCD + FAR global paths + local grid avoidance, fake Sport on private localhost DDS.
# Never source setup_unitree_dds.sh or run a real-robot launch from here.
set -euo pipefail
PCD_FAR_SIM_PROJECT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PCD_FAR_SIM_OVERLAY="${GO2_NAV_SIM_OVERLAY:-}"
if [[ -z "$PCD_FAR_SIM_OVERLAY" ]]; then
  # Keep the current developer build ahead of its older underlay. A clean
  # release has no .deploy/ and builds all packages into its own install/.
  if [[ -f "$PCD_FAR_SIM_PROJECT/.deploy/pcd_far_v22_install/setup.bash" ]]; then
    PCD_FAR_SIM_OVERLAY="$PCD_FAR_SIM_PROJECT/.deploy/pcd_far_v22_install"
  else
    PCD_FAR_SIM_OVERLAY="$PCD_FAR_SIM_PROJECT/install"
  fi
fi
PCD_FAR_SIM_DOMAIN="${GO2_NAV_SIM_DOMAIN:-189}"
if [[ ! "$PCD_FAR_SIM_DOMAIN" =~ ^[0-9]+$ || ${#PCD_FAR_SIM_DOMAIN} -gt 3 ]]; then
  # Avoid arithmetic parsing of arbitrary strings/environment expressions.
  echo "仿真 DDS domain 必须为 166–199 的整数。" >&2; exit 2
fi
if (( 10#$PCD_FAR_SIM_DOMAIN < 166 || 10#$PCD_FAR_SIM_DOMAIN > 199 )); then
  echo "仿真 DDS domain 必须为 166–199，不能使用实机 domain。" >&2; exit 2
fi
PCD_FAR_SIM_DOMAIN="$((10#$PCD_FAR_SIM_DOMAIN))"
PCD_FAR_SIM_OUTPUT="$PCD_FAR_SIM_PROJECT/results/rviz_pcd_far_sim_$(TZ=Asia/Shanghai date +%Y%m%d_%H%M%S_%N)"
PCD_FAR_SIM_MAP="${GO2_MAP_PATH:-$PCD_FAR_SIM_PROJECT/maps/clean_with_route.pcd}"
PCD_FAR_SIM_ARGUMENTS=()
for PCD_FAR_SIM_ARGUMENT in "$@"; do
  if [[ "$PCD_FAR_SIM_ARGUMENT" == --help || "$PCD_FAR_SIM_ARGUMENT" == -h ]]; then
    echo "用法：./scripts/start_pcd_far_rviz_sim.sh [参数:=值 ...]"
    echo "FAR 全局路径 + competition 局部避障；既有 PCD 地图，二维运动学。"
    echo "RViz: 先 2D Pose Estimate 设置起点，再 Publish Point 点击目标。"
    echo "障碍物：Add Obstacle 放置，Interact 拖动/右键往返，Remove/Clear 删除。"
    echo "允许参数：profile, pcd_path, start_rviz, start_x, start_y, start_yaw(rad),"
    echo "  ground_z, sensor_offset_x, robot_ground_offset, require_initial_pose,"
    echo "  observation_radius, max_speed, max_yaw_rate, simulation_speed(默认3),"
    echo "  reverse_distance_limit(默认1米，远处后方先转身), output_directory。"
    echo "例：$0 profile:=competition start_rviz:=true"
    echo "无图形检查：$0 start_rviz:=false require_initial_pose:=false"
    echo "发行包默认使用本项目 install/；GO2_NAV_SIM_OVERLAY 可指定其他已构建安装目录。"
    exit 0
  fi
  if [[ "$PCD_FAR_SIM_ARGUMENT" != *:=* ]]; then
    echo "仅接受列出的 launch 参数（name:=value），拒绝：$PCD_FAR_SIM_ARGUMENT" >&2; exit 2
  fi
  PCD_FAR_SIM_KEY="${PCD_FAR_SIM_ARGUMENT%%:=*}"
  PCD_FAR_SIM_VALUE="${PCD_FAR_SIM_ARGUMENT#*:=}"
  if [[ -z "$PCD_FAR_SIM_VALUE" ]]; then
    echo "参数值不能为空：$PCD_FAR_SIM_KEY" >&2; exit 2
  fi
  case "$PCD_FAR_SIM_KEY" in
    pcd_path) PCD_FAR_SIM_MAP="$PCD_FAR_SIM_VALUE" ;;
    output_directory) PCD_FAR_SIM_OUTPUT="$PCD_FAR_SIM_VALUE" ;;
    profile|start_rviz|start_x|start_y|start_yaw|ground_z|sensor_offset_x|robot_ground_offset|require_initial_pose|observation_radius|max_speed|max_yaw_rate|simulation_speed|reverse_distance_limit)
      PCD_FAR_SIM_ARGUMENTS+=("$PCD_FAR_SIM_ARGUMENT") ;;
    *) echo "仿真入口拒绝未知/实机参数：$PCD_FAR_SIM_KEY" >&2; exit 2 ;;
  esac
done
if [[ ! -r "$PCD_FAR_SIM_MAP" || ! -f "$PCD_FAR_SIM_MAP" || "${PCD_FAR_SIM_MAP,,}" != *.pcd ]]; then
  echo "PCD 地图不存在、不可读或扩展名错误：$PCD_FAR_SIM_MAP" >&2; exit 2
fi
if [[ -e "$PCD_FAR_SIM_OUTPUT" ]]; then
  echo "输出目录已存在，拒绝覆盖：$PCD_FAR_SIM_OUTPUT" >&2; exit 2
fi
if [[ ! -f "$PCD_FAR_SIM_OVERLAY/setup.bash" ]]; then
  echo "缺少仿真构建：$PCD_FAR_SIM_OVERLAY/setup.bash" >&2
  echo "请先执行 ./scripts/build_workspace.sh；仿真需要 go2_ground_nav、vehicle_simulator、far_planner、far_pcd_terrain_adapter 和 simulation_obstacle_rviz_plugin。" >&2; exit 1
fi
set +u
source /opt/ros/foxy/setup.bash
if [[ -f "$PCD_FAR_SIM_PROJECT/install/setup.bash" ]]; then
  source "$PCD_FAR_SIM_PROJECT/install/setup.bash"
fi
if [[ "$PCD_FAR_SIM_OVERLAY" != "$PCD_FAR_SIM_PROJECT/install" ]]; then
  source "$PCD_FAR_SIM_OVERLAY/setup.bash"
fi
set -u
export GO2_PROJECT_ROOT="$PCD_FAR_SIM_PROJECT"
# Override inherited real-device DDS settings after all setup files.
unset CYCLONEDDS_URI FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_LOCALHOST_ONLY=1
export ROS_DOMAIN_ID="$PCD_FAR_SIM_DOMAIN"
export ROS_LOG_DIR="${PCD_FAR_SIM_OUTPUT}_ros_logs"
# Read-only graph check, no publishers. Runtime simulator repeats the original
# Sport check, so starting another node later cannot silently bypass isolation.
python3 - <<'PY'
import os
import sys
import time
import rclpy

rclpy.init()
node = rclpy.create_node("pcd_far_sim_readonly_preflight_" + str(os.getpid()))
deadline = time.monotonic() + 1.2
while time.monotonic() < deadline:
    rclpy.spin_once(node, timeout_sec=0.15)
topics = ("/api/sport/request", "/simulation_only/sport_request", "/state_estimation",
          "/go2_ground_nav/cmd_vel_raw", "/far_pcd_terrain_adapter/full_map",
          "/far_planner/global_path", "/way_point", "/viz_graph_topic")
occupied = [(topic, node.count_publishers(topic)) for topic in topics if node.count_publishers(topic)]
node.destroy_node()
rclpy.shutdown()
if occupied:
    print("私有仿真 domain 已有相关发布者，拒绝启动：" + repr(occupied), file=sys.stderr)
    sys.exit(2)
PY
echo "RViz FAR 交互仿真：FAR 全局规划 + 局部栅格避障，真实 PCD，理想二维运动学。"
echo "隔离 DDS：FastDDS / localhost / domain $PCD_FAR_SIM_DOMAIN"
echo "地图（只读）：$PCD_FAR_SIM_MAP"
echo "结果目录：$PCD_FAR_SIM_OUTPUT"
echo "ROS 日志：$ROS_LOG_DIR"
echo "先用 RViz 2D Pose Estimate 设置起点/朝向，再用 Publish Point 点击目标。"
exec ros2 launch vehicle_simulator pcd_far_navigation_interactive_sim.launch.py \
  pcd_path:="$PCD_FAR_SIM_MAP" output_directory:="$PCD_FAR_SIM_OUTPUT" "${PCD_FAR_SIM_ARGUMENTS[@]}"

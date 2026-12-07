#!/usr/bin/env bash
# Historical v10 navigation programs with the current interactive RViz UI.
set -euo pipefail
V10_SIM_PROJECT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
V10_SIM_UI="$V10_SIM_PROJECT/.deploy/pcd_far_v21_install"
V10_SIM_DOMAIN="${GO2_NAV_SIM_DOMAIN:-198}"
V10_SIM_MAP="${GO2_MAP_PATH:-$V10_SIM_PROJECT/maps/clean_with_route.pcd}"
V10_SIM_OUTPUT="$V10_SIM_PROJECT/results/rviz_pcd_v10_$(TZ=Asia/Shanghai date +%Y%m%d_%H%M%S_%N)"
V10_SIM_ARGUMENTS=()
if [[ ! "$V10_SIM_DOMAIN" =~ ^[0-9]+$ || ${#V10_SIM_DOMAIN} -gt 3 ]]; then
  echo "仿真 DDS domain 必须为 166–199 的整数。" >&2; exit 2
fi
if (( 10#$V10_SIM_DOMAIN < 166 || 10#$V10_SIM_DOMAIN > 199 )); then
  echo "仿真 DDS domain 必须为 166–199，不能使用实机 domain。" >&2; exit 2
fi
V10_SIM_DOMAIN="$((10#$V10_SIM_DOMAIN))"
for V10_SIM_ARGUMENT in "$@"; do
  if [[ "$V10_SIM_ARGUMENT" == --help || "$V10_SIM_ARGUMENT" == -h ]]; then
    echo "用法：$0 [参数:=值 ...]"
    echo "旧 v10 算法 + 同款 RViz 界面 / standard / 35cm规划半径 / 默认3倍运动学。"
    echo "2D Pose Estimate 设置起点，Publish Point 设置目标；O 添加、I 拖动/菜单、D 删除障碍。"
    echo "允许参数：pcd_path, start_rviz, start_x, start_y, start_yaw(rad), ground_z,"
    echo " sensor_offset_x, robot_ground_offset, require_initial_pose, observation_radius,"
    echo " max_speed, max_yaw_rate, simulation_speed, output_directory。"
    echo "仅虚拟 Sport，默认 localhost 私有 domain 198；不修改当前算法入口。"
    exit 0
  fi
  if [[ "$V10_SIM_ARGUMENT" != *:=* || -z "${V10_SIM_ARGUMENT#*:=}" ]]; then
    echo "参数格式必须为 name:=value：$V10_SIM_ARGUMENT" >&2; exit 2
  fi
  case "${V10_SIM_ARGUMENT%%:=*}" in
    pcd_path) V10_SIM_MAP="${V10_SIM_ARGUMENT#*:=}" ;;
    output_directory) V10_SIM_OUTPUT="${V10_SIM_ARGUMENT#*:=}" ;;
    profile)
      if [[ "${V10_SIM_ARGUMENT#*:=}" != standard ]]; then
        echo "历史 v10 对照只支持 standard 配置。" >&2; exit 2
      fi ;;
    start_rviz|start_x|start_y|start_yaw|ground_z|sensor_offset_x|robot_ground_offset|require_initial_pose|observation_radius|max_speed|max_yaw_rate|simulation_speed)
      V10_SIM_ARGUMENTS+=("$V10_SIM_ARGUMENT") ;;
    *) echo "v10 仿真入口拒绝未知/实机参数：${V10_SIM_ARGUMENT%%:=*}" >&2; exit 2 ;;
  esac
done
if [[ ! -f "$V10_SIM_MAP" || ! -r "$V10_SIM_MAP" || "${V10_SIM_MAP,,}" != *.pcd ]]; then
  echo "PCD 地图不存在、不可读或扩展名错误：$V10_SIM_MAP" >&2; exit 2
fi
if [[ -e "$V10_SIM_OUTPUT" ]]; then
  echo "输出目录已存在，拒绝覆盖：$V10_SIM_OUTPUT" >&2; exit 2
fi
if [[ ! -f "$V10_SIM_UI/setup.bash" ]]; then
  echo "缺少当前 RViz 仿真界面构建：$V10_SIM_UI/setup.bash" >&2; exit 1
fi
"$V10_SIM_PROJECT/scripts/visualize_navigation_v10_baseline.sh" --prepare-only
set +u
source /opt/ros/foxy/setup.bash
source "$V10_SIM_PROJECT/install/setup.bash"
source "$V10_SIM_UI/setup.bash"
set -u
unset CYCLONEDDS_URI FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_LOCALHOST_ONLY=1
export ROS_DOMAIN_ID="$V10_SIM_DOMAIN"
export ROS_LOG_DIR="${V10_SIM_OUTPUT}_ros_logs"
python3 - <<'PY'
import os, sys, time
import rclpy
rclpy.init()
node = rclpy.create_node("v10_rviz_sim_preflight_" + str(os.getpid()))
deadline = time.monotonic() + 1.2
while time.monotonic() < deadline:
    rclpy.spin_once(node, timeout_sec=.1)
topics = ("/api/sport/request", "/simulation_only/sport_request", "/state_estimation",
          "/go2_ground_nav/cmd_vel_raw", "/far_pcd_terrain_adapter/full_map")
occupied = [(topic, node.count_publishers(topic)) for topic in topics if node.count_publishers(topic)]
node.destroy_node(); rclpy.shutdown()
if occupied:
    print("私有仿真 domain 已被占用，拒绝启动：" + repr(occupied), file=sys.stderr)
    sys.exit(2)
PY
echo "v10 RViz 交互仿真：原四个导航程序和35cm标准配置，同款地图/障碍编辑界面。"
echo "localhost / 私有 domain $V10_SIM_DOMAIN；结果：$V10_SIM_OUTPUT"
echo "2D Pose Estimate 设起点和朝向，Publish Point 点目标。"
exec ros2 launch "$V10_SIM_PROJECT/src/bringup/vehicle_simulator/launch/pcd_v10_navigation_interactive_sim.launch.py" \
  pcd_path:="$V10_SIM_MAP" output_directory:="$V10_SIM_OUTPUT" "${V10_SIM_ARGUMENTS[@]}"

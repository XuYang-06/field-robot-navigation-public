#!/usr/bin/env bash
set -euo pipefail
PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$PROJECT_ROOT"
export GO2_INSTALL_BASE="$PROJECT_ROOT/install_wheeled"
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_DOMAIN_ID="${WHEELED_ROS_DOMAIN_ID:-${ROS_DOMAIN_ID:-0}}" ROS_LOCALHOST_ONLY=0
unset CYCLONEDDS_URI GO2_SHADOW_RMW
source scripts/setup_environment.sh
export MID360_INTERFACE="${MID360_INTERFACE:-eth0}" MID360_LIDAR_IP="${MID360_LIDAR_IP:-192.168.1.192}"
source scripts/check_mid360.sh
if pgrep -f '(^|/)(pointlio_mapping|livox_ros_driver2_node)( |$)' >/dev/null; then
  echo "请先在导航终端按 Ctrl+C，等待雷达和 Point-LIO 退出，再启动建图。" >&2
  exit 1
fi
export MAPPING_OUTPUT_PATH="${MAPPING_OUTPUT_PATH:-$HOME/wheeled_map_$(date +%Y%m%d_%H%M%S).pcd}"
if [[ -e "$MAPPING_OUTPUT_PATH" ]]; then
  echo "输出已存在，请使用新的 MAPPING_OUTPUT_PATH：$MAPPING_OUTPUT_PATH" >&2
  exit 1
fi
mkdir -p "$(dirname "$MAPPING_OUTPUT_PATH")"
echo "建图输出：$MAPPING_OUTPUT_PATH"
echo "等待 IMU 初始化完成，再用遥控器缓慢行驶；本程序不连接底盘 USB。"
echo "停止前在另一个 ROS 终端保存：ros2 service call /save_map std_srvs/srv/Trigger '{}'"
exec ros2 launch "$PROJECT_ROOT/scripts/wheeled_mapping.launch.py" "$@"

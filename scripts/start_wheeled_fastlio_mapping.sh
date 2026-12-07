#!/usr/bin/env bash
# Start FAST-LIO2 mapping with MID360.
# Parallel to start_wheeled_mapping.sh but uses FAST-LIO2 backend.
set -euo pipefail
PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$PROJECT_ROOT"
export GO2_INSTALL_BASE="$PROJECT_ROOT/install_wheeled"
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_DOMAIN_ID="${WHEELED_ROS_DOMAIN_ID:-${ROS_DOMAIN_ID:-0}}" ROS_LOCALHOST_ONLY=0
unset CYCLONEDDS_URI GO2_SHADOW_RMW
source scripts/setup_environment.sh
export MID360_INTERFACE="${MID360_INTERFACE:-eth0}" MID360_LIDAR_IP="${MID360_LIDAR_IP:-192.168.1.192}"
source scripts/check_mid360.sh
if pgrep -f '(^|/)(pointlio_mapping|fastlio_mapping|livox_ros_driver2_node)( |$)' >/dev/null; then
  echo "请先退出已有的雷达/LIO进程，再启动建图。" >&2
  exit 1
fi
export MAPPING_OUTPUT_PATH="${MAPPING_OUTPUT_PATH:-$HOME/wheeled_fastlio_map_$(date +%Y%m%d_%H%M%S).pcd}"
if [[ -e "$MAPPING_OUTPUT_PATH" ]]; then
  echo "输出已存在，请使用新的 MAPPING_OUTPUT_PATH：$MAPPING_OUTPUT_PATH" >&2
  exit 1
fi
mkdir -p "$(dirname "$MAPPING_OUTPUT_PATH")"
echo "FAST-LIO2 建图输出：$MAPPING_OUTPUT_PATH"
echo "等待 IMU 初始化完成，再用遥控器缓慢行驶。"
echo "FAST-LIO2 在进程退出时保存 PCD；按 Ctrl+C 正常退出以保存地图。"
exec ros2 launch "$PROJECT_ROOT/scripts/wheeled_fastlio_mapping.launch.py" "$@"
# Source FAST-LIO2 workspace if not built locally
if [[ -d "$PROJECT_ROOT/install_wheeled/fast_lio" ]]; then
  : # fast_lio available in local workspace
elif [[ -d "$HOME/openarm/ws_fastlio/install/fast_lio" ]]; then
  echo "使用已有的 FAST-LIO2 构建：$HOME/openarm/ws_fastlio"
  source "$HOME/openarm/ws_fastlio/install/setup.bash"
else
  echo "FAST-LIO2 未构建。请先按以下步骤构建：" >&2
  echo "  cd $PROJECT_ROOT/src/mapping && git clone -b ros2 https://github.com/Ericsii/FAST_LIO_ROS2.git fast_lio" >&2
  echo "  cd $PROJECT_ROOT && colcon build --packages-select fast_lio --symlink-install" >&2
  exit 1
fi

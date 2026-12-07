#!/usr/bin/env bash

set -euo pipefail
PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

# On the Jetson this selects the currently connected Go2 and MID-360 network
# interfaces without changing NetworkManager or persistent host settings.
source "$PROJECT_ROOT/scripts/setup_nx_environment.sh"

set +u
source "$PROJECT_ROOT/scripts/setup_unitree_dds.sh"
source "$PROJECT_ROOT/scripts/setup_environment.sh"
source "$PROJECT_ROOT/scripts/check_mid360.sh"
set -u

# Two pathFollower/Point-LIO instances would publish competing robot commands
# and sensor estimates.  Refuse to start until the previous navigation launch
# has been stopped cleanly.
if pgrep -f '[/]pointlio_mapping([[:space:]]|$)' >/dev/null 2>&1 \
    || pgrep -f '[/]pathFollower([[:space:]]|$)' >/dev/null 2>&1; then
  echo "错误：检测到已有 Point-LIO 或 pathFollower 进程。" >&2
  echo "请先在原启动终端按 Ctrl-C，确认旧导航完全退出后再启动本模式。" >&2
  exit 1
fi

cd "$PROJECT_ROOT"
echo "启动无全局地图的实时局部避障：MID-360 -> Point-LIO -> terrain_analysis -> localPlanner"
echo "本模式不读取任何 PCD；默认手柄辅助驾驶，最大速度 0.30 m/s。"
echo "空气误障碍抑制：noDataObstacle=false、负障碍默认关闭、原始点云启用空间离群过滤。"

exec ros2 launch vehicle_simulator \
  system_real_robot_local_avoidance.launch.py "$@"

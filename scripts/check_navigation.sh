#!/usr/bin/env bash

set -euo pipefail
PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

set +u
source "$PROJECT_ROOT/scripts/setup_unitree_dds.sh"
source "$PROJECT_ROOT/scripts/setup_environment.sh"
set -u

# ros2 daemon 固定使用启动时的 RMW。若此前由普通 ROS 环境启动过 Fast DDS
# daemon，它会让 CycloneDDS 真机话题的发布/订阅数量显示错误。检查前重建 daemon，
# 确保它和导航节点使用相同的 CycloneDDS、Domain ID 与网卡配置。
ros2 daemon stop >/dev/null 2>&1 || true
ros2 daemon start >/dev/null

echo "=== 定位 ==="
ros2 topic info /localization_ready || true
ros2 topic info /localization_status || true

echo "=== 全局规划 ==="
ros2 topic info /far_pcd_terrain_adapter/status || true
ros2 topic info /far_pcd_terrain_adapter/global_guide_path || true

echo "=== 局部避障 ==="
ros2 topic info /terrain_map || true
ros2 topic info /local_route_repair/status || true
ros2 topic info /path || true

echo "=== Go2 运动链 ==="
ros2 topic info /cmd_vel || true
SPORT_INFO="$(ros2 topic info /api/sport/request 2>&1)" || {
  echo "$SPORT_INFO"
  echo "错误：未发现 /api/sport/request；请检查 Go2 网线、网卡和 DDS 环境。" >&2
  exit 1
}
echo "$SPORT_INFO"
if ! grep -Eq '^Subscription count: [1-9][0-9]*$' <<<"$SPORT_INFO"; then
  echo "错误：狗端未订阅 /api/sport/request，禁止发送运动命令。" >&2
  exit 1
fi
echo "Go2 DDS 控制链正常：狗端已订阅 /api/sport/request。"

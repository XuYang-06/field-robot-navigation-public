#!/usr/bin/env bash
# Live MID-360/Point-LIO/NDT + the FAR simulation's shared planning profile.
set -euo pipefail
# Current wiring: Go2 on eth1; MID-360 on eth0. Explicit overrides remain valid.
export GO2_INTERFACE="${GO2_INTERFACE:-${NX_GO2_INTERFACE:-eth1}}"
export MID360_INTERFACE="${MID360_INTERFACE:-${NX_MID360_INTERFACE:-eth0}}"
export NX_GO2_INTERFACE="${NX_GO2_INTERFACE:-$GO2_INTERFACE}"
export NX_MID360_INTERFACE="${NX_MID360_INTERFACE:-$MID360_INTERFACE}"
PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PCD_PATH="${GO2_MAP_PATH:-$PROJECT_ROOT/maps/clean_with_route.pcd}"
HAS_MAP_ARGUMENT=false
HAS_SPEED_ARGUMENT=false
HAS_YAW_ARGUMENT=false
MAX_SPEED="0.80"
MAX_YAW_RATE="1.00"
for argument in "$@"; do
  case "$argument" in
    pcd_path:=*) PCD_PATH="${argument#pcd_path:=}"; HAS_MAP_ARGUMENT=true ;;
    maxSpeed:=*) MAX_SPEED="${argument#maxSpeed:=}"; HAS_SPEED_ARGUMENT=true ;;
    maxYawRate:=*) MAX_YAW_RATE="${argument#maxYawRate:=}"; HAS_YAW_ARGUMENT=true ;;
  esac
done
[[ -r "$PCD_PATH" && -f "$PCD_PATH" ]] || { echo "地图不存在或不可读：$PCD_PATH" >&2; exit 1; }
echo "实机 FAR 局部优先候选版：使用 competition 规划参数、25 cm 规划圆；最大速度 ${MAX_SPEED} m/s，转向上限 ${MAX_YAW_RATE} rad/s。" >&2
export GO2_GROUND_NAV_LAUNCH=system_real_robot_pcd_far_navigation_local_priority.launch.py
if [[ "$HAS_MAP_ARGUMENT" == false ]]; then
  set -- "pcd_path:=$PCD_PATH" "$@"
fi
if [[ "$HAS_SPEED_ARGUMENT" == false ]]; then
  set -- "maxSpeed:=$MAX_SPEED" "$@"
fi
if [[ "$HAS_YAW_ARGUMENT" == false ]]; then
  set -- "maxYawRate:=$MAX_YAW_RATE" "$@"
fi
exec "$PROJECT_ROOT/scripts/start_outdoor_ground_grid_navigation_local_priority.sh" "$@"

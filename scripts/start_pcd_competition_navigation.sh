#!/usr/bin/env bash
set -euo pipefail

PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PCD_PATH="${GO2_MAP_PATH:-$PROJECT_ROOT/maps/clean_with_route.pcd}"
MOTION_REQUESTED=false
PCD_ARGUMENT_PROVIDED=false
for argument in "$@"; do
  case "$argument" in
    pcd_path:=*) PCD_PATH="${argument#pcd_path:=}"; PCD_ARGUMENT_PROVIDED=true ;;
    enable_motion:=false|enable_motion:=0) ;;
    enable_motion:=*) MOTION_REQUESTED=true ;;
  esac
done

if [[ ! -f "$PCD_PATH" || ! -r "$PCD_PATH" ]]; then
  echo "错误：全局 PCD 地图不存在或不可读：$PCD_PATH" >&2
  exit 1
fi
echo "比赛模式：25 cm 圆形保护不是实测机身/腿部轮廓，可能发生接触或碰撞。" >&2
echo "仅限有人看护、有急停、无人员进入的封闭赛道；定位/断流/急停保护仍保留。" >&2
if [[ "$MOTION_REQUESTED" == true && "${GO2_COMPETITION_CONTACT_ACK:-}" != "YES" ]]; then
  echo "错误：比赛运动模式须显式设置 GO2_COMPETITION_CONTACT_ACK=YES 确认接触风险。" >&2
  exit 1
fi
# Existing launcher also requires GO2_MOTION_ARMED=YES, a measured Sport graph,
# exclusive command ownership and working Unitree/MID360 connections.
# Do not silently switch the normal v10 launch or an already running process.
if [[ -z "${GO2_GROUND_NAV_OVERLAY:-}" &&
      -f "$PROJECT_ROOT/.deploy/pcd_ground_grid_v15_install/setup.bash" ]]; then
  export GO2_GROUND_NAV_OVERLAY="$PROJECT_ROOT/.deploy/pcd_ground_grid_v15_install"
fi
export GO2_GROUND_NAV_LAUNCH=system_real_robot_pcd_competition_navigation.launch.py
if [[ "$PCD_ARGUMENT_PROVIDED" == true ]]; then
  exec "$PROJECT_ROOT/scripts/start_outdoor_ground_grid_navigation.sh" "$@"
fi
exec "$PROJECT_ROOT/scripts/start_outdoor_ground_grid_navigation.sh" "pcd_path:=$PCD_PATH" "$@"

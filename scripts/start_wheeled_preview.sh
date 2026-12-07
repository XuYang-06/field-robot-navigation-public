#!/usr/bin/env bash
# Localization/planning preview only; the chassis bridge always remains dry-run.
set -euo pipefail
PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
CONFIG="$PROJECT_ROOT/src/navigation/wheeled_nav/config/wheeled_preview.yaml"
PCD_PATH="${WHEELED_MAP_PATH:-$PROJECT_ROOT/maps/clean_with_route.pcd}"
START_RVIZ=true
NAV_ARGUMENTS=()
for argument in "$@"; do
  case "$argument" in
    wheeled_config:=*) CONFIG="${argument#wheeled_config:=}" ;;
    pcd_path:=*) PCD_PATH="${argument#pcd_path:=}" ;;
    start_rviz:=*) START_RVIZ="${argument#start_rviz:=}" ;;
    enable_motion:=false|enable_motion:=False|enable_motion:=FALSE|enable_motion:=0) ;;
    enable_motion:=*)
      echo "预览入口固定 enable_motion=false，拒绝开启底盘运动。" >&2; exit 2 ;;
    bridge_dry_run:=true|bridge_dry_run:=True|bridge_dry_run:=TRUE|bridge_dry_run:=1) ;;
    bridge_dry_run:=*)
      echo "预览入口固定 bridge_dry_run=true，拒绝打开底盘控制输出。" >&2; exit 2 ;;
    *) NAV_ARGUMENTS+=("$argument") ;;
  esac
done
case "$START_RVIZ" in true|false|0|1) ;; *) echo "start_rviz 需要 true 或 false。" >&2; exit 2 ;; esac
exec "$PROJECT_ROOT/scripts/start_pcd_far_navigation_wheeled.sh" \
  "wheeled_config:=$CONFIG" "pcd_path:=$PCD_PATH" "start_rviz:=$START_RVIZ" \
  "enable_motion:=false" "bridge_dry_run:=true" \
  ${NAV_ARGUMENTS[@]+"${NAV_ARGUMENTS[@]}"}

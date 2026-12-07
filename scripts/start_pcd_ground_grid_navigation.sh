#!/usr/bin/env bash
set -euo pipefail

PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PCD_PATH="${GO2_MAP_PATH:-$PROJECT_ROOT/maps/clean_with_route.pcd}"
for argument in "$@"; do
  case "$argument" in
    pcd_path:=*) PCD_PATH="${argument#pcd_path:=}" ;;
  esac
done
if [[ ! -f "$PCD_PATH" || ! -r "$PCD_PATH" ]]; then
  echo "错误：全局 PCD 地图不存在或不可读：$PCD_PATH" >&2
  exit 1
fi
# Local historical deployments remain selectable; a source release builds all
# current packages into install/ and does not contain machine-specific overlays.
if [[ -z "${GO2_GROUND_NAV_OVERLAY:-}" &&
      -f "$PROJECT_ROOT/.deploy/pcd_ground_grid_v10_install/setup.bash" ]]; then
  export GO2_GROUND_NAV_OVERLAY="$PROJECT_ROOT/.deploy/pcd_ground_grid_v10_install"
fi
for argument in "$@"; do
  if [[ "$argument" == pcd_path:=* ]]; then
    export GO2_GROUND_NAV_LAUNCH=system_real_robot_pcd_ground_grid_navigation.launch.py
    exec "$PROJECT_ROOT/scripts/start_outdoor_ground_grid_navigation.sh" "$@"
  fi
done
export GO2_GROUND_NAV_LAUNCH=system_real_robot_pcd_ground_grid_navigation.launch.py
exec "$PROJECT_ROOT/scripts/start_outdoor_ground_grid_navigation.sh" "pcd_path:=$PCD_PATH" "$@"

#!/usr/bin/env bash

set -euo pipefail
PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

set +u
source "$PROJECT_ROOT/scripts/setup_unitree_dds.sh"
source "$PROJECT_ROOT/scripts/setup_environment.sh"
source "$PROJECT_ROOT/scripts/check_mid360.sh"
set -u

HAS_MAP_ARGUMENT=false
HAS_GO2_INTERFACE_ARGUMENT=false
for ARGUMENT in "$@"; do
  case "$ARGUMENT" in
    pcd_path:=*) HAS_MAP_ARGUMENT=true ;;
    go2_network_interface:=*) HAS_GO2_INTERFACE_ARGUMENT=true ;;
  esac
done

if [[ "$HAS_MAP_ARGUMENT" == false ]]; then
  [[ -f "$GO2_MAP_PATH" ]] || { echo "错误：地图不存在：$GO2_MAP_PATH" >&2; exit 1; }
  set -- "pcd_path:=$GO2_MAP_PATH" "$@"
fi
if [[ "$HAS_GO2_INTERFACE_ARGUMENT" == false ]]; then
  set -- "go2_network_interface:=$GO2_INTERFACE" "$@"
fi

cd "$PROJECT_ROOT"
exec ros2 launch vehicle_simulator \
  system_real_robot_with_route_planner_initial_localization.launch.py "$@"

#!/usr/bin/env bash

set -euo pipefail
PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
unset CYCLONEDDS_URI

set +u
source "$PROJECT_ROOT/scripts/setup_environment.sh"
source "$PROJECT_ROOT/scripts/check_mid360.sh"
set -u

HAS_MAP_ARGUMENT=false
for ARGUMENT in "$@"; do
  case "$ARGUMENT" in
    map_path:=*) HAS_MAP_ARGUMENT=true ;;
  esac
done

if [[ "$HAS_MAP_ARGUMENT" == false ]]; then
  [[ -f "$GO2_MAP_PATH" ]] || { echo "错误：地图不存在：$GO2_MAP_PATH" >&2; exit 1; }
  set -- "map_path:=$GO2_MAP_PATH" "$@"
fi

exec ros2 launch ndt_initial_localizer standalone_matcher_mid360.launch.py "$@"

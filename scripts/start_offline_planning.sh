#!/usr/bin/env bash

set -euo pipefail
PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

# 离线规划不需要 Go2 DDS，使用系统默认 RMW，因此未接机器狗
# 网口时也能运行。
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
unset CYCLONEDDS_URI

set +u
source "$PROJECT_ROOT/scripts/setup_environment.sh"
set -u

HAS_MAP_ARGUMENT=false
for ARGUMENT in "$@"; do
  case "$ARGUMENT" in
    pcd_path:=*) HAS_MAP_ARGUMENT=true ;;
  esac
done

if [[ "$HAS_MAP_ARGUMENT" == false ]]; then
  [[ -f "$GO2_MAP_PATH" ]] || { echo "错误：地图不存在：$GO2_MAP_PATH" >&2; exit 1; }
  set -- "pcd_path:=$GO2_MAP_PATH" "$@"
fi

exec ros2 launch far_pcd_offline_demo far_scans_offline.launch.py "$@"

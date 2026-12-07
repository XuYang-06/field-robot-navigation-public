#!/usr/bin/env bash

set -euo pipefail
PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
unset CYCLONEDDS_URI

set +u
source "$PROJECT_ROOT/scripts/setup_environment.sh"
source "$PROJECT_ROOT/scripts/check_mid360.sh"
set -u

MAP_FILE="${MAPPING_OUTPUT_PATH:-$PROJECT_ROOT/maps/scans.pcd}"
BACKUP_DIR="$PROJECT_ROOT/maps/backups"
mkdir -p "$BACKUP_DIR"

if [[ -f "$MAP_FILE" ]]; then
  BACKUP_FILE="$BACKUP_DIR/scans_$(date +%Y%m%d_%H%M%S).pcd"
  cp -a "$MAP_FILE" "$BACKUP_FILE"
  echo "旧地图已备份：$BACKUP_FILE"
fi

echo "建图输出：$MAP_FILE"
echo "等 Point-LIO IMU 初始化到 100% 后再缓慢移动。"
echo "保存命令：ros2 service call /save_map std_srvs/srv/Trigger '{}'"

exec ros2 launch point_lio_unilidar mapping_mid360.launch \
  start_livox_driver:=true \
  pcd_save_en:=true \
  pcd_save_interval:=-1 \
  pcd_save_path:="$MAP_FILE" \
  publish_path:=true \
  rviz:=true \
  "$@"

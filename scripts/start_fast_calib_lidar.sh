#!/usr/bin/env bash
set -euo pipefail
PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$PROJECT_ROOT"
export GO2_INSTALL_BASE="$PROJECT_ROOT/install_wheeled"
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_DOMAIN_ID="${WHEELED_ROS_DOMAIN_ID:-${ROS_DOMAIN_ID:-0}}" ROS_LOCALHOST_ONLY=0
unset CYCLONEDDS_URI GO2_SHADOW_RMW
source scripts/setup_environment.sh
export MID360_INTERFACE="${MID360_INTERFACE:-eth0}" MID360_LIDAR_IP="${MID360_LIDAR_IP:-192.168.1.192}" MID360_HOST_CIDR="${MID360_HOST_CIDR:-192.168.1.2/24}"
source scripts/check_mid360.sh
if pgrep -f '(^|/)livox_ros_driver2_node( |$)' >/dev/null; then
  echo "雷达驱动已经运行；请先关闭原驱动，或确认现有 /livox/lidar 是原始 PointCloud2 后直接采集。" >&2
  exit 1
fi
/usr/bin/python3 - <<'PY'
import json
import os
with open(os.environ.get('WHEELED_LIVOX_CONFIG','src/navigation/wheeled_nav/config/MID360_wheeled_config.json')) as f:
    config=json.load(f)
assert all(not any(sensor['extrinsic_parameter'].values()) for sensor in config['lidar_configs']), '标定需要零驱动外参的原始雷达点云'
PY
exec ros2 run livox_ros_driver2 livox_ros_driver2_node --ros-args \
  -p xfer_format:=0 -p multi_topic:=0 -p data_src:=0 -p publish_freq:=10.0 \
  -p output_data_type:=0 -p frame_id:=livox_frame \
  -p user_config_path:="${WHEELED_LIVOX_CONFIG:-$PROJECT_ROOT/src/navigation/wheeled_nav/config/MID360_wheeled_config.json}"

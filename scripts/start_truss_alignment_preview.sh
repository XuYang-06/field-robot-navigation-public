#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
set +u
source /opt/ros/foxy/setup.bash
source install_astar2d/setup.bash
if [[ -f install_truss/setup.bash ]]; then source install_truss/setup.bash; fi
set -u
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_DOMAIN_ID="${WHEELED_ROS_DOMAIN_ID:-${ROS_DOMAIN_ID:-0}}" ROS_LOCALHOST_ONLY=0
export FASTRTPS_DEFAULT_PROFILES_FILE="$ROOT/scripts/fastdds_large_data.xml"
unset CYCLONEDDS_URI GO2_SHADOW_RMW
exec ros2 launch "$ROOT/scripts/truss_alignment_preview.launch.py"

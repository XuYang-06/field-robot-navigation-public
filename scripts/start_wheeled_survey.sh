#!/usr/bin/env bash
set -euo pipefail
PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$PROJECT_ROOT"
MOTION=false
CONFIG="${WHEELED_SURVEY_CONFIG:-$PROJECT_ROOT/src/navigation/wheeled_survey/config/task1_survey.yaml}"
CHECK=false
ARGS=()
for arg in "$@"; do
  case "$arg" in
    --motion) MOTION=true ;;
    --dry-run) MOTION=false ;;
    --check-config) CHECK=true ;;
    config:=*) CONFIG="${arg#config:=}" ;;
    enable_motion:=*|start_sensors:=*) echo "请使用 --motion 或 --dry-run；此入口使用实时雷达。" >&2; exit 2 ;;
    *) ARGS+=("$arg") ;;
  esac
done
/usr/bin/python3 - "$PROJECT_ROOT" "$CONFIG" "$CHECK" <<'PY'
import sys
import yaml
sys.path.insert(0,sys.argv[1]+'/src/navigation/wheeled_survey/scripts')
from survey_core import validate_config
with open(sys.argv[2]) as f:
    config=validate_config(yaml.safe_load(f),require_start=sys.argv[3]!='true')
print('场地巡检配置检查通过。')
if config['arena']['start_body_xyyaw'] is None or config['arena']['start_support_radius'] is None:
    print('启动前需填写场地中的底盘初始位姿，以及停放区已确认平整地面半径。')
PY
[[ "$CHECK" == true ]] && exit 0
if pgrep -f '(^|/)(pointlio_mapping|livox_ros_driver2_node|wheeled_command_gate|rostoc\.py|survey_node\.py)( |$)' >/dev/null; then
  echo "已有建图或底盘控制进程，请先在原终端停止，避免重复控制。" >&2
  exit 1
fi
export GO2_INSTALL_BASE="$PROJECT_ROOT/install_wheeled"
export WHEELED_BRIDGE_PATH="${WHEELED_BRIDGE_PATH:-$PROJECT_ROOT/integrations/ros2_bridge/rostoc.py}"
source scripts/setup_environment.sh
set +u
source "$PROJECT_ROOT/install_survey/setup.bash"
set +u
export ROS_DOMAIN_ID="${WHEELED_ROS_DOMAIN_ID:-0}" RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_LOCALHOST_ONLY=0
export FASTRTPS_DEFAULT_PROFILES_FILE="$PROJECT_ROOT/scripts/fastdds_large_data.xml"
unset CYCLONEDDS_URI GO2_SHADOW_RMW
export MID360_INTERFACE="${MID360_INTERFACE:-eth0}" MID360_LIDAR_IP="${MID360_LIDAR_IP:-192.168.1.192}" MID360_HOST_CIDR="${MID360_HOST_CIDR:-192.168.1.2/24}"
source scripts/check_mid360.sh
set -u
export SURVEY_OUTPUT_DIRECTORY="${SURVEY_OUTPUT_DIRECTORY:-$HOME/task1_maps/$(date +%Y%m%d_%H%M%S)}"
echo "自主回字建图：运动=${MOTION}，输出=${SURVEY_OUTPUT_DIRECTORY}"
exec ros2 launch "$PROJECT_ROOT/scripts/wheeled_survey.launch.py" \
  "config:=$CONFIG" "enable_motion:=$MOTION" "${ARGS[@]}"

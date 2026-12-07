#!/usr/bin/env bash

set -euo pipefail
PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

# This test has no Go2 command path and does not need the Unitree DDS network.
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
unset CYCLONEDDS_URI

set +u
source "$PROJECT_ROOT/scripts/setup_environment.sh"
source "$PROJECT_ROOT/scripts/check_mid360.sh"
set -u

REPORT_DIR="${DRIFT_REPORT_DIR:-$PROJECT_ROOT/results/localization_drift}"
mkdir -p "$REPORT_DIR"
REPORT_PATH="${DRIFT_REPORT_PATH:-$REPORT_DIR/drift_$(date +%Y%m%d_%H%M%S).json}"

HAS_REPORT_ARGUMENT=false
for ARGUMENT in "$@"; do
  case "$ARGUMENT" in
    report_path:=*) HAS_REPORT_ARGUMENT=true ;;
  esac
done
if [[ "$HAS_REPORT_ARGUMENT" == false ]]; then
  set -- "report_path:=$REPORT_PATH" "$@"
fi

echo "启动纯 Point-LIO 定位闭环漂移测试（不加载全局地图/NDT/规划/运动命令）"
echo "默认报告：$REPORT_PATH"
echo "起点服务：ros2 service call /localization_drift/capture_start std_srvs/srv/Trigger '{}'"
echo "终点服务：ros2 service call /localization_drift/capture_end std_srvs/srv/Trigger '{}'"

cd "$PROJECT_ROOT"
exec ros2 launch online_mapping_navigation localization_drift_test.launch.py "$@"

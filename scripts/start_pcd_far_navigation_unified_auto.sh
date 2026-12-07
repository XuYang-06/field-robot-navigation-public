#!/usr/bin/env bash
# One-command real-robot entry; the existing launcher rechecks the live baseline.
set -euo pipefail

PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
CHECK_ONLY=false
NAV_ARGUMENTS=()
for argument in "$@"; do
  case "$argument" in
    --check-only) CHECK_ONLY=true ;;
    enable_motion:=*|expectedSportPublishers:=*)
      echo "错误：此入口自动设置运动模式和 Sport 基线，无需传入 ${argument}。" >&2
      exit 2 ;;
    *) NAV_ARGUMENTS+=("$argument") ;;
  esac
done

check_old_navigation() {
  if pgrep -x pathFollower >/dev/null 2>&1 || pgrep -x vel_ctrl >/dev/null 2>&1 ||
      pgrep -f '/go2_ground_nav/lib/go2_ground_nav/go2_sport_command_gate' >/dev/null 2>&1; then
    echo "错误：已有导航控制进程，请先在原导航终端按 Ctrl+C 停止。" >&2
    exit 1
  fi
}
check_old_navigation
unset GO2_SHADOW_RMW
# Desktop terminals may still export the interface names used before the swap.
# Resolve both names from the existing addresses; never change network settings.
NETWORK_ADDRESSES="$(ip -o -4 address show)"
DETECTED_GO2_INTERFACE="$(awk '$4 ~ /^192\.168\.123\./ {print $2}' \
  <<< "$NETWORK_ADDRESSES" | sort -u)"
if [[ -z "$DETECTED_GO2_INTERFACE" || "$DETECTED_GO2_INTERFACE" == *$'\n'* ]]; then
  echo "错误：需要唯一一个配置 192.168.123.x 地址的狗端网口，请检查网口地址。" >&2
  exit 1
fi
export GO2_INTERFACE="$DETECTED_GO2_INTERFACE"
export NX_GO2_INTERFACE="$GO2_INTERFACE"
DETECTED_MID360_INTERFACE="$(awk -v cidr="${MID360_HOST_CIDR:-192.168.1.2/24}" \
  '$4 == cidr {print $2}' <<< "$NETWORK_ADDRESSES" | sort -u)"
if [[ "$DETECTED_MID360_INTERFACE" == *$'\n'* ]]; then
  echo "错误：多个网口使用雷达主机地址，请检查网口地址。" >&2
  exit 1
elif [[ -n "$DETECTED_MID360_INTERFACE" ]]; then
  export MID360_INTERFACE="$DETECTED_MID360_INTERFACE"
  export NX_MID360_INTERFACE="$MID360_INTERFACE"
else
  export MID360_INTERFACE="${MID360_INTERFACE:-${NX_MID360_INTERFACE:-eth0}}"
  export NX_MID360_INTERFACE="${NX_MID360_INTERFACE:-$MID360_INTERFACE}"
fi
echo "按实际地址识别网口：Go2=${GO2_INTERFACE}，MID-360=${MID360_INTERFACE}。" >&2
export GO2_SKIP_INTERFACE_CHECK=false
source "$PROJECT_ROOT/scripts/setup_nx_environment.sh"
# ROS-generated environment files read optional unset variables.
set +u
source "$PROJECT_ROOT/scripts/setup_unitree_dds.sh"
source "$PROJECT_ROOT/scripts/setup_environment.sh"
set -u

echo "正在自动检查 Go2 Sport 连接和启动前发布者数量……" >&2
SPORT_BASELINE="$(python3 - <<'PY'
import os
import sys
import time
import rclpy

rclpy.init(args=[])
node = rclpy.create_node('go2_sport_startup_probe_' + str(os.getpid()))
started = time.monotonic()
previous = None
stable_samples = 0
publishers, subscribers = [], []

def signature(endpoints):
    return tuple(sorted((item.node_namespace, item.node_name, item.topic_type,
                         tuple(item.endpoint_gid)) for item in endpoints))

try:
    while time.monotonic() - started < 12.0:
        rclpy.spin_once(node, timeout_sec=0.5)
        publishers = node.get_publishers_info_by_topic('/api/sport/request')
        subscribers = node.get_subscriptions_info_by_topic('/api/sport/request')
        current = (signature(publishers), signature(subscribers))
        stable_samples = stable_samples + 1 if current == previous else 1
        previous = current
        if subscribers and stable_samples >= 3 and time.monotonic() - started >= 2.0:
            print('Sport 检查通过：发布者 %d，订阅者 %d。' %
                  (len(publishers), len(subscribers)), file=sys.stderr)
            print(len(publishers))
            break
    else:
        print('错误：Sport 连接未就绪或数量持续变化（发布者 %d，订阅者 %d）；'
              '请检查 Go2 电源、网线和其他控制程序。' %
              (len(publishers), len(subscribers)), file=sys.stderr)
        sys.exit(1)
finally:
    node.destroy_node()
    rclpy.shutdown()
PY
)"
[[ "$SPORT_BASELINE" =~ ^[0-9]+$ ]] || {
  echo "错误：无法获取有效 Sport 发布者基线。" >&2
  exit 1
}
check_old_navigation
if [[ "$CHECK_ONLY" == true ]]; then
  echo "检查完成：expectedSportPublishers:=${SPORT_BASELINE}；未启动导航。"
  exit 0
fi

export GO2_MOTION_ARMED=YES
export GO2_COMPETITION_CONTACT_ACK=YES
cd "$PROJECT_ROOT"
exec "$PROJECT_ROOT/scripts/start_pcd_far_navigation_unified.sh" \
  enable_motion:=true "expectedSportPublishers:=$SPORT_BASELINE" \
  start_rviz:=true ${NAV_ARGUMENTS[@]+"${NAV_ARGUMENTS[@]}"}

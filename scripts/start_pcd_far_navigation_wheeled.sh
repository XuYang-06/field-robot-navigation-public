#!/usr/bin/env bash
# Separate wheel entry: no Unitree transport, Go2 NIC or Sport discovery.
set -euo pipefail
PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
CONFIG="${WHEELED_CONFIG:-$PROJECT_ROOT/src/navigation/wheeled_nav/config/wheeled_base.yaml}"
LIVOX_CONFIG="${WHEELED_LIVOX_CONFIG:-$PROJECT_ROOT/src/navigation/wheeled_nav/config/MID360_wheeled_config.json}"
BRIDGE="${WHEELED_BRIDGE_PATH:-$PROJECT_ROOT/integrations/ros2_bridge/rostoc.py}"
ENABLE_MOTION=false
BRIDGE_DRY_RUN=true
CHECK_ONLY=false
CHECK_CONFIG=false
CHECK_NETWORK=false
# A sourced Go2 workspace may retain a different site's map in GO2_MAP_PATH.
PCD_PATH="${WHEELED_MAP_PATH:-$PROJECT_ROOT/maps/clean_with_route.pcd}"
NAV_ARGUMENTS=()
for argument in "$@"; do
  case "$argument" in
    --check-only) CHECK_ONLY=true ;;
    --check-config) CHECK_CONFIG=true ;;
    --check-network) CHECK_NETWORK=true ;;
    wheeled_config:=*) CONFIG="${argument#wheeled_config:=}" ;;
    wheeled_livox_config:=*) LIVOX_CONFIG="${argument#wheeled_livox_config:=}" ;;
    bridge_path:=*) BRIDGE="${argument#bridge_path:=}" ;;
    enable_motion:=*) ENABLE_MOTION="${argument#enable_motion:=}" ;;
    bridge_dry_run:=*) BRIDGE_DRY_RUN="${argument#bridge_dry_run:=}" ;;
    pcd_path:=*) PCD_PATH="${argument#pcd_path:=}" ;;
    expectedSportPublishers:=*) echo "轮式底盘不使用 Sport 发布者数量。" >&2; exit 2 ;;
    *) NAV_ARGUMENTS+=("$argument") ;;
  esac
done
echo "轮式导航地图：$PCD_PATH"
# Resolve the same device JSON used by the driver. Never retain a historical
# MID360_LIDAR_IP (.3) that disagrees with the wheel device configuration.
LIDAR_ADDRESSES="$(/usr/bin/python3 - "$LIVOX_CONFIG" "${MID360_HOST_CIDR:-}" <<'PY'
import ipaddress
import json
from pathlib import Path
import sys

def numeric_ipv4(value):
    if not isinstance(value, str):
        raise ValueError('Wheel MID360 IP values must be numeric IPv4 strings')
    return str(ipaddress.IPv4Address(value))

try:
    path = Path(sys.argv[1]).expanduser()
    if not path.is_absolute() or not path.is_file():
        raise ValueError('wheeled_livox_config must be an existing absolute JSON path')
    with path.open(encoding='utf-8') as source:
        config = json.load(source)
    lidars = config['lidar_configs']
    if not isinstance(lidars, list) or len(lidars) != 1:
        raise ValueError('Wheel configuration requires exactly one MID360')
    lidar_ip = numeric_ipv4(lidars[0]['ip'])
    supported_models = ('MID360', 'Mid360s')
    device_sections = [key for key in supported_models if key in config]
    if len(device_sections) != 1:
        raise ValueError('Wheel lidar JSON requires exactly one device section; '
                         'supported model keys: MID360, Mid360s (case-sensitive)')
    device = config[device_sections[0]]
    host = device['host_net_info']
    destinations = {numeric_ipv4(host[key]) for key in
        ('cmd_data_ip', 'push_msg_ip', 'point_data_ip', 'imu_data_ip')}
    if len(destinations) != 1:
        raise ValueError('Wheel MID360 destinations must use the same host IP')
    host_ip = next(iter(destinations))
    if lidar_ip == host_ip:
        raise ValueError('Wheel lidar and host IP must differ')
    if host.get('log_data_ip', '') not in ('', host_ip):
        raise ValueError('Wheel MID360 log destination must be empty or the same host IP')
    for endpoints in (host, device['lidar_net_info']):
        for name, value in endpoints.items():
            if name.endswith('_port') and (isinstance(value, bool) or
                    not isinstance(value, int) or not 1 <= value <= 65535):
                raise ValueError('Invalid wheel MID360 UDP port: ' + name)
    host_cidr = ipaddress.IPv4Interface(sys.argv[2] or host_ip + '/24')
    if str(host_cidr.ip) != host_ip:
        raise ValueError('MID360_HOST_CIDR disagrees with the device JSON host IP')
    print(lidar_ip, str(host_cidr))
except (ValueError, TypeError, KeyError, OSError) as error:
    print('MID360 wheel configuration error: ' + str(error), file=sys.stderr)
    sys.exit(2)
PY
)"
read -r MID360_LIDAR_IP MID360_HOST_CIDR <<< "$LIDAR_ADDRESSES"
export MID360_LIDAR_IP MID360_HOST_CIDR
echo "轮式 MID360 配置：雷达 ${MID360_LIDAR_IP}，主机 ${MID360_HOST_CIDR}（${LIVOX_CONFIG}）。"
# Validation does not import rclpy/serial, open USB, or start a ROS node.
/usr/bin/python3 "$PROJECT_ROOT/src/bringup/vehicle_simulator/launch/wheeled_navigation_profile.py" \
  "$CONFIG" --enable-motion "$ENABLE_MOTION" --bridge-dry-run "$BRIDGE_DRY_RUN"
if [[ "$CHECK_CONFIG" == true ]]; then
  echo "轮式配置检查通过；未检查网口、地图或 USB。"
  exit 0
fi
[[ "$BRIDGE" == /* && -f "$BRIDGE" && -r "$BRIDGE" ]] || {
  echo "轮式控制桥不是可读的绝对路径：$BRIDGE" >&2; exit 2;
}
if [[ "$CHECK_ONLY" == true ]]; then
  echo "轮式配置检查通过；未启动导航或 USB 控制桥。"
  exit 0
fi
[[ -f "$PCD_PATH" && -r "$PCD_PATH" ]] || { echo "地图不存在或不可读：$PCD_PATH" >&2; exit 1; }
if pgrep -f '(^|/)(wheeled_command_gate|rostoc\.py)( |$)' >/dev/null 2>&1; then
  echo "已有轮式控制进程，请先停止原控制终端。" >&2
  exit 1
fi
set +u
export GO2_INSTALL_BASE="${WHEELED_NAV_INSTALL_BASE:-$PROJECT_ROOT/install_wheeled}"
source "$PROJECT_ROOT/scripts/setup_environment.sh"
set +u
if [[ -n "${WHEELED_NAV_OVERLAY:-}" ]]; then
  # Include the recorded parent overlays used to build this installation.
  source "$WHEELED_NAV_OVERLAY/setup.bash"
fi
set +u
# Keep the operator-selected domain; Fast DDS needs no Go2 network adapter.
export ROS_DOMAIN_ID="${WHEELED_ROS_DOMAIN_ID:-${ROS_DOMAIN_ID:-0}}"
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
unset CYCLONEDDS_URI
# Large point clouds exceed the default 512 KB Fast DDS shared-memory segment.
export FASTRTPS_DEFAULT_PROFILES_FILE="${WHEELED_FASTRTPS_PROFILES_FILE:-$PROJECT_ROOT/scripts/fastdds_large_data.xml}"
# The wheel device JSON owns the host address. A desktop terminal may retain
# MID360_INTERFACE from the old Go2/USB adapter even after that adapter is gone.
# Resolve after setup.bash so underlay environment hooks cannot restore it.
read -r MID360_LIDAR_IP MID360_HOST_CIDR <<< "$LIDAR_ADDRESSES"
export MID360_LIDAR_IP MID360_HOST_CIDR
WHEELED_MID360_INTERFACE="$(
  ip -o -4 address show 2>/dev/null |
    awk -v cidr="$MID360_HOST_CIDR" '$4 == cidr {
      sub(/@.*/, "", $2); if (!seen[$2]++) print $2
    }'
)"
if [[ "$WHEELED_MID360_INTERFACE" == *$'\n'* ]]; then
  echo "错误：多个网口持有雷达主机地址 ${MID360_HOST_CIDR}，请先消除重复地址。" >&2
  exit 1
elif [[ -n "$WHEELED_MID360_INTERFACE" ]]; then
  if [[ -n "${MID360_INTERFACE:-}" && "$MID360_INTERFACE" != "$WHEELED_MID360_INTERFACE" ]]; then
    echo "轮式雷达网口更新：${MID360_INTERFACE} -> ${WHEELED_MID360_INTERFACE}（按 ${MID360_HOST_CIDR} 识别）。"
  fi
  export MID360_INTERFACE="$WHEELED_MID360_INTERFACE"
  export NX_MID360_INTERFACE="$WHEELED_MID360_INTERFACE"
elif [[ "${MID360_SKIP_NETWORK_CHECK:-false}" != true ]]; then
  echo "错误：没有网口持有轮式雷达主机地址 ${MID360_HOST_CIDR}。" >&2
  ip -br -4 address show >&2 || true
  exit 1
fi
echo "轮式雷达当前网口：${MID360_INTERFACE:-未识别}。"
source "$PROJECT_ROOT/scripts/check_mid360.sh"
set -u
if [[ "$CHECK_NETWORK" == true ]]; then
  echo "轮式雷达网口与连通检查通过；未启动导航或打开 USB。"
  exit 0
fi
echo "轮式导航：enable_motion=${ENABLE_MOTION}，bridge_dry_run=${BRIDGE_DRY_RUN}，ROS_DOMAIN_ID=${ROS_DOMAIN_ID}。"
exec ros2 launch vehicle_simulator system_real_robot_pcd_far_navigation_wheeled.launch.py \
  "wheeled_config:=$CONFIG" "bridge_path:=$BRIDGE" "enable_motion:=$ENABLE_MOTION" \
  "wheeled_livox_config:=$LIVOX_CONFIG" \
  "bridge_dry_run:=$BRIDGE_DRY_RUN" "pcd_path:=$PCD_PATH" \
  ${NAV_ARGUMENTS[@]+"${NAV_ARGUMENTS[@]}"}

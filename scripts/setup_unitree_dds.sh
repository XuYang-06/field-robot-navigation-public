#!/usr/bin/env bash

# 仅完整真机导航和 Go2 摄像头入口需要本环境。
if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
  echo "请从真机启动脚本 source 本文件。" >&2
  exit 1
fi

set +u
source /opt/ros/foxy/setup.bash

# unitree_ros2 is installed next to the user's workspaces, not three levels
# above this script (which resolves to /home for /home/<user>/<project>).
# Resolve the current account's home directory explicitly so both the NX
# deployment path and migrated local copies find the same overlay.
CURRENT_USER_HOME="$(getent passwd "$(id -un)" | cut -d: -f6)"
UNITREE_CYCLONEDDS_PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
if [[ -z "${UNITREE_CYCLONEDDS_SETUP:-}" ]]; then
  if [[ -f "$CURRENT_USER_HOME/unitree_ros2/cyclonedds_ws/install/setup.bash" ]]; then
    UNITREE_CYCLONEDDS_SETUP="$CURRENT_USER_HOME/unitree_ros2/cyclonedds_ws/install/setup.bash"
  else
    UNITREE_CYCLONEDDS_SETUP="$UNITREE_CYCLONEDDS_PROJECT_ROOT/.deps/unitree_cyclonedds_ws/install/setup.bash"
  fi
fi
if [[ -f "$UNITREE_CYCLONEDDS_SETUP" ]]; then
  source "$UNITREE_CYCLONEDDS_SETUP"
else
  echo "错误：未找到兼容的 Unitree CycloneDDS 覆盖层：$UNITREE_CYCLONEDDS_SETUP" >&2
  return 1
fi

export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_DOMAIN_ID="${GO2_ROS_DOMAIN_ID:-0}"
export ROS_LOCALHOST_ONLY="${GO2_ROS_LOCALHOST_ONLY:-0}"
GO2_INTERFACE="${GO2_INTERFACE:-enp42s0}"
if [[ "${GO2_SKIP_INTERFACE_CHECK:-false}" != "true" ]] \
    && ! ip link show dev "$GO2_INTERFACE" >/dev/null 2>&1; then
  echo "错误：Go2 DDS 网口不存在：$GO2_INTERFACE" >&2
  echo "请连接机器狗网线，或用 GO2_INTERFACE 指定正确网口。" >&2
  return 1
fi
if [[ "${GO2_SKIP_INTERFACE_CHECK:-false}" != "true" ]] \
    && ! ip -o link show dev "$GO2_INTERFACE" 2>/dev/null | grep -q 'LOWER_UP'; then
  echo "错误：Go2 DDS 网口没有物理链路：$GO2_INTERFACE" >&2
  echo "请检查机器狗网线和狗端电源。" >&2
  return 1
fi
if [[ "${GO2_SKIP_INTERFACE_CHECK:-false}" != "true" ]] \
    && ! ip -o -4 address show dev "$GO2_INTERFACE" 2>/dev/null \
      | awk '{print $4}' | grep -Eq '^192\.168\.123\.'; then
  echo "错误：Go2 DDS 网口 $GO2_INTERFACE 没有 192.168.123.x 地址。" >&2
  echo "请在该接口配置狗端同网段静态地址后再启动。" >&2
  return 1
fi
export CYCLONEDDS_URI="<CycloneDDS><Domain><General><Interfaces><NetworkInterface name=\"${GO2_INTERFACE}\" priority=\"default\" multicast=\"default\" /></Interfaces></General></Domain></CycloneDDS>"

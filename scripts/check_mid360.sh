#!/usr/bin/env bash

# 真机入口共用的 MID-360 网口检查。本文件必须被 source。
if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
  echo "请从真机启动脚本 source 本文件。" >&2
  exit 1
fi

# Jetson may name the same radar adapter eth1 while desktop Linux may name it
# enx<mac>.  Detect the interface which already owns the configured host CIDR
# first, then retain the historical enx fallbacks.  An operator may always
# override this with MID360_INTERFACE=....
MID360_HOST_CIDR="${MID360_HOST_CIDR:-192.168.1.2/24}"
MID360_LIDAR_IP="${MID360_LIDAR_IP:-192.168.1.3}"

if [[ -n "${MID360_INTERFACE:-}" ]]; then
  : # explicit override
elif MID360_INTERFACE="$(
    ip -o -4 address show 2>/dev/null |
      awk -v cidr="$MID360_HOST_CIDR" '$4 == cidr {print $2; exit}'
  )" && [[ -n "$MID360_INTERFACE" ]]; then
  : # interface already configured with the required lidar host address
elif ip link show dev enx000ec67f1418 >/dev/null 2>&1; then
  MID360_INTERFACE="enx000ec67f1418"
else
  MID360_INTERFACE="$(ip -o link show 2>/dev/null | awk -F': ' '$2 ~ /^enx/ {print $2; exit}')"
fi

if [[ "${MID360_SKIP_NETWORK_CHECK:-false}" != "true" ]]; then
  if [[ -z "$MID360_INTERFACE" ]]; then
    echo "错误：未找到 MID-360 网口（没有接口持有 $MID360_HOST_CIDR，也没有 enx* 接口）。" >&2
    echo "请插入 MID-360 网线，或显式设置 MID360_INTERFACE=<接口名>。" >&2
    return 1
  fi
  if ! ip -o -4 address show dev "$MID360_INTERFACE" 2>/dev/null \
      | awk '{print $4}' | grep -Fxq "$MID360_HOST_CIDR"; then
    echo "错误：MID-360 网口 $MID360_INTERFACE 未配置 $MID360_HOST_CIDR" >&2
    echo "当前链路状态：$(ip -br link show dev "$MID360_INTERFACE" 2>/dev/null || echo unknown)" >&2
    echo "可先执行：sudo ip addr add $MID360_HOST_CIDR dev $MID360_INTERFACE && sudo ip link set $MID360_INTERFACE up" >&2
    return 1
  fi

  if ! ping -c 1 -W 1 "$MID360_LIDAR_IP" >/dev/null 2>&1; then
    echo "错误：无法连通 MID-360 $MID360_LIDAR_IP" >&2
    echo "只有明确禁用 ICMP 时才设 MID360_SKIP_NETWORK_CHECK=true。" >&2
    return 1
  fi
fi

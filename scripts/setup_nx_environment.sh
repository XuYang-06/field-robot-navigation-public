#!/usr/bin/env bash

# Project-local Jetson NX network defaults.  Keep all deployment-specific
# overrides inside this workspace instead of changing ~/.bashrc, NetworkManager,
# or an older autonomy_stack_go2 installation.
if [[ "$(uname -m)" != "aarch64" ]]; then
  return 0 2>/dev/null || exit 0
fi

# setup_unitree_dds.sh resolves the current account's existing Unitree install
# or this project's .deps build. Do not impose another machine's username/path.

# Interface numbering can change when the MID-360 USB adapter is unplugged.
# Prefer the interface that already owns a 192.168.123.x address, then a live
# wired interface.  During an explicitly requested no-hardware dry run, bind
# CycloneDDS to the default live interface so ROS nodes can still be tested.
if [[ -n "${NX_GO2_INTERFACE:-}" ]]; then
  export GO2_INTERFACE="$NX_GO2_INTERFACE"
elif [[ -n "${GO2_INTERFACE:-}" ]]; then
  export GO2_INTERFACE
else
  NX_GO2_CANDIDATE="$(
    ip -o -4 address show 2>/dev/null |
      awk '$4 ~ /^192\.168\.123\./ {print $2; exit}'
  )"
  if [[ -z "$NX_GO2_CANDIDATE" ]]; then
    for candidate in eth1 eth0; do
      if ip -o link show dev "$candidate" 2>/dev/null | grep -q 'LOWER_UP'; then
        NX_GO2_CANDIDATE="$candidate"
        break
      fi
    done
  fi
  if [[ -z "$NX_GO2_CANDIDATE" && "${GO2_SKIP_INTERFACE_CHECK:-false}" == "true" ]]; then
    NX_GO2_CANDIDATE="$(ip route show default 2>/dev/null | awk '{print $5; exit}')"
  fi
  if [[ -z "$NX_GO2_CANDIDATE" ]]; then
    for candidate in eth1 eth0; do
      if ip link show dev "$candidate" >/dev/null 2>&1; then
        NX_GO2_CANDIDATE="$candidate"
        break
      fi
    done
  fi
  if [[ -n "$NX_GO2_CANDIDATE" ]]; then
    export GO2_INTERFACE="$NX_GO2_CANDIDATE"
  fi
  unset NX_GO2_CANDIDATE
fi

# If the old environment assigned the same interface to the lidar and Go2,
# discard that value.  check_mid360.sh will discover the attached enx* adapter,
# or the operator can explicitly provide MID360_INTERFACE.
if [[ -n "${NX_MID360_INTERFACE:-}" ]]; then
  export MID360_INTERFACE="$NX_MID360_INTERFACE"
elif [[ -n "$(ip -o link show 2>/dev/null | awk -F': ' '$2 ~ /^enx/ {print $2; exit}')" ]]; then
  MID360_INTERFACE="$(ip -o link show 2>/dev/null | awk -F': ' '$2 ~ /^enx/ {print $2; exit}')"
  export MID360_INTERFACE
elif [[ "${MID360_INTERFACE:-}" == "${GO2_INTERFACE:-}" ]]; then
  unset MID360_INTERFACE
fi

export MID360_HOST_CIDR="${MID360_HOST_CIDR:-192.168.1.2/24}"
export MID360_LIDAR_IP="${MID360_LIDAR_IP:-192.168.1.3}"
export ROS_DOMAIN_ID="${GO2_ROS_DOMAIN_ID:-${ROS_DOMAIN_ID:-0}}"
export ROS_LOCALHOST_ONLY="${GO2_ROS_LOCALHOST_ONLY:-0}"

#!/usr/bin/env bash

set -euo pipefail
if [[ $# -ne 1 || ! "$1" =~ ^[0-9]+$ ]]; then
  echo "用法：$0 <非负 ArUco ID>" >&2
  exit 2
fi

PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
MARKER_ID="$1"

set +u
source "$PROJECT_ROOT/scripts/setup_unitree_dds.sh"
source "$PROJECT_ROOT/scripts/setup_environment.sh"
set -u

(
  ulimit -v "${ARUCO_CLI_MAX_VMEM_KB:-1572864}"
  ros2 param set --no-daemon --spin-time 5.0 \
    /aruco_initial_pose survey_tag_id "$MARKER_ID"
)
(
  ulimit -v "${ARUCO_CLI_MAX_VMEM_KB:-1572864}"
  ros2 service call /aruco_initial_pose/capture_anchor \
    std_srvs/srv/Trigger "{}"
)

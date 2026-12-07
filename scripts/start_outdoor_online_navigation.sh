#!/usr/bin/env bash

set -euo pipefail
PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

# The NX profile only changes variables in this process.  It does not modify
# the host network or shell configuration, and is a no-op on x86 computers.
source "$PROJECT_ROOT/scripts/setup_nx_environment.sh"

# Go2 DDS is still required for the final velocity command.  The radar check
# is intentionally strict: use MID360_SKIP_NETWORK_CHECK=true only for a
# bench/recorded-data dry run, never for a moving robot.
set +u
source "$PROJECT_ROOT/scripts/setup_unitree_dds.sh"
source "$PROJECT_ROOT/scripts/setup_environment.sh"
source "$PROJECT_ROOT/scripts/check_mid360.sh"
set -u

cd "$PROJECT_ROOT"
echo "启动户外在线导航：Point-LIO -> terrain_analysis -> FAR visibility graph -> local planner"
echo "在线地图保存服务：ros2 service call /online_map/save std_srvs/srv/Trigger '{}'"
echo "健康复位服务（仅排除误报后使用）：ros2 service call /online_mapping/reset_health std_srvs/srv/Trigger '{}'"

exec ros2 launch vehicle_simulator \
  system_real_robot_online_mapping_navigation.launch.py "$@"

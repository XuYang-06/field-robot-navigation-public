#!/usr/bin/env bash
# Pure localhost kinematics. Never source Unitree DDS or start sensor drivers.
set -euo pipefail
PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SIM_OVERLAY="${GO2_NAV_SIM_OVERLAY:-}"
if [[ -z "$SIM_OVERLAY" ]]; then
  if [[ -f "$PROJECT_ROOT/.deploy/pcd_far_v22_install/setup.bash" ]]; then
    SIM_OVERLAY="$PROJECT_ROOT/.deploy/pcd_far_v22_install"
  else
    SIM_OVERLAY="$PROJECT_ROOT/install"
  fi
fi
if [[ ! -f "$SIM_OVERLAY/setup.bash" ]]; then
  echo "缺少导航构建：$SIM_OVERLAY。请先执行 ./scripts/build_workspace.sh。" >&2
  exit 1
fi
set +u
source /opt/ros/foxy/setup.bash
if [[ -f "$PROJECT_ROOT/install/setup.bash" ]]; then
  source "$PROJECT_ROOT/install/setup.bash"
fi
if [[ "$SIM_OVERLAY" != "$PROJECT_ROOT/install" ]]; then
  source "$SIM_OVERLAY/setup.bash"
fi
set -u
export GO2_PROJECT_ROOT="$PROJECT_ROOT"
unset CYCLONEDDS_URI FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_LOCALHOST_ONLY=1
export ROS_DOMAIN_ID=187
SIM_OUTPUT="$PROJECT_ROOT/results/navigation_sim_$(TZ=Asia/Shanghai date +%Y%m%d_%H%M%S)"
SIM_ARGUMENTS=()
while (( $# > 0 )); do
  case "$1" in
    --output)
      if (( $# < 2 )); then echo "--output 缺少目录" >&2; exit 2; fi
      SIM_OUTPUT="$2"; shift 2 ;;
    --output=*) SIM_OUTPUT="${1#--output=}"; shift ;;
    *) SIM_ARGUMENTS+=("$1"); shift ;;
  esac
done
echo "运行二维运动学闭环仿真（非步态/雷达/SLAM 仿真），不会控制实机。"
echo "结果目录：$SIM_OUTPUT"
exec python3 "$PROJECT_ROOT/src/navigation/go2_ground_nav/test/test_navigation_closed_loop.py" \
  --install "$SIM_OVERLAY" --output "$SIM_OUTPUT" "${SIM_ARGUMENTS[@]}"

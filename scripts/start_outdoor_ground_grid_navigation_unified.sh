#!/usr/bin/env bash
set -euo pipefail

PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$PROJECT_ROOT/scripts/setup_nx_environment.sh"
GROUND_NAV_LAUNCH="${GO2_GROUND_NAV_LAUNCH:-system_real_robot_ground_grid_navigation.launch.py}"
case "$GROUND_NAV_LAUNCH" in
  system_real_robot_ground_grid_navigation.launch.py|system_real_robot_pcd_ground_grid_navigation.launch.py|system_real_robot_pcd_competition_navigation.launch.py|system_real_robot_pcd_far_navigation.launch.py|system_real_robot_pcd_far_navigation_optimized.launch.py|system_real_robot_pcd_far_navigation_local_priority.launch.py|system_real_robot_pcd_far_navigation_unified.launch.py) ;;
  *) echo "错误：不支持的地面导航入口：$GROUND_NAV_LAUNCH" >&2; exit 1 ;;
esac

# This launcher must never share the robot's command topic with the legacy
# pathFollower or joystick-to-Sport publisher, even during shadow tests.
if pgrep -x pathFollower >/dev/null 2>&1 || pgrep -x vel_ctrl >/dev/null 2>&1; then
  echo "错误：已有旧版 Go2 Sport 发布者运行，请先停止旧导航/vel_ctrl。" >&2
  exit 1
fi
if pgrep -f '/go2_ground_nav/lib/go2_ground_nav/go2_sport_command_gate' >/dev/null 2>&1; then
  echo "错误：另一条 Go2 地面导航运动门控仍在运行，禁止同时启动两套导航。" >&2
  exit 1
fi

MOTION_REQUESTED=false
EXPECTED_SPORT_PUBLISHERS=""
for launch_arg in "$@"; do
  case "$launch_arg" in
    enable_motion:=false|enable_motion:=0) ;;
    enable_motion:=*) MOTION_REQUESTED=true ;;
    expectedSportPublishers:=*)
      EXPECTED_SPORT_PUBLISHERS="${launch_arg#expectedSportPublishers:=}" ;;
  esac
done
if [[ "$MOTION_REQUESTED" == true ]]; then
  if [[ ( "$GROUND_NAV_LAUNCH" == system_real_robot_pcd_competition_navigation.launch.py ||
          "$GROUND_NAV_LAUNCH" == system_real_robot_pcd_far_navigation.launch.py ||
          "$GROUND_NAV_LAUNCH" == system_real_robot_pcd_far_navigation_optimized.launch.py ||
          "$GROUND_NAV_LAUNCH" == system_real_robot_pcd_far_navigation_local_priority.launch.py ||
          "$GROUND_NAV_LAUNCH" == system_real_robot_pcd_far_navigation_unified.launch.py ) &&
        "${GO2_COMPETITION_CONTACT_ACK:-}" != "YES" ]]; then
    echo "错误：比赛模式必须设置 GO2_COMPETITION_CONTACT_ACK=YES；25 cm 圆形保护可能允许机身/腿部碰撞。" >&2
    exit 1
  fi
  if [[ ! "$EXPECTED_SPORT_PUBLISHERS" =~ ^[0-9]+$ ]]; then
    echo "错误：运动模式必须显式提供 expectedSportPublishers:=<现场已确认数量>。" >&2
    exit 1
  fi
  if [[ "${GO2_MOTION_ARMED:-}" != "YES" ]]; then
    echo "错误：确认现场有急停、牵引/看护及安全空地后，才可设置 GO2_MOTION_ARMED=YES。" >&2
    exit 1
  fi
fi

set +u
if [[ "${GO2_SHADOW_RMW:-}" == "fastdds" ]]; then
  if [[ "$MOTION_REQUESTED" == true ]]; then
    echo "错误：GO2_SHADOW_RMW=fastdds 只允许影子模式，不能发送 Go2 运动请求。" >&2
    exit 1
  fi
  source "$PROJECT_ROOT/scripts/setup_environment.sh"
  unset CYCLONEDDS_URI
  export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
  echo "影子模式使用 Fast DDS，不依赖狗端网口；此模式不能控制 Go2。" >&2
else
if [[ -z "${UNITREE_CYCLONEDDS_SETUP:-}" ]]; then
  CURRENT_USER_HOME="$(getent passwd "$(id -un)" | cut -d: -f6)"
  if [[ -f "$CURRENT_USER_HOME/unitree_ros2/cyclonedds_ws/install/setup.bash" ]]; then
    UNITREE_CYCLONEDDS_SETUP="$CURRENT_USER_HOME/unitree_ros2/cyclonedds_ws/install/setup.bash"
  else
    UNITREE_CYCLONEDDS_SETUP="$PROJECT_ROOT/.deps/unitree_cyclonedds_ws/install/setup.bash"
  fi
fi
if [[ -f "$UNITREE_CYCLONEDDS_SETUP" ]]; then
  source "$PROJECT_ROOT/scripts/setup_unitree_dds.sh"
  source "$PROJECT_ROOT/scripts/setup_environment.sh"
else
  # The system Foxy CycloneDDS on some desktop hosts is too old for Unitree's
  # discovery data and may crash.  Fast DDS is only a sensor/shadow fallback.
  for launch_arg in "$@"; do
    if [[ "$launch_arg" == enable_motion:=* && "$launch_arg" != enable_motion:=false &&
          "$launch_arg" != enable_motion:=0 ]]; then
      echo "错误：缺少 Unitree CycloneDDS 覆盖层，禁止启用实机运动。" >&2
      exit 1
    fi
  done
  source "$PROJECT_ROOT/scripts/setup_environment.sh"
  unset CYCLONEDDS_URI
  export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
  echo "未找到 Unitree CycloneDDS 覆盖层；仅运行 Fast DDS 影子模式。" >&2
fi
fi
# setup_environment.sh restores nounset; colcon's generated setup.bash reads
# optional variables such as COLCON_TRACE without a default. Keep nounset off
# while sourcing the extra overlay, then restore it after sensor setup.
set +u
if [[ -n "${GO2_GROUND_NAV_OVERLAY:-}" ]]; then
  if [[ ! -f "$GO2_GROUND_NAV_OVERLAY/setup.bash" ]]; then
    echo "错误：地面导航隔离构建尚未完成：$GO2_GROUND_NAV_OVERLAY" >&2
    exit 1
  fi
  source "$GO2_GROUND_NAV_OVERLAY/setup.bash"
fi
source "$PROJECT_ROOT/scripts/check_mid360.sh"
set -u

if [[ "$MOTION_REQUESTED" == true ]]; then
  SPORT_TOPIC_INFO="$(ros2 topic info /api/sport/request -v)"
  LIVE_SPORT_PUBLISHERS="$(awk '/^Publisher count:/ {print $3}' <<< "$SPORT_TOPIC_INFO")"
  LIVE_SPORT_SUBSCRIBERS="$(awk '/^Subscription count:/ {print $3}' <<< "$SPORT_TOPIC_INFO")"
  if [[ "$LIVE_SPORT_PUBLISHERS" != "$EXPECTED_SPORT_PUBLISHERS" ||
        ! "$LIVE_SPORT_SUBSCRIBERS" =~ ^[1-9][0-9]*$ ]]; then
    echo "错误：Go2 Sport DDS 图与已确认基线不符：发布者 $LIVE_SPORT_PUBLISHERS，订阅者 $LIVE_SPORT_SUBSCRIBERS。" >&2
    exit 1
  fi
  echo "运动模式预检通过：$LIVE_SPORT_PUBLISHERS 个现有发布者、$LIVE_SPORT_SUBSCRIBERS 个订阅者。" >&2
fi

cd "$PROJECT_ROOT"
if [[ "$MOTION_REQUESTED" == true ]]; then
  echo "警告：正在启动实机运动模式；保持急停和牵引人员就位。" >&2
else
  echo "启动 $GROUND_NAV_LAUNCH 影子模式；不向 Go2 发送运动请求。"
fi
exec ros2 launch vehicle_simulator "$GROUND_NAV_LAUNCH" "$@"

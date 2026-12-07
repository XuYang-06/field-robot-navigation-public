#!/usr/bin/env bash
# Complete wheel navigation trial, including the final command gate and USB bridge.
set -euo pipefail
PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
CONFIG="$PROJECT_ROOT/src/navigation/wheeled_nav/config/wheeled_motion_test.yaml"
PCD_PATH="${WHEELED_MAP_PATH:-$PROJECT_ROOT/maps/clean_with_route.pcd}"
START_RVIZ=true
DRY_RUN=false
CHECK_ONLY=false
REQUESTED_DRY_RUN=""
NAV_ARGUMENTS=()
for argument in "$@"; do
  case "$argument" in
    -h|--help)
      cat <<'HELP'
完整轮式实车试运行：默认打开 USB 底盘输出，收到有效目标后车辆可能移动。
用法：./scripts/start_wheeled_navigation.sh [--enhanced] [--dry-run] [--check-config|--check-only|--check-network]
      [pcd_path:=/绝对路径/地图.pcd] [wheeled_config:=/绝对路径/配置.yaml]
      [start_rviz:=true|false]
默认配置 wheeled_motion_test.yaml 的 ROS 指令上限为 0.10 m/s、0.10 rad/s，
raw 输出上限为 0.40/0.12；使用原桥临时映射，实际物理速度尚未完成标定。
--enhanced 选择增强联调档：名义 ROS 上限 0.20/0.30，raw 上限 0.80/0.36；
该档仍未标定，不代表实测物理速度。其他几何与避障保护沿用原联调档。
当前底盘遥控器上档为上位机控制模式（2026-10-20 现场确认）。
--dry-run 保留完整最终门控及桥接链路，但不打开 USB、不发送串口帧。
--check-config/--check-only 仅检查，不启动导航或 USB。
--check-network 检查网口与雷达连通性，不启动导航或 USB。
运动开关固定 enable_motion=true；请用 --dry-run 选择无串口输出模式。
HELP
      exit 0 ;;
    --dry-run) DRY_RUN=true ;;
    --enhanced) CONFIG="$PROJECT_ROOT/src/navigation/wheeled_nav/config/wheeled_motion_test_enhanced.yaml" ;;
    --check-config|--check-only|--check-network) CHECK_ONLY=true; NAV_ARGUMENTS+=("$argument") ;;
    wheeled_config:=*) CONFIG="${argument#wheeled_config:=}" ;;
    config:=*) CONFIG="${argument#config:=}" ;;
    pcd_path:=*) PCD_PATH="${argument#pcd_path:=}" ;;
    start_rviz:=*) START_RVIZ="${argument#start_rviz:=}" ;;
    enable_motion:=true|enable_motion:=True|enable_motion:=TRUE|enable_motion:=1) ;;
    enable_motion:=*)
      echo "完整试运行入口固定 enable_motion=true；无运动预览请使用 start_wheeled_preview.sh。" >&2
      exit 2 ;;
    bridge_dry_run:=true|bridge_dry_run:=True|bridge_dry_run:=TRUE|bridge_dry_run:=1)
      if [[ "$REQUESTED_DRY_RUN" == false ]]; then
        echo "拒绝重复且相反的 bridge_dry_run 参数。" >&2; exit 2
      fi
      REQUESTED_DRY_RUN=true ;;
    bridge_dry_run:=false|bridge_dry_run:=False|bridge_dry_run:=FALSE|bridge_dry_run:=0)
      if [[ "$REQUESTED_DRY_RUN" == true ]]; then
        echo "拒绝重复且相反的 bridge_dry_run 参数。" >&2; exit 2
      fi
      REQUESTED_DRY_RUN=false ;;
    bridge_dry_run:=*) echo "bridge_dry_run 需要 true 或 false。" >&2; exit 2 ;;
    *) NAV_ARGUMENTS+=("$argument") ;;
  esac
done
case "$START_RVIZ" in true|false|0|1) ;; *) echo "start_rviz 需要 true 或 false。" >&2; exit 2 ;; esac
if [[ -n "$REQUESTED_DRY_RUN" && "$REQUESTED_DRY_RUN" != "$DRY_RUN" ]]; then
  echo "bridge_dry_run 与所选模式冲突；请用 --dry-run 选择无串口输出，移除相反的参数覆盖。" >&2
  exit 2
fi
echo "完整轮式试运行：配置 ${CONFIG}，地图 ${PCD_PATH}。"
echo "速度与 raw 限幅按所选配置校验并显示；实际物理速度尚未完成标定。"
if [[ "$CHECK_ONLY" == true ]]; then
  echo "本次只执行启动检查，不启动导航或打开 USB。"
elif [[ "$DRY_RUN" == true ]]; then
  echo "完整门控 dry-run：不打开 USB，不发送串口帧。"
else
  echo "底盘控制模式：请将当前底盘遥控器置于上档（上位机控制）。"
  echo "真实 USB 输出已选择：桥接启动后收到有效目标，车辆可能移动；Ctrl+C 停止。"
fi
exec "$PROJECT_ROOT/scripts/start_pcd_far_navigation_wheeled.sh" \
  "wheeled_config:=$CONFIG" "pcd_path:=$PCD_PATH" "start_rviz:=$START_RVIZ" \
  "enable_motion:=true" "bridge_dry_run:=$DRY_RUN" \
  ${NAV_ARGUMENTS[@]+"${NAV_ARGUMENTS[@]}"}

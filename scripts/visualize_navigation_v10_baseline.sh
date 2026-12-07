#!/usr/bin/env bash
# Frozen v10 binaries + recorded 2026-10-10 parameters, using the current test harness.
set -euo pipefail
V10_PROJECT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
V10_ORIGINAL="$V10_PROJECT/.deploy/pcd_ground_grid_v10_install"
V10_FROZEN="$V10_PROJECT/.deploy/pcd_ground_grid_v10_reference_install"
V10_TEMPLATE="$V10_PROJECT/src/navigation/go2_ground_nav/config/v10_reference_parameters.yaml"
V10_OUTPUT="$V10_PROJECT/results/navigation_v10_reference_$(TZ=Asia/Shanghai date +%Y%m%d_%H%M%S_%N)"
V10_VIDEO=true
V10_OUTPUT_SET=false
V10_PREPARE_ONLY=false
if [[ "${1:-}" == --help || "${1:-}" == -h ]]; then
  echo "用法：$0 [不存在的输出目录] [--no-video]"
  echo "重跑 2026-10-10 的 v10 标准算法六场景，固定四个二进制及原参数。"
  echo "localhost / 私有 DDS domain 198 / 虚拟 Sport，当前版本保持不变。"
  echo "默认生成 HTML、PNG、MP4；--no-video 只生成 HTML 和 PNG。"
  echo "--prepare-only 仅准备并核验历史二进制副本，不启动仿真。"
  exit 0
fi
for V10_ARGUMENT in "$@"; do
  if [[ "$V10_ARGUMENT" == --prepare-only ]]; then
    V10_PREPARE_ONLY=true
  elif [[ "$V10_ARGUMENT" == --no-video ]]; then
    V10_VIDEO=false
  elif [[ "$V10_ARGUMENT" == -* ]]; then
    echo "未知参数：$V10_ARGUMENT" >&2; exit 2
  elif [[ "$V10_OUTPUT_SET" == false ]]; then
    V10_OUTPUT="$V10_ARGUMENT"
    V10_OUTPUT_SET=true
  else
    echo "仅接受一个输出目录。" >&2; exit 2
  fi
done
if [[ -e "$V10_OUTPUT" ]]; then
  echo "结果目录已存在，拒绝覆盖：$V10_OUTPUT" >&2; exit 2
fi
declare -A V10_HASHES=(
  [far_pcd_terrain_adapter/lib/far_pcd_terrain_adapter/far_pcd_terrain_adapter_node]=858cc8c950f788b5ba68a35c832f70baaaa4fb39ed67a07e70c905175aa7bdc3
  [go2_ground_nav/lib/go2_ground_nav/go2_grid_planner]=9ca7922826b5c8f623c941f53ae5a2f7da29e10644183c89cc325773d77c65a6
  [go2_ground_nav/lib/go2_ground_nav/go2_map_goal_bridge]=46fb1fcb47ac4aaeccdb7e21caad31299e58f3564936fa0d73d633912a4190f0
  [go2_ground_nav/lib/go2_ground_nav/go2_sport_command_gate]=2f0a7693ada636464d67e2c389514d85b65bda1deabdcda2168d2162f8bfbbe8
)
v10_verify_binaries() {
  local v10_prefix="$1" v10_relative v10_digest
  for v10_relative in "${!V10_HASHES[@]}"; do
    if [[ ! -x "$v10_prefix/$v10_relative" ]]; then
      echo "缺少 v10 可执行文件：$v10_prefix/$v10_relative" >&2; return 1
    fi
    v10_digest="$(sha256sum "$v10_prefix/$v10_relative")"
    if [[ "${v10_digest%% *}" != "${V10_HASHES[$v10_relative]}" ]]; then
      echo "v10 二进制与历史记录不一致：$v10_relative；停止对照。" >&2; return 1
    fi
  done
}
if [[ ! -e "$V10_FROZEN" ]]; then
  v10_verify_binaries "$V10_ORIGINAL"
  # Copy through symlinks so later rebuilding the original overlay cannot change this baseline.
  cp -aL -- "$V10_ORIGINAL" "$V10_FROZEN"
fi
v10_verify_binaries "$V10_FROZEN"
V10_TEMPLATE_DIGEST="$(sha256sum "$V10_TEMPLATE")"
if [[ "${V10_TEMPLATE_DIGEST%% *}" != 3fa3507e5364248e422c0c5aa512345d94d986010d35a2ccecc4e7faec70ea12 ]]; then
  echo "v10 参数模板与原始记录不一致，停止对照。" >&2; exit 1
fi
if [[ "$V10_PREPARE_ONLY" == true ]]; then
  echo "v10 二进制及参数已核验：$V10_FROZEN"
  exit 0
fi
set +u
source /opt/ros/foxy/setup.bash
source "$V10_PROJECT/install/setup.bash"
source "$V10_FROZEN/setup.bash"
set -u
unset CYCLONEDDS_URI FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_LOCALHOST_ONLY=1
export ROS_DOMAIN_ID=198
echo "v10 标准算法对照：固定旧二进制、35cm圆形规划半径、六个原场景。"
echo "使用当前测试框架和原参数；时序可能与历史录制不同。结果：$V10_OUTPUT"
python3 "$V10_PROJECT/src/navigation/go2_ground_nav/test/test_navigation_closed_loop.py" \
  --install "$V10_FROZEN" --parameter-template "$V10_TEMPLATE" \
  --output "$V10_OUTPUT" --profile standard --domain 198 --speedup 4 \
  --cases open,detour,near_front_detour,corridor_100cm,corridor_60cm,rear_start
V10_RENDER_ARGUMENTS=()
if [[ "$V10_VIDEO" == true ]]; then V10_RENDER_ARGUMENTS+=(--video); fi
python3 "$V10_PROJECT/scripts/render_navigation_sim.py" "$V10_OUTPUT" "${V10_RENDER_ARGUMENTS[@]}"
if [[ -n "${DISPLAY:-}${WAYLAND_DISPLAY:-}" ]] && command -v xdg-open >/dev/null; then
  xdg-open "$V10_OUTPUT/index.html" || true
fi

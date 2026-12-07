#!/usr/bin/env bash
# Explicit competition-policy simulation. Never sources the Unitree DDS setup.
set -euo pipefail
COMP_SIM_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
COMP_SIM_OUTPUT="${1:-$COMP_SIM_ROOT/results/competition_visual_$(TZ=Asia/Shanghai date +%Y%m%d_%H%M%S)}"
if [[ -e "$COMP_SIM_OUTPUT" ]]; then
  echo "结果目录已存在，拒绝覆盖：$COMP_SIM_OUTPUT" >&2
  exit 2
fi
echo "仅仿真：比赛策略优先推进、允许机身接触风险；不连接真实机器狗。"
# The shared headless entry chooses the current release install/ and honors an
# explicit GO2_NAV_SIM_OVERLAY instead of silently pinning historical v15.
"$COMP_SIM_ROOT/scripts/test_pcd_navigation_sim.sh" --output "$COMP_SIM_OUTPUT" \
  --profile competition --domain 187 --speedup 4 \
  --cases open,detour,near_front_detour,corridor_100cm,corridor_60cm,rear_start,close_front_recovery
python3 "$COMP_SIM_ROOT/scripts/render_navigation_sim.py" "$COMP_SIM_OUTPUT" --video
if [[ -n "${DISPLAY:-}${WAYLAND_DISPLAY:-}" ]] && command -v xdg-open >/dev/null; then
  xdg-open "$COMP_SIM_OUTPUT/index.html" || true
fi

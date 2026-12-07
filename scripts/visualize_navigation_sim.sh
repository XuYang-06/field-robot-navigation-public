#!/usr/bin/env bash
# Isolated navigation tests followed by offline, self-contained visualization.
set -euo pipefail
VIS_PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
VIS_OUTPUT="${1:-$VIS_PROJECT_ROOT/results/navigation_visual_$(TZ=Asia/Shanghai date +%Y%m%d_%H%M%S)}"
if [[ -e "$VIS_OUTPUT" ]]; then
  echo "结果目录已存在，拒绝覆盖：$VIS_OUTPUT" >&2
  exit 2
fi
"$VIS_PROJECT_ROOT/scripts/test_pcd_navigation_sim.sh" --output "$VIS_OUTPUT" \
  --cases open,detour,near_front_detour,corridor_100cm,corridor_60cm,rear_start --speedup 4
python3 "$VIS_PROJECT_ROOT/scripts/render_navigation_sim.py" "$VIS_OUTPUT" --video
if [[ -n "${DISPLAY:-}${WAYLAND_DISPLAY:-}" ]] && command -v xdg-open >/dev/null; then
  xdg-open "$VIS_OUTPUT/index.html" || true
fi

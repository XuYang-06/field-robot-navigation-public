#!/usr/bin/env bash
# Cost-aware 2D A*, fixed map and the existing differential-drive follower.
set -euo pipefail
PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export WHEELED_NAV_OVERLAY="$PROJECT_ROOT/install_astar2d"
for arg in "$@"; do
  case "$arg" in
    planning_algorithm:=*) echo "此入口固定使用 2D A*。" >&2; exit 2 ;;
  esac
done
echo "2D A* 静态地图导航：按离墙代价选路，必要拐角原地转向。"
exec "$PROJECT_ROOT/scripts/start_wheeled_hybrid_static_navigation.sh" planning_algorithm:=astar2d "$@"

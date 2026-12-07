#!/usr/bin/env bash
# Explicit Hybrid experiment; the A entry and its default remain unchanged.
set -euo pipefail
PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export WHEELED_CONFIG="${WHEELED_CONFIG:-$PROJECT_ROOT/src/navigation/wheeled_nav/config/wheeled_hybrid_competition.yaml}"
export WHEELED_NAV_OVERLAY="${WHEELED_NAV_OVERLAY:-$PROJECT_ROOT/install_hybrid}"
ARGS=()
for arg in "$@"; do
  case "$arg" in
    --motion) ARGS+=(enable_motion:=true bridge_dry_run:=false) ;;
    --dry-run) ARGS+=(enable_motion:=false bridge_dry_run:=true) ;;
    local_planner:=*) echo "此入口固定使用 Smac Hybrid A*。" >&2; exit 2 ;;
    *) ARGS+=("$arg") ;;
  esac
done
exec "$PROJECT_ROOT/scripts/start_pcd_far_navigation_wheeled.sh" local_planner:=hybrid "${ARGS[@]}"

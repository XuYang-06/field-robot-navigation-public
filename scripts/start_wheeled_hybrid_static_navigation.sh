#!/usr/bin/env bash
# Fixed-map competition entry; localization still uses the live lidar.
set -euo pipefail
PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
for arg in "$@"; do
  case "$arg" in
    static_map_only:=*) echo "此入口固定使用静态地图；动态版请使用 start_wheeled_hybrid_navigation.sh。" >&2; exit 2 ;;
  esac
done
echo "静态地图导航：实时雷达用于定位，不会添加或清除地图障碍。"
exec "$PROJECT_ROOT/scripts/start_wheeled_hybrid_navigation.sh" static_map_only:=true "$@"

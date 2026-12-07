#!/usr/bin/env bash
set -euo pipefail
PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# Build just the new package, in its own prefix; no legacy binaries overwritten.
set +u
source /opt/ros/foxy/setup.bash
set -u
cd "$PROJECT_ROOT"
colcon --log-base "$PROJECT_ROOT/.deploy/mid360_si_log" build \
  --base-paths "$PROJECT_ROOT/src/drivers/mid360_native_adapter" \
  --packages-select mid360_native_adapter \
  --build-base "$PROJECT_ROOT/.deploy/mid360_si_build" \
  --install-base "$PROJECT_ROOT/.deploy/mid360_si_install" \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
echo "独立 SI 适配器构建完成，旧启动入口和配置未改动。"

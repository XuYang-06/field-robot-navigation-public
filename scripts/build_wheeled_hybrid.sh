#!/usr/bin/env bash
# Build the experiment, shared obstacle producer and launch resources over A.
set -euo pipefail
PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$PROJECT_ROOT"
export GO2_INSTALL_BASE="${WHEELED_NAV_INSTALL_BASE:-$PROJECT_ROOT/install_wheeled}"
source "$PROJECT_ROOT/scripts/setup_environment.sh"
set +u
export CMAKE_BUILD_PARALLEL_LEVEL="${CMAKE_BUILD_PARALLEL_LEVEL:-2}"
colcon --log-base log_hybrid build --build-base build_hybrid --install-base install_hybrid \
  --executor sequential --packages-select wheeled_nav go2_ground_nav far_pcd_terrain_adapter wheeled_hybrid_nav vehicle_simulator \
  --allow-overriding wheeled_nav go2_ground_nav far_pcd_terrain_adapter vehicle_simulator \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON \
  -DPython3_EXECUTABLE="$(command -v python3)" \
  -DOpenCV_DIR=/usr/lib/aarch64-linux-gnu/cmake/opencv4

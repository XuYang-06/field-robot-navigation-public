#!/usr/bin/env bash
# Keep the tested Hybrid installation available for comparison and rollback.
set -euo pipefail
PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$PROJECT_ROOT"
export GO2_INSTALL_BASE="${WHEELED_NAV_INSTALL_BASE:-$PROJECT_ROOT/install_wheeled}"
source scripts/setup_environment.sh
set +u
source install_hybrid/local_setup.bash
export CMAKE_BUILD_PARALLEL_LEVEL="${CMAKE_BUILD_PARALLEL_LEVEL:-2}"
colcon --log-base log_astar2d build --build-base build_astar2d --install-base install_astar2d \
  --executor sequential --packages-select wheeled_nav wheeled_hybrid_nav vehicle_simulator \
  --allow-overriding wheeled_nav wheeled_hybrid_nav vehicle_simulator \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON \
  -DPython3_EXECUTABLE=/usr/bin/python3 -DOpenCV_DIR=/usr/lib/aarch64-linux-gnu/cmake/opencv4

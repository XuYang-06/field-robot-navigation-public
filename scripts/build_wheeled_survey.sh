#!/usr/bin/env bash
set -euo pipefail
PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$PROJECT_ROOT"
set +u
source install_astar2d/setup.bash
export CMAKE_BUILD_PARALLEL_LEVEL="${CMAKE_BUILD_PARALLEL_LEVEL:-2}"
colcon --log-base log_survey build --build-base build_survey --install-base install_survey \
  --executor sequential --packages-select wheeled_nav wheeled_hybrid_nav wheeled_survey online_mapping_navigation \
  --allow-overriding wheeled_nav wheeled_hybrid_nav online_mapping_navigation \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON -DPython3_EXECUTABLE=/usr/bin/python3

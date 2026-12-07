#!/usr/bin/env bash
# Build the Unitree-compatible CycloneDDS version inside this project only.
# No apt, sudo, or system ROS files are changed.
set -euo pipefail

PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$PROJECT_ROOT/scripts/lib/build_common.sh"
WORKSPACE="${GO2_UNITREE_DDS_WORKSPACE:-${GO2_DEPS_ROOT:-$PROJECT_ROOT/.deps}/unitree_cyclonedds_ws}"
SOURCE="$WORKSPACE/src/cyclonedds"
EXPECTED_COMMIT="9995905bce6c4cf9f740d6438bbf7fcfd1c83dfd" # 0.10.2
BUILD_JOBS="$(go2_build_jobs)"
VENDOR_SOURCE="$PROJECT_ROOT/third_party/cyclonedds"

mkdir -p "$WORKSPACE/src"
if [[ -f "$VENDOR_SOURCE/CMakeLists.txt" ]]; then
  go2_assert_source_revision "$VENDOR_SOURCE" "$EXPECTED_COMMIT"
  SOURCE="$VENDOR_SOURCE"
fi
if [[ ! -e "$SOURCE" ]]; then
  git clone --depth 1 --branch 0.10.2 \
    https://github.com/eclipse-cyclonedds/cyclonedds.git "$SOURCE"
fi
go2_assert_source_revision "$SOURCE" "$EXPECTED_COMMIT"
BUILD_BASE="$WORKSPACE/build"
if [[ -f "$BUILD_BASE/cyclonedds/CMakeCache.txt" ]]; then
  CACHED_SOURCE="$(sed -n 's/^CMAKE_HOME_DIRECTORY:INTERNAL=//p' "$BUILD_BASE/cyclonedds/CMakeCache.txt")"
  if [[ "$CACHED_SOURCE" != "$SOURCE" ]]; then
    BUILD_BASE="$WORKSPACE/build-vendored"
    echo "已有 DDS 缓存对应另一源码目录，本次使用 $BUILD_BASE。"
  fi
fi

# Unitree's Foxy instructions require a clean shell for the CycloneDDS build.
# Clear only this child process's ROS overlays; do not alter the user's shell.
cd "$WORKSPACE"
env -u AMENT_PREFIX_PATH -u CMAKE_PREFIX_PATH -u COLCON_PREFIX_PATH \
    -u ROS_DISTRO -u ROS_VERSION -u ROS_PYTHON_VERSION -u LD_LIBRARY_PATH \
    -u PYTHONPATH \
    CMAKE_BUILD_PARALLEL_LEVEL="$BUILD_JOBS" MAKEFLAGS="-j$BUILD_JOBS" \
    colcon --log-base log build --packages-select cyclonedds --base-paths "$SOURCE" \
      --build-base "$BUILD_BASE" --install-base install \
      --executor sequential \
      --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
go2_assert_elf_arch "$WORKSPACE/install/cyclonedds/lib/libddsc.so"
echo "私有 CycloneDDS 0.10.2 已就绪：$WORKSPACE/install/setup.bash"

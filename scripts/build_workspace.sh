#!/usr/bin/env bash

set -euo pipefail

PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$PROJECT_ROOT/scripts/lib/build_common.sh"
SDK_SOURCE="$PROJECT_ROOT/third_party/Livox-SDK2"
DEPENDENCIES_ROOT="${GO2_DEPS_ROOT:-$PROJECT_ROOT/.deps}"
SDK_BUILD="$DEPENDENCIES_ROOT/livox-sdk2-build"
SDK_PREFIX="${LIVOX_SDK_PREFIX:-$DEPENDENCIES_ROOT/livox-sdk2}"
export TEASER_DEPS_ROOT="${TEASER_DEPS_ROOT:-$DEPENDENCIES_ROOT}"
TEASER_PREFIX="${TEASERPP_PREFIX:-$TEASER_DEPS_ROOT/teaserpp}"
export TEASERPP_PREFIX="$TEASER_PREFIX"
BUILD_JOBS="$(go2_build_jobs)"
export CMAKE_BUILD_PARALLEL_LEVEL="$BUILD_JOBS"
export MAKEFLAGS="-j$BUILD_JOBS"
ROS_SETUP="${GO2_ROS_SETUP:-/opt/ros/foxy/setup.bash}"
if [[ ! -f "$ROS_SETUP" ]]; then
  echo "错误：未安装 ROS 2 Foxy：$ROS_SETUP" >&2
  echo "Ubuntu 20.04 请先运行 scripts/install_release_dependencies.sh --with-ros --apply。" >&2
  exit 1
fi

# ROS 2 Foxy 的生成环境脚本会先读取部分可选变量，因此
# source 期间临时关闭 nounset，完成后再恢复。
set +u
source "$ROS_SETUP"
set -u
if [[ "${ROS_DISTRO:-}" != foxy ]]; then
  echo "错误：发行版仅验证 ROS 2 Foxy，当前为 ${ROS_DISTRO:-unknown}。" >&2
  exit 1
fi
echo "本机源码构建：$(uname -m)，包顺序编译，每个包最多 $BUILD_JOBS 个编译任务。"

if [[ ! -f "$SDK_PREFIX/lib/liblivox_lidar_sdk_shared.so" ]]; then
  echo "[1/3] 编译项目内 Livox SDK2"
  cmake -S "$SDK_SOURCE" -B "$SDK_BUILD" \
    -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_INSTALL_PREFIX="$SDK_PREFIX"
  cmake --build "$SDK_BUILD" --parallel "$BUILD_JOBS"
  cmake --install "$SDK_BUILD"
else
  go2_assert_elf_arch "$SDK_PREFIX/lib/liblivox_lidar_sdk_shared.so"
  echo "[1/3] Livox SDK2 已存在，跳过重建"
fi

export LD_LIBRARY_PATH="$SDK_PREFIX/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"

echo "[2/3] 编译固定版本 TEASER++ 鲁棒配准库"
"$PROJECT_ROOT/scripts/build_teaserpp.sh"
export CMAKE_PREFIX_PATH="$TEASER_PREFIX${CMAKE_PREFIX_PATH:+:$CMAKE_PREFIX_PATH}"
export LD_LIBRARY_PATH="$TEASER_PREFIX/lib:$LD_LIBRARY_PATH"

echo "[3/3] 编译 ROS 2 工作区"
cd "$PROJECT_ROOT"
# 工作区曾从 88 复制到 99；CMake 会把源目录绝对路径写入缓存，直接复用旧
# build/ 会报 source directory 不匹配。检测到这种缓存时自动切换到 build/ 下的
# 独立 colcon99 子目录，保留已有 install/setup.bash 入口且不删除用户构建产物。
COLCON_BUILD_BASE="${GO2_BUILD_BASE:-$PROJECT_ROOT/build}"
COLCON_INSTALL_BASE="${GO2_INSTALL_BASE:-$PROJECT_ROOT/install}"
COLCON_LOG_BASE="${GO2_LOG_BASE:-$PROJECT_ROOT/log}"
if [[ "$COLCON_BUILD_BASE" == "$PROJECT_ROOT/build" ]]; then
  STALE_CACHE=""
  while IFS= read -r CACHE_FILE; do
    CACHE_HOME="$(sed -n 's/^CMAKE_HOME_DIRECTORY:INTERNAL=//p' "$CACHE_FILE" | head -n 1)"
    # CMAKE_HOME_DIRECTORY 指向具体包目录（例如 src/planning/far_planner），
    # 而不是统一的 src 根目录。只要它不位于当前工作区的 src/ 下，就视为
    # 从旧工作区复制来的缓存。
    if [[ -z "$CACHE_HOME" || "$CACHE_HOME" != "$PROJECT_ROOT/src/"* ]]; then
      STALE_CACHE="$CACHE_FILE"
      break
    fi
  done < <(find "$COLCON_BUILD_BASE" -name CMakeCache.txt -print 2>/dev/null)
  if [[ -n "$STALE_CACHE" ]]; then
    COLCON_BUILD_BASE="$PROJECT_ROOT/build/colcon99"
    echo "检测到旧工作区 CMake 缓存，使用独立构建目录：$COLCON_BUILD_BASE"
  fi
fi

colcon --log-base "$COLCON_LOG_BASE" build \
  --build-base "$COLCON_BUILD_BASE" \
  --install-base "$COLCON_INSTALL_BASE" \
  --base-paths "$PROJECT_ROOT/src" \
  --symlink-install \
  --executor sequential \
  --cmake-args \
    -DROS_EDITION=ROS2 \
    -DCMAKE_BUILD_TYPE="${GO2_BUILD_TYPE:-Release}" \
    -DCMAKE_LIBRARY_PATH="$SDK_PREFIX/lib" \
    -DCMAKE_INCLUDE_PATH="$SDK_PREFIX/include" \
    -DCMAKE_PREFIX_PATH="$TEASER_PREFIX" \
  "$@"

echo "编译完成：$COLCON_INSTALL_BASE/setup.bash"

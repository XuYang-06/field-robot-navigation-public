#!/usr/bin/env bash

# 所有整理版入口的统一环境。本文件必须被 source。
if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
  echo "请使用 source scripts/setup_environment.sh，不要直接执行。" >&2
  exit 1
fi

export GO2_PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

# Small per-frame point transforms should not start a BLAS thread team on NX.
# Keep explicit user choices; native planners retain their own parallelism.
export OPENBLAS_NUM_THREADS="${OPENBLAS_NUM_THREADS:-1}"

set +u
source /opt/ros/foxy/setup.bash

GO2_RUNTIME_DEPS="${GO2_DEPS_ROOT:-$GO2_PROJECT_ROOT/.deps}"
LIVOX_SDK2_PREFIX="${LIVOX_SDK2_PREFIX:-${LIVOX_SDK_PREFIX:-$GO2_RUNTIME_DEPS/livox-sdk2}}"
if [[ ! -f "$LIVOX_SDK2_PREFIX/lib/liblivox_lidar_sdk_shared.so" ]]; then
  echo "错误：未找到项目内 Livox SDK2：$LIVOX_SDK2_PREFIX" >&2
  echo "请先执行：$GO2_PROJECT_ROOT/scripts/build_workspace.sh" >&2
  return 1
fi
export LD_LIBRARY_PATH="$LIVOX_SDK2_PREFIX/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"

TEASERPP_PREFIX="${TEASERPP_PREFIX:-${TEASER_DEPS_ROOT:-$GO2_RUNTIME_DEPS}/teaserpp}"
if [[ -f "$TEASERPP_PREFIX/lib/cmake/teaserpp/teaserppConfig.cmake" ]]; then
  export CMAKE_PREFIX_PATH="$TEASERPP_PREFIX${CMAKE_PREFIX_PATH:+:$CMAKE_PREFIX_PATH}"
  export LD_LIBRARY_PATH="$TEASERPP_PREFIX/lib:$LD_LIBRARY_PATH"
else
  echo "提示：未找到 TEASER++，定位器将使用原 3D 体素粗匹配回退。" >&2
fi

GO2_RUNTIME_INSTALL="${GO2_INSTALL_BASE:-$GO2_PROJECT_ROOT/install}"
if [[ ! -f "$GO2_RUNTIME_INSTALL/setup.bash" ]]; then
  echo "错误：整理版尚未编译。" >&2
  echo "请先执行：$GO2_PROJECT_ROOT/scripts/build_workspace.sh" >&2
  return 1
fi
source "$GO2_RUNTIME_INSTALL/setup.bash"

# NX 部署时可把只更新的定位包构建到独立 overlay，避免在导航运行期间
# 覆盖 install/ 下正在执行的二进制。overlay 存在时必须在主工作区之后
# source，才能让 ros2 launch 优先解析到更新后的 ndt_initial_localizer。
GO2_LOCALIZATION_OVERLAY="${GO2_LOCALIZATION_OVERLAY:-$GO2_PROJECT_ROOT/.deploy/teaser_install}"
if [[ -f "$GO2_LOCALIZATION_OVERLAY/setup.bash" ]]; then
  source "$GO2_LOCALIZATION_OVERLAY/setup.bash"
  echo "已加载定位部署 overlay：$GO2_LOCALIZATION_OVERLAY"
fi
set -u

export GO2_MAP_PATH="${GO2_MAP_PATH:-$GO2_PROJECT_ROOT/maps/clean_with_route.pcd}"
export ROS_LOG_DIR="${ROS_LOG_DIR:-$GO2_PROJECT_ROOT/log_runtime}"
mkdir -p "$ROS_LOG_DIR"

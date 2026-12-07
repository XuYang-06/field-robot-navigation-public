#!/usr/bin/env bash
# Build FAST-LIO2 for the migration workspace.
# Source: Ericsii/FAST_LIO_ROS2 (ros2 branch) — proven on Jetson Orin NX / Jazzy.
# License: GPL-2.0 (upstream hku-mars/FAST_LIO)
#
# Prerequisites:
#   conda activate ros2_jazzy
#   source ~/openarm/ws_livox/install/setup.bash  # livox_ros_driver2 dependency
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
NAV_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"
SRC_DIR="$NAV_ROOT/src/mapping"

echo "=== FAST-LIO2 构建脚本 ==="

# Step 1: Clone if not present
if [[ ! -d "$SRC_DIR/fast_lio" ]]; then
    echo "克隆 FAST-LIO2 ROS2..."
    mkdir -p "$SRC_DIR"
    git clone -b ros2 https://github.com/Ericsii/FAST_LIO_ROS2.git "$SRC_DIR/fast_lio"
    echo "来源：https://github.com/Ericsii/FAST_LIO_ROS2.git (ros2 branch)"
    echo "许可证：GPL-2.0"
    echo "Commit: $(cd "$SRC_DIR/fast_lio" && git rev-parse HEAD)"
else
    echo "FAST-LIO2 源码已存在：$SRC_DIR/fast_lio"
    echo "Commit: $(cd "$SRC_DIR/fast_lio" && git rev-parse HEAD 2>/dev/null || echo 'unknown')"
fi

# Step 2: Copy MID360 config from existing working build if available
if [[ -f "$HOME/openarm/ws_fastlio/src/FAST_LIO_ROS2/config/mid360.yaml" ]]; then
    echo "复制已验证的 MID360 配置..."
    cp "$HOME/openarm/ws_fastlio/src/FAST_LIO_ROS2/config/mid360"*.yaml "$SRC_DIR/fast_lio/config/" 2>/dev/null || true
fi

# Step 3: Source livox dependency
if [[ -f "$HOME/openarm/ws_livox/install/setup.bash" ]]; then
    source "$HOME/openarm/ws_livox/install/setup.bash"
    echo "已加载 livox_ros_driver2 工作空间"
else
    echo "警告：livox_ros_driver2 未找到；如果构建失败，请先构建 livox 驱动" >&2
fi

# Step 4: Build
echo "开始构建..."
cd "$NAV_ROOT"
colcon build --packages-select fast_lio --symlink-install 2>&1

if [[ $? -eq 0 ]]; then
    echo "=== FAST-LIO2 构建成功 ==="
    echo "可执行文件：$(find install -name fastlio_mapping -type f -o -name fastlio_mapping -type l 2>/dev/null | head -1)"
else
    echo "=== FAST-LIO2 构建失败 ===" >&2
    exit 1
fi

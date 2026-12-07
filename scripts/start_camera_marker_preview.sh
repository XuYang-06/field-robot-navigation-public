#!/usr/bin/env bash
# ============================================================================
# start_camera_marker_preview.sh – Launch wrapper for Section III camera-only
# ArUco marker preview.
#
# Sets up the ROS2 Jazzy conda environment and runs camera_marker_preview.py.
# All arguments are forwarded to the Python script.
#
# Usage:
#   ./start_camera_marker_preview.sh [--image-topic ...] [--info-topic ...] \
#       [--dictionary DICT_5X5_250] [--marker-size 0.15] [--headless ...]
#
# Without arguments, uses defaults (see camera_marker_preview.py --help).
# ============================================================================
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/../.." && pwd)"
PREVIEW_SCRIPT="${REPO_ROOT}/scripts/camera_marker_preview.py"

# ---------- Activate conda ROS2 environment ----------
CONDA_ENV="${CONDA_ENV:-ros2_jazzy}"

if [ -n "${CONDA_EXE:-}" ]; then
    CONDA_BASE="$(dirname "$(dirname "$CONDA_EXE")")"
elif [ -d "$HOME/miniforge3" ]; then
    CONDA_BASE="$HOME/miniforge3"
elif [ -d "$HOME/mambaforge" ]; then
    CONDA_BASE="$HOME/mambaforge"
elif [ -d "/opt/conda" ]; then
    CONDA_BASE="/opt/conda"
else
    echo "ERROR: Cannot find conda installation." >&2
    exit 1
fi

# shellcheck disable=SC1091
source "${CONDA_BASE}/etc/profile.d/conda.sh"
conda activate "${CONDA_ENV}" 2>/dev/null || {
    echo "ERROR: conda activate ${CONDA_ENV} failed." >&2
    echo "Available envs:" >&2
    conda env list >&2
    exit 1
}

echo "[camera_marker_preview] Using conda env: ${CONDA_ENV}"
echo "[camera_marker_preview] Python: $(which python3)"
echo "[camera_marker_preview] OpenCV: $(python3 -c 'import cv2; print(cv2.__version__)' 2>/dev/null || echo 'N/A')"

# ---------- Source ROS2 workspace if available ----------
# The navigation workspace overlay (built via colcon)
NAV_INSTALL="${SCRIPT_DIR}/../install/setup.bash"
if [ -f "${NAV_INSTALL}" ]; then
    echo "[camera_marker_preview] Sourcing navigation workspace overlay"
    # shellcheck disable=SC1090
    source "${NAV_INSTALL}"
fi

# Also try the integration scripts setup_ros_env.sh if present
INTEGRATION_ROS_ENV="${REPO_ROOT}/scripts/setup_ros_env.sh"
if [ -f "${INTEGRATION_ROS_ENV}" ]; then
    echo "[camera_marker_preview] Sourcing integration ROS env"
    # shellcheck disable=SC1090
    source "${INTEGRATION_ROS_ENV}"
fi

# ---------- Verify prerequisites ----------
python3 -c "import rclpy" 2>/dev/null || {
    echo "ERROR: rclpy not available. Is ROS2 Jazzy installed in ${CONDA_ENV}?" >&2
    exit 1
}
python3 -c "import cv2; assert hasattr(cv2, 'aruco')" 2>/dev/null || {
    echo "ERROR: cv2.aruco not available. Install opencv-contrib-python." >&2
    exit 1
}

# ---------- Run ----------
echo "[camera_marker_preview] Launching: python3 ${PREVIEW_SCRIPT} $*"
echo "---"
exec python3 "${PREVIEW_SCRIPT}" "$@"

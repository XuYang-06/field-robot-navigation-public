#!/usr/bin/env bash
set -euo pipefail
PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export GO2_INTERFACE="${GO2_INTERFACE:-eth0}"
export MID360_INTERFACE="${MID360_INTERFACE:-eth1}"
export OPENBLAS_NUM_THREADS="${OPENBLAS_NUM_THREADS:-1}"
export OMP_NUM_THREADS="${OMP_NUM_THREADS:-4}"
# No speech process or extra motion gate is started by this entry point.
set +u
source "$PROJECT_ROOT/scripts/setup_unitree_dds.sh"
source "$PROJECT_ROOT/scripts/setup_environment.sh"
source "$PROJECT_ROOT/scripts/check_mid360.sh"
NATIVE_OVERLAY="$PROJECT_ROOT/.deploy/mid360_si_install/local_setup.bash"
if [[ ! -f "$NATIVE_OVERLAY" ]]; then
  echo "错误：先执行 ./scripts/build_mid360_si_profile.sh" >&2
  exit 1
fi
source "$NATIVE_OVERLAY"
set -u
HAS_MAP=false
HAS_INTERFACE=false
for ARGUMENT in "$@"; do
  case "$ARGUMENT" in
    pcd_path:=*) HAS_MAP=true ;;
    go2_network_interface:=*) HAS_INTERFACE=true ;;
  esac
done
if [[ "$HAS_MAP" == false ]]; then
  [[ -f "$GO2_MAP_PATH" ]] || { echo "错误：地图不存在：$GO2_MAP_PATH" >&2; exit 1; }
  set -- "pcd_path:=$GO2_MAP_PATH" "$@"
fi
if [[ "$HAS_INTERFACE" == false ]]; then
  set -- "go2_network_interface:=$GO2_INTERFACE" "$@"
fi
echo "MID360 SI 修复版：C++ 双执行线程；g→m/s²；保留项目速度、定位和避障默认值。"
cd "$PROJECT_ROOT"
exec ros2 launch mid360_native_adapter navigation_mid360_si.launch.py "$@"

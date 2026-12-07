#!/usr/bin/env bash
# Read-only deployment checks; safe before hardware is connected.
set -euo pipefail
PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$PROJECT_ROOT/scripts/lib/build_common.sh"
CHECK_INSTALLED=false
for ARG in "$@"; do
  case "$ARG" in
    --installed) CHECK_INSTALLED=true ;;
    -h|--help)
      printf '%s\n' '用法：scripts/check_release_environment.sh [--installed]' \
        '默认检查构建依赖和源码；--installed 还检查当前项目 install 与本机 ELF 架构。'
      exit 0 ;;
    *) echo "错误：未知参数 $ARG" >&2; exit 2 ;;
  esac
done
FAILURES=0
check_fail() { printf '[缺少] %s\n' "$*"; FAILURES=$((FAILURES + 1)); }
check_ok() { printf '[正常] %s\n' "$*"; }
source /etc/os-release
if [[ "${ID:-}" == ubuntu && "${VERSION_ID:-}" == 20.04 ]]; then
  check_ok "${PRETTY_NAME}"
else
  check_fail "支持系统为 Ubuntu 20.04；本机 ${PRETTY_NAME:-unknown}"
fi
case "$(uname -m)" in
  x86_64|aarch64|arm64) check_ok "本机架构 $(uname -m)" ;;
  *) check_fail "架构 $(uname -m) 不在发行版目标中" ;;
esac
for CMD in cmake gcc g++ colcon curl git readelf tar sha256sum python3; do
  if command -v "$CMD" >/dev/null; then check_ok "$CMD"; else check_fail "$CMD"; fi
done
echo "默认编译并行数：$(go2_build_jobs)；可设置 GO2_BUILD_JOBS=1 降低内存峰值。"

if [[ -f /opt/ros/foxy/setup.bash ]]; then
  set +u
  source /opt/ros/foxy/setup.bash
  set -u
  check_ok 'ROS 2 Foxy /opt/ros/foxy'
  ROS_PACKAGES=(ament_cmake ament_cmake_auto ament_cmake_python rclcpp rclpy
    pcl_ros pcl_conversions tf2_eigen tf2_sensor_msgs tf2_geometry_msgs
    tf_transformations interactive_markers joy rviz2 rviz_common rviz_rendering
    rviz_default_plugins rosbag2_storage_default_plugins rmw_cyclonedds_cpp rmw_fastrtps_cpp)
  for PKG in "${ROS_PACKAGES[@]}"; do
    if [[ -f "/opt/ros/foxy/share/ament_index/resource_index/packages/$PKG" ]]; then
      check_ok "$PKG"
    else
      check_fail "ROS 软件包 $PKG"
    fi
  done
else
  check_fail '/opt/ros/foxy/setup.bash'
fi
for PKG in libeigen3-dev libpcl-dev libopencv-dev libopencv-contrib-dev libapr1-dev \
  libyaml-cpp-dev libboost-all-dev libssl-dev qtbase5-dev qtdeclarative5-dev python3-dev; do
  if [[ "$(dpkg-query -W -f='${db:Status-Status}' "$PKG" 2>/dev/null || true)" == installed ]]; then
    check_ok "$PKG"
  else
    check_fail "$PKG"
  fi
done
for MODULE in numpy yaml matplotlib psutil cv2; do
  if /usr/bin/python3 -c "import $MODULE" >/dev/null 2>&1; then
    check_ok "Python $MODULE"
  else
    check_fail "Python $MODULE"
  fi
done
if /usr/bin/python3 -c 'import cv2; assert hasattr(cv2, "aruco")' >/dev/null 2>&1; then
  check_ok 'OpenCV ArUco 模块'
else
  echo '[可选功能缺少] OpenCV ArUco；相机标记定位需带 contrib 的 OpenCV。'
fi
if /usr/bin/python3 -c 'import unitree_sdk2py' >/dev/null 2>&1; then
  check_ok '可选 Unitree SDK2 Python 相机依赖'
else
  echo '[可选功能缺少] unitree_sdk2py；普通导航/Point-LIO/RViz 仿真不依赖相机。'
fi
for SOURCE in third_party/Livox-SDK2/CMakeLists.txt third_party/teaserpp/CMakeLists.txt \
  third_party/teaserpp_deps/pmc/CMakeLists.txt third_party/teaserpp_deps/tinyply/source/tinyply.h \
  third_party/teaserpp_deps/spectra/include/Spectra/SymEigsSolver.h third_party/cyclonedds/CMakeLists.txt; do
  if [[ -f "$PROJECT_ROOT/$SOURCE" ]]; then check_ok "$SOURCE"; else check_fail "$SOURCE"; fi
done
if [[ "$CHECK_INSTALLED" == true ]]; then
  PREFIX="${GO2_INSTALL_BASE:-$PROJECT_ROOT/install}"
  DEPENDENCIES_ROOT="${GO2_DEPS_ROOT:-$PROJECT_ROOT/.deps}"
  SDK_PREFIX="${LIVOX_SDK2_PREFIX:-${LIVOX_SDK_PREFIX:-$DEPENDENCIES_ROOT/livox-sdk2}}"
  TEASER_PREFIX="${TEASERPP_PREFIX:-${TEASER_DEPS_ROOT:-$DEPENDENCIES_ROOT}/teaserpp}"
  for REL in go2_ground_nav/lib/go2_ground_nav/go2_grid_planner \
    far_planner/lib/far_planner/far_planner \
    far_pcd_terrain_adapter/lib/far_pcd_terrain_adapter/far_pcd_terrain_adapter_node \
    point_lio_unilidar/lib/point_lio_unilidar/pointlio_mapping \
    ndt_initial_localizer/lib/ndt_initial_localizer/initial_localizer_node; do
    if go2_assert_elf_arch "$PREFIX/$REL"; then check_ok "$REL"; else check_fail "$REL"; fi
  done
  if [[ -f "$PREFIX/setup.bash" ]]; then check_ok "$PREFIX/setup.bash"; else check_fail "$PREFIX/setup.bash"; fi
  for ARTIFACT in "$SDK_PREFIX/lib/liblivox_lidar_sdk_shared.so" \
    "$TEASER_PREFIX/lib/libteaser_registration.so"; do
    if go2_assert_elf_arch "$ARTIFACT"; then check_ok "$ARTIFACT"; else check_fail "$ARTIFACT"; fi
  done
  DDS_PREFIX="${GO2_UNITREE_DDS_WORKSPACE:-$DEPENDENCIES_ROOT/unitree_cyclonedds_ws}/install"
  if [[ -f "$DDS_PREFIX/setup.bash" ]]; then
    if go2_assert_elf_arch "$DDS_PREFIX/cyclonedds/lib/libddsc.so"; then
      check_ok '私有 CycloneDDS 0.10.2（实机通信）'
    else
      check_fail '私有 CycloneDDS 架构'
    fi
  else
    echo '[实机尚未配置] 请运行 scripts/build_unitree_cyclonedds.sh。'
  fi
fi
echo "检查完成：$FAILURES 项必须处理。"
(( FAILURES == 0 ))

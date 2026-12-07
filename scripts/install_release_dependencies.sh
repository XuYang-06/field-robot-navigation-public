#!/usr/bin/env bash
# Reviewable, explicit dependency provisioning for the supported source release.
# No system changes are made unless --apply is supplied.
set -euo pipefail

MODE=dry-run
WITH_ROS=false
PRINT_PACKAGES=false
for ARG in "$@"; do
  case "$ARG" in
    --dry-run) MODE=dry-run ;;
    --apply) MODE=apply ;;
    --with-ros) WITH_ROS=true ;;
    --print-packages) PRINT_PACKAGES=true ;;
    -h|--help)
      printf '%s\n' \
        '用法：scripts/install_release_dependencies.sh [--dry-run | --apply] [--with-ros]' \
        '默认仅列出安装命令。--apply 才会执行 sudo apt。' \
        '--with-ros：配置官方 ROS apt 源并安装 Foxy desktop（Ubuntu 20.04）。' \
        '已安装 Foxy 时不需要 --with-ros；相机的 unitree_sdk2py 需另行安装。'
      exit 0 ;;
    *) echo "错误：未知参数 $ARG" >&2; exit 2 ;;
  esac
done

PACKAGES=(
  build-essential cmake git curl ca-certificates gnupg lsb-release pkg-config
  python3-dev python3-pip python3-setuptools python3-colcon-common-extensions
  python3-rosdep python3-numpy python3-yaml python3-matplotlib python3-psutil
  python3-opencv python3-pytest libeigen3-dev libpcl-dev libopencv-dev
  libopencv-contrib-dev libyaml-cpp-dev libapr1-dev libboost-all-dev
  libssl-dev qtbase5-dev qtdeclarative5-dev ffmpeg unzip iproute2 iputils-ping
  ros-foxy-desktop ros-foxy-ament-cmake-auto ros-foxy-ament-cmake-python
  ros-foxy-ament-cmake-gtest ros-foxy-ament-lint-auto ros-foxy-ament-lint-common
  ros-foxy-rclcpp-components ros-foxy-rosidl-default-generators
  ros-foxy-rosidl-default-runtime ros-foxy-rosidl-generator-dds-idl
  ros-foxy-rmw-cyclonedds-cpp ros-foxy-rmw-fastrtps-cpp
  ros-foxy-pcl-ros ros-foxy-pcl-conversions ros-foxy-cv-bridge
  ros-foxy-tf2-eigen ros-foxy-tf2-sensor-msgs ros-foxy-tf2-geometry-msgs
  ros-foxy-tf-transformations ros-foxy-interactive-markers ros-foxy-joy
  ros-foxy-rosbag2 ros-foxy-rosbag2-storage-default-plugins
  ros-foxy-rviz2 ros-foxy-rviz-common ros-foxy-rviz-rendering
  ros-foxy-rviz-default-plugins ros-foxy-rviz-ogre-vendor
)
if [[ "$PRINT_PACKAGES" == true ]]; then
  printf '%s\n' "${PACKAGES[@]}"
  exit 0
fi

source /etc/os-release
ARCH="$(uname -m)"
if [[ "${ID:-}" != ubuntu || "${VERSION_ID:-}" != 20.04 ]]; then
  echo "错误：本发行版依赖方案支持 Ubuntu 20.04 + ROS 2 Foxy；当前为 ${PRETTY_NAME:-unknown}。" >&2
  echo "Ubuntu 22.04/24.04 不应混装 Foxy 软件包；请使用 Ubuntu 20.04 或先完成专门的 ROS 移植。" >&2
  exit 1
fi
case "$ARCH" in x86_64|aarch64|arm64) ;; *) echo "错误：不支持的架构 $ARCH" >&2; exit 1 ;; esac

if [[ "$MODE" == dry-run ]]; then
  echo "当前仅预览；加 --apply 才会安装。Ubuntu 20.04 / $ARCH。"
  if [[ "$WITH_ROS" == true ]]; then
    echo "将启用 universe，并使用官方 ros/rosdistro 的 ros.key 配置 packages.ros.org/ros2/ubuntu focal。"
  fi
  printf 'sudo apt-get update\n'
  printf 'sudo apt-get install -y'
  printf ' %q' "${PACKAGES[@]}"
  printf '\n'
  exit 0
fi

if [[ "$WITH_ROS" == true ]]; then
  sudo apt-get update
  sudo apt-get install -y software-properties-common curl ca-certificates gnupg
  sudo add-apt-repository -y universe
  KEY_TEMP="$(mktemp -d -t go2-ros-key.XXXXXX)"
  trap 'rm -f "$KEY_TEMP/ros.key"; rmdir "$KEY_TEMP"' EXIT
  curl -fL --retry 3 --connect-timeout 15 --max-time 120 \
    https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
    -o "$KEY_TEMP/ros.key"
  sudo install -m 0644 "$KEY_TEMP/ros.key" /usr/share/keyrings/ros-archive-keyring.gpg
  printf 'deb [arch=%s signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu focal main\n' \
    "$(dpkg --print-architecture)" | sudo tee /etc/apt/sources.list.d/ros2.list >/dev/null
fi
sudo apt-get update
if ! apt-cache show ros-foxy-desktop >/dev/null 2>&1; then
  echo "错误：apt 中没有 ros-foxy-desktop。请检查 ROS apt 源和网络；首次安装可加 --with-ros。" >&2
  exit 1
fi
sudo apt-get install -y "${PACKAGES[@]}"
echo "系统依赖安装完成。下一步：scripts/check_release_environment.sh，然后 scripts/build_workspace.sh。"

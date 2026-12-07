# FAST-Calib deployment provenance

- Original project: <https://github.com/hku-mars/FAST-Calib>
- ROS2 port used here: <https://github.com/ichangjian/FAST-Calib-ROS2>
- Revision: `707df94bf7a4acdcb806affed7a9e41ee179518c` (`dev_humble`).
- Upstream license: GPL-2.0; retain its license and copyright notices.
- NX workspace: `/home/cvir/fast_calib_ws`; source was exported from the pinned revision, then patched. Raw captures and build products are outside the navigation repository.

`foxy.patch` adapts the rosbag reader to Foxy, adds missing serialization/includes, rejects missing input/centre sets, and selects isolated OpenCV 4.2 headers and the existing matching runtime libraries. It does not change calibration mathematics. This ROS2 revision solves one scene at a time; the newer original ROS1 multi-scene solver is not included.

## Reproduce on this NX image

The image has NVIDIA OpenCV 4.5.4 development headers but Ubuntu OpenCV 4.2 ArUco libraries. Installing Ubuntu development packages over NVIDIA's headers would mix versions. Download and extract matching headers locally instead; these commands do not install or replace system packages.

From a fresh workspace, with this navigation checkout at the path shown:

```bash
mkdir -p ~/fast_calib_ws/src
cd ~/fast_calib_ws/src
git clone --branch dev_humble https://github.com/ichangjian/FAST-Calib-ROS2.git fast_calib
cd fast_calib
git checkout 707df94bf7a4acdcb806affed7a9e41ee179518c
git apply ~/wheeled_source_v22_20261019/autonomy_stack_go2/calibration/fast_calib/foxy.patch

mkdir -p ~/fast_calib_ws/deps/debs ~/fast_calib_ws/deps/opencv42
cd ~/fast_calib_ws/deps/debs
for component in core imgproc calib3d features2d imgcodecs highgui videoio flann contrib; do
  apt-get download "libopencv-${component}-dev=4.2.0+dfsg-5"
done
for package in ./*.deb; do
  dpkg-deb -x "$package" ../opencv42
done

cd ~/fast_calib_ws
source /opt/ros/foxy/setup.bash
colcon build --packages-select fast_calib --executor sequential \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
  -DFAST_CALIB_OPENCV_ROOT="$PWD/deps/opencv42"
ldd install/fast_calib/lib/fast_calib/fast_calib | grep opencv

cd ~/wheeled_source_v22_20261019/autonomy_stack_go2
/usr/bin/python3 calibration/fast_calib/test_scene.py
```

The isolated build option is specific to this ARM64 Ubuntu 20.04 image and requires existing `/usr/lib/aarch64-linux-gnu/libopencv_*.so.4.2`. On a machine with a consistent OpenCV installation, omit `FAST_CALIB_OPENCV_ROOT` and use normal CMake dependency discovery. Runtime capture also uses the installed `ffmpeg`, Python YAML/OpenCV, ROS2 bag recorder and sensor_msgs packages.

For camera/board configuration and capture commands, see [the Chinese operator guide](../../docs/FAST_CALIB_NX_CN.md).

# Copyright 2026 IRL
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Setuptools configuration for go2_camera_bridge."""

from glob import glob
import os

from setuptools import setup


package_name = "go2_camera_bridge"


setup(
    name=package_name,
    version="0.2.0",
    packages=[package_name],
    data_files=[
        (
            "share/ament_index/resource_index/packages",
            ["resource/" + package_name],
        ),
        ("share/" + package_name, ["package.xml"]),
        (
            os.path.join("share", package_name, "launch"),
            glob("launch/*.launch.py"),
        ),
        (
            os.path.join("share", package_name, "config"),
            glob("config/*.yaml"),
        ),
        ("share/" + package_name, ["README_CN.md"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="IRL",
    maintainer_email="irl@todo.todo",
    description=(
        "Publishes Hikvision UVC/V4L2 USB images and preserves ArUco/localization features."
    ),
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "hikvision_camera_bridge = go2_camera_bridge.hikvision_camera_bridge:main",
            "d435_camera = go2_camera_bridge.d435_camera:main",
            "d435i_realsense_driver = go2_camera_bridge.d435i_realsense_driver:main",
            "go2_camera_bridge = "
            "go2_camera_bridge.go2_camera_bridge:main",
            "aruco_detector = "
            "go2_camera_bridge.aruco_detector:main",
            "aruco_initial_pose = "
            "go2_camera_bridge.aruco_initial_pose:main",
        ],
    },
)

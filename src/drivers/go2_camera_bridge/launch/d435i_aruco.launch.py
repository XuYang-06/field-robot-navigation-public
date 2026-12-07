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

"""Launch D435i RealSense driver + ArUco detector with topic remapping."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler, Shutdown
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory("go2_camera_bridge")

    # ── defaults ─────────────────────────────────────────────────────
    defaults = dict(
        # D435i driver
        serial_number="",
        color_width="640",
        color_height="480",
        color_fps="30",
        enable_depth="false",
        align_depth="false",
        color_image_topic="/d435i/color/image_raw",
        color_camera_info_topic="/d435i/color/camera_info",
        color_optical_frame="d435i_color_optical_frame",
        use_hardware_timestamp="true",
        reconnect_interval_sec="3.0",
        # ArUco detector
        dictionary="DICT_4X4_50",
        marker_size="0.033",
        marker_sizes_by_id_json="{}",
        require_known_marker_size="false",
        publish_debug_image="true",
        publish_tf="true",
        tf_prefix="workpiece_aruco_",
        # Field ArUco (optional second detector)
        start_field_detector="false",
        field_parameters=os.path.join(share, "config", "field_aruco.yaml"),
    )

    values = {k: LaunchConfiguration(k) for k in defaults}
    arguments = [
        DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()
    ]

    # ── D435i driver node ────────────────────────────────────────────
    d435i_driver = Node(
        package="go2_camera_bridge",
        executable="d435i_realsense_driver",
        name="d435i_realsense_driver",
        output="screen",
        parameters=[
            {
                "serial_number": ParameterValue(
                    values["serial_number"], value_type=str
                ),
                "color_width": ParameterValue(
                    values["color_width"], value_type=int
                ),
                "color_height": ParameterValue(
                    values["color_height"], value_type=int
                ),
                "color_fps": ParameterValue(
                    values["color_fps"], value_type=int
                ),
                "enable_depth": ParameterValue(
                    values["enable_depth"], value_type=bool
                ),
                "align_depth": ParameterValue(
                    values["align_depth"], value_type=bool
                ),
                "color_image_topic": ParameterValue(
                    values["color_image_topic"], value_type=str
                ),
                "color_camera_info_topic": ParameterValue(
                    values["color_camera_info_topic"], value_type=str
                ),
                "color_optical_frame": ParameterValue(
                    values["color_optical_frame"], value_type=str
                ),
                "use_hardware_timestamp": ParameterValue(
                    values["use_hardware_timestamp"], value_type=bool
                ),
                "reconnect_interval_sec": ParameterValue(
                    values["reconnect_interval_sec"], value_type=float
                ),
            }
        ],
    )

    # Shared topic params forwarded to both aruco detectors
    aruco_common = {
        "image_topic": ParameterValue(
            values["color_image_topic"], value_type=str
        ),
        "camera_info_topic": ParameterValue(
            values["color_camera_info_topic"], value_type=str
        ),
    }

    # ── ArUco detector ───────────────────────────────────────────────
    aruco_detector = Node(
        package="go2_camera_bridge",
        executable="aruco_detector",
        name="aruco_detector",
        namespace="aruco",
        output="screen",
        parameters=[
            dict(
                aruco_common,
                dictionary=ParameterValue(
                    values["dictionary"], value_type=str
                ),
                marker_size=ParameterValue(
                    values["marker_size"], value_type=float
                ),
                marker_sizes_by_id_json=ParameterValue(
                    values["marker_sizes_by_id_json"], value_type=str
                ),
                require_known_marker_size=ParameterValue(
                    values["require_known_marker_size"], value_type=bool
                ),
                publish_debug_image=ParameterValue(
                    values["publish_debug_image"], value_type=bool
                ),
                publish_tf=ParameterValue(
                    values["publish_tf"], value_type=bool
                ),
                tf_prefix=ParameterValue(
                    values["tf_prefix"], value_type=str
                ),
            )
        ],
    )

    # ── Field ArUco detector (optional) ──────────────────────────────
    field_detector = Node(
        package="go2_camera_bridge",
        executable="aruco_detector",
        name="field_aruco_detector",
        namespace="field_aruco",
        output="screen",
        condition=IfCondition(values["start_field_detector"]),
        parameters=[values["field_parameters"], aruco_common],
    )

    # ── shutdown-on-exit handlers ────────────────────────────────────
    exits = [
        RegisterEventHandler(
            OnProcessExit(
                target_action=node,
                on_exit=[Shutdown(reason="D435i/ArUco subprocess exited")],
            )
        )
        for node in (d435i_driver, aruco_detector, field_detector)
    ]

    return LaunchDescription(arguments + exits + [
        d435i_driver,
        aruco_detector,
        field_detector,
    ])

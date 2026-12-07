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

"""Tests for ArUco landmark transform and motion compensation."""

import math

import numpy as np

from go2_camera_bridge.aruco_initial_pose import (
    format_anchor_yaml,
    fuse_marker_candidates,
    matrix_from_xyzrpy,
    normalize_angle,
    planar_pose_from_marker,
    robot_transform_from_marker,
)


def test_marker_chain_recovers_robot_pose():
    """Known landmark and camera observation recover map-to-robot."""
    map_to_robot = matrix_from_xyzrpy(
        [2.0, -1.0, 0.2, 0.0, 0.0, 0.7]
    )
    robot_to_camera = matrix_from_xyzrpy(
        [0.25, 0.0, 0.18, -math.pi / 2.0, 0.0, -math.pi / 2.0]
    )
    map_to_marker = matrix_from_xyzrpy(
        [4.0, 1.5, 1.0, math.pi / 2.0, 0.0, -2.0]
    )
    camera_to_marker = (
        np.linalg.inv(robot_to_camera)
        @ np.linalg.inv(map_to_robot)
        @ map_to_marker
    )

    reconstructed = robot_transform_from_marker(
        map_to_marker,
        camera_to_marker,
        robot_to_camera,
    )
    assert np.allclose(reconstructed, map_to_robot, atol=1.0e-9)
    x, y, yaw = planar_pose_from_marker(
        map_to_marker,
        camera_to_marker,
        robot_to_camera,
    )
    assert abs(x - 2.0) < 1.0e-9
    assert abs(y + 1.0) < 1.0e-9
    assert abs(math.atan2(
        math.sin(yaw - 0.7),
        math.cos(yaw - 0.7),
    )) < 1.0e-9


def test_local_odometry_compensates_a_moving_observer():
    """Different moving observations recover one map-to-local transform."""
    map_to_local = matrix_from_xyzrpy(
        [10.0, 3.0, 0.0, 0.0, 0.0, -0.3]
    )
    robot_to_camera = matrix_from_xyzrpy(
        [0.25, 0.0, 0.18, -math.pi / 2.0, 0.0, -math.pi / 2.0]
    )
    map_to_marker = matrix_from_xyzrpy(
        [12.0, 3.0, 1.0, math.pi / 2.0, 0.0, -2.0]
    )

    for local_pose in (
        [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        [0.8, 0.2, 0.0, 0.0, 0.0, 0.15],
    ):
        local_to_robot = matrix_from_xyzrpy(local_pose)
        map_to_robot = map_to_local @ local_to_robot
        camera_to_marker = (
            np.linalg.inv(robot_to_camera)
            @ np.linalg.inv(map_to_robot)
            @ map_to_marker
        )
        solved_map_to_robot = robot_transform_from_marker(
            map_to_marker,
            camera_to_marker,
            robot_to_camera,
        )
        solved_map_to_local = (
            solved_map_to_robot @ np.linalg.inv(local_to_robot)
        )
        assert np.allclose(
            solved_map_to_local,
            map_to_local,
            atol=1.0e-9,
        )


def test_multiple_landmarks_recover_the_same_robot_pose():
    """Independent map anchors agree on one robot pose."""
    map_to_robot = matrix_from_xyzrpy(
        [-4.0, 2.5, 0.1, 0.0, 0.0, -1.2]
    )
    robot_to_camera = matrix_from_xyzrpy(
        [0.23, 0.02, -0.25, -1.57, -0.04, -1.54]
    )
    anchors = {
        0: matrix_from_xyzrpy(
            [-2.0, 1.0, 0.8, 1.5, 0.1, 0.3]
        ),
        5: matrix_from_xyzrpy(
            [-5.0, 4.0, 1.2, 1.6, -0.1, -2.4]
        ),
    }

    for map_to_marker in anchors.values():
        camera_to_marker = (
            np.linalg.inv(robot_to_camera)
            @ np.linalg.inv(map_to_robot)
            @ map_to_marker
        )
        reconstructed = robot_transform_from_marker(
            map_to_marker,
            camera_to_marker,
            robot_to_camera,
        )
        assert np.allclose(reconstructed, map_to_robot, atol=1.0e-9)


def test_consistent_marker_candidates_are_weighted_and_fused():
    """A lower-error marker contributes more to the fused pose."""
    result = fuse_marker_candidates(
        [
            (0.2, 0, (1.00, 2.00, math.radians(179.0))),
            (0.8, 5, (1.12, 1.94, math.radians(-179.0))),
        ],
        max_translation_spread=0.25,
        max_yaw_spread=math.radians(5.0),
    )
    pose, marker_ids, consistent, translation_spread, yaw_spread = result

    assert marker_ids == (0, 5)
    assert consistent
    assert pose[0] < 1.03
    assert pose[1] > 1.98
    assert abs(normalize_angle(pose[2] - math.pi)) < math.radians(1.1)
    assert translation_spread < 0.15
    assert yaw_spread < math.radians(3.0)


def test_conflicting_marker_candidates_are_rejected():
    """A moved or incorrectly surveyed marker fails agreement checking."""
    result = fuse_marker_candidates(
        [
            (0.5, 0, (1.0, 2.0, 0.1)),
            (0.5, 8, (2.5, 2.0, 0.8)),
        ],
        max_translation_spread=0.50,
        max_yaw_spread=math.radians(12.0),
    )
    _, marker_ids, consistent, translation_spread, yaw_spread = result

    assert marker_ids == (0, 8)
    assert not consistent
    assert translation_spread > 0.50
    assert yaw_spread > math.radians(12.0)


def test_anchor_yaml_contains_all_ids_in_sorted_order():
    """Repeated surveys return one directly copyable complete block."""
    anchors = {
        8: matrix_from_xyzrpy([8.0, 1.0, 0.2, 0.1, -0.2, 0.3]),
        0: matrix_from_xyzrpy([0.0, 2.0, 0.4, -0.1, 0.2, -0.3]),
    }

    output = format_anchor_yaml(anchors)

    assert "anchors_configured: true" in output
    assert "tag_ids: [0, 8]" in output
    assert output.count(",") == 12
    assert output.index("0.000000000") < output.index("8.000000000")

#!/usr/bin/env python3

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

"""Convert known ArUco landmarks into repeatable map initial poses."""

from collections import deque
import math

from aruco_msgs.msg import ArucoDetectionArray
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Int32MultiArray, String
from std_srvs.srv import Trigger


def normalize_angle(angle):
    """Wrap an angle to [-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def rotation_from_rpy(roll, pitch, yaw):
    """Return Rz(yaw) * Ry(pitch) * Rx(roll)."""
    cr = math.cos(roll)
    sr = math.sin(roll)
    cp = math.cos(pitch)
    sp = math.sin(pitch)
    cy = math.cos(yaw)
    sy = math.sin(yaw)
    return np.array(
        [
            [
                cy * cp,
                cy * sp * sr - sy * cr,
                cy * sp * cr + sy * sr,
            ],
            [
                sy * cp,
                sy * sp * sr + cy * cr,
                sy * sp * cr - cy * sr,
            ],
            [-sp, cp * sr, cp * cr],
        ],
        dtype=np.float64,
    )


def matrix_from_xyzrpy(values):
    """Build a homogeneous transform from x, y, z, roll, pitch, yaw."""
    transform = np.eye(4, dtype=np.float64)
    transform[:3, :3] = rotation_from_rpy(
        values[3],
        values[4],
        values[5],
    )
    transform[:3, 3] = values[:3]
    return transform


def matrix_from_pose(pose):
    """Build a homogeneous transform from a geometry Pose."""
    quaternion = np.array(
        [
            pose.orientation.x,
            pose.orientation.y,
            pose.orientation.z,
            pose.orientation.w,
        ],
        dtype=np.float64,
    )
    norm = float(np.linalg.norm(quaternion))
    if not math.isfinite(norm) or norm < 1.0e-9:
        raise ValueError("pose quaternion is invalid")
    x, y, z, w = quaternion / norm
    rotation = np.array(
        [
            [
                1.0 - 2.0 * (y * y + z * z),
                2.0 * (x * y - z * w),
                2.0 * (x * z + y * w),
            ],
            [
                2.0 * (x * y + z * w),
                1.0 - 2.0 * (x * x + z * z),
                2.0 * (y * z - x * w),
            ],
            [
                2.0 * (x * z - y * w),
                2.0 * (y * z + x * w),
                1.0 - 2.0 * (x * x + y * y),
            ],
        ],
        dtype=np.float64,
    )
    transform = np.eye(4, dtype=np.float64)
    transform[:3, :3] = rotation
    transform[:3, 3] = [
        pose.position.x,
        pose.position.y,
        pose.position.z,
    ]
    if not np.all(np.isfinite(transform)):
        raise ValueError("pose contains a non-finite value")
    return transform


def rpy_from_matrix(transform):
    """Extract roll, pitch, yaw from a homogeneous transform."""
    rotation = transform[:3, :3]
    pitch = math.asin(float(np.clip(-rotation[2, 0], -1.0, 1.0)))
    if abs(math.cos(pitch)) > 1.0e-8:
        roll = math.atan2(rotation[2, 1], rotation[2, 2])
        yaw = math.atan2(rotation[1, 0], rotation[0, 0])
    else:
        roll = 0.0
        yaw = math.atan2(-rotation[0, 1], rotation[1, 1])
    return roll, pitch, yaw


def robot_transform_from_marker(
    map_to_marker,
    camera_to_marker,
    robot_to_camera,
):
    """Compute the full map-to-robot transform from one observation."""
    return (
        map_to_marker
        @ np.linalg.inv(camera_to_marker)
        @ np.linalg.inv(robot_to_camera)
    )


def planar_pose_from_marker(
    map_to_marker,
    camera_to_marker,
    robot_to_camera,
):
    """Compute map-to-robot x, y and yaw from one marker observation."""
    map_to_robot = robot_transform_from_marker(
        map_to_marker,
        camera_to_marker,
        robot_to_camera,
    )
    yaw = math.atan2(map_to_robot[1, 0], map_to_robot[0, 0])
    return (
        float(map_to_robot[0, 3]),
        float(map_to_robot[1, 3]),
        normalize_angle(yaw),
    )


def format_anchor_yaml(anchors):
    """Format a complete, deterministically ordered landmark YAML block."""
    marker_ids = sorted(anchors)
    values = []
    for marker_id in marker_ids:
        transform = anchors[marker_id]
        roll, pitch, yaw = rpy_from_matrix(transform)
        values.extend(
            [
                float(transform[0, 3]),
                float(transform[1, 3]),
                float(transform[2, 3]),
                roll,
                pitch,
                yaw,
            ]
        )
    return (
        "anchors_configured: true\n"
        "tag_ids: [%s]\n"
        "tag_map_poses_xyzrpy: [%s]"
        % (
            ", ".join(str(marker_id) for marker_id in marker_ids),
            ", ".join("%.9f" % value for value in values),
        )
    )


def fuse_marker_candidates(
    candidates,
    max_translation_spread,
    max_yaw_spread,
):
    """Fuse simultaneous marker poses and report cross-marker agreement."""
    if not candidates:
        raise ValueError("at least one marker candidate is required")

    errors = np.asarray(
        [max(float(item[0]), 0.1) for item in candidates],
        dtype=np.float64,
    )
    xs = np.asarray([float(item[2][0]) for item in candidates])
    ys = np.asarray([float(item[2][1]) for item in candidates])
    yaws = np.asarray([float(item[2][2]) for item in candidates])
    if not (
        np.all(np.isfinite(errors))
        and np.all(np.isfinite(xs))
        and np.all(np.isfinite(ys))
        and np.all(np.isfinite(yaws))
    ):
        raise ValueError("marker candidates must contain finite values")

    weights = 1.0 / np.square(errors)
    weight_sum = float(np.sum(weights))
    mean_x = float(np.dot(weights, xs) / weight_sum)
    mean_y = float(np.dot(weights, ys) / weight_sum)
    mean_yaw = math.atan2(
        float(np.dot(weights, np.sin(yaws))),
        float(np.dot(weights, np.cos(yaws))),
    )
    translation_spread = float(np.max(np.hypot(
        xs - mean_x,
        ys - mean_y,
    )))
    yaw_spread = float(np.max(np.abs([
        normalize_angle(value - mean_yaw) for value in yaws
    ])))
    marker_ids = tuple(int(item[1]) for item in candidates)
    consistent = (
        translation_spread <= max_translation_spread
        and yaw_spread <= max_yaw_spread
    )
    return (
        (mean_x, mean_y, normalize_angle(mean_yaw)),
        marker_ids,
        consistent,
        translation_spread,
        yaw_spread,
    )


class ArucoInitialPoseNode(Node):
    """Publish one stable initial pose per marker visibility episode."""

    def __init__(self):
        """Declare configuration and create ROS interfaces."""
        super().__init__("aruco_initial_pose")

        self.declare_parameter("enabled", True)
        self.declare_parameter("anchors_configured", False)
        self.declare_parameter("camera_extrinsic_configured", False)
        self.declare_parameter("detections_topic", "/field_aruco/detections")
        self.declare_parameter("initial_pose_topic", "/initialpose")
        self.declare_parameter(
            "candidate_pose_topic",
            "/aruco_initial_pose/candidate",
        )
        self.declare_parameter(
            "status_topic",
            "/aruco_initial_pose/status",
        )
        self.declare_parameter(
            "used_marker_ids_topic",
            "/aruco_initial_pose/used_marker_ids",
        )
        self.declare_parameter(
            "localization_ready_topic",
            "/localization_ready",
        )
        self.declare_parameter(
            "global_odometry_topic",
            "/state_estimation",
        )
        self.declare_parameter("map_frame", "map")
        self.declare_parameter(
            "camera_frame",
            "hikvision_camera_optical_frame",
        )
        self.declare_parameter("dictionary", "DICT_5X5_250")
        self.declare_parameter("tag_ids", [0])
        self.declare_parameter(
            "tag_map_poses_xyzrpy",
            [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        )
        self.declare_parameter(
            "robot_to_camera_xyzrpy",
            [
                0.0,
                0.0,
                0.0,
                -math.pi / 2.0,
                0.0,
                -math.pi / 2.0,
            ],
        )
        self.declare_parameter(
            "local_odometry_topic",
            "/state_estimation_local",
        )
        self.declare_parameter("required_observations", 2)
        self.declare_parameter("max_reprojection_error_px", 2.0)
        self.declare_parameter("min_marker_distance_m", 0.15)
        self.declare_parameter("max_marker_distance_m", 4.0)
        self.declare_parameter("max_observation_gap_sec", 0.40)
        self.declare_parameter("max_odometry_sync_error_sec", 0.25)
        self.declare_parameter("odometry_history_sec", 3.0)
        self.declare_parameter("max_candidate_spread_m", 0.25)
        self.declare_parameter("max_candidate_yaw_spread_deg", 8.0)
        self.declare_parameter("max_cross_marker_spread_m", 0.50)
        self.declare_parameter("max_cross_marker_yaw_spread_deg", 12.0)
        self.declare_parameter("reject_inconsistent_markers", True)
        self.declare_parameter("rearm_after_sec", 2.0)
        self.declare_parameter("min_publish_interval_sec", 10.0)
        # ArUco supplies the initial global prior.  Once NDT is localized,
        # Point-LIO odometry propagates that transform and another /initialpose
        # would unnecessarily drop localization_ready and stop navigation.
        self.declare_parameter("trigger_when_localized", False)
        self.declare_parameter("output_z", 0.0)
        self.declare_parameter("initial_xy_stddev", 0.30)
        self.declare_parameter("initial_yaw_stddev_deg", 10.0)
        self.declare_parameter("survey_tag_id", 0)
        self.declare_parameter("survey_max_age_sec", 1.0)

        self.enabled = bool(self.get_parameter("enabled").value)
        self.anchors_configured = bool(
            self.get_parameter("anchors_configured").value
        )
        self.camera_extrinsic_configured = bool(
            self.get_parameter("camera_extrinsic_configured").value
        )
        self.detections_topic = str(
            self.get_parameter("detections_topic").value
        )
        self.initial_pose_topic = str(
            self.get_parameter("initial_pose_topic").value
        )
        self.candidate_pose_topic = str(
            self.get_parameter("candidate_pose_topic").value
        )
        self.status_topic = str(
            self.get_parameter("status_topic").value
        )
        self.used_marker_ids_topic = str(
            self.get_parameter("used_marker_ids_topic").value
        )
        self.localization_ready_topic = str(
            self.get_parameter("localization_ready_topic").value
        )
        self.global_odometry_topic = str(
            self.get_parameter("global_odometry_topic").value
        )
        self.local_odometry_topic = str(
            self.get_parameter("local_odometry_topic").value
        )
        self.map_frame = str(self.get_parameter("map_frame").value)
        self.camera_frame = str(
            self.get_parameter("camera_frame").value
        )
        self.dictionary = str(
            self.get_parameter("dictionary").value
        ).upper()
        self.required_observations = int(
            self.get_parameter("required_observations").value
        )
        self.max_reprojection_error = float(
            self.get_parameter("max_reprojection_error_px").value
        )
        self.min_marker_distance = float(
            self.get_parameter("min_marker_distance_m").value
        )
        self.max_marker_distance = float(
            self.get_parameter("max_marker_distance_m").value
        )
        self.max_observation_gap = float(
            self.get_parameter("max_observation_gap_sec").value
        )
        self.max_odometry_sync_error = float(
            self.get_parameter("max_odometry_sync_error_sec").value
        )
        self.odometry_history = float(
            self.get_parameter("odometry_history_sec").value
        )
        self.max_candidate_spread = float(
            self.get_parameter("max_candidate_spread_m").value
        )
        self.max_candidate_yaw_spread = math.radians(float(
            self.get_parameter(
                "max_candidate_yaw_spread_deg"
            ).value
        ))
        self.max_cross_marker_spread = float(
            self.get_parameter("max_cross_marker_spread_m").value
        )
        self.max_cross_marker_yaw_spread = math.radians(float(
            self.get_parameter(
                "max_cross_marker_yaw_spread_deg"
            ).value
        ))
        self.reject_inconsistent_markers = bool(
            self.get_parameter("reject_inconsistent_markers").value
        )
        self.rearm_after = float(
            self.get_parameter("rearm_after_sec").value
        )
        self.min_publish_interval = float(
            self.get_parameter("min_publish_interval_sec").value
        )
        self.trigger_when_localized = bool(
            self.get_parameter("trigger_when_localized").value
        )
        self.output_z = float(self.get_parameter("output_z").value)
        self.initial_xy_variance = float(
            self.get_parameter("initial_xy_stddev").value
        ) ** 2
        self.initial_yaw_variance = math.radians(float(
            self.get_parameter("initial_yaw_stddev_deg").value
        )) ** 2
        self.survey_max_age = float(
            self.get_parameter("survey_max_age_sec").value
        )

        extrinsic = [
            float(value)
            for value in self.get_parameter(
                "robot_to_camera_xyzrpy"
            ).value
        ]
        if len(extrinsic) != 6:
            raise ValueError(
                "robot_to_camera_xyzrpy must contain 6 values"
            )
        self.robot_to_camera = matrix_from_xyzrpy(extrinsic)
        self.anchors = self._read_anchors()
        self.surveyed_anchors = dict(self.anchors)
        self._validate_limits()

        self.samples = {marker_id: [] for marker_id in self.anchors}
        self.armed = {marker_id: True for marker_id in self.anchors}
        self.last_seen = {}
        self.latest_marker_poses = {}
        self.last_publish_time = -math.inf
        self.localization_ready = False
        self.latest_global_odometry = None
        self.latest_global_odometry_time = -math.inf
        self.local_odometry = deque()
        self.last_status = None

        self.initial_pose_pub = self.create_publisher(
            PoseWithCovarianceStamped,
            self.initial_pose_topic,
            10,
        )
        self.candidate_pub = self.create_publisher(
            PoseStamped,
            self.candidate_pose_topic,
            10,
        )
        self.status_pub = self.create_publisher(
            String,
            self.status_topic,
            10,
        )
        self.used_marker_ids_pub = self.create_publisher(
            Int32MultiArray,
            self.used_marker_ids_topic,
            10,
        )
        self.detections_sub = self.create_subscription(
            ArucoDetectionArray,
            self.detections_topic,
            self.on_detections,
            10,
        )
        self.ready_sub = self.create_subscription(
            Bool,
            self.localization_ready_topic,
            self.on_localization_ready,
            10,
        )
        self.odometry_sub = self.create_subscription(
            Odometry,
            self.global_odometry_topic,
            self.on_global_odometry,
            10,
        )
        self.local_odometry_sub = self.create_subscription(
            Odometry,
            self.local_odometry_topic,
            self.on_local_odometry,
            50,
        )
        self.capture_service = self.create_service(
            Trigger,
            "/aruco_initial_pose/capture_anchor",
            self.on_capture_anchor,
        )

        if not self.enabled:
            self._set_status("DISABLED: automatic ArUco pose is off")
        elif not self.camera_extrinsic_configured:
            self._set_status(
                "CONFIG_ERROR: configure robot_to_camera_xyzrpy",
                warning=True,
            )
        elif not self.anchors_configured:
            self._set_status(
                "SURVEY_REQUIRED: manually localize once, then call "
                "/aruco_initial_pose/capture_anchor",
                warning=True,
            )
        else:
            self._set_status(
                "WAITING_FOR_MARKER: configured IDs=%s"
                % sorted(self.anchors)
            )

    def _read_anchors(self):
        """Read flattened marker map poses into transform matrices."""
        tag_ids = [
            int(value)
            for value in self.get_parameter("tag_ids").value
        ]
        poses = [
            float(value)
            for value in self.get_parameter(
                "tag_map_poses_xyzrpy"
            ).value
        ]
        if len(poses) != 6 * len(tag_ids):
            raise ValueError(
                "tag_map_poses_xyzrpy must have 6 values per tag_id"
            )
        if any(marker_id < 0 for marker_id in tag_ids):
            raise ValueError("tag_ids must be non-negative")
        if len(set(tag_ids)) != len(tag_ids):
            raise ValueError("tag_ids must be unique")
        return {
            marker_id: matrix_from_xyzrpy(
                poses[index * 6:(index + 1) * 6]
            )
            for index, marker_id in enumerate(tag_ids)
        }

    def _validate_limits(self):
        """Reject unsafe or internally inconsistent thresholds."""
        if self.required_observations < 2:
            raise ValueError("required_observations must be at least 2")
        if self.max_reprojection_error <= 0.0:
            raise ValueError(
                "max_reprojection_error_px must be positive"
            )
        if (
            self.min_marker_distance < 0.0
            or self.max_marker_distance <= self.min_marker_distance
        ):
            raise ValueError("marker distance limits are invalid")
        if (
            self.max_observation_gap <= 0.0
            or self.max_odometry_sync_error <= 0.0
            or self.odometry_history <= 0.0
            or self.max_candidate_spread <= 0.0
            or self.max_candidate_yaw_spread <= 0.0
            or self.max_cross_marker_spread <= 0.0
            or self.max_cross_marker_yaw_spread <= 0.0
            or self.rearm_after <= 0.0
            or self.min_publish_interval < 0.0
        ):
            raise ValueError("timing and stability limits must be positive")

    def _now_seconds(self):
        """Return the node clock as seconds."""
        return self.get_clock().now().nanoseconds * 1.0e-9

    def _set_status(self, text, warning=False):
        """Publish and log a status only when it changes."""
        if text == self.last_status:
            return
        self.last_status = text
        message = String()
        message.data = text
        self.status_pub.publish(message)
        if warning:
            self.get_logger().warning(text)
        else:
            self.get_logger().info(text)

    def on_localization_ready(self, message):
        """Cache whether the NDT localizer currently accepts navigation."""
        self.localization_ready = bool(message.data)

    def on_global_odometry(self, message):
        """Cache the current map-to-robot pose for landmark surveying."""
        self.latest_global_odometry = message
        self.latest_global_odometry_time = self._now_seconds()

    @staticmethod
    def _stamp_seconds(stamp):
        """Convert a ROS stamp to floating-point seconds."""
        return float(stamp.sec) + float(stamp.nanosec) * 1.0e-9

    def on_local_odometry(self, message):
        """Keep local poses so moving marker observations can be aligned."""
        stamp = self._stamp_seconds(message.header.stamp)
        if stamp <= 0.0:
            stamp = self._now_seconds()
        try:
            transform = matrix_from_pose(message.pose.pose)
        except ValueError:
            return
        self.local_odometry.append((stamp, transform))
        minimum_stamp = stamp - self.odometry_history
        while (
            len(self.local_odometry) > 1
            and self.local_odometry[0][0] < minimum_stamp
        ):
            self.local_odometry.popleft()

    def _local_pose_at(self, stamp):
        """Return the local robot pose closest to an image timestamp."""
        if not self.local_odometry:
            return None
        best = min(
            self.local_odometry,
            key=lambda item: abs(item[0] - stamp),
        )
        if abs(best[0] - stamp) > self.max_odometry_sync_error:
            return None
        return best[1]

    def _current_robot_pose(self, map_to_local_planar):
        """Propagate a filtered map-to-local transform to current time."""
        if not self.local_odometry:
            return None
        map_to_local = matrix_from_xyzrpy(
            [
                map_to_local_planar[0],
                map_to_local_planar[1],
                0.0,
                0.0,
                0.0,
                map_to_local_planar[2],
            ]
        )
        map_to_robot = map_to_local @ self.local_odometry[-1][1]
        return (
            float(map_to_robot[0, 3]),
            float(map_to_robot[1, 3]),
            normalize_angle(math.atan2(
                map_to_robot[1, 0],
                map_to_robot[0, 0],
            )),
        )

    def _rearm_missing_markers(self, now):
        """Re-arm a marker only after a real absence from the image."""
        for marker_id, seen_time in list(self.last_seen.items()):
            if (
                not self.armed.get(marker_id, True)
                and now - seen_time >= self.rearm_after
            ):
                self.armed[marker_id] = True
                self.samples.setdefault(marker_id, []).clear()
                self._set_status(
                    "REARMED: marker %d may trigger on next sighting"
                    % marker_id
                )

    def _valid_detection_transform(self, detection):
        """Validate one observation and return camera-to-marker."""
        if not detection.pose_valid:
            return None
        if detection.dictionary.upper() != self.dictionary:
            return None
        if (
            not math.isfinite(detection.reprojection_error)
            or detection.reprojection_error
            > self.max_reprojection_error
        ):
            return None
        try:
            transform = matrix_from_pose(detection.pose)
        except ValueError:
            return None
        distance = float(np.linalg.norm(transform[:3, 3]))
        if (
            distance < self.min_marker_distance
            or distance > self.max_marker_distance
        ):
            return None
        return transform

    def _append_candidate(self, marker_id, now, candidate):
        """Append a candidate, resetting on a large observation gap."""
        samples = self.samples.setdefault(marker_id, [])
        if samples and now - samples[-1][0] > self.max_observation_gap:
            samples.clear()
        samples.append((now, candidate[0], candidate[1], candidate[2]))
        if len(samples) > self.required_observations:
            del samples[:-self.required_observations]

    def _stable_mean(self, marker_id):
        """Return the mean candidate when the recent window is stable."""
        samples = self.samples.get(marker_id, [])
        if len(samples) < self.required_observations:
            return None
        xs = np.asarray([sample[1] for sample in samples])
        ys = np.asarray([sample[2] for sample in samples])
        yaws = np.asarray([sample[3] for sample in samples])
        mean_x = float(np.mean(xs))
        mean_y = float(np.mean(ys))
        mean_yaw = math.atan2(
            float(np.mean(np.sin(yaws))),
            float(np.mean(np.cos(yaws))),
        )
        translations = np.hypot(xs - mean_x, ys - mean_y)
        yaw_errors = np.abs([
            normalize_angle(value - mean_yaw)
            for value in yaws
        ])
        if (
            float(np.max(translations)) > self.max_candidate_spread
            or float(np.max(yaw_errors))
            > self.max_candidate_yaw_spread
        ):
            return None
        return mean_x, mean_y, mean_yaw

    def _pose_stamped(self, x, y, yaw):
        """Create the diagnostic planar candidate pose."""
        message = PoseStamped()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = self.map_frame
        message.pose.position.x = x
        message.pose.position.y = y
        message.pose.position.z = self.output_z
        message.pose.orientation.z = math.sin(yaw / 2.0)
        message.pose.orientation.w = math.cos(yaw / 2.0)
        return message

    def _publish_initial_pose(self, marker_ids, candidate):
        """Publish a standard /initialpose message for the NDT matcher."""
        x, y, yaw = candidate
        diagnostic = self._pose_stamped(x, y, yaw)
        self.candidate_pub.publish(diagnostic)

        message = PoseWithCovarianceStamped()
        message.header = diagnostic.header
        message.pose.pose = diagnostic.pose
        message.pose.covariance[0] = self.initial_xy_variance
        message.pose.covariance[7] = self.initial_xy_variance
        message.pose.covariance[35] = self.initial_yaw_variance
        self.initial_pose_pub.publish(message)
        self._set_status(
            "PUBLISHED: markers=%s x=%.3f y=%.3f yaw=%.2f deg; "
            "NDT verification started"
            % (list(marker_ids), x, y, math.degrees(yaw))
        )

    def on_detections(self, message):
        """Process a frame and publish at most one stable initial pose."""
        if not self.enabled or not self.camera_extrinsic_configured:
            return
        now = self._now_seconds()
        image_stamp = self._stamp_seconds(message.header.stamp)
        if image_stamp <= 0.0:
            image_stamp = now
        self._rearm_missing_markers(now)

        if (
            message.header.frame_id
            and message.header.frame_id != self.camera_frame
        ):
            self._set_status(
                "FRAME_ERROR: detections use %s, expected %s"
                % (message.header.frame_id, self.camera_frame),
                warning=True,
            )
            return

        valid_candidates = []
        for detection in message.detections:
            marker_id = int(detection.id)
            if marker_id in self.anchors:
                self.last_seen[marker_id] = now
            transform = self._valid_detection_transform(detection)
            if transform is None:
                continue

            self.latest_marker_poses[marker_id] = (now, transform)
            if (
                not self.anchors_configured
                or marker_id not in self.anchors
            ):
                continue
            if not self.armed.get(marker_id, True):
                continue

            map_to_robot = robot_transform_from_marker(
                self.anchors[marker_id],
                transform,
                self.robot_to_camera,
            )
            local_to_robot = self._local_pose_at(image_stamp)
            if local_to_robot is None:
                self._set_status(
                    "WAITING_FOR_ODOMETRY_SYNC: image stamp %.3f"
                    % image_stamp,
                    warning=True,
                )
                continue
            map_to_local = map_to_robot @ np.linalg.inv(
                local_to_robot
            )
            compensated = (
                float(map_to_local[0, 3]),
                float(map_to_local[1, 3]),
                normalize_angle(math.atan2(
                    map_to_local[1, 0],
                    map_to_local[0, 0],
                )),
            )
            self._append_candidate(marker_id, now, compensated)
            stable = self._stable_mean(marker_id)
            if stable is not None:
                current_pose = self._current_robot_pose(stable)
                if current_pose is None:
                    continue
                valid_candidates.append(
                    (
                        float(detection.reprojection_error),
                        marker_id,
                        current_pose,
                    )
                )
            else:
                self._set_status(
                    "COLLECTING: marker=%d stable_frames=%d/%d"
                    % (
                        marker_id,
                        len(self.samples[marker_id]),
                        self.required_observations,
                    )
                )

        if not valid_candidates:
            return
        valid_candidates.sort(key=lambda item: item[0])
        (
            candidate,
            marker_ids,
            consistent,
            translation_spread,
            yaw_spread,
        ) = fuse_marker_candidates(
            valid_candidates,
            self.max_cross_marker_spread,
            self.max_cross_marker_yaw_spread,
        )
        if not consistent and self.reject_inconsistent_markers:
            used_ids = Int32MultiArray()
            used_ids.data = list(marker_ids)
            self.used_marker_ids_pub.publish(used_ids)
            self._set_status(
                "MULTI_MARKER_CONFLICT: ids=%s spread=%.3f m "
                "yaw_spread=%.2f deg; correction rejected"
                % (
                    list(marker_ids),
                    translation_spread,
                    math.degrees(yaw_spread),
                ),
                warning=True,
            )
            for marker_id in marker_ids:
                self.samples.setdefault(marker_id, []).clear()
            return
        if not consistent:
            _, marker_id, candidate = valid_candidates[0]
            marker_ids = (marker_id,)
        used_ids = Int32MultiArray()
        used_ids.data = list(marker_ids)
        self.used_marker_ids_pub.publish(used_ids)
        self.candidate_pub.publish(self._pose_stamped(*candidate))

        if not any(self.armed.get(marker_id, True) for marker_id in marker_ids):
            return
        if (
            self.localization_ready
            and not self.trigger_when_localized
        ):
            self._set_status(
                "IGNORED_LOCALIZED: markers %s are stable"
                % list(marker_ids)
            )
            return
        if now - self.last_publish_time < self.min_publish_interval:
            return

        self._publish_initial_pose(marker_ids, candidate)
        self.last_publish_time = now
        for visible_id, seen_time in self.last_seen.items():
            if now - seen_time < self.rearm_after:
                self.armed[visible_id] = False
                self.samples.setdefault(visible_id, []).clear()

    def on_capture_anchor(self, request, response):
        """Accumulate surveyed landmarks and return the complete YAML."""
        del request
        now = self._now_seconds()
        survey_tag_id = int(
            self.get_parameter("survey_tag_id").value
        )
        if survey_tag_id < 0:
            response.success = False
            response.message = "survey_tag_id must be non-negative."
            return response
        if not self.camera_extrinsic_configured:
            response.success = False
            response.message = (
                "Configure robot_to_camera_xyzrpy before surveying."
            )
            return response
        if not self.localization_ready:
            response.success = False
            response.message = (
                "NDT is not LOCALIZED; manually localize first."
            )
            return response
        if (
            self.latest_global_odometry is None
            or now - self.latest_global_odometry_time
            > self.survey_max_age
        ):
            response.success = False
            response.message = "No fresh /state_estimation odometry."
            return response
        observation = self.latest_marker_poses.get(survey_tag_id)
        if (
            observation is None
            or now - observation[0] > self.survey_max_age
        ):
            response.success = False
            response.message = (
                "ArUco ID %d is not currently visible."
                % survey_tag_id
            )
            return response

        map_to_robot = matrix_from_pose(
            self.latest_global_odometry.pose.pose
        )
        map_to_marker = (
            map_to_robot
            @ self.robot_to_camera
            @ observation[1]
        )
        self.surveyed_anchors[survey_tag_id] = map_to_marker
        response.success = True
        response.message = (
            "Copy into aruco_initial_pose.yaml:\n"
            + format_anchor_yaml(self.surveyed_anchors)
        )
        self._set_status(
            "SURVEY_COMPLETE: captured marker %d; accumulated IDs=%s"
            % (survey_tag_id, sorted(self.surveyed_anchors))
        )
        return response


def main(args=None):
    """Run the ArUco-to-initial-pose node."""
    rclpy.init(args=args)
    node = None
    try:
        node = ArucoInitialPoseNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

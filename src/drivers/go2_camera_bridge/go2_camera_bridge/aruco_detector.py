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

"""Detect ArUco markers in a synchronized ROS 2 camera stream."""

import array
import math
import json

from aruco_msgs.msg import ArucoDetection, ArucoDetectionArray
import cv2
from geometry_msgs.msg import Point, Pose, PoseArray, TransformStamped
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import TransformBroadcaster


def rotation_matrix_to_quaternion(matrix):
    """Convert a 3x3 rotation matrix to an (x, y, z, w) quaternion."""
    trace = float(np.trace(matrix))
    if trace > 0.0:
        scale = math.sqrt(trace + 1.0) * 2.0
        return (
            (matrix[2, 1] - matrix[1, 2]) / scale,
            (matrix[0, 2] - matrix[2, 0]) / scale,
            (matrix[1, 0] - matrix[0, 1]) / scale,
            0.25 * scale,
        )

    diagonal = np.diag(matrix)
    index = int(np.argmax(diagonal))
    if index == 0:
        scale = math.sqrt(
            1.0 + matrix[0, 0] - matrix[1, 1] - matrix[2, 2]
        ) * 2.0
        quaternion = (
            0.25 * scale,
            (matrix[0, 1] + matrix[1, 0]) / scale,
            (matrix[0, 2] + matrix[2, 0]) / scale,
            (matrix[2, 1] - matrix[1, 2]) / scale,
        )
    elif index == 1:
        scale = math.sqrt(
            1.0 + matrix[1, 1] - matrix[0, 0] - matrix[2, 2]
        ) * 2.0
        quaternion = (
            (matrix[0, 1] + matrix[1, 0]) / scale,
            0.25 * scale,
            (matrix[1, 2] + matrix[2, 1]) / scale,
            (matrix[0, 2] - matrix[2, 0]) / scale,
        )
    else:
        scale = math.sqrt(
            1.0 + matrix[2, 2] - matrix[0, 0] - matrix[1, 1]
        ) * 2.0
        quaternion = (
            (matrix[0, 2] + matrix[2, 0]) / scale,
            (matrix[1, 2] + matrix[2, 1]) / scale,
            0.25 * scale,
            (matrix[1, 0] - matrix[0, 1]) / scale,
        )

    norm = math.sqrt(sum(value * value for value in quaternion))
    return tuple(value / norm for value in quaternion)


class ArucoDetectorNode(Node):
    """Publish IDs, image corners, poses, TF, and an annotated image."""

    def __init__(self):
        """Create the OpenCV detector and ROS interfaces."""
        super().__init__("aruco_detector")

        self.declare_parameter("dictionary", "DICT_4X4_50")
        self.declare_parameter("marker_size", 0.033)
        self.declare_parameter("marker_sizes_by_id_json", "{}")
        self.declare_parameter("require_known_marker_size", False)
        self.marker_sizes = json.loads(self.get_parameter("marker_sizes_by_id_json").value)
        self.strict_sizes = self.get_parameter("require_known_marker_size").value
        if (not isinstance(self.marker_sizes, dict) or any(
                not str(key).isdigit() or not isinstance(value, (float, int)) or isinstance(value, bool)
                or not math.isfinite(value) or value <= 0 for key, value in self.marker_sizes.items())):
            raise ValueError('marker_sizes_by_id_json必须为非负ID到正米制边长的映射')
        self.marker_sizes = {int(key): value for key, value in self.marker_sizes.items()}
        self.declare_parameter("image_topic", "/hikvision_camera/image_raw")
        self.declare_parameter(
            "camera_info_topic",
            "/hikvision_camera/camera_info",
        )
        self.declare_parameter(
            "detections_topic",
            "/aruco/detections",
        )
        self.declare_parameter("poses_topic", "/aruco/poses")
        self.declare_parameter(
            "debug_image_topic",
            "/aruco/debug_image",
        )
        self.declare_parameter("publish_debug_image", True)
        self.declare_parameter("publish_tf", True)
        self.declare_parameter("tf_prefix", "aruco_")
        self.declare_parameter("corner_refinement", True)
        self.declare_parameter("axis_length", 0.030)

        self.dictionary_name = str(
            self.get_parameter("dictionary").value
        )
        self.marker_size = float(
            self.get_parameter("marker_size").value
        )
        self.image_topic = str(
            self.get_parameter("image_topic").value
        )
        self.camera_info_topic = str(
            self.get_parameter("camera_info_topic").value
        )
        self.detections_topic = str(
            self.get_parameter("detections_topic").value
        )
        self.poses_topic = str(
            self.get_parameter("poses_topic").value
        )
        self.debug_image_topic = str(
            self.get_parameter("debug_image_topic").value
        )
        self.publish_debug_image = bool(
            self.get_parameter("publish_debug_image").value
        )
        self.publish_tf = bool(
            self.get_parameter("publish_tf").value
        )
        self.tf_prefix = str(
            self.get_parameter("tf_prefix").value
        )
        self.corner_refinement = bool(
            self.get_parameter("corner_refinement").value
        )
        self.axis_length = float(
            self.get_parameter("axis_length").value
        )

        self._validate_parameters()
        self._create_detector()

        self.camera_matrix = None
        self.distortion = None
        self.calibration_frame = None
        self.calibration_size = None
        self.last_detected_ids = None
        self.warned_missing_camera_info = False

        self.detection_pub = self.create_publisher(
            ArucoDetectionArray,
            self.detections_topic,
            10,
        )
        self.pose_pub = self.create_publisher(
            PoseArray,
            self.poses_topic,
            10,
        )
        if self.publish_debug_image:
            self.debug_pub = self.create_publisher(
                Image,
                self.debug_image_topic,
                qos_profile_sensor_data,
            )
        else:
            self.debug_pub = None

        self.tf_broadcaster = (
            TransformBroadcaster(self) if self.publish_tf else None
        )
        self.camera_info_sub = self.create_subscription(
            CameraInfo,
            self.camera_info_topic,
            self.on_camera_info,
            qos_profile_sensor_data,
        )
        self.image_sub = self.create_subscription(
            Image,
            self.image_topic,
            self.on_image,
            qos_profile_sensor_data,
        )

        self.get_logger().info(
            "ArUco detector ready: dictionary=%s, marker_size=%.3f m, "
            "image=%s, detections=%s"
            % (
                self.dictionary_name,
                self.marker_size,
                self.image_topic,
                self.detections_topic,
            )
        )

    def _validate_parameters(self):
        """Reject parameters that cannot produce a valid detection."""
        if self.marker_size <= 0.0:
            raise ValueError("marker_size must be positive")
        if self.axis_length <= 0.0:
            raise ValueError("axis_length must be positive")
        if not self.tf_prefix:
            raise ValueError("tf_prefix must not be empty")

    def _create_detector(self):
        """Create a detector compatible with OpenCV 4 and OpenCV 5."""
        dictionary_name = self.dictionary_name.upper()
        if not dictionary_name.startswith("DICT_"):
            dictionary_name = "DICT_" + dictionary_name
        if not hasattr(cv2.aruco, dictionary_name):
            available = sorted(
                name
                for name in dir(cv2.aruco)
                if name.startswith("DICT_")
            )
            raise ValueError(
                "Unknown ArUco dictionary '%s'. Available: %s"
                % (self.dictionary_name, ", ".join(available))
            )

        dictionary_id = getattr(cv2.aruco, dictionary_name)
        self.dictionary_name = dictionary_name
        self.dictionary = cv2.aruco.getPredefinedDictionary(
            dictionary_id
        )
        if hasattr(cv2.aruco, "DetectorParameters"):
            self.detector_parameters = cv2.aruco.DetectorParameters()
        else:
            self.detector_parameters = (
                cv2.aruco.DetectorParameters_create()
            )
        if self.corner_refinement:
            self.detector_parameters.cornerRefinementMethod = (
                cv2.aruco.CORNER_REFINE_SUBPIX
            )

        if hasattr(cv2.aruco, "ArucoDetector"):
            self.detector = cv2.aruco.ArucoDetector(
                self.dictionary,
                self.detector_parameters,
            )
        else:
            self.detector = None

    def on_camera_info(self, message):
        """Cache the most recent intrinsic matrix and distortion model."""
        matrix = np.asarray(message.k, dtype=np.float64).reshape(3, 3)
        self.camera_matrix = self.distortion = None
        distortion = np.asarray(message.d, dtype=np.float64)
        if (matrix[0, 0] <= 0.0 or matrix[1, 1] <= 0.0 or
                not np.all(np.isfinite(matrix)) or not np.all(np.isfinite(distortion)) or
                not message.header.frame_id or message.width <= 0 or message.height <= 0 or
                message.distortion_model not in ('plumb_bob', 'rational_polynomial')):
            self.camera_matrix = None
            self.distortion = None
            return
        self.camera_matrix = matrix
        self.distortion = distortion
        self.calibration_frame = message.header.frame_id
        self.calibration_size = (message.width, message.height)

    def _decode_image(self, message):
        """Return grayscale and writable BGR views of a ROS Image."""
        height = int(message.height)
        width = int(message.width)
        encoding = message.encoding.lower()
        data = np.frombuffer(message.data, dtype=np.uint8)

        if encoding in ("mono8", "8uc1"):
            rows = data.reshape(height, int(message.step))
            gray = rows[:, :width].copy()
            return gray, cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)

        if encoding in ("bgr8", "rgb8"):
            rows = data.reshape(height, int(message.step))
            colour = rows[:, : width * 3].reshape(height, width, 3).copy()
            if encoding == "rgb8":
                colour = cv2.cvtColor(colour, cv2.COLOR_RGB2BGR)
            gray = cv2.cvtColor(colour, cv2.COLOR_BGR2GRAY)
            return gray, colour

        raise ValueError(
            "Unsupported image encoding '%s'; use mono8, bgr8, or rgb8"
            % message.encoding
        )

    def _detect(self, gray):
        """Detect markers with the active OpenCV API."""
        if self.detector is not None:
            return self.detector.detectMarkers(gray)
        return cv2.aruco.detectMarkers(
            gray,
            self.dictionary,
            parameters=self.detector_parameters,
        )

    def _estimate_pose(self, image_corners, marker_size):
        """Estimate one square marker pose and reprojection error."""
        half = marker_size / 2.0
        object_points = np.array(
            [
                [-half, half, 0.0],
                [half, half, 0.0],
                [half, -half, 0.0],
                [-half, -half, 0.0],
            ],
            dtype=np.float64,
        )
        success, rotation_vector, translation_vector = cv2.solvePnP(
            object_points,
            image_corners.astype(np.float64),
            self.camera_matrix,
            self.distortion,
            flags=cv2.SOLVEPNP_IPPE_SQUARE,
        )
        if not success:
            return None

        projected, _ = cv2.projectPoints(
            object_points,
            rotation_vector,
            translation_vector,
            self.camera_matrix,
            self.distortion,
        )
        projected = projected.reshape(4, 2)
        error = float(
            np.sqrt(np.mean(np.sum(
                (projected - image_corners) ** 2,
                axis=1,
            )))
        )

        rotation_matrix, _ = cv2.Rodrigues(rotation_vector)
        quaternion = rotation_matrix_to_quaternion(rotation_matrix)
        return (
            translation_vector.reshape(3),
            quaternion,
            error,
            rotation_vector,
        )

    @staticmethod
    def _pose_message(translation, quaternion):
        """Build a Pose message from numeric translation and quaternion."""
        pose = Pose()
        pose.position.x = float(translation[0])
        pose.position.y = float(translation[1])
        pose.position.z = float(translation[2])
        pose.orientation.x = float(quaternion[0])
        pose.orientation.y = float(quaternion[1])
        pose.orientation.z = float(quaternion[2])
        pose.orientation.w = float(quaternion[3])
        return pose

    def _broadcast_transform(self, header, marker_id, pose):
        """Broadcast a camera-to-marker transform."""
        transform = TransformStamped()
        transform.header = header
        transform.child_frame_id = "%s%d" % (
            self.tf_prefix,
            marker_id,
        )
        transform.transform.translation.x = pose.position.x
        transform.transform.translation.y = pose.position.y
        transform.transform.translation.z = pose.position.z
        transform.transform.rotation = pose.orientation
        self.tf_broadcaster.sendTransform(transform)

    @staticmethod
    def _debug_image_message(image, header):
        """Create a bgr8 Image message from a contiguous NumPy array."""
        image = np.ascontiguousarray(image, dtype=np.uint8)
        message = Image()
        message.header = header
        message.height = image.shape[0]
        message.width = image.shape[1]
        message.encoding = "bgr8"
        message.is_bigendian = 0
        message.step = image.shape[1] * 3
        message.data = array.array('B', image.tobytes())
        return message

    def on_image(self, image_message):
        """Run detection and publish all outputs for one image."""
        try:
            gray, debug_image = self._decode_image(image_message)
            corners, ids, _ = self._detect(gray)
        except Exception as error:  # noqa: B902
            self.get_logger().error(
                "ArUco image processing failed: %s: %s"
                % (type(error).__name__, error)
            )
            return

        detection_array = ArucoDetectionArray()
        detection_array.header = image_message.header
        pose_array = PoseArray()
        pose_array.header = image_message.header

        detected_ids = []
        if ids is not None:
            ids = ids.reshape(-1)
            cv2.aruco.drawDetectedMarkers(debug_image, corners, ids)

            for marker_id_raw, marker_corners_raw in zip(ids, corners):
                marker_id = int(marker_id_raw)
                marker_corners = marker_corners_raw.reshape(4, 2)
                detected_ids.append(marker_id)

                detection = ArucoDetection()
                detection.id = marker_id
                detection.dictionary = self.dictionary_name
                marker_size = self.marker_sizes.get(marker_id, 0.0 if self.strict_sizes else self.marker_size)
                detection.marker_size = marker_size
                center = np.mean(marker_corners, axis=0)
                detection.center = Point(
                    x=float(center[0]),
                    y=float(center[1]),
                    z=0.0,
                )
                detection.corners = [
                    Point(x=float(point[0]), y=float(point[1]), z=0.0)
                    for point in marker_corners
                ]
                detection.pose.orientation.w = 1.0
                detection.pose_valid = False
                detection.reprojection_error = -1.0

                if (self.camera_matrix is not None and marker_size > 0 and
                        image_message.header.frame_id == self.calibration_frame and
                        (image_message.width, image_message.height) == self.calibration_size):
                    pose_result = self._estimate_pose(marker_corners, marker_size)
                    if pose_result is not None:
                        translation, quaternion, error, rotation = (
                            pose_result
                        )
                        detection.pose = self._pose_message(
                            translation,
                            quaternion,
                        )
                        detection.pose_valid = True
                        detection.reprojection_error = error
                        pose_array.poses.append(detection.pose)
                        if self.tf_broadcaster is not None:
                            self._broadcast_transform(
                                image_message.header,
                                marker_id,
                                detection.pose,
                            )
                        if self.debug_pub is not None:
                            cv2.drawFrameAxes(
                                debug_image,
                                self.camera_matrix,
                                self.distortion,
                                rotation,
                                translation.reshape(3, 1),
                                self.axis_length,
                            )
                elif not self.warned_missing_camera_info:
                    self.get_logger().warning(
                        "No valid CameraInfo yet; publishing IDs and "
                        "corners without poses"
                    )
                    self.warned_missing_camera_info = True

                detection_array.detections.append(detection)

        self.detection_pub.publish(detection_array)
        self.pose_pub.publish(pose_array)
        if self.debug_pub is not None:
            self.debug_pub.publish(
                self._debug_image_message(
                    debug_image,
                    image_message.header,
                )
            )

        detected_ids.sort()
        current_ids = tuple(detected_ids)
        if current_ids != self.last_detected_ids:
            if current_ids:
                self.get_logger().info(
                    "Detected ArUco marker IDs: %s"
                    % ", ".join(str(value) for value in current_ids)
                )
            elif self.last_detected_ids:
                self.get_logger().info("ArUco markers no longer visible")
            self.last_detected_ids = current_ids


def main(args=None):
    """Run the ArUco detector node."""
    rclpy.init(args=args)
    node = None
    try:
        node = ArucoDetectorNode()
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

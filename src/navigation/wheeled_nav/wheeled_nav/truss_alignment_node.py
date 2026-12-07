"""Preview truss parking errors; publishes poses/status, never velocity."""
import json
import math
import time
from pathlib import Path
import numpy as np
import yaml
import rclpy
from rclpy.node import Node
from aruco_msgs.msg import ArucoDetectionArray
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
from go2_camera_bridge.aruco_initial_pose import matrix_from_pose, matrix_from_xyzrpy
from go2_camera_bridge.aruco_detector import rotation_matrix_to_quaternion
from .truss_geometry import target_from_markers


class TrussAlignment(Node):
    def __init__(self):
        super().__init__('truss_alignment_preview')
        path = self.declare_parameter('config_path', '').value
        self.config = yaml.safe_load(Path(path).read_text())
        self.pose_pub = self.create_publisher(PoseStamped, '/truss_alignment/target_pose', 2)
        self.status_pub = self.create_publisher(String, '/truss_alignment/status', 2)
        self.create_subscription(ArucoDetectionArray, '/truss/detections', self.observe, 2)
        self.nav_state = 'UNKNOWN'
        self.create_subscription(String, '/hybrid_astar/tracking_status', self.navigation, 2)
        self.last = 0.
        self.timer = self.create_timer(.2, self.check_stale)
        self.status('WAIT_IMAGE')

    def status(self, state, **data):
        self.status_pub.publish(String(data=json.dumps(dict(
            state=state, navigation_state=self.nav_state, motion_enabled=False, **data))))

    def navigation(self, msg):
        try:
            self.nav_state = json.loads(msg.data).get('state', 'UNKNOWN')
        except (ValueError, AttributeError):
            self.nav_state = 'UNKNOWN'

    def check_stale(self):
        if time.monotonic()-self.last > self.config['observation_timeout']:
            self.status('WAIT_FRESH_MARKERS')

    def observe(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9
        age = self.get_clock().now().nanoseconds*1e-9-stamp
        if (msg.header.frame_id != 'truss_camera_optical' or
                not 0 <= age <= self.config['observation_timeout']):
            return
        c = self.config
        observations = {}
        visible = [d.id for d in msg.detections]
        for d in msg.detections:
            if (d.id not in c['marker_xyzrpy'] or not d.pose_valid or
                    d.dictionary != c['dictionary'] or
                    abs(d.marker_size-c['marker_size']) > 1e-6 or
                    not math.isfinite(d.reprojection_error) or
                    not 0 <= d.reprojection_error <= c['max_reprojection_error']):
                continue
            if d.id in observations:
                self.status('DUPLICATE_TARGET_ID', visible_ids=visible)
                return
            try:
                transform = matrix_from_pose(d.pose)
                if transform[2, 3] > 0:
                    observations[d.id] = transform
            except ValueError:
                continue
        self.last = time.monotonic()
        missing = [k for k in ('front_extent', 'body_from_camera_xyzrpy') if c[k] is None]
        anchors = {int(i): matrix_from_xyzrpy(p) for i, p in c['marker_xyzrpy'].items() if p is not None}
        if not anchors:
            missing.append('marker_xyzrpy')
        if missing:
            self.status('WAIT_GEOMETRY', visible_ids=visible, valid_ids=list(observations), missing=missing)
            return
        try:
            target, ids = target_from_markers(observations, anchors,
                matrix_from_xyzrpy(c['body_from_camera_xyzrpy']), c['front_extent'], c['clearance'])
        except ValueError as e:
            self.status('NO_TARGET_POSE', visible_ids=visible, reason=str(e))
            return
        pose = PoseStamped()
        pose.header = msg.header
        pose.header.frame_id = 'vehicle'
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = map(float, target[:3, 3])
        q = rotation_matrix_to_quaternion(target[:3, :3])
        pose.pose.orientation.x, pose.pose.orientation.y, pose.pose.orientation.z, pose.pose.orientation.w = map(float, q)
        self.pose_pub.publish(pose)
        self.status('TARGET_COMPUTED', marker_ids=ids,
            forward_error_m=float(target[0, 3]), left_error_m=float(target[1, 3]),
            yaw_error_deg=math.degrees(math.atan2(target[1, 0], target[0, 0])))


def main():
    rclpy.init()
    node = TrussAlignment()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

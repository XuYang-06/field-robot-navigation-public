"""Run with the truss overlay sourced, in an unused ROS_DOMAIN_ID."""
import json
import math
from pathlib import Path
import time
import unittest
import numpy as np


class TrussRosTest(unittest.TestCase):
    def test_missing_geometry_and_metric_target_and_stale_observation(self):
        import rclpy
        from rclpy.node import Node
        from aruco_msgs.msg import ArucoDetection, ArucoDetectionArray
        from geometry_msgs.msg import PoseStamped
        from std_msgs.msg import String
        from go2_camera_bridge.aruco_detector import ArucoDetectorNode, rotation_matrix_to_quaternion
        from go2_camera_bridge.aruco_initial_pose import matrix_from_xyzrpy
        from wheeled_nav.truss_alignment_node import TrussAlignment

        config = Path(__file__).resolve().parents[1]/'config/truss_alignment.yaml'
        rclpy.init(args=['--ros-args', '-p', 'config_path:='+str(config)])
        node = TrussAlignment()
        probe = Node('truss_test_probe')
        states, targets = [], []
        probe.create_subscription(String, '/truss_alignment/status',
                                  lambda m: states.append(json.loads(m.data)), 10)
        probe.create_subscription(PoseStamped, '/truss_alignment/target_pose', targets.append, 10)
        pub = probe.create_publisher(ArucoDetectionArray, '/truss/detections', 2)

        def spin(seconds):
            until = time.monotonic()+seconds
            while time.monotonic() < until:
                rclpy.spin_once(node, timeout_sec=.01)
                rclpy.spin_once(probe, timeout_sec=.01)

        def send(observed):
            msg = ArucoDetectionArray()
            msg.header.stamp = probe.get_clock().now().to_msg()
            msg.header.frame_id = 'truss_camera_optical'
            d = ArucoDetection()
            d.id, d.dictionary, d.marker_size = 2, 'DICT_4X4_50', .022
            d.pose_valid, d.reprojection_error = True, .2
            d.pose.position.x, d.pose.position.y, d.pose.position.z = map(float, observed[:3, 3])
            q = rotation_matrix_to_quaternion(observed[:3, :3])
            d.pose.orientation.x, d.pose.orientation.y, d.pose.orientation.z, d.pose.orientation.w = map(float, q)
            msg.detections = [d]
            pub.publish(msg)
            return msg

        try:
            from std_msgs.msg import Header
            pixels = np.arange(18, dtype=np.uint8).reshape(2, 3, 3)
            debug = ArucoDetectorNode._debug_image_message(pixels, Header())
            self.assertEqual((debug.height, debug.width, debug.step), (2, 3, 9))
            self.assertEqual(bytes(debug.data), pixels.tobytes())
            spin(.5)
            dummy = np.eye(4); dummy[2, 3] = 1.
            for _ in range(3):
                send(dummy); spin(.05)
            self.assertTrue(any(s['state']=='WAIT_GEOMETRY' for s in states))
            self.assertEqual(targets, [])
            node.config['body_from_camera_xyzrpy'] = [.17, .08, .6, -math.pi/2, 0., -math.pi/2]
            node.config['front_extent'] = .29
            node.config['marker_xyzrpy'] = {2: [0., .3, .5, 0., 0., 0.]}
            bc = matrix_from_xyzrpy(node.config['body_from_camera_xyzrpy'])
            bt = matrix_from_xyzrpy([1.3, .2, 0., 0., 0., math.pi])
            tm = matrix_from_xyzrpy(node.config['marker_xyzrpy'][2])
            observed = np.linalg.inv(bc) @ bt @ tm
            for _ in range(3):
                msg = send(observed); spin(.05)
            self.assertTrue(targets)
            self.assertAlmostEqual(targets[-1].pose.position.x, .91, places=5)
            self.assertAlmostEqual(targets[-1].pose.position.y, .2, places=5)
            self.assertEqual(targets[-1].header.frame_id, 'vehicle')
            count = len(targets)
            spin(.6)
            msg.header.stamp.sec -= 10
            pub.publish(msg); spin(.1)
            self.assertEqual(len(targets), count)
            self.assertEqual(states[-1]['state'], 'WAIT_FRESH_MARKERS')
            for topic in ['/wheeled_nav/cmd_vel_raw', '/wheeled_nav/cmd_vel']:
                self.assertEqual(probe.count_publishers(topic), 0)
        finally:
            node.destroy_node(); probe.destroy_node(); rclpy.shutdown()


if __name__ == '__main__':
    unittest.main()

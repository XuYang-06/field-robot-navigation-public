#!/usr/bin/env python3
"""Installation viewer only: Livox raw acceleration is in g, not m/s^2."""
from collections import deque
import math
import sys
import time
import numpy as np

G = 9.80665

def level_quaternion(acc):
    a = np.asarray(acc, dtype=float)
    norm = np.linalg.norm(a)
    if a.shape != (3,) or not np.isfinite(a).all() or norm < 1e-6:
        raise ValueError('invalid acceleration')
    up = a / norm
    q = np.array([-up[1], up[0], 0., 1. + up[2]])
    if np.linalg.norm(q) < 1e-6:
        return up, np.array([1., 0., 0., 0.])
    return up, q / np.linalg.norm(q)

def self_test():
    for a in ([0, 0, 1], [0, 0, -1], [1, 0, 0], [-.7, .3, .2]):
        up, q = level_quaternion(a)
        x, y, z, w = q
        actual = [2*(x*z+w*y), 2*(y*z-w*x), 1-2*(x*x+y*y)]
        assert np.allclose(actual, up)
        assert np.isclose(np.linalg.norm(q), 1)
    try:
        level_quaternion([0, 0, 0])
    except ValueError:
        pass
    else:
        raise AssertionError('zero acceleration accepted')
    assert np.isclose(np.linalg.norm(np.array([0, 0, 1])*G), 9.80665)
    print('Gravity display self-check passed')

if __name__ == '__main__' and '--self-test' in sys.argv:
    self_test()
    raise SystemExit(0)

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from geometry_msgs.msg import Point, TransformStamped
from visualization_msgs.msg import Marker, MarkerArray
from tf2_ros import TransformBroadcaster

class GravityView(Node):
    def __init__(self):
        super().__init__('calib_gravity_view')
        self.samples = deque(maxlen=100)
        self.last = None
        self.received = 0.
        self.tf = TransformBroadcaster(self)
        self.pub = self.create_publisher(MarkerArray, '/calib/gravity_markers', 2)
        self.sub = self.create_subscription(Imu, '/livox/imu', self.receive, qos_profile_sensor_data)
        self.timer = self.create_timer(.05, self.publish)

    def receive(self, msg):
        a, w = msg.linear_acceleration, msg.angular_velocity
        row = [a.x, a.y, a.z, w.x, w.y, w.z]
        if msg.header.frame_id.lstrip('/') != 'livox_frame' or not np.isfinite(row).all():
            return
        if not .1 < np.linalg.norm(row[:3]) < 3:
            return
        self.samples.append(row)
        self.last = msg
        self.received = time.monotonic()

    def marker(self, ident, kind, colour):
        m = Marker()
        m.header.frame_id = 'livox_frame'
        m.ns = 'installation_gravity'
        m.id, m.type, m.action = ident, kind, Marker.ADD
        m.pose.orientation.w = 1.
        m.color.r, m.color.g, m.color.b, m.color.a = colour
        m.lifetime.sec = 1
        return m

    def publish(self):
        if self.last is None or time.monotonic()-self.received > .5:
            return
        data = np.asarray(self.samples)
        acc = data[:, :3].mean(axis=0)
        up, q = level_quaternion(acc)
        tf = TransformStamped()
        tf.header = self.last.header
        tf.header.frame_id = 'livox_frame'
        tf.child_frame_id = 'calib_gravity_level'
        tf.transform.rotation.x, tf.transform.rotation.y, tf.transform.rotation.z, tf.transform.rotation.w = map(float, q)
        self.tf.sendTransform(tf)
        markers = []
        for ident, direction, length, colour in [
                (0, -up, 1., (1., .15, .1, 1.)),
                (1, up, .7, (0., 1., 1., 1.))]:
            m = self.marker(ident, Marker.ARROW, colour)
            m.points = [Point(), Point(x=float(direction[0]*length), y=float(direction[1]*length), z=float(direction[2]*length))]
            m.scale.x, m.scale.y, m.scale.z = .045, .10, .16
            markers.append(m)
        moving = (np.linalg.norm(data[:, 3:], axis=1).mean() > .10 or
                  np.linalg.norm(data[:, :3].std(axis=0)) > .04 or
                  abs(np.linalg.norm(acc)-1.) > .10)
        text = self.marker(2, Marker.TEXT_VIEW_FACING, (1., 1., 1., 1.))
        text.pose.position.x, text.pose.position.y, text.pose.position.z = map(float, up*1.1)
        text.scale.z = .14
        values = acc*G
        text.text = ('Accel [m/s^2]: x=%+.2f y=%+.2f z=%+.2f\n|a|=%.2f |w|=%.2f rad/s\n'
                     'RED: gravity down (-a at rest)  CYAN: accel up\n%s\nGrid: level through sensor, NOT measured floor') % (
                         *values, np.linalg.norm(values), np.linalg.norm(data[:, 3:], axis=1).mean(),
                         'MOVING - gravity direction approximate' if moving else 'STILL - gravity reference')
        markers.append(text)
        self.pub.publish(MarkerArray(markers=markers))

def main():
    rclpy.init()
    node = GravityView()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()

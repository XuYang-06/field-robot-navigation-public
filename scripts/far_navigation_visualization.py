"""Shared map visualization, independent of ROS nodes and navigation state.

Message constructors and publish functions are supplied by the caller. This
keeps the inline and separate-process renderers identical and permits geometry
and reset tests without creating any DDS participant.
"""
import copy
import math
from collections import deque

import numpy as np


class FarNavigationVisualization:
    def __init__(self, messages, height, offset_x, offset_y, radius,
                 publish_path, publish_robot, publish_grid):
        self.messages = messages
        self.height, self.offset_x, self.offset_y, self.radius = height, offset_x, offset_y, radius
        self.publish_path, self.publish_robot, self.publish_grid = publish_path, publish_robot, publish_grid
        self.pose_z = 0.
        self.trajectory = deque(maxlen=3000)
        self.last_trajectory_time = self.last_grid_time = 0.

    def on_odometry(self, msg, now):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        if msg.header.frame_id.lstrip('/') != 'map' or not all(
                math.isfinite(value) for value in (p.x, p.y, p.z, q.x, q.y, q.z, q.w)):
            return
        self.pose_z = p.z
        if now - self.last_trajectory_time < .2:
            return
        self.last_trajectory_time = now
        Point, PoseStamped, Path = self.messages.Point, self.messages.PoseStamped, self.messages.Path
        Marker, MarkerArray = self.messages.Marker, self.messages.MarkerArray
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        bx = p.x - math.cos(yaw) * self.offset_x + math.sin(yaw) * self.offset_y
        by = p.y - math.sin(yaw) * self.offset_x - math.cos(yaw) * self.offset_y
        pose = PoseStamped(header=msg.header, pose=copy.deepcopy(msg.pose.pose))
        pose.pose.position.x, pose.pose.position.y = bx, by
        self.trajectory.append(pose)
        self.publish_path(Path(header=msg.header, poses=list(self.trajectory)))
        ring = Marker(header=msg.header, ns='live_robot', id=0, type=Marker.LINE_STRIP, action=Marker.ADD)
        ring.pose.orientation.w, ring.scale.x = 1., .025
        ring.color.r, ring.color.g, ring.color.b, ring.color.a = .2, .8, 1., .9
        ring.points = [Point(x=bx + self.radius * math.cos(a), y=by + self.radius * math.sin(a),
                             z=p.z - self.height + .06) for a in np.linspace(0, 2 * math.pi, 49)]
        arrow = Marker(header=msg.header, ns='live_robot', id=1, type=Marker.ARROW, action=Marker.ADD)
        arrow.pose.orientation.w = 1.
        arrow.scale.x, arrow.scale.y, arrow.scale.z = .04, .08, .10
        arrow.color = ring.color
        arrow.points = [Point(x=bx, y=by, z=p.z),
                        Point(x=bx + .45 * math.cos(yaw), y=by + .45 * math.sin(yaw), z=p.z)]
        self.publish_robot(MarkerArray(markers=[ring, arrow]))

    def on_grid(self, msg, now):
        if msg.header.frame_id.lstrip('/') != 'map' or now - self.last_grid_time < .5:
            return
        self.last_grid_time = now
        Point, Marker, MarkerArray = self.messages.Point, self.messages.Marker, self.messages.MarkerArray
        data = np.asarray(msg.data).reshape(msg.info.height, msg.info.width)
        markers = []
        for ident, mask, color in ((0, data >= 50, (1., .2, .15, .60)), (1, data == 0, (.1, .7, .6, .16))):
            ys, xs = np.where(mask)
            marker = Marker(header=msg.header, ns='actual_local_grid', id=ident,
                            type=Marker.CUBE_LIST, action=Marker.ADD)
            marker.pose = msg.info.origin
            marker.scale.x = marker.scale.y = msg.info.resolution * .94
            marker.scale.z = .015
            marker.color.r, marker.color.g, marker.color.b, marker.color.a = color
            # Points are local to the grid; marker.pose applies its origin once.
            z = self.pose_z - self.height + .03 - msg.info.origin.position.z
            marker.points = [Point(x=(float(x) + .5) * msg.info.resolution,
                                   y=(float(y) + .5) * msg.info.resolution, z=z)
                             for x, y in zip(xs, ys)]
            markers.append(marker)
        self.publish_grid(MarkerArray(markers=markers))

    def reset(self, stamp):
        Marker, MarkerArray, Path = self.messages.Marker, self.messages.MarkerArray, self.messages.Path
        self.trajectory.clear()
        self.publish_robot(MarkerArray(markers=[Marker(action=Marker.DELETEALL)]))
        self.publish_grid(MarkerArray(markers=[Marker(action=Marker.DELETEALL)]))
        empty_path = Path()
        empty_path.header.frame_id, empty_path.header.stamp = 'map', stamp
        self.publish_path(empty_path)

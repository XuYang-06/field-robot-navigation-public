#!/usr/bin/env python3
"""Editable synthetic boxes for the isolated PCD navigation simulation."""
import json
import math
import time
from dataclasses import dataclass

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import PointStamped, Pose
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Empty, Header, String
from std_srvs.srv import Trigger
from visualization_msgs.msg import InteractiveMarker, InteractiveMarkerControl, InteractiveMarkerFeedback, Marker, MenuEntry
from interactive_markers.interactive_marker_server import InteractiveMarkerServer

from pcd_navigation_interactive_sim import array_from_cloud, cloud, require_isolation

MENU_MOVE_X, MENU_MOVE_Y, MENU_STOP, MENU_DELETE = 1, 2, 3, 4
MENU_SMALL, MENU_MEDIUM, MENU_LARGE = 5, 6, 7


@dataclass
class Obstacle:
    id: str
    x: float
    y: float
    z: float
    size_x: float = .4
    size_y: float = .4
    height: float = .8
    motion_axis: str = ""
    anchor: float = 0.
    travel: float = 0.


class SimulationObstacles(Node):
    def __init__(self):
        super().__init__("pcd_sim_obstacles")
        self.expected_floor = float(self.declare_parameter("ground_z", -.625).value)
        self.motion_speed = .20  # Wall-clock m/s, independent of robot motion multiplier.
        self.half_travel = .60
        self.boxes = {}
        self.next_id = 1
        self.revision = 0
        self.candidates = np.empty((0, 3), dtype=np.float32)
        self.local_samples = {}
        self.last_action = "READY: Add Obstacle (O); Interact (I) to drag/right-click"
        self.previous = time.monotonic()
        self.ticks = 0
        retained = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                              durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.cloud_pub = self.create_publisher(PointCloud2, "/simulation/obstacle_cloud", qos_profile_sensor_data)
        self.status_pub = self.create_publisher(String, "/simulation/obstacles/status", retained)
        self.server = InteractiveMarkerServer(self, "/simulation/obstacle_controls",
                                             update_pub_qos=QoSProfile(depth=10))
        self.subs = [
            self.create_subscription(PointStamped, "/simulation/obstacles/add", self.on_add, 10),
            self.create_subscription(PointStamped, "/simulation/obstacles/remove", self.on_remove, 10),
            self.create_subscription(Empty, "/simulation/obstacles/clear", lambda _: self.clear(), 10),
            self.create_subscription(PointCloud2, "/far_pcd_terrain_adapter/surface_candidates_debug",
                                     self.on_candidates, retained),
        ]
        self.create_service(Trigger, "/simulation/obstacles/clear_all", self.on_clear_service)
        self.create_timer(.1, self.tick)
        self.publish_status()

    def on_candidates(self, message):
        if message.header.frame_id.lstrip("/") == "map":
            self.candidates = array_from_cloud(message, ("x", "y", "z"))

    def floor_at(self, x, y):
        if not len(self.candidates) or not math.isfinite(x) or not math.isfinite(y):
            return None
        d2 = (self.candidates[:, 0]-x)**2 + (self.candidates[:, 1]-y)**2
        valid = (d2 <= .4**2) & (np.abs(self.candidates[:, 2]-self.expected_floor) <= .3)
        if not valid.any():
            return None
        choices = self.candidates[valid]
        score = d2[valid] + (choices[:, 2]-self.expected_floor)**2
        return float(choices[np.argmin(score), 2])

    def publish_status(self):
        objects = [{"id": b.id, "x": b.x, "y": b.y, "z": b.z,
                    "size_x": b.size_x, "size_y": b.size_y, "height": b.height,
                    "motion_axis": b.motion_axis} for b in self.boxes.values()]
        self.status_pub.publish(String(data=json.dumps({"count": len(objects), "objects": objects, "revision": self.revision,
            "last_action": self.last_action, "automatic_speed_wall_mps": self.motion_speed,
            "automatic_half_travel_m": self.half_travel}, ensure_ascii=False)))

    def announce(self, message):
        self.revision += 1
        self.last_action = message
        self.publish_status()
        self.get_logger().info(message)

    @staticmethod
    def box_pose(box):
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = box.x, box.y, box.z
        pose.orientation.w = 1.
        return pose

    def insert_marker(self, box):
        marker = InteractiveMarker(header=Header(frame_id="map"), name=box.id,
                                   description=box.id + " | drag / right-click", scale=max(box.size_x, box.size_y)+.25,
                                   pose=self.box_pose(box))
        control = InteractiveMarkerControl(name="move_xy", interaction_mode=InteractiveMarkerControl.MOVE_PLANE,
                                          always_visible=True)
        # MOVE_PLANE's normal is control X; rotate it onto world Z.
        control.orientation.y = -math.sqrt(.5)
        control.orientation.w = math.sqrt(.5)
        control.orientation_mode = InteractiveMarkerControl.FIXED
        cube = Marker(type=Marker.CUBE)
        cube.pose.orientation.w = 1.
        cube.pose.position.z = box.height/2
        cube.scale.x, cube.scale.y, cube.scale.z = box.size_x, box.size_y, box.height
        cube.color.r, cube.color.g, cube.color.b, cube.color.a = 1., .28, .06, .85
        control.markers.append(cube)
        marker.controls.append(control)
        marker.menu_entries = [MenuEntry(id=i, title=title, command_type=MenuEntry.FEEDBACK) for i, title in (
            (MENU_MOVE_X, "Move X back/forth (0.20 m/s)"),
            (MENU_MOVE_Y, "Move Y back/forth (0.20 m/s)"),
            (MENU_STOP, "Stop moving"), (MENU_DELETE, "Delete obstacle"),
            (MENU_SMALL, "Size: 0.25 x 0.25 m"), (MENU_MEDIUM, "Size: 0.40 x 0.40 m"),
            (MENU_LARGE, "Size: 0.80 x 0.80 m"))]
        self.server.insert(marker, feedback_callback=self.on_feedback)

    def on_add(self, message):
        if message.header.frame_id.lstrip("/") != "map":
            self.announce("REJECTED: obstacle clicks must use map frame")
            return
        if len(self.boxes) >= 20:
            self.announce("REJECTED: maximum 20 editable boxes; remove or clear first")
            return
        x, y = float(message.point.x), float(message.point.y)
        floor = self.floor_at(x, y)
        if floor is None:
            self.announce("REJECTED: wait for PCD ground, then click within its supported floor")
            return
        name = "obstacle_" + str(self.next_id)
        self.next_id += 1
        self.boxes[name] = box = Obstacle(name, x, y, floor)
        self.insert_marker(box)
        self.server.applyChanges()
        self.announce("ADDED " + name)

    def remove(self, name):
        if name in self.boxes:
            del self.boxes[name]
            self.server.erase(name)
            self.server.applyChanges()
            self.announce("REMOVED " + name)

    def on_remove(self, message):
        if message.header.frame_id.lstrip("/") != "map" or not self.boxes:
            return
        x, y = message.point.x, message.point.y
        if not math.isfinite(x) or not math.isfinite(y):
            return
        nearest = min(self.boxes.values(), key=lambda b: math.hypot(x-b.x, y-b.y))
        if math.hypot(x-nearest.x, y-nearest.y) <= max(.6, math.hypot(nearest.size_x, nearest.size_y)/2):
            self.remove(nearest.id)
        else:
            self.announce("NO_BOX_NEAR_CLICK: click the orange box")

    def clear(self):
        self.boxes.clear()
        self.server.clear()
        self.server.applyChanges()
        self.announce("CLEARED all simulation obstacles")

    def on_clear_service(self, request, response):
        self.clear()
        response.success, response.message = True, "Simulation obstacles cleared"
        return response

    def on_feedback(self, feedback):
        box = self.boxes.get(feedback.marker_name)
        if box is None:
            return
        if feedback.event_type in (InteractiveMarkerFeedback.MOUSE_DOWN,
                                   InteractiveMarkerFeedback.POSE_UPDATE, InteractiveMarkerFeedback.MOUSE_UP):
            box.motion_axis = ""
            if feedback.event_type != InteractiveMarkerFeedback.MOUSE_DOWN:
                x, y = feedback.pose.position.x, feedback.pose.position.y
                floor = self.floor_at(x, y) if feedback.header.frame_id.lstrip("/") == "map" else None
                if floor is not None:
                    box.x, box.y, box.z = float(x), float(y), floor
                # Keep markers grounded/axis aligned; reject invalid drag coordinates.
                self.server.setPose(box.id, self.box_pose(box), Header(frame_id="map"))
                self.server.applyChanges()
                if feedback.event_type == InteractiveMarkerFeedback.MOUSE_UP:
                    self.announce("MOVED " + box.id)
        elif feedback.event_type == InteractiveMarkerFeedback.MENU_SELECT:
            action = feedback.menu_entry_id
            if action == MENU_DELETE:
                self.remove(box.id)
                return
            if action in (MENU_MOVE_X, MENU_MOVE_Y):
                box.motion_axis = "x" if action == MENU_MOVE_X else "y"
                box.anchor = box.x if box.motion_axis == "x" else box.y
                box.travel = 0.
            elif action == MENU_STOP:
                box.motion_axis = ""
            elif action in (MENU_SMALL, MENU_MEDIUM, MENU_LARGE):
                box.size_x = box.size_y = {MENU_SMALL: .25, MENU_MEDIUM: .4, MENU_LARGE: .8}[action]
                self.insert_marker(box)
                self.server.applyChanges()
            self.announce("UPDATED " + box.id + (" moving " + box.motion_axis if box.motion_axis else " stopped"))

    def samples_for(self, box):
        key = (box.size_x, box.size_y)
        if key not in self.local_samples:
            xs = np.linspace(-box.size_x/2, box.size_x/2, int(math.ceil(box.size_x/.05))+1)
            ys = np.linspace(-box.size_y/2, box.size_y/2, int(math.ceil(box.size_y/.05))+1)
            xx, yy, hh = np.meshgrid(xs, ys, [.35, .50, .65], indexing="ij")
            self.local_samples[key] = np.column_stack((xx.ravel(), yy.ravel(), hh.ravel(), hh.ravel())).astype(np.float32)
        points = self.local_samples[key].copy()
        points[:, 0] += box.x
        points[:, 1] += box.y
        points[:, 2] += box.z
        return points

    def tick(self):
        now = time.monotonic()
        elapsed, self.previous = min(.2, now-self.previous), now
        changed = False
        for box in self.boxes.values():
            if not box.motion_axis:
                continue
            box.travel += self.motion_speed*elapsed
            a = self.half_travel
            phase = (box.travel+a) % (4*a)
            offset = phase-a if phase <= 2*a else 3*a-phase
            x, y = (box.anchor+offset, box.y) if box.motion_axis == "x" else (box.x, box.anchor+offset)
            floor = self.floor_at(x, y)
            if floor is None:
                box.motion_axis = ""
                self.announce("STOPPED_AT_FLOOR_EDGE " + box.id)
                continue
            box.x, box.y, box.z = x, y, floor
            self.server.setPose(box.id, self.box_pose(box), Header(frame_id="map"))
            changed = True
        if changed:
            self.server.applyChanges()
        samples = [self.samples_for(box) for box in self.boxes.values()]
        points = np.concatenate(samples) if samples else np.empty((0, 4), dtype=np.float32)
        self.cloud_pub.publish(cloud("map", points, self.get_clock().now().to_msg()))
        if self.ticks % 5 == 0:
            self.publish_status()
        self.ticks += 1


def main():
    require_isolation()
    rclpy.init()
    node = SimulationObstacles()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.server.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

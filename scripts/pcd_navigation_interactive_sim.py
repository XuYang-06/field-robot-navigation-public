#!/usr/bin/env python3
"""Isolated, interactive ideal-pose simulator for the real prebuilt-PCD stack.

Uses map-derived local terrain, NOT a ray-traced Livox, SLAM or leg simulation.
Only subscribes to a private fake Sport interface. Never publishes real Sport.
"""
import csv
from datetime import datetime, timedelta, timezone
import json
import math
import os
from pathlib import Path
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from rcl_interfaces.msg import SetParametersResult
from geometry_msgs.msg import Point, PoseWithCovarianceStamped, PoseStamped, TransformStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path as NavPath
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Bool, Empty, Header, String
from std_srvs.srv import SetBool, Trigger
from tf2_ros import TransformBroadcaster
from unitree_api.msg import Request
from visualization_msgs.msg import Marker, MarkerArray


def require_isolation():
    if (os.environ.get("RMW_IMPLEMENTATION") != "rmw_fastrtps_cpp" or
            os.environ.get("ROS_LOCALHOST_ONLY") != "1" or
            not 166 <= int(os.environ.get("ROS_DOMAIN_ID", "0")) <= 199):
        raise RuntimeError("simulation requires FastDDS, localhost-only and private domain 166..199")


def array_from_cloud(message, names):
    fields = {field.name: field for field in message.fields}
    if any(name not in fields or fields[name].datatype != 7 for name in names):
        raise ValueError("expected float32 " + repr(names))
    endian = ">" if message.is_bigendian else "<"
    dtype = np.dtype({"names": names, "formats": [endian + "f4"] * len(names),
                      "offsets": [fields[name].offset for name in names],
                      "itemsize": message.point_step})
    data = np.ndarray((message.height, message.width), dtype=dtype, buffer=message.data,
                      strides=(message.row_step, message.point_step)).reshape(-1)
    result = np.column_stack([data[name] for name in names]).astype(np.float32)
    return result[np.isfinite(result).all(axis=1)]


def cloud(frame, points, stamp):
    points = np.ascontiguousarray(points, dtype=np.float32).reshape((-1, 4))
    return PointCloud2(header=Header(frame_id=frame, stamp=stamp), height=1, width=len(points),
        fields=[PointField(name=name, offset=4*i, datatype=7, count=1)
                for i, name in enumerate(("x", "y", "z", "intensity"))],
        point_step=16, row_step=16*len(points), is_dense=True, data=points.tobytes())


class InteractivePcdSimulation(Node):
    def __init__(self):
        super().__init__("pcd_navigation_interactive_sim")
        self.x = float(self.declare_parameter("start_x", 0.).value)
        self.y = float(self.declare_parameter("start_y", 0.).value)
        self.yaw = float(self.declare_parameter("start_yaw", 0.).value)
        self.expected_floor = float(self.declare_parameter("ground_z", -.625).value)
        self.floor = self.expected_floor
        self.offset = float(self.declare_parameter("sensor_offset_x", .22).value)
        self.height = float(self.declare_parameter("robot_ground_offset", .50).value)
        self.radius = float(self.declare_parameter("planning_radius", .25).value)
        self.profile = str(self.declare_parameter("profile", "competition").value)
        self.algorithm_label = str(self.declare_parameter("algorithm_label", "").value)
        self.observation_radius = float(self.declare_parameter("observation_radius", 4.).value)
        self.require_initial_pose = bool(self.declare_parameter("require_initial_pose", True).value)
        self.max_speed = float(self.declare_parameter("max_speed", .10).value)
        self.max_yaw_rate = float(self.declare_parameter("max_yaw_rate", .20).value)
        # Match the existing closed-loop test's motion multiplier. ROS stamps,
        # sensor/control rates and freshness watchdogs stay on real wall time;
        # this is accelerated kinematics, not a whole-stack /clock simulation.
        self.simulation_speed = float(self.declare_parameter("simulation_speed", 3.).value)
        self.obstacles_required = bool(self.declare_parameter("require_obstacle_source", False).value)
        default_output = "results/rviz_pcd_sim_" + datetime.now(
            timezone(timedelta(hours=8))).strftime("%Y%m%d_%H%M%S")
        output = Path(str(self.declare_parameter("output_directory", default_output).value)).resolve()
        if (not all(math.isfinite(v) for v in (self.x, self.y, self.yaw, self.floor,
                self.offset, self.height, self.radius, self.observation_radius)) or
                not 0 < self.max_speed <= .25 or not 0 < self.max_yaw_rate <= .50 or
                not .1 <= self.radius <= 1. or not .5 <= self.observation_radius <= 8. or
                not math.isfinite(self.simulation_speed) or not 1. <= self.simulation_speed <= 5.):
            raise ValueError("invalid simulation geometry or speeds")
        output.mkdir(parents=True, exist_ok=False)
        self.output = output
        self.csv_stream = (output / "trajectory.csv").open("w")
        self.writer = csv.writer(self.csv_stream)
        self.writer.writerow(["wall_s", "x", "y", "yaw", "ground_z", "vx", "vy", "wz",
                              "paused", "planner", "control", "gate", "motion_scale"])
        self.events = (output / "events.jsonl").open("w")
        self.start_pose = (self.x, self.y, self.yaw)
        self.initialized = not self.require_initial_pose
        self.paused = True
        self.velocity = [0., 0., 0.]
        self.request_time = 0.
        self.quiet_until = 0.
        self.started = self.previous = time.monotonic()
        self.tick_count = 0
        self.terrain = np.empty((0, 4), dtype=np.float32)
        self.candidates = np.empty((0, 3), dtype=np.float32)
        self.terrain_received = 0.
        self.obstacles_received = 0.
        self.dynamic_obstacles = np.empty((0, 4), dtype=np.float32)
        self.obstacle_count = 0
        self.obstacle_action = ""
        self.obstacle_revision = None
        self.statuses = {}
        self.grid_message = None
        self.grid_visual_key = None
        self.trace = NavPath(header=Header(frame_id="map"))
        self.trace_dirty = True
        self.last_trace_pose = None
        retained = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                              durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.odom_pub = self.create_publisher(Odometry, "/state_estimation", qos_profile_sensor_data)
        self.terrain_pub = self.create_publisher(PointCloud2, "/terrain_map", qos_profile_sensor_data)
        self.raw_pub = self.create_publisher(PointCloud2, "/utlidar/transformed_cloud", qos_profile_sensor_data)
        self.observed_pub = self.create_publisher(PointCloud2, "/simulation/observed_cloud", qos_profile_sensor_data)
        self.ready_pub = self.create_publisher(Bool, "/localization_ready", 10)
        self.pose_reset_pub = self.create_publisher(Empty, "/simulation/pose_reset", 10)
        self.trace_pub = self.create_publisher(NavPath, "/simulation/trajectory", retained)
        self.marker_pub = self.create_publisher(MarkerArray, "/simulation/robot_markers", retained)
        self.status_pub = self.create_publisher(MarkerArray, "/simulation/status_markers", retained)
        self.grid_marker_pub = self.create_publisher(MarkerArray, "/simulation/grid_markers", retained)
        self.tf = TransformBroadcaster(self)
        self.subs = [
            self.create_subscription(Request, "/simulation_only/sport_request", self.on_sport, 10),
            self.create_subscription(PoseWithCovarianceStamped, "/initialpose", self.on_initial_pose, 10),
            self.create_subscription(PointCloud2, "/far_pcd_terrain_adapter/terrain_local_cloud",
                                     self.on_terrain, retained),
            self.create_subscription(PointCloud2, "/far_pcd_terrain_adapter/surface_candidates_debug",
                                     self.on_candidates, retained),
            self.create_subscription(String, "/go2_ground_nav/goal_click_status", self.on_goal_status, retained),
            self.create_subscription(OccupancyGrid, "/go2_ground_nav/grid",
                                     lambda message: setattr(self, "grid_message", message), 10),
            self.create_subscription(PointCloud2, "/simulation/obstacle_cloud", self.on_obstacles,
                                     qos_profile_sensor_data),
            self.create_subscription(String, "/simulation/obstacles/status", self.on_obstacle_status, retained),
            self.create_subscription(String, "/far_planner/status", self.on_far_status, retained),
        ]
        for key, topic in {
            "planner": "/go2_ground_nav/status", "control": "/go2_ground_nav/control_status",
            "gate": "/go2_ground_nav/gate_status", "adapter": "/far_pcd_terrain_adapter/status",
        }.items():
            self.subs.append(self.create_subscription(String, topic,
                lambda message, key=key: self.statuses.update({key: message.data}), 10))
        self.create_service(SetBool, "/simulation/pause", self.on_pause)
        self.create_service(Trigger, "/simulation/reset", self.on_reset)
        self.timer = self.create_timer(.05, self.tick)
        self.add_on_set_parameters_callback(self.on_parameters)
        self.event("started", profile=self.profile, map_source="PCD adapter local terrain",
                   planning_radius_m=self.radius, private_domain=os.environ["ROS_DOMAIN_ID"],
                   motion_scale=self.simulation_speed,
                   scope="ideal pose, unoccluded map-derived perception, 2D kinematics; no hardware")
        self.get_logger().info("SIM ONLY: 2D Pose Estimate sets body pose; Publish Point sets goal. "
                               "Repositioning pauses old goal until a new accepted goal. Output: " + str(output))

    def event(self, event, **values):
        record = {"wall_s": time.monotonic()-self.started, "event": event, **values}
        self.events.write(json.dumps(record, ensure_ascii=False) + "\n")
        self.events.flush()

    def on_parameters(self, parameters):
        speed = self.simulation_speed
        for parameter in parameters:
            if parameter.name == "simulation_speed":
                if (not isinstance(parameter.value, (float, int)) or isinstance(parameter.value, bool) or
                        not math.isfinite(parameter.value) or not 1. <= parameter.value <= 5.):
                    return SetParametersResult(successful=False, reason="simulation_speed must be finite, 1..5")
                speed = float(parameter.value)
        if speed != self.simulation_speed:
            self.simulation_speed = speed
            self.event("motion_scale_changed", motion_scale=speed)
        return SetParametersResult(successful=True)

    def on_sport(self, message):
        self.velocity[:] = [0., 0., 0.]
        self.request_time = time.monotonic()
        if message.header.identity.api_id != 1008:
            return
        try:
            data = json.loads(message.parameter)
            values = [float(data[key]) for key in ("x", "y", "z")]
            if (all(math.isfinite(v) for v in values) and
                    math.hypot(values[0], values[1]) <= self.max_speed + 1e-6 and
                    abs(values[2]) <= self.max_yaw_rate + 1e-6):
                self.velocity[:] = values
        except (ValueError, KeyError, TypeError):
            pass

    def on_candidates(self, message):
        if message.header.frame_id.lstrip("/") == "map":
            self.candidates = array_from_cloud(message, ("x", "y", "z"))

    def floor_at(self, x, y):
        if not len(self.candidates):
            return self.expected_floor
        squared = (self.candidates[:, 0]-x)**2 + (self.candidates[:, 1]-y)**2
        valid = (squared <= .4**2) & (np.abs(self.candidates[:, 2]-self.expected_floor) <= .3)
        if not valid.any():
            return self.expected_floor
        choices = self.candidates[valid]
        score = squared[valid] + (choices[:, 2]-self.expected_floor)**2
        return float(choices[np.argmin(score), 2])

    def on_terrain(self, message):
        if message.header.frame_id.lstrip("/") != "map":
            return
        self.terrain = array_from_cloud(message, ("x", "y", "z", "intensity"))
        self.terrain_received = time.monotonic()

    def on_obstacles(self, message):
        if message.header.frame_id.lstrip("/") == "map":
            self.dynamic_obstacles = array_from_cloud(message, ("x", "y", "z", "intensity"))
            self.obstacles_received = time.monotonic()

    def on_obstacle_status(self, message):
        try:
            status = json.loads(message.data)
            self.obstacle_count = int(status["count"])
            self.obstacle_action = str(status["last_action"])
            if status["revision"] != self.obstacle_revision:
                self.event("obstacles_changed", **status)
                self.obstacle_revision = status["revision"]
        except (ValueError, KeyError, TypeError):
            pass

    def on_initial_pose(self, message):
        if message.header.frame_id.lstrip("/") != "map":
            return
        p, q = message.pose.pose.position, message.pose.pose.orientation
        if not all(math.isfinite(v) for v in (p.x, p.y, q.x, q.y, q.z, q.w)):
            return
        self.x, self.y = p.x, p.y
        self.yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        self.floor = self.floor_at(self.x, self.y)
        self.initialized, self.paused = True, True
        self.statuses.pop("far", None)
        self.velocity[:] = [0., 0., 0.]
        self.quiet_until = time.monotonic() + .8
        self.trace.poses.clear()
        self.last_trace_pose = None
        self.trace_dirty = True
        self.event("initial_pose", body_xyz=[self.x, self.y, self.floor], yaw=self.yaw,
                   paused_until_new_accepted_goal=True)
        self.get_logger().info("Sim pose set; paused. Wait for terrain readiness, then Publish Point.")
        self.pose_reset_pub.publish(Empty())

    def on_goal_status(self, message):
        self.statuses['click'] = message.data
        if message.data.startswith("ACCEPTED") and self.initialized:
            self.statuses.pop("far", None)
            self.paused = False
            self.velocity[:] = [0., 0., 0.]
            self.quiet_until = max(self.quiet_until, time.monotonic() + .35)
            self.event("goal_accepted", status=message.data)
        elif message.data.startswith("REJECTED"):
            self.event("goal_rejected", status=message.data)

    def on_far_status(self, message):
        previous = self.statuses.get("far", "")
        # FAR reports arrival once, then IDLE. Keep arrival visible until a new
        # goal/pose reset rather than replacing it one frame later with IDLE.
        if message.data.startswith("IDLE") and previous.startswith("GOAL_REACHED"):
            return
        if message.data.startswith("GOAL_REACHED") and message.data != previous:
            self.event("far_goal_reached", status=message.data)
        # Keep the failure reason in the session, not just an ephemeral RViz
        # label. Retry counters/graph sizes need not produce a log at 5 Hz.
        fields = message.data.split()
        category = tuple(fields[:1] + [field for field in fields if field.startswith('reason=')])
        now = time.monotonic()
        if (category != getattr(self, '_far_event_category', None) or
                (message.data.startswith('NO_PATH_RETRYING') and
                 now - getattr(self, '_far_event_time', 0.) >= 5.)):
            self.event('far_status', status=message.data, body_pose=[self.x, self.y, self.yaw])
            self._far_event_category, self._far_event_time = category, now
        self.statuses["far"] = message.data

    def on_pause(self, request, response):
        self.paused = bool(request.data)
        self.velocity[:] = [0., 0., 0.]
        response.success = True
        response.message = "Simulation paused" if self.paused else "Simulation resumed (existing goal may continue)"
        self.event("pause", paused=self.paused)
        return response

    def on_reset(self, request, response):
        self.x, self.y, self.yaw = self.start_pose
        self.floor = self.floor_at(self.x, self.y)
        self.initialized = not self.require_initial_pose
        self.statuses.pop("far", None)
        self.paused = True
        self.velocity[:] = [0., 0., 0.]
        self.trace.poses.clear()
        self.last_trace_pose = None
        self.trace_dirty = True
        response.success, response.message = True, "Reset and paused; set initial pose and a NEW goal."
        self.event("reset")
        self.pose_reset_pub.publish(Empty())
        return response

    def tick(self):
        now = time.monotonic()
        dt = min(.1, now-self.previous) * self.simulation_speed
        self.previous = now
        if self.count_publishers("/api/sport/request"):
            raise RuntimeError("Unexpected original Sport publisher in simulation domain; refusing to continue")
        effective = list(self.velocity)
        obstacles_fresh = now-self.obstacles_received <= .5
        if (self.paused or not self.initialized or now < self.quiet_until or
                now-self.request_time > .35 or (self.obstacles_required and not obstacles_fresh)):
            effective[:] = [0., 0., 0.]
        vx, vy, wz = effective
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        if abs(wz) < 1e-9:
            self.x += dt*(vx*c-vy*s)
            self.y += dt*(vx*s+vy*c)
        else:
            next_yaw = self.yaw + dt*wz
            self.x += (vx*(math.sin(next_yaw)-s)+vy*(math.cos(next_yaw)-c))/wz
            self.y += (vx*(c-math.cos(next_yaw))+vy*(math.sin(next_yaw)-s))/wz
        self.yaw = math.atan2(math.sin(self.yaw+dt*wz), math.cos(self.yaw+dt*wz))
        self.floor = self.floor_at(self.x, self.y)
        stamp = self.get_clock().now().to_msg()
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        odom = Odometry(header=Header(frame_id="map", stamp=stamp), child_frame_id="body")
        odom.pose.pose.position.x = self.x + self.offset*c
        odom.pose.pose.position.y = self.y + self.offset*s
        odom.pose.pose.position.z = self.floor + self.height
        odom.pose.pose.orientation.z = math.sin(self.yaw/2)
        odom.pose.pose.orientation.w = math.cos(self.yaw/2)
        self.odom_pub.publish(odom)
        terrain_fresh = bool(len(self.terrain)) and now-self.terrain_received <= 1.2
        ready = (self.initialized and terrain_fresh and now >= self.quiet_until and
                 (obstacles_fresh or not self.obstacles_required))
        self.ready_pub.publish(Bool(data=ready))
        transforms = []
        for parent, child in (("map", "vehicle"), ("vehicle", "body")):
            tr = TransformStamped(header=Header(frame_id=parent, stamp=stamp), child_frame_id=child)
            if parent == "map":
                tr.transform.translation.x, tr.transform.translation.y, tr.transform.translation.z = self.x, self.y, self.floor
                tr.transform.rotation.z, tr.transform.rotation.w = math.sin(self.yaw/2), math.cos(self.yaw/2)
            else:
                tr.transform.translation.x, tr.transform.translation.z = self.offset, self.height
                tr.transform.rotation.w = 1.
            transforms.append(tr)
        self.tf.sendTransform(transforms)
        if self.tick_count % 2 == 0:
            points = self.terrain
            if len(points):
                mask = (points[:, 0]-self.x)**2 + (points[:, 1]-self.y)**2 <= self.observation_radius**2
                local = points[mask]
            else:
                local = np.empty((0, 4), dtype=np.float32)
            if obstacles_fresh and len(self.dynamic_obstacles):
                dynamic = self.dynamic_obstacles
                visible = (dynamic[:, 0]-self.x)**2 + (dynamic[:, 1]-self.y)**2 <= self.observation_radius**2
                local = np.concatenate((local, dynamic[visible]))
            terrain_message = cloud("map", local, stamp)
            self.terrain_pub.publish(terrain_message)
            if self.observed_pub.get_subscription_count():
                self.observed_pub.publish(terrain_message)
            obstacles = local[local[:, 3] >= .30]
            raw = np.empty((len(obstacles), 4), dtype=np.float32)
            if len(obstacles):
                dx, dy = obstacles[:, 0]-self.x, obstacles[:, 1]-self.y
                raw[:, 0], raw[:, 1] = c*dx+s*dy-self.offset, -s*dx+c*dy
                raw[:, 2], raw[:, 3] = obstacles[:, 2]-self.floor-self.height, 0.
            self.raw_pub.publish(cloud("body", raw, stamp))
            # Record full-rate CSV, but do not grow and serialize a 5000-pose
            # visualization while standing still. Sample display after 1 cm
            # translation or 0.02 rad rotation; CSV keeps every 10 Hz sample.
            last = self.last_trace_pose
            if (last is None or math.hypot(self.x-last[0], self.y-last[1]) >= .01 or
                    abs(math.atan2(math.sin(self.yaw-last[2]), math.cos(self.yaw-last[2]))) >= .02 or
                    abs(self.floor-last[3]) >= .01):
                pose = PoseStamped(header=Header(frame_id="map", stamp=stamp))
                pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = self.x, self.y, self.floor+.08
                pose.pose.orientation.z = math.sin(self.yaw/2)
                pose.pose.orientation.w = math.cos(self.yaw/2)
                self.trace.poses.append(pose)
                if len(self.trace.poses) > 5000:
                    del self.trace.poses[:-5000]
                self.last_trace_pose = (self.x, self.y, self.yaw, self.floor)
                self.trace_dirty = True
            self.writer.writerow([now-self.started, self.x, self.y, self.yaw, self.floor,
                                  *effective, self.paused, self.statuses.get("planner", ""),
                                  self.statuses.get("control", ""), self.statuses.get("gate", ""),
                                  self.simulation_speed])
            self.csv_stream.flush()
        if self.tick_count % 4 == 0:
            if self.trace_dirty:
                self.trace.header.stamp = stamp
                self.trace_pub.publish(self.trace)
                self.trace_dirty = False
            self.publish_markers(stamp, ready, effective)
        if self.tick_count % 8 == 0 and self.grid_message is not None:
            self.publish_grid_markers(stamp)
        self.tick_count += 1

    def publish_grid_markers(self, stamp):
        # Some host drivers fail RViz's indexed-map GLSL sampler. These are the
        # SAME occupancy cells rendered as coplanar rectangles. Merge adjacent
        # same-state cells in each row to reduce geometry without changing a
        # single cell's extent/classification. Unknown cells are not painted.
        grid = self.grid_message
        resolution, width, height = grid.info.resolution, grid.info.width, grid.info.height
        if resolution <= 0 or width <= 0 or height <= 0 or len(grid.data) != width*height:
            return
        origin = grid.info.origin
        cells = np.asarray(grid.data, dtype=np.int8).reshape((height, width))
        key = (grid.header.frame_id, width, height, resolution,
               origin.position.x, origin.position.y, self.floor,
               origin.orientation.x, origin.orientation.y,
               origin.orientation.z, origin.orientation.w, cells.tobytes())
        if key == self.grid_visual_key:
            return
        markers = []
        for marker_id, state, color in ((0, 100, (.95, .20, .20, .45)),
                                        (1, 0, (.15, .80, .45, .12))):
            marker = Marker(header=Header(frame_id=grid.header.frame_id, stamp=stamp), ns="actual_grid",
                            id=marker_id, type=Marker.TRIANGLE_LIST, action=Marker.ADD)
            marker.pose.orientation = origin.orientation
            marker.pose.position.x, marker.pose.position.y = origin.position.x, origin.position.y
            marker.pose.position.z = self.floor+.035
            marker.scale.x = marker.scale.y = marker.scale.z = 1.
            marker.color.r, marker.color.g, marker.color.b, marker.color.a = color
            transitions = np.diff(np.pad((cells == state).astype(np.int8),
                                         ((0, 0), (1, 1))), axis=1)
            rows, starts = np.nonzero(transitions == 1)
            _, ends = np.nonzero(transitions == -1)
            vertices = []
            for row, start, end in zip(rows, starts, ends):
                left, right = float(start*resolution), float(end*resolution)
                bottom, top = float(row*resolution), float((row+1)*resolution)
                vertices.extend((Point(x=left, y=bottom), Point(x=right, y=bottom), Point(x=right, y=top),
                                 Point(x=left, y=bottom), Point(x=right, y=top), Point(x=left, y=top)))
            marker.points = vertices
            markers.append(marker)
        self.grid_marker_pub.publish(MarkerArray(markers=markers))
        self.grid_visual_key = key

    def publish_markers(self, stamp, ready, velocity):
        circle = Marker(header=Header(frame_id="vehicle", stamp=stamp), ns="sim_robot", id=0,
                        type=Marker.CYLINDER, action=Marker.ADD)
        circle.pose.orientation.w, circle.pose.position.z = 1., .03
        circle.scale.x = circle.scale.y = 2*self.radius
        circle.scale.z = .06
        circle.color.r, circle.color.g, circle.color.b, circle.color.a = .15, .75, .90, .45
        heading = Marker(header=circle.header, ns="sim_robot", id=1, type=Marker.ARROW, action=Marker.ADD)
        heading.pose.orientation.w, heading.pose.position.z = 1., .18
        heading.scale.x, heading.scale.y, heading.scale.z = .45, .07, .07
        heading.color.g, heading.color.b, heading.color.a = .95, .90, 1.
        text = Marker(header=Header(frame_id="map", stamp=stamp), ns="sim_status", id=0,
                      type=Marker.TEXT_VIEW_FACING, action=Marker.ADD)
        text.pose.position.x, text.pose.position.y, text.pose.position.z = self.x, self.y+1., self.floor+1.
        text.pose.orientation.w, text.scale.z = 1., .14
        text.color.r, text.color.g, text.color.b, text.color.a = .95, .95, .95, 1.
        mode = "WAIT INITIAL POSE" if not self.initialized else "PAUSED / CLICK NEW GOAL" if self.paused else "RUNNING"
        text.text = ("SIM ONLY | %s | motion x%.1f | %s\nbody=(%.2f, %.2f) cmd_v=%.2f cmd_w=%.2f ready=%s\n%s\n%s\nObstacles: %d | O add, I drag/menu, D remove\n%s" %
            (self.profile, self.simulation_speed, mode, self.x, self.y, velocity[0], velocity[2], ready,
             self.statuses.get("planner", "WAIT MAP"), self.statuses.get("control", ""),
             self.obstacle_count, self.obstacle_action))
        if self.algorithm_label:
            text.text = self.algorithm_label + "\n" + text.text
        if "far" in self.statuses:
            text.text += "\nFAR: " + self.statuses["far"].split(' original_goal=')[0]
        if "click" in self.statuses:
            text.text += "\nClick: " + self.statuses["click"]
        self.marker_pub.publish(MarkerArray(markers=[circle, heading]))
        self.status_pub.publish(MarkerArray(markers=[text]))

    def close(self):
        self.event("stopped", body_pose=[self.x, self.y, self.yaw], last_statuses=self.statuses,
                   original_sport_publishers=self.count_publishers("/api/sport/request") if rclpy.ok() else None)
        self.events.close()
        self.csv_stream.close()


def main():
    require_isolation()
    rclpy.init()
    node = InteractivePcdSimulation()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

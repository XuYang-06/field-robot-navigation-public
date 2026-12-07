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

"""Intel RealSense D435i driver for ROS 2 Jazzy.

Uses pyrealsense2 SDK (not V4L2) to publish colour, depth, and aligned-depth
streams with hardware timestamps and SDK-sourced intrinsics.  Works on
aarch64 / Jetson Orin NX without ros-jazzy-cv-bridge by manually constructing
sensor_msgs/Image messages.
"""

from __future__ import annotations

import array
import threading
from typing import Optional

import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy

from sensor_msgs.msg import Image, CameraInfo
from builtin_interfaces.msg import Time as TimeMsg

# ── pyrealsense2 import with clear error on missing SDK ──────────────
try:
    import pyrealsense2 as rs  # type: ignore[import-untyped]
except ImportError as exc:
    raise ImportError(
        "pyrealsense2 is required but not installed.\n"
        "On aarch64 / Jetson you must build librealsense from source with "
        "Python bindings enabled, or install a compatible wheel.\n"
        "  pip install pyrealsense2          # x86 only\n"
        "  # aarch64: build from https://github.com/IntelRealSense/librealsense"
    ) from exc


# ── helpers ──────────────────────────────────────────────────────────


def _hw_stamp_to_ros(hw_timestamp_ms: float) -> TimeMsg:
    """Convert a RealSense hardware timestamp (ms) to a ROS Time message.

    The SDK reports timestamps in *milliseconds* from an unspecified epoch.
    We convert to seconds + nanoseconds.
    """
    sec_f = hw_timestamp_ms / 1000.0
    sec_i = int(sec_f)
    nsec_i = int((sec_f - sec_i) * 1e9)
    msg = TimeMsg()
    msg.sec = sec_i
    msg.nanosec = nsec_i
    return msg


def _intrinsics_to_camera_info(
    intrinsics: "rs.intrinsics",
    frame_id: str,
    stamp: TimeMsg,
) -> CameraInfo:
    """Build a CameraInfo from SDK intrinsics (no external YAML needed)."""
    ci = CameraInfo()
    ci.header.stamp = stamp
    ci.header.frame_id = frame_id
    ci.width = intrinsics.width
    ci.height = intrinsics.height
    ci.distortion_model = "plumb_bob"
    ci.d = list(intrinsics.coeffs)  # [k1, k2, p1, p2, k3]
    fx, fy = intrinsics.fx, intrinsics.fy
    cx, cy = intrinsics.ppx, intrinsics.ppy
    ci.k = [fx, 0.0, cx,
             0.0, fy, cy,
             0.0, 0.0, 1.0]
    ci.r = [1.0, 0.0, 0.0,
             0.0, 1.0, 0.0,
             0.0, 0.0, 1.0]
    ci.p = [fx, 0.0, cx, 0.0,
             0.0, fy, cy, 0.0,
             0.0, 0.0, 1.0, 0.0]
    return ci


def _frame_to_image_msg(
    frame: "rs.frame",
    encoding: str,
    bpp: int,
    frame_id: str,
    stamp: TimeMsg,
) -> Image:
    """Convert an rs.frame to sensor_msgs/Image without cv_bridge."""
    img = Image()
    img.header.stamp = stamp
    img.header.frame_id = frame_id
    vf = frame.as_video_frame()
    img.height = vf.get_height()
    img.width = vf.get_width()
    img.encoding = encoding
    img.is_bigendian = 0
    img.step = img.width * bpp
    data = np.asanyarray(frame.get_data())
    # ROS accepts a byte array directly, avoiding Python checks on every 1080p byte.
    img.data = array.array('B', data.tobytes())
    return img


# ── ROS 2 Node ───────────────────────────────────────────────────────


class D435iRealsenseDriver(Node):
    """ROS 2 node that streams Intel RealSense D435i data.

    Optical frame convention: X-right, Y-down, Z-forward – the standard
    for ``*_optical_frame`` in REP-103.  The frame_id published in every
    Image and CameraInfo header is the *optical* frame; downstream nodes
    (TF static publisher or URDF) are expected to provide the transform
    from the camera's mounting frame to this optical frame.
    """

    _DEFAULT_WIDTH = 640
    _DEFAULT_HEIGHT = 480
    _DEFAULT_FPS = 30

    def __init__(self) -> None:
        super().__init__("d435i_realsense_driver")

        # ── parameters ───────────────────────────────────────────────
        self._declare_params()
        self._read_params()

        # ── publishers ───────────────────────────────────────────────
        qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self._pub_color = self.create_publisher(Image, self._color_topic, qos)
        self._pub_color_info = self.create_publisher(
            CameraInfo, self._color_info_topic, qos
        )

        self._pub_depth: Optional[rclpy.publisher.Publisher] = None
        self._pub_depth_info: Optional[rclpy.publisher.Publisher] = None
        self._pub_aligned: Optional[rclpy.publisher.Publisher] = None

        if self._enable_depth:
            self._pub_depth = self.create_publisher(
                Image, self._depth_topic, qos
            )
            self._pub_depth_info = self.create_publisher(
                CameraInfo, self._depth_info_topic, qos
            )
        if self._align_depth:
            self._pub_aligned = self.create_publisher(
                Image, self._aligned_depth_topic, qos
            )

        # ── pipeline state ───────────────────────────────────────────
        self._pipeline: Optional["rs.pipeline"] = None
        self._align_filter: Optional["rs.align"] = None
        self._running = False
        self._stream_thread: Optional[threading.Thread] = None
        self._lock = threading.Lock()
        self._reconnect_timer = None

        # Start streaming (or schedule reconnect)
        self._start_pipeline()

    # ── parameter declarations ───────────────────────────────────────

    def _declare_params(self) -> None:
        self.declare_parameter("serial_number", "")
        # Colour stream
        self.declare_parameter("color_width", self._DEFAULT_WIDTH)
        self.declare_parameter("color_height", self._DEFAULT_HEIGHT)
        self.declare_parameter("color_fps", self._DEFAULT_FPS)
        # Depth stream
        self.declare_parameter("enable_depth", False)
        self.declare_parameter("align_depth", False)
        self.declare_parameter("depth_width", self._DEFAULT_WIDTH)
        self.declare_parameter("depth_height", self._DEFAULT_HEIGHT)
        self.declare_parameter("depth_fps", self._DEFAULT_FPS)
        # Topics
        self.declare_parameter("color_image_topic", "/d435i/color/image_raw")
        self.declare_parameter(
            "color_camera_info_topic", "/d435i/color/camera_info"
        )
        self.declare_parameter("depth_image_topic", "/d435i/depth/image_raw")
        self.declare_parameter(
            "depth_camera_info_topic", "/d435i/depth/camera_info"
        )
        self.declare_parameter(
            "aligned_depth_image_topic", "/d435i/aligned_depth/image_raw"
        )
        # Frames (optical frame: X-right, Y-down, Z-forward per REP-103)
        self.declare_parameter(
            "color_optical_frame", "d435i_color_optical_frame"
        )
        self.declare_parameter(
            "depth_optical_frame", "d435i_depth_optical_frame"
        )
        # Behaviour
        self.declare_parameter("reconnect_interval_sec", 3.0)
        self.declare_parameter("use_hardware_timestamp", True)

    def _read_params(self) -> None:
        p = self.get_parameter
        self._serial: str = p("serial_number").value
        self._color_width: int = p("color_width").value
        self._color_height: int = p("color_height").value
        self._color_fps: int = p("color_fps").value
        self._enable_depth: bool = p("enable_depth").value
        self._align_depth: bool = p("align_depth").value
        self._depth_width: int = p("depth_width").value
        self._depth_height: int = p("depth_height").value
        self._depth_fps: int = p("depth_fps").value
        self._color_topic: str = p("color_image_topic").value
        self._color_info_topic: str = p("color_camera_info_topic").value
        self._depth_topic: str = p("depth_image_topic").value
        self._depth_info_topic: str = p("depth_camera_info_topic").value
        self._aligned_depth_topic: str = p("aligned_depth_image_topic").value
        self._color_frame_id: str = p("color_optical_frame").value
        self._depth_frame_id: str = p("depth_optical_frame").value
        self._reconnect_interval: float = p("reconnect_interval_sec").value
        self._use_hw_timestamp: bool = p("use_hardware_timestamp").value

    # ── pipeline management ──────────────────────────────────────────

    def _start_pipeline(self) -> None:
        """Configure and start the RealSense pipeline.

        On failure (device not connected, wrong serial, USB error) a
        reconnect timer is scheduled so the node keeps trying.
        """
        try:
            ctx = rs.context()
            devices = ctx.query_devices()

            if len(devices) == 0:
                self.get_logger().warn(
                    "No RealSense devices found – will retry in "
                    f"{self._reconnect_interval:.1f} s"
                )
                self._schedule_reconnect()
                return

            # Bind by serial if requested
            if self._serial:
                serials = [
                    d.get_info(rs.camera_info.serial_number)
                    for d in devices
                ]
                if self._serial not in serials:
                    self.get_logger().warn(
                        f"Device serial '{self._serial}' not found "
                        f"(available: {serials}) – retrying …"
                    )
                    self._schedule_reconnect()
                    return

            cfg = rs.config()
            if self._serial:
                cfg.enable_device(self._serial)

            # Colour stream
            cfg.enable_stream(
                rs.stream.color,
                self._color_width,
                self._color_height,
                rs.format.rgb8,
                self._color_fps,
            )

            # Depth stream (only when needed)
            if self._enable_depth or self._align_depth:
                cfg.enable_stream(
                    rs.stream.depth,
                    self._depth_width,
                    self._depth_height,
                    rs.format.z16,
                    self._depth_fps,
                )

            pipeline = rs.pipeline(ctx)
            profile = pipeline.start(cfg)

            # Log device info
            dev = profile.get_device()
            dev_name = dev.get_info(rs.camera_info.name)
            dev_serial = dev.get_info(rs.camera_info.serial_number)
            fw = dev.get_info(rs.camera_info.firmware_version)
            self.get_logger().info(
                f"Started {dev_name} (S/N {dev_serial}, FW {fw}) – "
                f"color {self._color_width}x{self._color_height}"
                f"@{self._color_fps} fps"
            )

            if self._align_depth:
                self._align_filter = rs.align(rs.stream.color)

            with self._lock:
                self._pipeline = pipeline
                self._running = True

            self._stream_thread = threading.Thread(
                target=self._stream_loop, daemon=True, name="d435i_stream"
            )
            self._stream_thread.start()

        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(
                f"Failed to start RealSense pipeline: {exc} – retrying …"
            )
            self._schedule_reconnect()

    def _stop_pipeline(self) -> None:
        with self._lock:
            self._running = False
        if self._stream_thread is not None:
            self._stream_thread.join(timeout=5.0)
            self._stream_thread = None
        with self._lock:
            if self._pipeline is not None:
                try:
                    self._pipeline.stop()
                except Exception:  # noqa: BLE001
                    pass
                self._pipeline = None
            self._align_filter = None

    def _schedule_reconnect(self) -> None:
        """Create a one-shot timer that attempts reconnection."""
        # Cancel any previous reconnect timer
        if self._reconnect_timer is not None:
            self._reconnect_timer.cancel()
        self._reconnect_timer = self.create_timer(
            self._reconnect_interval, self._reconnect_cb
        )

    def _reconnect_cb(self) -> None:
        # Make the timer one-shot by destroying it immediately
        if self._reconnect_timer is not None:
            self._reconnect_timer.cancel()
            self._reconnect_timer = None
        self._stop_pipeline()
        self._start_pipeline()

    # ── streaming loop (background thread) ───────────────────────────

    def _stream_loop(self) -> None:
        consecutive_errors = 0
        max_consecutive = 10

        while True:
            with self._lock:
                if not self._running:
                    return
                pipeline = self._pipeline

            if pipeline is None:
                return

            # ── grab frames ──────────────────────────────────────────
            try:
                frames = pipeline.wait_for_frames(timeout_ms=5000)
                consecutive_errors = 0
            except RuntimeError as exc:
                consecutive_errors += 1
                self.get_logger().warn(
                    f"wait_for_frames failed "
                    f"({consecutive_errors}/{max_consecutive}): {exc}"
                )
                if consecutive_errors >= max_consecutive:
                    self.get_logger().error(
                        "Too many consecutive frame errors – "
                        "scheduling reconnect"
                    )
                    with self._lock:
                        self._running = False
                    # Schedule reconnect from ROS executor thread
                    self._schedule_reconnect()
                    return
                continue

            # ── timestamp ────────────────────────────────────────────
            color_frame = frames.get_color_frame()
            if not color_frame:
                continue

            if self._use_hw_timestamp and (
                color_frame.get_frame_timestamp_domain()
                == rs.timestamp_domain.hardware_clock
            ):
                stamp = _hw_stamp_to_ros(color_frame.get_timestamp())
            else:
                stamp = self.get_clock().now().to_msg()

            # ── colour ───────────────────────────────────────────────
            color_msg = _frame_to_image_msg(
                color_frame, "rgb8", 3, self._color_frame_id, stamp
            )
            self._pub_color.publish(color_msg)

            intrinsics = (
                color_frame.get_profile()
                .as_video_stream_profile()
                .get_intrinsics()
            )
            ci = _intrinsics_to_camera_info(
                intrinsics, self._color_frame_id, stamp
            )
            self._pub_color_info.publish(ci)

            # ── depth (unaligned) ────────────────────────────────────
            if self._enable_depth and self._pub_depth is not None:
                depth_frame = frames.get_depth_frame()
                if depth_frame:
                    depth_msg = _frame_to_image_msg(
                        depth_frame,
                        "16UC1",
                        2,
                        self._depth_frame_id,
                        stamp,
                    )
                    self._pub_depth.publish(depth_msg)

                    d_intr = (
                        depth_frame.get_profile()
                        .as_video_stream_profile()
                        .get_intrinsics()
                    )
                    di = _intrinsics_to_camera_info(
                        d_intr, self._depth_frame_id, stamp
                    )
                    assert self._pub_depth_info is not None
                    self._pub_depth_info.publish(di)

            # ── aligned depth ────────────────────────────────────────
            if (
                self._align_depth
                and self._align_filter is not None
                and self._pub_aligned is not None
            ):
                aligned = self._align_filter.process(frames)
                aligned_depth = aligned.get_depth_frame()
                if aligned_depth:
                    ad_msg = _frame_to_image_msg(
                        aligned_depth,
                        "16UC1",
                        2,
                        self._color_frame_id,
                        stamp,
                    )
                    self._pub_aligned.publish(ad_msg)

    # ── shutdown ─────────────────────────────────────────────────────

    def destroy_node(self) -> None:
        self.get_logger().info("Shutting down D435i driver …")
        self._stop_pipeline()
        super().destroy_node()


# ── entry point ──────────────────────────────────────────────────────


def main(args=None) -> None:
    rclpy.init(args=args)
    node = D435iRealsenseDriver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

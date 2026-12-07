#!/usr/bin/env python3
"""ROS 2 TwistStamped -> STM32 USB CDC motor bridge.

The 32-byte packet encoder is copied from the verified motor_link_test.py.
Physical directions observed with that test are:

    raw vx > 0  -> right turn       raw vx < 0  -> left turn
    raw wz > 0  -> backward         raw wz < 0  -> forward

Therefore the default ROS mapping is:

    raw vx = -(angular.z / max_angular_z) * raw_turn_max
    raw wz = -(linear.x  / max_linear_x)  * raw_drive_max

This node subscribes to geometry_msgs/msg/TwistStamped. A stale, invalid, or
missing command always produces a zero command.

Deployment defaults adopted 2026-10-14: forward_gain=7.8125,
backward_gain=6.25, left_gain=2.0, right_gain=1.69, raw_drive_limit=0.50.
These are provisional commissioning settings, not a full-range calibration.
"""

import math
import struct
import sys
import time
from typing import Optional, Tuple


FRAME_HEADER = 0xA6
FRAME_SIZE = 32
PAYLOAD_SIZE = 30
STM32_USB_VID = 0x0483
STM32_USB_PID = 0x5740
_PAYLOAD_STRUCT = struct.Struct("<BBBBffffffH")


def crc16_mcrf4xx(data: bytes) -> int:
    """CRC used by the supplied STM32 CRC8_CRC16 implementation."""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ 0x8408 if crc & 1 else crc >> 1
    return crc & 0xFFFF


def build_velocity_frame(raw_vx: float, raw_wz: float) -> bytes:
    """Build one packed little-endian type=0 command frame."""
    if not math.isfinite(raw_vx) or not math.isfinite(raw_wz):
        raise ValueError("raw_vx and raw_wz must be finite")
    payload = _PAYLOAD_STRUCT.pack(
        FRAME_HEADER,
        0,              # fire_advice
        0,              # type=0: continuous command
        0,              # reserved
        0.0,            # pitch, unused
        0.0,            # yaw, unused
        0.0,            # distance, unused
        float(raw_vx),  # observed physical function: right(+)/left(-)
        0.0,            # liny, unused
        float(raw_wz),  # observed physical function: backward(+)/forward(-)
        0,              # reserved uint16
    )
    if len(payload) != PAYLOAD_SIZE:
        raise AssertionError(f"payload is {len(payload)} bytes, expected 30")
    frame = payload + struct.pack("<H", crc16_mcrf4xx(payload))
    if len(frame) != FRAME_SIZE:
        raise AssertionError(f"frame is {len(frame)} bytes, expected 32")
    return frame


def clamp(value: float, magnitude: float) -> float:
    return max(-magnitude, min(magnitude, value))


def map_ros_command(
    linear_x: float,
    angular_z: float,
    max_linear_x: float,
    max_angular_z: float,
    raw_drive_max: float,
    raw_turn_max: float,
    drive_sign: float = -1.0,
    turn_sign: float = -1.0,
) -> Tuple[float, float]:
    """Convert standard ROS forward/yaw commands to the observed raw axes."""
    if not math.isfinite(linear_x) or not math.isfinite(angular_z):
        raise ValueError("ROS command contains NaN or infinity")
    linear_x = clamp(linear_x, max_linear_x)
    angular_z = clamp(angular_z, max_angular_z)
    raw_vx = turn_sign * angular_z / max_angular_z * raw_turn_max
    raw_wz = drive_sign * linear_x / max_linear_x * raw_drive_max
    return raw_vx, raw_wz


def protocol_self_test() -> None:
    """Validate both the known packet bytes and the physical-axis mapping."""
    cases = (
        (0.0, 0.0,
         "A60000000000000000000000000000000000000000000000000000000000CAA6"),
        (1.0, 0.0,
         "A60000000000000000000000000000000000803F000000000000000000008987"),
        (-1.0, 0.0,
         "A6000000000000000000000000000000000080BF000000000000000000009215"),
        (0.0, 1.0,
         "A600000000000000000000000000000000000000000000000000803F0000CD47"),
    )
    for raw_vx, raw_wz, expected in cases:
        actual = build_velocity_frame(raw_vx, raw_wz).hex().upper()
        if actual != expected:
            raise AssertionError(
                f"protocol mismatch at raw_vx={raw_vx}, raw_wz={raw_wz}\n"
                f"expected: {expected}\nactual:   {actual}"
            )

    mapping_cases = (
        (0.20, 0.0, 0.0, -0.10, "forward"),
        (-0.20, 0.0, 0.0, 0.10, "backward"),
        (0.0, 0.35, -0.20, 0.0, "left"),
        (0.0, -0.35, 0.20, 0.0, "right"),
    )
    for linear_x, angular_z, expected_vx, expected_wz, name in mapping_cases:
        raw_vx, raw_wz = map_ros_command(
            linear_x, angular_z, 0.20, 0.35, 0.10, 0.20
        )
        if not (
            math.isclose(raw_vx, expected_vx, abs_tol=1e-7)
            and math.isclose(raw_wz, expected_wz, abs_tol=1e-7)
        ):
            raise AssertionError(
                f"{name} mapping failed: raw_vx={raw_vx}, raw_wz={raw_wz}"
            )
    print("[PASS] Protocol: 4 known frames matched byte for byte.")
    print("[PASS] Mapping: ROS forward/backward/left/right signs are correct.")


def calibrated_mapping(raw_vx, raw_wz, linear_x, angular_z,
                       forward_gain, backward_gain, left_gain, right_gain,
                       raw_drive_limit, raw_turn_limit):
    drive_gain = forward_gain if linear_x >= 0 else backward_gain
    turn_gain = left_gain if angular_z >= 0 else right_gain
    unbounded_vx, unbounded_wz = raw_vx * turn_gain, raw_wz * drive_gain
    output_vx = clamp(unbounded_vx, raw_turn_limit)
    output_wz = clamp(unbounded_wz, raw_drive_limit)
    saturated = (abs(unbounded_vx - output_vx) > 1e-9 or
                 abs(unbounded_wz - output_wz) > 1e-9)
    return output_vx, output_wz, saturated


def run_ros_bridge() -> int:
    try:
        import serial
        from serial.tools import list_ports
    except ImportError as exc:
        print(
            "[FAIL] pyserial unavailable. Install: sudo apt install python3-serial",
            file=sys.stderr,
        )
        return 2

    try:
        import rclpy
        from geometry_msgs.msg import TwistStamped
        from std_msgs.msg import String
        from rclpy.node import Node
        from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile
        from rclpy.qos import ReliabilityPolicy
    except ImportError as exc:
        print(
            "[FAIL] ROS 2 Python modules unavailable. First run: "
            "source /opt/ros/foxy/setup.bash",
            file=sys.stderr,
        )
        return 2

    class RosToChassisBridge(Node):
        def __init__(self) -> None:
            super().__init__("ros_to_chassis_bridge")

            defaults = {
                "cmd_vel_topic": "/cmd_vel",
                "port": "auto",
                "baud_rate": 115200,
                "send_rate_hz": 20.0,
                "cmd_timeout_sec": 0.30,
                "reconnect_interval_sec": 1.0,
                "max_linear_x": 0.20,
                "max_angular_z": 0.35,
                # Base scaling; direction gains below apply the adopted settings.
                "raw_drive_max": 0.10,
                "raw_turn_max": 0.20,
                "drive_sign": -1.0,
                "turn_sign": -1.0,
                "expected_frame_id": "vehicle",
                "log_commands": True,
                "dry_run": False,
                "status_topic": "/rostoc/status",
                "forward_gain": 7.8125,
                "backward_gain": 6.25,
                "left_gain": 2.0,
                "right_gain": 1.69,
                "raw_drive_limit": 0.50,
                "raw_turn_limit": 0.50,
            }
            for name, value in defaults.items():
                self.declare_parameter(name, value)
            for name in defaults:
                setattr(self, name, self.get_parameter(name).value)
            self._validate_parameters()

            self.connection: Optional[serial.Serial] = None
            self.connected_port = ""
            self.next_connect_time = 0.0
            self.last_command_time: Optional[float] = None
            self.linear_x = 0.0
            self.angular_z = 0.0
            self.tx_frames = 0
            self.rx_bytes = 0
            self.last_log_time = 0.0
            self.frame_warning_sent = False
            self.lateral_warning_sent = False
            self.rx_commands = 0
            self.simulated_frames = 0
            self.last_raw = (0.0, 0.0)
            self.output_state = "STARTING"
            self.saturated = False
            self.status_pub = self.create_publisher(String, self.status_topic, 2)
            self.status_timer = self.create_timer(0.20, self._publish_status)

            qos = QoSProfile(
                history=HistoryPolicy.KEEP_LAST,
                depth=2,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.VOLATILE,
            )
            self.subscription = self.create_subscription(
                TwistStamped, self.cmd_vel_topic, self._command_callback, qos
            )
            self.timer = self.create_timer(
                1.0 / float(self.send_rate_hz), self._timer_callback
            )
            self.get_logger().info(
                "Listening for TwistStamped on %s; send rate %.1f Hz, "
                "watchdog %.2f s"
                % (self.cmd_vel_topic, self.send_rate_hz, self.cmd_timeout_sec)
            )
            self.get_logger().info(
                "Mapping: ROS +linear.x -> raw -wz (forward), "
                "ROS +angular.z -> raw -vx (left)"
            )
            if self.dry_run:
                self.get_logger().warn("DRY RUN: ROS receives/encodes commands; USB is never opened")

        def _validate_parameters(self) -> None:
            positive = (
                "baud_rate", "send_rate_hz", "cmd_timeout_sec",
                "reconnect_interval_sec", "max_linear_x", "max_angular_z",
                "raw_drive_max", "raw_turn_max",
                "forward_gain", "backward_gain", "left_gain", "right_gain",
                "raw_drive_limit", "raw_turn_limit",
            )
            for name in positive:
                value = float(getattr(self, name))
                if not math.isfinite(value) or value <= 0.0:
                    raise ValueError(f"parameter {name} must be finite and positive")
            if float(self.send_rate_hz) > 100.0:
                raise ValueError("parameter send_rate_hz must be at most 100")
            if float(self.raw_drive_max) > 0.80:
                raise ValueError("parameter raw_drive_max must be at most 0.80")
            if float(self.raw_turn_max) > 0.50:
                raise ValueError("parameter raw_turn_max must be at most 0.50")
            if self.raw_drive_limit > 0.80 or self.raw_turn_limit > 0.50:
                raise ValueError("raw limits must be <= 0.80 (drive), <= 0.50 (turn)")
            for name in ("drive_sign", "turn_sign"):
                if float(getattr(self, name)) not in (-1.0, 1.0):
                    raise ValueError(f"parameter {name} must be -1.0 or 1.0")

        def _command_callback(self, message) -> None:
            self.rx_commands += 1
            linear_x = float(message.twist.linear.x)
            angular_z = float(message.twist.angular.z)
            if not math.isfinite(linear_x) or not math.isfinite(angular_z):
                self.last_command_time = None
                self.get_logger().error("Rejected non-finite /cmd_vel; sending STOP")
                return
            if (
                self.expected_frame_id
                and message.header.frame_id
                and message.header.frame_id != self.expected_frame_id
                and not self.frame_warning_sent
            ):
                self.get_logger().warn(
                    "Received frame_id '%s', expected '%s'; values are used as "
                    "base-frame commands"
                    % (message.header.frame_id, self.expected_frame_id)
                )
                self.frame_warning_sent = True
            if abs(float(message.twist.linear.y)) > 1e-6 and not self.lateral_warning_sent:
                self.get_logger().warn(
                    "linear.y is ignored because this chassis is differential drive"
                )
                self.lateral_warning_sent = True
            self.linear_x = linear_x
            self.angular_z = angular_z
            self.last_command_time = time.monotonic()

        def _find_port(self) -> str:
            if str(self.port).lower() != "auto":
                return str(self.port)
            matches = [
                item.device
                for item in list_ports.comports()
                if item.vid == STM32_USB_VID and item.pid == STM32_USB_PID
            ]
            if not matches:
                raise RuntimeError("STM32 USB CDC 0483:5740 not found")
            if len(matches) > 1:
                raise RuntimeError(
                    "multiple STM32 ports found: " + ", ".join(matches)
                )
            return matches[0]

        def _connect(self, now: float) -> bool:
            if self.connection is not None:
                return True
            if now < self.next_connect_time:
                return False
            self.next_connect_time = now + float(self.reconnect_interval_sec)
            try:
                port = self._find_port()
                connection = serial.Serial(
                    port=port,
                    baudrate=int(self.baud_rate),
                    bytesize=serial.EIGHTBITS,
                    parity=serial.PARITY_NONE,
                    stopbits=serial.STOPBITS_ONE,
                    timeout=0,
                    write_timeout=0.20,
                    exclusive=True,
                )
                connection.reset_input_buffer()
                connection.reset_output_buffer()
                self.connection = connection
                self.connected_port = port
                # A command received before a disconnect must never restart motion.
                self.last_command_time = None
                self._write_frame(0.0, 0.0)
                self.get_logger().info(
                    "Opened %s; STOP sent. Waiting for a new /cmd_vel." % port
                )
                return True
            except (RuntimeError, OSError, serial.SerialException) as exc:
                self.get_logger().warn("USB not ready: %s" % exc)
                self._close_serial()
                return False

        def _drain_input(self) -> None:
            if self.connection is None:
                return
            waiting = self.connection.in_waiting
            if waiting:
                self.rx_bytes += len(self.connection.read(min(waiting, 4096)))

        def _write_frame(self, raw_vx: float, raw_wz: float) -> None:
            if self.connection is None:
                raise serial.SerialException("serial port is closed")
            self._drain_input()
            written = self.connection.write(build_velocity_frame(raw_vx, raw_wz))
            if written != FRAME_SIZE:
                raise serial.SerialTimeoutException(
                    f"short USB write: {written}/{FRAME_SIZE} bytes"
                )
            self.tx_frames += 1

        def _timer_callback(self) -> None:
            now = time.monotonic()
            connected = bool(self.dry_run) or self._connect(now)
            fresh = (
                self.last_command_time is not None
                and now - self.last_command_time <= float(self.cmd_timeout_sec)
            )
            if fresh:
                try:
                    raw_vx, raw_wz = map_ros_command(
                        self.linear_x,
                        self.angular_z,
                        float(self.max_linear_x),
                        float(self.max_angular_z),
                        float(self.raw_drive_max),
                        float(self.raw_turn_max),
                        float(self.drive_sign),
                        float(self.turn_sign),
                    )
                except ValueError:
                    raw_vx, raw_wz = 0.0, 0.0
                raw_vx, raw_wz, self.saturated = calibrated_mapping(
                    raw_vx, raw_wz, self.linear_x, self.angular_z,
                    self.forward_gain, self.backward_gain, self.left_gain, self.right_gain,
                    self.raw_drive_limit, self.raw_turn_limit)
            else:
                raw_vx, raw_wz = 0.0, 0.0
                self.saturated = False
            self.last_raw = (raw_vx, raw_wz)
            self.output_state = ("ACTIVE" if fresh else "STOP/watchdog")
            if not connected:
                self.output_state = "NO_USB"
                return
            try:
                if self.dry_run:
                    build_velocity_frame(raw_vx, raw_wz)
                    self.simulated_frames += 1
                else:
                    self._write_frame(raw_vx, raw_wz)
                if bool(self.log_commands) and now - self.last_log_time >= 1.0:
                    state = "ACTIVE" if fresh else "STOP/watchdog"
                    self.get_logger().info(
                        "%s ROS(x=%+.3f,z=%+.3f) -> raw(vx=%+.3f,wz=%+.3f)"
                        % (
                            state,
                            self.linear_x if fresh else 0.0,
                            self.angular_z if fresh else 0.0,
                            raw_vx,
                            raw_wz,
                        )
                    )
                    self.last_log_time = now
            except (OSError, serial.SerialException) as exc:
                self.get_logger().error("USB write failed: %s; reconnecting" % exc)
                self._close_serial()
                self.last_command_time = None
                self.output_state = "USB_ERROR"

        def _publish_status(self) -> None:
            import json
            age = (None if self.last_command_time is None else
                   time.monotonic() - self.last_command_time)
            self.status_pub.publish(String(data=json.dumps({
                "cmd_vel_topic": self.cmd_vel_topic,
                "dry_run": bool(self.dry_run),
                "connected": self.connection is not None,
                "state": self.output_state,
                "rx_commands": self.rx_commands,
                "tx_frames": self.tx_frames,
                "simulated_frames": self.simulated_frames,
                "command_age_sec": age,
                "linear_x": self.linear_x,
                "angular_z": self.angular_z,
                "raw_vx": self.last_raw[0],
                "raw_wz": self.last_raw[1],
                "saturated": self.saturated,
                "max_linear_x": self.max_linear_x,
                "max_angular_z": self.max_angular_z,
                "raw_drive_max": self.raw_drive_max,
                "raw_turn_max": self.raw_turn_max,
                "raw_drive_limit": self.raw_drive_limit,
                "raw_turn_limit": self.raw_turn_limit,
                "forward_gain": self.forward_gain,
                "backward_gain": self.backward_gain,
                "left_gain": self.left_gain,
                "right_gain": self.right_gain,
            })))

        def _close_serial(self) -> None:
            connection = self.connection
            self.connection = None
            self.connected_port = ""
            if connection is not None:
                try:
                    connection.close()
                except (OSError, serial.SerialException):
                    pass

        def stop_and_close(self) -> None:
            connection = self.connection
            if connection is not None:
                stop_frame = build_velocity_frame(0.0, 0.0)
                try:
                    for _ in range(6):
                        written = connection.write(stop_frame)
                        if written != FRAME_SIZE:
                            break
                        self.tx_frames += 1
                        time.sleep(0.05)
                    connection.flush()
                    self.get_logger().info(
                        "Final STOP sent; TX frames=%d, RX bytes=%d"
                        % (self.tx_frames, self.rx_bytes)
                    )
                except (OSError, serial.SerialException) as exc:
                    self.get_logger().error("Final STOP failed: %s" % exc)
            self._close_serial()

    rclpy.init(args=sys.argv)
    node = None
    exit_code = 0
    try:
        node = RosToChassisBridge()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except (ValueError, RuntimeError) as exc:
        print(f"[FAIL] {exc}", file=sys.stderr)
        exit_code = 2
    finally:
        if node is not None:
            node.stop_and_close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return exit_code


def main() -> int:
    try:
        protocol_self_test()
    except AssertionError as exc:
        print(f"[FAIL] {exc}", file=sys.stderr)
        return 2
    if "--self-test" in sys.argv[1:]:
        if len(sys.argv) != 2:
            print("[FAIL] --self-test cannot be combined with ROS arguments", file=sys.stderr)
            return 2
        print("[SAFE] ROS and USB were not opened; no command was transmitted.")
        return 0
    return run_ros_bridge()


if __name__ == "__main__":
    raise SystemExit(main())


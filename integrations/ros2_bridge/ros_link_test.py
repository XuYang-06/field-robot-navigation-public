#!/usr/bin/env python3
"""Interactive ROS 2 Foxy execution/link and manual velocity calibration test.

Publishes TwistStamped (never opens USB). Requires the accompanying rostoc.py
status topic. Menu numbering follows motor_link_test: right/left/back/forward.
"""
import argparse
import csv
import json
import math
import os
import sys
import time
import unicodedata
from datetime import datetime


def normalize(value):
    return unicodedata.normalize("NFKC", value).replace("\x1b[200~", "").replace(
        "\x1b[201~", "").strip().lower()


def calibration_result(command, seconds, measured, gain):
    if not all(math.isfinite(v) and v > 0 for v in
               (abs(command), seconds, measured, gain)):
        raise ValueError("command, duration, measured magnitude and gain must be positive")
    expected = abs(command) * seconds
    ratio = measured / expected
    ideal = gain / ratio
    # Conservative recommendation, not automatically applied.
    next_gain = max(gain * 0.80, min(gain * 1.25, ideal))
    return dict(expected=expected, measured=measured,
                measured_average=measured / seconds,
                error_percent=(ratio - 1.0) * 100.0,
                ideal_gain=ideal, suggested_gain=next_gain)


def self_test():
    result = calibration_result(0.1, 2.0, 0.02, 1.0)
    assert math.isclose(result["ideal_gain"], 10.0)
    assert math.isclose(result["suggested_gain"], 1.25)
    assert math.isclose(result["error_percent"], -90.0)
    try:
        calibration_result(0.1, 2.0, 0.0, 1.0)
    except ValueError:
        pass
    else:
        raise AssertionError("zero displacement must not produce infinite gain")
    assert normalize("ＲＵＮ") == "run"
    print("[PASS] Calibration math, bounded gain recommendation, input normalization.")
    print("[SAFE] ROS and USB were not opened.")


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--topic", default="/cmd_vel")
    parser.add_argument("--status-topic", default="/rostoc/status")
    parser.add_argument("--frame-id", default="vehicle")
    parser.add_argument("--speed", type=float, default=0.05,
                        help="ROS linear speed, m/s (0 < speed <= 0.20)")
    parser.add_argument("--yaw-rate", type=float, default=0.10,
                        help="ROS angular speed, rad/s (0 < rate <= 0.35)")
    parser.add_argument("--duration", type=float, default=2.0,
                        help="movement duration in seconds (0.5 .. 10)")
    parser.add_argument("--rate", type=float, default=20.0)
    parser.add_argument("--output-dir", default="ros_link_results")
    parser.add_argument("--self-test", action="store_true")
    args = parser.parse_args()
    for name, low, high in (("speed", 0.001, 0.20), ("yaw_rate", 0.001, 0.35),
                            ("duration", 0.5, 10.0), ("rate", 10.0, 50.0)):
        value = getattr(args, name)
        if not math.isfinite(value) or not low <= value <= high:
            parser.error("--%s must be in [%s, %s]" % (name.replace("_", "-"), low, high))
    return args


def run(args):
    try:
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
        from geometry_msgs.msg import TwistStamped
        from std_msgs.msg import String
    except ImportError:
        print("[FAIL] Run source /opt/ros/foxy/setup.bash and use /usr/bin/python3.")
        return 2

    class LinkTest(Node):
        def __init__(self):
            super().__init__("ros_link_test")
            qos = QoSProfile(depth=2, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.VOLATILE)
            self.pub = self.create_publisher(TwistStamped, args.topic, qos)
            self.sub = self.create_subscription(String, args.status_topic, self.on_status, qos)
            self.status = None
            self.status_time = 0.0
            self.history = []
            self.capture = False

        def on_status(self, msg):
            try:
                status = json.loads(msg.data)
                if status.get("cmd_vel_topic") != args.topic:
                    return
                self.status = status
                self.status_time = time.monotonic()
                if self.capture:
                    self.history.append(status)
            except (ValueError, TypeError):
                pass

        def send(self, x=0.0, z=0.0):
            msg = TwistStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = args.frame_id
            msg.twist.linear.x = float(x)
            msg.twist.angular.z = float(z)
            self.pub.publish(msg)

        def pump(self, seconds):
            deadline = time.monotonic() + seconds
            while rclpy.ok() and time.monotonic() < deadline:
                rclpy.spin_once(self, timeout_sec=min(0.05, max(0.0, deadline-time.monotonic())))

        def stop(self, seconds=0.6):
            deadline = time.monotonic() + seconds
            while rclpy.ok() and time.monotonic() < deadline:
                self.send()
                self.pump(1.0 / args.rate)

        def check(self):
            self.pump(0.35)
            others = [e.node_namespace.rstrip("/") + "/" + e.node_name
                      for e in self.get_publishers_info_by_topic(args.topic)
                      if e.node_name != self.get_name() or e.node_namespace != self.get_namespace()]
            if others:
                raise RuntimeError("other command publishers exist: %s; stop algorithm/CLI first" % others)
            subscriptions = self.get_subscriptions_info_by_topic(args.topic)
            if not any(e.node_name == "ros_to_chassis_bridge" and
                       e.topic_type == "geometry_msgs/msg/TwistStamped" for e in subscriptions):
                raise RuntimeError("matching ros_to_chassis_bridge subscription not discovered")
            status = self.status
            if status is None or time.monotonic() - self.status_time > 1.0:
                raise RuntimeError("no fresh bridge status; install updated rostoc.py")
            if not status.get("dry_run") and not status.get("connected"):
                raise RuntimeError("USB disconnected; use bridge dry_run for ROS-only tests")
            if args.speed > status["max_linear_x"] or args.yaw_rate > status["max_angular_z"]:
                raise RuntimeError("test input exceeds bridge ROS limits; lower speed/yaw-rate")
            return dict(status)

        def movement(self, x, z):
            # Establish STOP and fresh discovery/status before each movement.
            self.stop()
            before = self.check()
            self.history = []
            self.capture = True
            start = time.monotonic()
            deadline = start + args.duration
            next_send = start
            try:
                while rclpy.ok() and time.monotonic() < deadline:
                    now = time.monotonic()
                    if now >= next_send:
                        self.send(x, z)
                        next_send = now + 1.0 / args.rate
                    self.pump(min(0.01, max(0.0, deadline-time.monotonic())))
                    if time.monotonic() - self.status_time > 1.0:
                        raise RuntimeError("bridge status lost during movement")
                    if not self.status.get("dry_run") and not self.status.get("connected"):
                        raise RuntimeError("USB connection lost during movement")
                elapsed = time.monotonic() - start
            finally:
                self.capture = False
                self.stop()
            matches = [s for s in self.history if s.get("state") == "ACTIVE" and
                       math.isclose(s.get("linear_x", 999), x, abs_tol=1e-5) and
                       math.isclose(s.get("angular_z", 999), z, abs_tol=1e-5)]
            if not matches or self.status["rx_commands"] <= before["rx_commands"]:
                raise RuntimeError("no bridge acknowledgement of requested command")
            count_name = "simulated_frames" if before["dry_run"] else "tx_frames"
            if matches[-1][count_name] <= before[count_name]:
                raise RuntimeError("bridge output frame counter did not advance")
            if abs(self.status.get("raw_vx", 999)) > 1e-6 or abs(self.status.get("raw_wz", 999)) > 1e-6:
                raise RuntimeError("STOP not confirmed by bridge status")
            print("[PASS] Matching ROS input acknowledged; %s advanced; zero output confirmed." % count_name)
            print("[INFO] Last active raw(vx=%+.4f,wz=%+.4f), saturated=%s" %
                  (matches[-1]["raw_vx"], matches[-1]["raw_wz"], matches[-1]["saturated"]))
            return elapsed, before, matches[-1]

        def watchdog(self):
            self.stop()
            self.check()
            # STOP messages only: tests timeout state without unattended movement.
            self.send()
            self.pump(0.15)
            self.pump(1.2)
            if self.status.get("state") != "STOP/watchdog":
                raise RuntimeError("watchdog did not enter STOP state")
            print("[PASS] After publication stopped, bridge entered STOP/watchdog.")
            print("[NOTE] This checks software timeout with zero command, not MCU disconnect braking.")

    rclpy.init(args=[])
    node = LinkTest()
    os.makedirs(args.output_dir, exist_ok=True)
    session = datetime.now().strftime("%Y%m%d_%H%M%S")
    csv_path = os.path.join(args.output_dir, "measurements_" + session + ".csv")
    actions = {"1": (0.0, -args.yaw_rate, "right"),
               "2": (0.0, args.yaw_rate, "left"),
               "3": (-args.speed, 0.0, "backward"),
               "4": (args.speed, 0.0, "forward")}
    fields = ["timestamp", "direction", "command", "duration_sec", "expected",
              "measured", "measured_average", "error_percent", "raw_vx", "raw_wz",
              "gain_used", "ideal_gain", "suggested_gain", "saturated"]
    try:
        print("[WAIT] Discovering bridge. Stop navigation and other cmd_vel publishers first.")
        node.pump(2.0)
        status = node.check()
        print("[PASS] Bridge subscription and fresh status discovered.")
        print("[MODE] " + ("DRY RUN: no USB output" if status["dry_run"] else "LIVE USB: wheels may move"))
        print("Keep wheels raised for direction tests; measure on a clear flat floor for calibration.")
        if normalize(input("Type RUN to enable menu: ")) != "run":
            return 0
        while rclpy.ok():
            print("\n1 Right turn  2 Left turn  3 Backward  4 Forward")
            print("5 STOP  s Status  w Zero-command watchdog test  q STOP and quit")
            print("ROS speed=%.3f m/s, yaw=%.3f rad/s, duration=%.2f s" %
                  (args.speed, args.yaw_rate, args.duration))
            choice = normalize(input("Selection: "))
            if choice in ("q", "quit", "exit"):
                break
            if choice == "s":
                node.pump(0.4)
                print(json.dumps(node.status, indent=2))
            elif choice == "5":
                node.stop()
                print("[STOP] Zero messages published.")
            elif choice == "w":
                node.watchdog()
            elif choice in actions:
                x, z, direction = actions[choice]
                print("[RUN] %s: ROS x=%+.3f z=%+.3f" % (direction, x, z))
                elapsed, before, active = node.movement(x, z)
                if before["dry_run"]:
                    print("[SAFE] Dry run complete; no physical calibration recorded.")
                    continue
                turn = x == 0.0
                expected = abs(z if turn else x) * elapsed
                print("[TARGET] Integrated command %.4f %s; publish interval %.3f s." %
                      (math.degrees(expected) if turn else expected * 100,
                       "degrees" if turn else "cm", elapsed))
                value = normalize(input("Actual %s magnitude (positive); Enter skips: " %
                                        ("angle in degrees" if turn else "distance in cm")))
                if not value:
                    continue
                try:
                    measured_input = float(value)
                    measured = math.radians(measured_input) if turn else measured_input / 100.0
                    gain_name = direction + "_gain"
                    result = calibration_result(z if turn else x, elapsed, measured, before[gain_name])
                except ValueError as exc:
                    print("[WARN] Measurement rejected: %s. Check dead zone/direction if zero." % exc)
                    continue
                print("[MEASURE] Average=%.4f %s, error=%+.1f%%" %
                      (result["measured_average"], "rad/s" if turn else "m/s", result["error_percent"]))
                row = dict(result, timestamp=datetime.now().isoformat(), direction=direction,
                           command=z if turn else x, duration_sec=elapsed,
                           raw_vx=active["raw_vx"], raw_wz=active["raw_wz"],
                           gain_used=before[gain_name], saturated=active["saturated"])
                exists = os.path.exists(csv_path)
                with open(csv_path, "a", newline="", encoding="utf-8") as handle:
                    writer = csv.DictWriter(handle, fieldnames=fields)
                    if not exists:
                        writer.writeheader()
                    writer.writerow(row)
                if active["saturated"]:
                    print("[WARN] Raw output saturated: gain increase cannot correct this sample.")
                else:
                    print("[SUGGEST] Ideal linear-model gain %.4f; conservative next trial:" % result["ideal_gain"])
                    print("  -p %s:=%.4f" % (gain_name, result["suggested_gain"]))
                    print("Restart bridge with ALL previously calibrated gains. No change applied automatically.")
                print("[SAVED] " + csv_path)
            else:
                print("Unknown selection; no movement sent.")
        return 0
    except (RuntimeError, KeyboardInterrupt, EOFError) as exc:
        print("\n[STOP] %s" % (exc or "interrupted"))
        return 1
    finally:
        try:
            node.stop()
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()


if __name__ == "__main__":
    arguments = parse_args()
    if arguments.self_test:
        self_test()
    else:
        sys.exit(run(arguments))


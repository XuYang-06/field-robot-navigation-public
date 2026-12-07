#!/usr/bin/env python3
"""Review an independent SDK Sport probe; motion requires explicit --execute.

Default/dry-run uses only the Python standard library and prints the plan.
Execute only after site approval and stopping navigation. This script never
changes robot posture, gait, operating mode or joystick ownership.
"""
import argparse
import datetime
import json
import math
import os
from pathlib import Path
import shlex
import signal
import statistics
import subprocess
import sys
import threading
import time


FORBIDDEN_PROCESSES = {
    "go2_sport_command_gate", "go2_sport_command_gate.py", "pathFollower", "pathFollower.py",
    "vel_ctrl", "vel_ctrl.py", "velctrl", "velctrl.py", "velocity_controller", "velocity_controller.py",
}
MEASUREMENT_LIMITS = {
    "minimum_samples": 3, "freshness_seconds": .30,
    "before_window_seconds": .40, "before_minimum_span_seconds": .30,
    "after_window_seconds": .30, "after_minimum_span_seconds": .15,
    "stationary_planar_speed_mps": .03, "stationary_yaw_speed_radps": .10,
    "response_displacement_m": .02, "response_trajectory_span_m": .02,
    "response_median_planar_speed_mps": .03,
}


def summarize_samples(samples, now):
    if not samples:
        return {"sample_count": 0, "span_seconds": 0., "last_sample_age_seconds": None}
    positions = [item["position"] for item in samples]
    planar_speeds = [math.hypot(item["velocity"][0], item["velocity"][1]) for item in samples]
    yaw_anchor = samples[-1]["yaw"]
    yaw_offsets = [math.atan2(math.sin(item["yaw"] - yaw_anchor), math.cos(item["yaw"] - yaw_anchor))
                   for item in samples]
    yaw_median = yaw_anchor + statistics.median(yaw_offsets)
    summary = {
        "sample_count": len(samples), "span_seconds": samples[-1]["t"] - samples[0]["t"],
        "last_sample_age_seconds": max(0., now - samples[-1]["t"]),
        "first_sample_t": samples[0]["t"], "last_sample_t": samples[-1]["t"],
        "median_position": [statistics.median(point[axis] for point in positions) for axis in range(3)],
        "median_yaw": math.atan2(math.sin(yaw_median), math.cos(yaw_median)),
        "max_planar_speed_mps": max(planar_speeds),
        "median_planar_speed_mps": statistics.median(planar_speeds),
        "max_abs_yaw_speed_radps": max(abs(item["yaw_speed"]) for item in samples),
        "median_velocity": [statistics.median(item["velocity"][axis] for item in samples) for axis in range(3)],
    }
    stamped = [item for item in samples if "stamp_ns" in item]
    summary["stamp_fields_present"] = bool(stamped)
    if stamped:
        summary["unique_stamp_count"] = len({item["stamp_ns"] for item in stamped})
        summary["last_stamp_advance_age_seconds"] = max(0., now - stamped[-1]["last_stamp_advance_t"])
    return summary


def stationary_window(summary, minimum_span):
    return (summary["sample_count"] >= MEASUREMENT_LIMITS["minimum_samples"] and
            summary["span_seconds"] >= minimum_span and
            summary["last_sample_age_seconds"] <= MEASUREMENT_LIMITS["freshness_seconds"] and
            summary["max_planar_speed_mps"] <= MEASUREMENT_LIMITS["stationary_planar_speed_mps"] and
            summary["max_abs_yaw_speed_radps"] <= MEASUREMENT_LIMITS["stationary_yaw_speed_radps"] and
            (not summary.get("stamp_fields_present") or
             (summary["unique_stamp_count"] >= 2 and
              summary["last_stamp_advance_age_seconds"] <= MEASUREMENT_LIMITS["freshness_seconds"])))


def summarize_motion(report, now, duration):
    """Describe measured response independently of SDK interface completion."""
    before = report.get("before_baseline", {"sample_count": 0, "usable_for_baseline": False})
    after_samples = [item for item in report["samples"] if item["phase"] == "AFTER" and
                     now - item["t"] <= MEASUREMENT_LIMITS["after_window_seconds"]]
    after = summarize_samples(after_samples, now)
    after["usable_for_stop"] = stationary_window(after, MEASUREMENT_LIMITS["after_minimum_span_seconds"])
    during_samples = [item for item in report["samples"] if item["phase"] == "DURING"]
    during = summarize_samples(during_samples, now)
    if during_samples:
        xs, ys = [item["position"][0] for item in during_samples], [item["position"][1] for item in during_samples]
        during["trajectory_span_m"] = math.hypot(max(xs) - min(xs), max(ys) - min(ys))
        during["x_range_m"], during["y_range_m"] = max(xs) - min(xs), max(ys) - min(ys)
    report["after_stationary_window"], report["during_motion"] = after, during
    report["stopped_observed"] = after["usable_for_stop"]
    report["movement_response"] = "indeterminate"
    report["measurement_thresholds"] = dict(MEASUREMENT_LIMITS)
    if before.get("usable_for_baseline") and after["sample_count"]:
        delta = [after["median_position"][axis] - before["median_position"][axis] for axis in range(3)]
        report["median_position_delta_m"] = delta
        report["measured_displacement_m"] = math.hypot(delta[0], delta[1])
        report["median_yaw_delta_rad"] = math.atan2(math.sin(after["median_yaw"] - before["median_yaw"]),
                                                  math.cos(after["median_yaw"] - before["median_yaw"]))
        report["after_velocity_mps"] = after["median_velocity"]
        report["after_max_planar_speed_mps"] = after["max_planar_speed_mps"]
        report["after_max_abs_yaw_speed_radps"] = after["max_abs_yaw_speed_radps"]
    enough_during = (during["sample_count"] >= MEASUREMENT_LIMITS["minimum_samples"] and
                      during["span_seconds"] >= min(.15, duration * .5))
    if (report["move_attempts"] > 0 and report.get("control_observation_valid", False) and
            report.get("telemetry_stamp_valid", True) and before.get("usable_for_baseline") and
            after["usable_for_stop"] and enough_during):
        response_seen = (report["measured_displacement_m"] >= MEASUREMENT_LIMITS["response_displacement_m"] or
                         (during["trajectory_span_m"] >= MEASUREMENT_LIMITS["response_trajectory_span_m"] and
                          during["median_planar_speed_mps"] >= MEASUREMENT_LIMITS["response_median_planar_speed_mps"]))
        report["movement_response"] = "observed" if response_seen else "not_observed"


def request_signature(request):
    header = request.header
    return (int(header.identity.id), int(header.identity.api_id), str(request.parameter),
            int(header.lease.id), int(header.policy.priority), bool(header.policy.noreply))


def signature_fields(signature):
    return dict(zip(("id", "api_id", "parameter", "lease_id", "priority", "noreply"), signature))


class RequestObservation:
    def __init__(self, elapsed):
        self.lock, self.elapsed = threading.Lock(), elapsed
        self.own_signatures, self.sent, self.own, self.foreign = set(), [], [], []

    def register(self, method, signature):
        with self.lock:
            self.own_signatures.add(signature)
            self.sent.append({"t": self.elapsed(), "sdk_method": method, **signature_fields(signature)})

    def observe(self, request):
        self.observe_signature(request_signature(request))

    def observe_signature(self, signature):
        signature = tuple(signature)
        with self.lock:
            records = self.own if signature in self.own_signatures else self.foreign
            records.append({"t": self.elapsed(), **signature_fields(signature)})

    def require_no_foreign(self):
        with self.lock:
            if self.foreign:
                raise RuntimeError("Foreign Sport request observed; aborting independent probe")

    def results(self):
        with self.lock:
            own_move_seen = any(item["api_id"] == 1008 for item in self.own)
            return {"own_requests_sent": list(self.sent), "own_requests_observed": list(self.own),
                    "foreign_requests_observed": list(self.foreign), "own_move_loopback_observed": own_move_seen,
                    "control_observation_valid": own_move_seen and not self.foreign}


def instrument_sdk_requests(client, observer):
    """Wrap this instance's bound sends; preserve request objects and returns."""
    stub = getattr(client, "_ClientBase__stub")
    for method in ("Send", "SendRequest"):
        original = getattr(stub, method)

        def wrapped(request, timeout, original=original, method=method):
            observer.register(method, request_signature(request))
            return original(request, timeout)

        setattr(stub, method, wrapped)


def ros_observer_worker(connection):
    """Spawned ROS-only process: no official SDK imports or Sport publisher."""
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from unitree_api.msg import Request
    node = None
    try:
        rclpy.init(args=[])
        node = rclpy.create_node("independent_sport_response_graph_observer")

        def observed(request):
            connection.send({"kind": "request", "signature": request_signature(request)})

        subscription = node.create_subscription(
            Request, "/api/sport/request", observed,
            QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE))
        next_counts = 0.
        while rclpy.ok():
            if connection.poll() and connection.recv() == "close":
                break
            rclpy.spin_once(node, timeout_sec=.02)
            if time.monotonic() >= next_counts:
                connection.send({"kind": "counts", "t": time.monotonic(), "publishers": node.count_publishers("/api/sport/request"),
                                 "subscribers": node.count_subscribers("/api/sport/request")})
                next_counts = time.monotonic() + .05
    except BaseException as error:
        try:
            connection.send({"kind": "error", "error": repr(error)})
        except (BrokenPipeError, EOFError, OSError):
            pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        connection.close()


class RosObserverProcess:
    """Parent-side graph/request proxy; never initializes ROS in the SDK process."""
    def __init__(self, requests):
        import multiprocessing
        context = multiprocessing.get_context("spawn")
        self.connection, child_connection = context.Pipe(duplex=True)
        self.process = context.Process(target=ros_observer_worker, args=(child_connection,),
                                       name="sport_probe_ros_observer")
        self.requests, self.counts = requests, {"publishers": 0, "subscribers": 0}
        self.last_counts_time = None
        self.process.start()
        child_connection.close()

    def count_publishers(self, topic):
        return self.counts["publishers"]

    def count_subscribers(self, topic):
        return self.counts["subscribers"]

    def spin_once(self, timeout_sec=.02):
        ready = self.connection.poll(timeout_sec)
        for _ in range(200):
            if not ready:
                break
            try:
                message = self.connection.recv()
            except (EOFError, OSError) as error:
                raise RuntimeError("ROS observer pipe closed") from error
            if message["kind"] == "counts":
                self.counts = {"publishers": message["publishers"], "subscribers": message["subscribers"]}
                self.last_counts_time = message["t"]
            elif message["kind"] == "request":
                self.requests.observe_signature(message["signature"])
            elif message["kind"] == "error":
                raise RuntimeError("ROS observer failed: " + message["error"])
            ready = self.connection.poll()
        if not self.process.is_alive():
            raise RuntimeError("ROS observer exited with code " + str(self.process.exitcode))
        if self.last_counts_time is not None and time.monotonic() - self.last_counts_time > .5:
            raise RuntimeError("ROS observer heartbeat became stale")

    def close(self):
        try:
            if self.process.is_alive():
                try:
                    self.connection.send("close")
                except (BrokenPipeError, EOFError, OSError):
                    pass
                self.process.join(timeout=1.)
            if self.process.is_alive():
                self.process.terminate()
                self.process.join(timeout=1.)
            if self.process.is_alive():
                self.process.kill()
                self.process.join(timeout=.5)
        finally:
            self.connection.close()


def check_eth0_carrier():
    """Read Linux link state without opening DDS or sending network traffic."""
    try:
        carrier = Path("/sys/class/net/eth0/carrier").read_text(encoding="ascii").strip()
    except OSError as error:
        raise RuntimeError("Cannot read eth0 carrier: " + str(error)) from error
    if carrier != "1":
        raise RuntimeError("eth0 has no carrier; reconnect/power the robot before execution")
    return 1


def eth0_preflight():
    """Query the primary IPv4 address via a read-only Linux interface ioctl."""
    carrier = check_eth0_carrier()
    import fcntl
    import socket
    import struct
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as query:
            address = fcntl.ioctl(query.fileno(), 0x8915, struct.pack("256s", b"eth0"))
        ipv4 = socket.inet_ntoa(address[20:24])
    except OSError as error:
        raise RuntimeError("eth0 has no readable IPv4 address: " + str(error)) from error
    if ipv4 == "0.0.0.0":
        raise RuntimeError("eth0 has no configured IPv4 address")
    return {"carrier": carrier, "ipv4": ipv4, "method": "read-only carrier/sysfs and SIOCGIFADDR ioctl"}


def conflicting_processes():
    result = subprocess.run(["ps", "-eo", "pid=,comm=,args="], check=True, capture_output=True, text=True)
    conflicts = []
    for line in result.stdout.splitlines():
        parts = line.strip().split(None, 2)
        if len(parts) < 2 or int(parts[0]) == os.getpid():
            continue
        try:
            tokens = shlex.split(parts[2] if len(parts) > 2 else "")
        except ValueError:
            tokens = []
        names = {Path(parts[1]).name} | {Path(token).name for token in tokens}
        if names & FORBIDDEN_PROCESSES:
            conflicts.append({"pid": int(parts[0]), "program": parts[1], "command": parts[2] if len(parts) > 2 else ""})
    return conflicts


def plan(args):
    return {
        "action": "EXECUTE_REAL_ROBOT" if args.execute else "DRY_RUN_ONLY",
        "dds_initialized_in_dry_run": False,
        "domain": 0, "interface": "eth0", "official_sdk": "/home/irl/unitree_sdk2_python",
        "move": {"sdk_method": "SportClient.Move", "api_id": 1008,
                 "parameters": {"x": args.speed, "y": 0.0, "z": 0.0},
                 "duration_seconds": args.duration, "target_hz": 20,
                 "maximum_requested_distance_m": args.speed * args.duration},
        "finally_stop": {"sdk_method": "SportClient.StopMove", "api_id": 1003,
                         "parameters": {}, "attempts": 3, "interval_seconds": .05,
                         "when": "Whenever an SDK client was constructed, including preflight abort before any Move"},
        "telemetry": "rt/lf/sportmodestate: position, yaw, velocity, yaw_speed, mode, error_code",
        "execution_checks": ["GO2_MOTION_ARMED=YES", "No matching navigation/control process",
                             "eth0 carrier=1 and IPv4 present before DDS initialization",
                             "eth0 carrier stays 1 during motion; loss triggers finally StopMove",
                             "Real domain 0 and non-localhost DDS", "Sport subscribers > 0",
                             "Publisher count stays at pre-SDK baseline + one SDK publisher",
                             "Fresh stationary Sport baseline covers at least 0.3 seconds before Move",
                             "At least 0.5 seconds of preflight observes no foreign Sport requests",
                             "Foreign request during motion triggers finally StopMove",
                             "Own full-signature Move loopback is required for valid motion evidence"],
        "request_observer": {"topic": "/api/sport/request", "qos": "BEST_EFFORT / VOLATILE",
                             "process": "ROS-only spawned child; parent initializes only official SDK DDS",
                             "subscriber_count_adjustment": "Subtract the observer's own one subscriber",
                             "attribution": "Full id/api_id/parameter/lease_id/priority/noreply signature; never GID"},
        "process_names_checked": sorted(FORBIDDEN_PROCESSES),
        "limits": {"speed_cap_mps": .20, "duration_cap_seconds": 2.0,
                   "sdk_rpc_timeout_seconds": .10, "overall_alarm_seconds": 12.0},
        "measurement_thresholds": dict(MEASUREMENT_LIMITS),
        "measurement_method": "Static BEFORE baseline and AFTER position/yaw medians; DURING XY span and planar speeds",
        "exit_zero_means": "Probe and StopMove API flow completed; inspect movement_response for physical motion evidence",
        "output": str(args.output),
    }


def execute(args, reviewed_plan):
    if os.environ.get("GO2_MOTION_ARMED") != "YES":
        raise RuntimeError("Execution requires GO2_MOTION_ARMED=YES")
    if int(os.environ.get("ROS_DOMAIN_ID", "0")) != 0 or os.environ.get("ROS_LOCALHOST_ONLY", "0") == "1":
        raise RuntimeError("This independent real-robot test requires domain 0 and non-localhost DDS")
    network_preflight = eth0_preflight()
    conflicts = conflicting_processes()
    if conflicts:
        raise RuntimeError("Stop navigation/control processes first: " + json.dumps(conflicts))
    args.output.mkdir(parents=True, exist_ok=False)
    reviewed_plan["eth0_observed_preflight"] = network_preflight
    report = {"plan": reviewed_plan, "phase": "PREFLIGHT", "moves": [], "stops": [], "samples": [],
              "move_attempts": 0, "eth0_preflight": network_preflight}
    state_samples = report["samples"]
    (args.output / "plan.json").write_text(json.dumps(reviewed_plan, indent=2) + "\n", encoding="utf-8")
    stop_requested = threading.Event()
    sample_lock = threading.Lock()
    started = time.monotonic()
    requests = RequestObservation(lambda: time.monotonic() - started)
    stamp_tracking = {"last_stamp_ns": None, "last_advance_t": None,
                      "advances": 0, "duplicates": 0, "regressions": 0}
    client = subscriber = node = None
    phase = "BEFORE"
    old_handlers = {}

    def interrupted(signum, frame):
        stop_requested.set()

    def alarm_expired(signum, frame):
        stop_requested.set()
        raise TimeoutError("Independent probe exceeded its 12-second overall limit")

    def check_interruption():
        if stop_requested.is_set():
            raise KeyboardInterrupt("Stop requested")

    def on_state(message):
        try:
            sample = {"t": time.monotonic() - started, "phase": phase,
                      "position": [float(value) for value in message.position],
                      "yaw": float(message.imu_state.rpy[2]),
                      "velocity": [float(value) for value in message.velocity],
                      "yaw_speed": float(message.yaw_speed), "mode": int(message.mode),
                      "error_code": int(message.error_code)}
            if (all(math.isfinite(value) for key in ("position", "velocity") for value in sample[key]) and
                    math.isfinite(sample["yaw"]) and math.isfinite(sample["yaw_speed"])):
                with sample_lock:
                    stamp = getattr(message, "stamp", None)
                    if stamp is not None and hasattr(stamp, "sec") and hasattr(stamp, "nanosec"):
                        sample["stamp"] = {"sec": int(stamp.sec), "nanosec": int(stamp.nanosec)}
                        stamp_ns = int(stamp.sec) * 1000000000 + int(stamp.nanosec)
                        previous = stamp_tracking["last_stamp_ns"]
                        if previous is None or stamp_ns > previous:
                            stamp_tracking["last_stamp_ns"], stamp_tracking["last_advance_t"] = stamp_ns, sample["t"]
                            if previous is not None:
                                stamp_tracking["advances"] += 1
                        elif stamp_ns == previous:
                            stamp_tracking["duplicates"] += 1
                        else:
                            stamp_tracking["regressions"] += 1
                        sample["stamp_ns"], sample["last_stamp_advance_t"] = stamp_ns, stamp_tracking["last_advance_t"]
                    state_samples.append(sample)
        except (AttributeError, TypeError, ValueError) as error:
            report["telemetry_decode_error"] = repr(error)

    def spin_until(predicate, timeout, description):
        until = time.monotonic() + timeout
        while not predicate():
            check_interruption()
            requests.require_no_foreign()
            if time.monotonic() >= until:
                raise RuntimeError(description)
            node.spin_once(timeout_sec=.02)

    def fresh_state():
        with sample_lock:
            if not state_samples:
                return False
            now, last = time.monotonic() - started, state_samples[-1]
            return (now - last["t"] <= .30 and
                    ("stamp_ns" not in last or now - last["last_stamp_advance_t"] <= .30))

    def baseline_ready():
        now = time.monotonic() - started
        with sample_lock:
            samples = [item for item in state_samples if item["phase"] == "BEFORE" and
                       now - item["t"] <= MEASUREMENT_LIMITS["before_window_seconds"]]
        summary = summarize_samples(samples, now)
        summary["usable_for_baseline"] = stationary_window(summary, MEASUREMENT_LIMITS["before_minimum_span_seconds"])
        report["before_baseline"] = summary
        return summary["usable_for_baseline"]

    try:
        for signum in (signal.SIGINT, signal.SIGTERM, signal.SIGALRM):
            old_handlers[signum] = signal.getsignal(signum)
            signal.signal(signum, alarm_expired if signum == signal.SIGALRM else interrupted)
        signal.setitimer(signal.ITIMER_REAL, 12.0)
        # Foxy RMW and Unitree each explicitly create domain 0. Keep them in
        # separate fresh processes rather than initializing that domain twice.
        # Spawn imports this module without executing main; it never forks DDS.
        node = RosObserverProcess(requests)
        report["ros_observer_pid"] = node.process.pid
        # This observer is one subscriber itself; it is never evidence that the
        # robot's Sport service is listening.
        report["observer_sport_subscribers"] = 1
        spin_until(lambda: node.count_subscribers("/api/sport/request") > 1, 3., "No robot Sport subscriber discovered beyond observer")
        settle = time.monotonic() + .5
        while time.monotonic() < settle:
            check_interruption()
            requests.require_no_foreign()
            node.spin_once(timeout_sec=.02)
        baseline = node.count_publishers("/api/sport/request")
        report["sport_publishers_before_sdk"] = baseline
        report["sport_subscribers_before_sdk"] = node.count_subscribers("/api/sport/request")
        report["robot_sport_subscribers_before_sdk"] = report["sport_subscribers_before_sdk"] - 1
        sys.path.insert(0, "/home/irl/unitree_sdk2_python")
        from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
        from unitree_sdk2py.go2.sport.sport_client import SportClient
        from unitree_sdk2py.idl.unitree_go.msg.dds_ import SportModeState_
        ChannelFactoryInitialize(0, "eth0")
        subscriber = ChannelSubscriber("rt/lf/sportmodestate", SportModeState_)
        subscriber.Init(on_state, 10)
        client = SportClient()
        instrument_sdk_requests(client, requests)
        client.SetTimeout(.10)
        client.Init()
        expected_publishers = baseline + 1
        spin_until(lambda: node.count_publishers("/api/sport/request") == expected_publishers,
                   2., "SDK publisher count did not equal pre-SDK baseline + 1")
        spin_until(fresh_state, 1., "No fresh Sport state before motion")
        quiet_start = time.monotonic()
        spin_until(lambda: baseline_ready() and time.monotonic() - quiet_start >= .5, 2.,
                   "No stationary 0.3-second baseline and foreign-free 0.5-second observation before motion")
        requests.require_no_foreign()
        report["foreign_free_preflight_seconds"] = time.monotonic() - quiet_start
        conflicts = conflicting_processes()
        if conflicts:
            raise RuntimeError("Navigation/control process started during preflight: " + json.dumps(conflicts))
        check_eth0_carrier()
        report["sport_publishers_with_sdk"] = node.count_publishers("/api/sport/request")
        phase, report["phase"] = "DURING", "MOVING"
        movement_start = time.monotonic()
        deadline, next_command, next_guard = movement_start + args.duration, movement_start, movement_start
        while time.monotonic() < deadline:
            check_interruption()
            node.spin_once(timeout_sec=0.)
            requests.require_no_foreign()
            now = time.monotonic()
            if now >= next_guard:
                try:
                    check_eth0_carrier()
                except RuntimeError:
                    report["eth0_carrier_lost"] = True
                    raise
                if node.count_publishers("/api/sport/request") != expected_publishers:
                    raise RuntimeError("Sport publisher count changed during probe")
                if node.count_subscribers("/api/sport/request") <= 1 or not fresh_state():
                    raise RuntimeError("Sport subscriber or state became unavailable")
                if conflicting_processes():
                    raise RuntimeError("A navigation/control process appeared during probe")
                next_guard = now + .25
            if now >= next_command:
                if time.monotonic() >= deadline:
                    break
                # Move is the official no-reply API: code records local send
                # success, while physical response is assessed from telemetry.
                report["move_attempts"] += 1
                code = client.Move(args.speed, 0., 0.)
                report["moves"].append({"t": time.monotonic() - started, "code": code,
                                        "x": args.speed, "y": 0., "z": 0.})
                if code != 0:
                    raise RuntimeError("Official SDK Move send failed with code " + str(code))
                next_command += .05
                if next_command < time.monotonic():
                    next_command = time.monotonic() + .05
            time.sleep(min(.005, max(0., deadline - time.monotonic())))
        report["movement_wall_seconds"] = time.monotonic() - movement_start
    except BaseException as error:
        report["error"] = repr(error)
    finally:
        # Stop is attempted on success, signal, timeout and every SDK-stage
        # failure. The SDK RPC timeout bounds each attempt; no posture/mode API
        # is used. Signals arriving here only set the stop flag.
        signal.setitimer(signal.ITIMER_REAL, 0.)
        phase, report["phase"] = "AFTER", "STOPPING"
        report["cleanup_reason"] = "after_move_attempt" if report["move_attempts"] else "preflight_no_move_attempted"
        report["stop_cleanup_without_move"] = client is not None and report["move_attempts"] == 0
        if client is not None:
            for attempt in range(3):
                try:
                    code = client.StopMove()
                    report["stops"].append({"attempt": attempt + 1, "t": time.monotonic() - started, "code": code})
                except BaseException as error:
                    report["stops"].append({"attempt": attempt + 1, "error": repr(error)})
                if attempt < 2:
                    time.sleep(.05)
            if node is not None:
                until = time.monotonic() + .5
                while time.monotonic() < until:
                    try:
                        node.spin_once(timeout_sec=.02)
                    except Exception as error:
                        report["ros_observer_cleanup_error"] = repr(error)
                        break
        report["stop_acknowledged"] = len(report["stops"]) == 3 and all(item.get("code") == 0 for item in report["stops"])
        with sample_lock:
            report["samples"] = list(state_samples)
            report["telemetry_stamp_observation"] = dict(stamp_tracking)
        report["telemetry_stamp_valid"] = (stamp_tracking["last_stamp_ns"] is None or
                                            (stamp_tracking["advances"] > 0 and stamp_tracking["regressions"] == 0))
        report.update(requests.results())
        report["ros_observer_healthy"] = (node is not None and node.process.is_alive() and
                                           "ros_observer_cleanup_error" not in report)
        report["control_observation_valid"] = report["control_observation_valid"] and report["ros_observer_healthy"]
        report["control_observation_counts"] = {
            "own_sent": len(report["own_requests_sent"]), "own_loopback": len(report["own_requests_observed"]),
            "foreign": len(report["foreign_requests_observed"])}
        summarize_motion(report, time.monotonic() - started, args.duration)
        report["phase"] = ("NOT_STARTED" if client is None else
                           "NO_MOVE_STOP_CLEANUP" if report["move_attempts"] == 0 else
                           "STOPPED" if report["stop_acknowledged"] and report.get("stopped_observed", False)
                           else "STOP_REQUESTED")
        report["probe_api_flow_completed"] = "error" not in report and report["stop_acknowledged"]
        report["wall_seconds"] = time.monotonic() - started
        (args.output / "report.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
        if subscriber is not None and hasattr(subscriber, "Close"):
            subscriber.Close()
        if node is not None:
            node.close()
        for signum, handler in old_handlers.items():
            signal.signal(signum, handler)
        print(json.dumps({key: value for key, value in report.items()
                          if key not in ("samples", "moves", "own_requests_sent", "own_requests_observed")}, indent=2))
    return 0 if report["probe_api_flow_completed"] else 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--dry-run", action="store_true", help="Only print the plan; this is the default")
    mode.add_argument("--execute", action="store_true", help="Perform the reviewed real-robot test after site approval")
    parser.add_argument("--speed", type=float, default=.10)
    parser.add_argument("--duration", type=float, default=2.)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    if not math.isfinite(args.speed) or not 0. < args.speed <= .20:
        parser.error("--speed must be finite and in (0, 0.20] m/s")
    if not math.isfinite(args.duration) or not 0. < args.duration <= 2.:
        parser.error("--duration must be finite and in (0, 2.0] seconds")
    if args.output is None:
        suffix = datetime.datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        args.output = Path.cwd() / "results" / ("independent_sport_probe_" + suffix)
    args.output = args.output.expanduser().resolve()
    if args.output.exists():
        parser.error("--output must be a new path; refusing to overwrite " + str(args.output))
    reviewed_plan = plan(args)
    if not args.execute:
        print(json.dumps(reviewed_plan, indent=2))
        return 0
    return execute(args, reviewed_plan)


if __name__ == "__main__":
    raise SystemExit(main())

"""Pure command validation. All times are supplied by the ROS wrapper."""
import math


class GatePolicy:
    TIMEOUTS = {'ready': 0.75, 'raw': 0.5, 'terrain': 1.2, 'odom': 0.5,
                'bridge': 0.6}

    def __init__(self, max_speed=0.1, max_yaw_rate=0.1, bridge_dry_run=True,
                 expected_final_subscribers=1, check_bridge_capacity=False):
        if (not math.isfinite(max_speed) or not 0 < max_speed <= 3.0 or
                not math.isfinite(max_yaw_rate) or not 0 < max_yaw_rate <= 1.0):
            raise ValueError('Wheel limits: speed in (0, 3.0], yaw in (0, 1.0]')
        self.max_speed, self.max_yaw_rate = max_speed, max_yaw_rate
        self.bridge_dry_run = bridge_dry_run
        self.check_bridge_capacity = check_bridge_capacity
        if (isinstance(expected_final_subscribers, bool) or
                expected_final_subscribers not in (1, 2)):
            raise ValueError('Expected final subscribers must be bridge plus optional planner feedback')
        self.expected_final_subscribers = expected_final_subscribers
        self.inputs = {}
        self.command = None
        self.command_received = None
        self.last_stamp = {}
        self.stop_inputs = {}
        self.stop_latched = False
        self.ever_connected = False

    @staticmethod
    def valid_stamp(stamp, ros_now, max_age):
        return (math.isfinite(stamp) and math.isfinite(ros_now) and stamp > 0 and
                -0.05 <= ros_now - stamp <= max_age)

    def observe(self, kind, received, valid=True, stamp=None, ros_now=None):
        """Only fresh, strictly newer source samples refresh sensor health."""
        if kind not in self.TIMEOUTS:
            raise ValueError(kind)
        if stamp is not None:
            # A delayed DDS sample must not revoke a newer live sensor sample.
            # Ignoring it does not refresh the accepted sample's deadlines.
            if (valid and math.isfinite(stamp) and stamp > 0 and
                    stamp <= self.last_stamp.get(kind, -math.inf)):
                return False
            valid = (valid and self.valid_stamp(stamp, ros_now, self.TIMEOUTS[kind])
                     and stamp > self.last_stamp.get(kind, -math.inf))
            if valid:
                self.last_stamp[kind] = stamp
        # An invalid sample must not leave a previous valid sample active.
        self.inputs[kind] = received if valid else None
        return valid

    def accept_command(self, stamp, frame, values, received, ros_now):
        valid = (frame == 'vehicle' and len(values) == 6 and
                 all(math.isfinite(v) for v in values) and
                 all(abs(values[i]) <= 1e-6 for i in (1, 2, 3, 4)) and
                 abs(values[0]) <= self.max_speed + 1e-6 and
                 abs(values[5]) <= self.max_yaw_rate + 1e-6 and
                 self.valid_stamp(stamp, ros_now, 0.35) and
                 stamp > self.last_stamp.get('command', -math.inf))
        self.command = (values[0], values[5], stamp) if valid else None
        self.command_received = received if valid else None
        if valid:
            self.last_stamp['command'] = stamp
        return valid

    def bridge(self, status, received):
        valid = (isinstance(status, dict) and
                 status.get('dry_run') is self.bridge_dry_run and
                 status.get('cmd_vel_topic') == '/wheeled_nav/cmd_vel')
        if valid and self.check_bridge_capacity:
            valid = self.bridge_supports_limits(status)
        connected = valid and status.get('connected') is True
        if not self.bridge_dry_run:
            if self.ever_connected and not connected:
                self.stop_latched = True
            self.ever_connected = self.ever_connected or connected
            valid = connected and status.get('state') not in ('USB_ERROR', 'NO_USB')
        self.observe('bridge', received, valid)

    def bridge_supports_limits(self, status):
        """Reject a bridge that would clip commands before motor execution."""
        names = ('max_linear_x', 'max_angular_z', 'raw_drive_max', 'raw_turn_max',
                 'forward_gain', 'backward_gain', 'left_gain', 'right_gain',
                 'raw_drive_limit', 'raw_turn_limit')
        values = {key: status.get(key) for key in names}
        if any(isinstance(value, bool) or not isinstance(value, (int, float)) or
               not math.isfinite(value) or value <= 0.0 for value in values.values()):
            return False
        if (values['max_linear_x'] < self.max_speed or
                values['max_angular_z'] < self.max_yaw_rate):
            return False
        drive = (self.max_speed / values['max_linear_x'] * values['raw_drive_max'] *
                 max(values['forward_gain'], values['backward_gain']))
        turn = (self.max_yaw_rate / values['max_angular_z'] * values['raw_turn_max'] *
                max(values['left_gain'], values['right_gain']))
        return (drive <= values['raw_drive_limit'] + 1e-9 and
                turn <= values['raw_turn_limit'] + 1e-9)

    def stop(self, source, asserted):
        self.stop_inputs[source] = bool(asserted)
        if asserted:
            self.stop_latched = True

    def health_reason(self, steady_now, counts, ros_now=None):
        if counts.get('command_publishers') != 1:
            return 'STOP_COMMAND_PUBLISHER_COUNT'
        if counts.get('bridge_status_publishers') != 1:
            return 'STOP_BRIDGE_STATUS_PUBLISHER_COUNT'
        for kind, limit in self.TIMEOUTS.items():
            last = self.inputs.get(kind)
            source_stamp = self.last_stamp.get(kind)
            source_valid = (source_stamp is None or ros_now is None or
                            self.valid_stamp(source_stamp, ros_now, limit))
            if last is None or not 0 <= steady_now - last <= limit or not source_valid:
                if kind == 'bridge' and self.ever_connected:
                    self.stop_latched = True
                return 'STOP_' + kind.upper() + '_STALE_OR_INVALID'
        return None

    def reset(self, steady_now, counts, ros_now=None):
        if any(self.stop_inputs.values()):
            return False, 'stop input still asserted'
        reason = self.health_reason(steady_now, counts, ros_now)
        if reason:
            return False, reason
        self.stop_latched = False
        self.command = None
        self.command_received = None
        return True, 'latch reset; waiting for a new command'

    def evaluate(self, steady_now, ros_now, counts, final_enabled):
        reason = self.health_reason(steady_now, counts, ros_now)
        if self.stop_latched:
            return 'STOP_LATCHED', (0.0, 0.0)
        if reason:
            return reason, (0.0, 0.0)
        if final_enabled and (counts.get('final_publishers') != 1 or
                              counts.get('final_subscribers') != self.expected_final_subscribers):
            return 'STOP_FINAL_TOPIC_GRAPH', (0.0, 0.0)
        if (self.command is None or self.command_received is None or
                not 0 <= steady_now - self.command_received <= 0.35 or
                not self.valid_stamp(self.command[2], ros_now, 0.35)):
            return 'STOP_COMMAND_STALE_OR_INVALID', (0.0, 0.0)
        return ('READY' if final_enabled else 'READY_PREVIEW'), self.command[:2]

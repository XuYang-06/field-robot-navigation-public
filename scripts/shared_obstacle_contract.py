"""Transport contract for the C++ canonical raw-obstacle layer.

This module does not infer support, occupancy, free space or point lifetime.
The producer owns those decisions. Height 1 is a healthy complete snapshot,
including width 0; height 0/width 0 is an explicitly unhealthy heartbeat.
"""
import math

import numpy as np


class SharedObstacleSnapshot:
    def __init__(self, max_age=.5):
        if not math.isfinite(max_age) or not 0. < max_age <= 1.:
            raise ValueError('shared obstacle max age must be within (0, 1] seconds')
        self.max_age = float(max_age)
        self.max_age_ns = int(round(max_age * 1e9))
        self.last_stamp_ns = 0
        self.points = np.empty((0, 4), np.float32)
        self.valid = False
        self.source_stamp_ns = 0
        self.received_at = 0.
        self.reason = 'WAIT_SHARED_OBSTACLES'

    def _fail(self, reason):
        # Retaining the old points is diagnostic only. Consumers must check
        # healthy() before using them; an invalid update never means clear.
        self.valid = False
        self.reason = reason
        return False

    def reset(self, minimum_stamp_ns=0):
        self.last_stamp_ns = max(self.last_stamp_ns, int(minimum_stamp_ns))
        self.points = np.empty((0, 4), np.float32)
        self._fail('WAIT_SHARED_OBSTACLES_AFTER_RESET')

    def observe(self, message, now_ns, steady_now):
        try:
            stamp = message.header.stamp
            if stamp.sec <= 0 or not 0 <= stamp.nanosec < 1000000000:
                return self._fail('INVALID_SHARED_OBSTACLE_STAMP')
            source_ns = int(stamp.sec) * 1000000000 + int(stamp.nanosec)
            age_ns = int(now_ns) - source_ns
            if age_ns < -50000000 or age_ns > self.max_age_ns:
                return self._fail('STALE_OR_FUTURE_SHARED_OBSTACLES')
            if source_ns <= self.last_stamp_ns:
                return self._fail('NONMONOTONIC_SHARED_OBSTACLES')
            self.last_stamp_ns = source_ns
            expected = {'x': 0, 'y': 4, 'z': 8, 'intensity': 12}
            fields = list(message.fields)
            if (message.header.frame_id.lstrip('/') != 'map' or message.is_bigendian or
                    message.point_step != 16 or len(fields) != 4 or
                    any(sum(field.name == name and field.offset == offset and
                            field.datatype == 7 and field.count == 1 for field in fields) != 1
                        for name, offset in expected.items())):
                return self._fail('INVALID_SHARED_OBSTACLE_SCHEMA')
            if message.height == 0:
                if message.width != 0 or message.row_step != 0 or len(message.data):
                    return self._fail('INVALID_SHARED_OBSTACLE_SCHEMA')
                return self._fail('SHARED_OBSTACLES_UNHEALTHY')
            if (message.height != 1 or message.width < 0 or
                    message.row_step != message.width * 16 or
                    len(message.data) != message.row_step):
                return self._fail('INVALID_SHARED_OBSTACLE_SCHEMA')
            points = np.frombuffer(message.data, dtype='<f4').reshape(message.width, 4).copy()
            # Intensity is the producer's explicit obstacle label, never raw
            # reflectance or a new Python classification of height/support.
            if not np.isfinite(points).all() or not np.all(points[:, 3] == np.float32(1.)):
                return self._fail('INVALID_SHARED_OBSTACLE_LABEL_OR_POINT')
            if not math.isfinite(steady_now):
                return self._fail('INVALID_SHARED_OBSTACLE_RECEIPT_TIME')
            self.points = points
            self.source_stamp_ns = source_ns
            self.received_at = float(steady_now)
            self.valid = True
            self.reason = 'SHARED_OBSTACLES_HEALTHY'
            return True
        except (AttributeError, TypeError, ValueError, OverflowError):
            return self._fail('INVALID_SHARED_OBSTACLE_SCHEMA')

    def healthy(self, now_ns, steady_now):
        if not self.valid:
            return False
        age_ns = int(now_ns) - self.source_stamp_ns
        receipt_age = steady_now - self.received_at
        if (not math.isfinite(receipt_age) or receipt_age < 0. or
                receipt_age > self.max_age or age_ns < -50000000 or age_ns > self.max_age_ns):
            return self._fail('STALE_OR_FUTURE_SHARED_OBSTACLES')
        return True

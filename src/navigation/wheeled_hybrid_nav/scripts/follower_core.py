"""Differential-drive Hybrid A* tracking, independent of ROS.

The supplied occupancy grid already contains the robot clearance. All checks
below therefore sample the centre of the robot, without a second inflation.
"""
from bisect import bisect_right
from dataclasses import dataclass, replace
import math


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


@dataclass
class FollowerConfig:
    max_speed: float = 0.8
    max_yaw_rate: float = 1.0
    max_acceleration: float = 0.5
    max_deceleration: float = 0.8
    max_yaw_acceleration: float = 1.8
    lookahead: float = 0.55
    speed_lookahead_time: float = 0.30
    max_lookahead: float = 0.9
    minimum_lookahead: float = 0.06
    goal_tolerance: float = 0.18
    max_path_deviation: float = 0.65
    max_heading_deviation: float = 1.35
    max_lateral_acceleration: float = 0.8
    collision_horizon: float = 1.0
    yaw_ratio_left: float = 2.8
    yaw_ratio_right: float = 2.4
    cusp_tolerance: float = 0.04
    spin_tolerance: float = 0.04
    # ROS command units, after the directional yaw-response compensation.
    # Zero preserves the original controller; only stationary turns use it.
    min_spin_command_yaw_rate: float = 0.0
    # Zero shares the moving limit; a separate spin limit leaves driving unchanged.
    max_spin_yaw_rate: float = 0.0
    # Retry dwell applies only after a settled pulse produced no useful turn.
    min_spin_hold_time: float = 0.20
    spin_prediction_time: float = 0.30
    spin_settle_time: float = 0.35

    def __post_init__(self):
        for name, value in vars(self).items():
            if name in ('min_spin_command_yaw_rate', 'max_spin_yaw_rate'):
                if not math.isfinite(value) or value < 0.0:
                    raise ValueError(name + " must be finite and nonnegative")
            elif not math.isfinite(value) or value <= 0.0:
                raise ValueError(name + " must be finite and positive")
        spin_limit = self.max_spin_yaw_rate or self.max_yaw_rate
        if self.min_spin_command_yaw_rate * max(self.yaw_ratio_left, self.yaw_ratio_right) > spin_limit + 1e-9:
            raise ValueError("spin minimum command exceeds the configured yaw limit")
        if self.max_lookahead < self.lookahead:
            raise ValueError("max_lookahead must be >= lookahead")
        if self.minimum_lookahead > self.max_lookahead:
            raise ValueError("minimum_lookahead must be <= max_lookahead")


@dataclass
class Command:
    speed: float = 0.0
    yaw_rate: float = 0.0
    actual_yaw_rate: float = 0.0
    status: str = "WAIT_PATH"
    replan: bool = False
    progress: float = 0.0
    remaining: float = 0.0
    selected_lookahead: float = 0.0
    phase: str = 'FORWARD'
    direction: int = 1


class GridMap:
    def __init__(self, width, height, resolution, origin_x, origin_y, data,
                 origin_yaw=0.0, allow_unknown=False, obstacle_points=None,
                 planning_radius=0.0, precise_geometry=False):
        self.width, self.height = int(width), int(height)
        self.resolution = float(resolution)
        self.origin_x, self.origin_y = float(origin_x), float(origin_y)
        self.origin_yaw = float(origin_yaw)
        self.allow_unknown = bool(allow_unknown)
        self.precise_geometry = bool(precise_geometry)
        if self.precise_geometry and obstacle_points is None:
            raise ValueError("precise geometry requires an explicit obstacle snapshot")
        if (self.width <= 0 or self.height <= 0 or
                not all(math.isfinite(v) for v in (resolution, origin_x, origin_y, origin_yaw)) or
                resolution <= 0.0 or len(data) != self.width * self.height):
            raise ValueError("invalid occupancy grid")
        self.data = data
        self.c, self.s = math.cos(origin_yaw), math.sin(origin_yaw)
        self.planning_radius = float(planning_radius)
        if not math.isfinite(self.planning_radius) or self.planning_radius < 0.0:
            raise ValueError("planning_radius must be finite and nonnegative")
        # These are raw, uninflated obstacle points in world/map coordinates.
        # Exact snapshots use cells for ground support and circles for clearance.
        # Legacy maps retain both raster occupancy and circle checks.
        self._obstacle_bucket_size = max(self.resolution, self.planning_radius)
        self._obstacles = {}
        if obstacle_points is not None:
            for point in obstacle_points:
                if len(point) < 2 or not all(math.isfinite(v) for v in point[:2]):
                    raise ValueError("invalid obstacle point")
                x, y = float(point[0]), float(point[1])
                key = (math.floor(x / self._obstacle_bucket_size),
                       math.floor(y / self._obstacle_bucket_size))
                self._obstacles.setdefault(key, []).append((x, y))

    def _grid_xy(self, x, y):
        dx, dy = x - self.origin_x, y - self.origin_y
        return ((self.c * dx + self.s * dy) / self.resolution,
                (-self.s * dx + self.c * dy) / self.resolution)

    def _cell_free(self, ix, iy):
        if ix < 0 or iy < 0 or ix >= self.width or iy >= self.height:
            return False
        value = self.data[iy * self.width + ix]
        if self.precise_geometry:
            return 0 <= value <= 100
        return (value < 0 and self.allow_unknown) or 0 <= value < 100

    def _obstacle_segment_free(self, a, b):
        if not self._obstacles:
            return True
        radius = self.planning_radius
        bucket = self._obstacle_bucket_size
        # The swept circle lies inside this hash-bucket bounding box. The
        # narrow phase uses exact point-to-segment distance, not point samples.
        ix0 = math.floor((min(a[0], b[0]) - radius) / bucket)
        ix1 = math.floor((max(a[0], b[0]) + radius) / bucket)
        iy0 = math.floor((min(a[1], b[1]) - radius) / bucket)
        iy1 = math.floor((max(a[1], b[1]) + radius) / bucket)
        dx, dy = b[0] - a[0], b[1] - a[1]
        length2 = dx * dx + dy * dy
        radius2 = radius * radius
        for ix in range(ix0, ix1 + 1):
            for iy in range(iy0, iy1 + 1):
                for x, y in self._obstacles.get((ix, iy), ()):
                    t = (0.0 if length2 == 0.0 else
                         max(0.0, min(1.0, ((x - a[0]) * dx + (y - a[1]) * dy) / length2)))
                    ex, ey = x - a[0] - t * dx, y - a[1] - t * dy
                    if ex * ex + ey * ey <= radius2 + 1e-14:
                        return False
        return True

    def free(self, x, y):
        if not math.isfinite(x) or not math.isfinite(y):
            return False
        gx, gy = self._grid_xy(x, y)
        return (self._cell_free(math.floor(gx), math.floor(gy)) and
                self._obstacle_segment_free((x, y), (x, y)))

    @staticmethod
    def _touching_cells(gx, gy):
        # Closed-cell supercover: an edge belongs to both touching cells and a
        # corner to all four. This also covers a segment lying on a grid line.
        ix, iy = math.floor(gx), math.floor(gy)
        xs = (ix,)
        ys = (iy,)
        if abs(gx - round(gx)) <= 1e-10:
            boundary = round(gx)
            xs = (boundary - 1, boundary)
        if abs(gy - round(gy)) <= 1e-10:
            boundary = round(gy)
            ys = (boundary - 1, boundary)
        return ((x, y) for x in xs for y in ys)

    def segment_free(self, a, b):
        if (len(a) < 2 or len(b) < 2 or
                not all(math.isfinite(v) for v in (a[0], a[1], b[0], b[1]))):
            return False
        ax, ay = self._grid_xy(a[0], a[1])
        bx, by = self._grid_xy(b[0], b[1])
        if not (self._cell_free(math.floor(ax), math.floor(ay)) and
                self._cell_free(math.floor(bx), math.floor(by))):
            return False
        # Partition the exact segment at every grid-line crossing. Each open
        # interval occupies one cell; crossing points cover all touched cells.
        # Unlike uniform sampling this cannot skip a short corner intersection.
        crossings = [0.0, 1.0]
        for start, end in ((ax, bx), (ay, by)):
            delta = end - start
            if abs(delta) > 1e-15:
                for boundary in range(math.floor(min(start, end)) + 1,
                                      math.ceil(max(start, end))):
                    t = (boundary - start) / delta
                    if 0.0 < t < 1.0:
                        crossings.append(t)
        crossings.sort()
        checks = crossings + [(lo + hi) * .5 for lo, hi in zip(crossings, crossings[1:])]
        checked = set()
        for t in checks:
            for cell in self._touching_cells(ax + (bx - ax) * t, ay + (by - ay) * t):
                if cell not in checked:
                    if not self._cell_free(*cell):
                        return False
                    checked.add(cell)
        return self._obstacle_segment_free(a, b)


class HybridFollower:
    def __init__(self, config=None):
        self.config = config or FollowerConfig()
        self.points, self.arc = [], []
        self.route_id = None
        self.progress = 0.0
        self.speed = self.yaw_rate = 0.0
        self.last_pose = None
        self.finished = False
        self.replan_pending = False
        self._phases = []
        self._phase_index = 0
        self._phase_follower = None
        self._phase_start_progress = 0.0
        self._spin_remaining = None
        self._spin_last_yaw = None
        self._terminal_stop = False
        self._terminal_braking = False
        self._cusp_alignment = False
        self._reset_spin_compensation()

    def _reset_spin_compensation(self):
        self._spin_braking = False
        self._spin_settle_elapsed = 0.0
        self._spin_minimum_elapsed = 0.0
        self._spin_observed_rotation = 0.0
        self._spin_hold_required = False

    def reset(self):
        self.points, self.arc = [], []
        self.route_id = None
        self.progress = 0.0
        self.last_pose = None
        self.finished = self.replan_pending = False
        self.speed = self.yaw_rate = 0.0
        self._phases = []
        self._phase_index = 0
        self._phase_follower = None
        self._phase_start_progress = 0.0
        self._spin_remaining = self._spin_last_yaw = None
        self._terminal_braking = False
        self._cusp_alignment = False
        self._reset_spin_compensation()

    @staticmethod
    def _motion_phases(points):
        phases = []
        for a, b in zip(points, points[1:]):
            length = math.hypot(b[0] - a[0], b[1] - a[1])
            rotation = wrap(b[2] - a[2])
            if length < 1e-6:
                if abs(rotation) < 1e-6:
                    continue
                kind = 0
                spin_sign = 1 if rotation > 0 else -1
            else:
                mid_yaw = a[2] + rotation * .5
                projection = ((b[0] - a[0]) * math.cos(mid_yaw) +
                              (b[1] - a[1]) * math.sin(mid_yaw))
                kind = 1 if projection >= 0.0 else -1
                spin_sign = 0
            if (phases and phases[-1]['direction'] == kind and
                    phases[-1]['spin_sign'] == spin_sign):
                phases[-1]['points'].append(b)
                phases[-1]['length'] += length
                phases[-1]['rotation'] += rotation if kind == 0 else 0.0
            else:
                phases.append({'direction': kind, 'spin_sign': spin_sign,
                               'points': [a, b], 'length': length,
                               'rotation': rotation if kind == 0 else 0.0})
        return phases

    def set_path(self, points, route_id=None):
        if not points:
            self.reset()
            return True
        clean = []
        for p in points:
            if len(p) < 3 or not all(math.isfinite(v) for v in p[:3]):
                self.reset()
                return False
            point = (float(p[0]), float(p[1]), wrap(p[2]))
            if (not clean or math.hypot(point[0] - clean[-1][0], point[1] - clean[-1][1]) > 1e-6 or
                    abs(wrap(point[2] - clean[-1][2])) > 1e-6):
                clean.append(point)
        if len(clean) < 2:
            self.reset()
            return False
        same = len(clean) == len(self.points) and all(
            math.hypot(a[0] - b[0], a[1] - b[1]) < 1e-6 and abs(wrap(a[2] - b[2])) < 1e-6
            for a, b in zip(clean, self.points))
        if same:
            # A publication heartbeat must not rewind a curve or restart a
            # finished task. A reset/empty path starts an explicit new task.
            if route_id != self.route_id:
                # A fresh solver result can legitimately reuse the same curve
                # after a moving obstacle has cleared. Retry against its new
                # costmap without rewinding physical route progress.
                self.replan_pending = False
                if self._phase_follower is not None:
                    self._phase_follower.replan_pending = False
            self.route_id = route_id
            return True
        self.points = clean
        self.arc = [0.0]
        for a, b in zip(clean, clean[1:]):
            self.arc.append(self.arc[-1] + math.hypot(b[0] - a[0], b[1] - a[1]))
        self.progress = 0.0
        self.route_id = route_id
        self.last_pose = None
        self.finished = self.replan_pending = False
        phases = self._motion_phases(clean)
        # Keep the established forward-only path unchanged. Mixed paths use
        # explicit phases so a cusp cannot be cut by a lookahead on another leg.
        self._phases = phases if (any(p['direction'] != 1 for p in phases) or self.speed < -1e-6) else []
        self._phase_index = 0
        self._phase_follower = None
        self._phase_start_progress = 0.0
        self._spin_remaining = self._spin_last_yaw = None
        self._terminal_braking = False
        self._cusp_alignment = False
        self._reset_spin_compensation()
        # Preserve command continuity during a successful online replan. The
        # next tick checks the new curve before applying acceleration limits.
        return True

    def at(self, distance):
        distance = min(self.arc[-1], max(0.0, distance))
        index = min(len(self.points) - 2, max(0, bisect_right(self.arc, distance) - 1))
        a, b = self.points[index], self.points[index + 1]
        if self.arc[index + 1] - self.arc[index] < 1e-9:
            return b
        t = (distance - self.arc[index]) / (self.arc[index + 1] - self.arc[index])
        return (a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t,
                wrap(a[2] + wrap(b[2] - a[2]) * t))

    def _project(self, pose):
        # Limit forward projection to physically nearby progress. A crossing
        # or hairpin later on the route must not steal the current segment.
        travelled = (0.0 if self.last_pose is None else
                     math.hypot(pose[0] - self.last_pose[0], pose[1] - self.last_pose[1]))
        if self.last_pose is None:
            # The vehicle can advance along its old route while the planner
            # computes a replacement. Permit matching that bounded travelled
            # prefix, rather than insisting the new route starts at this tick.
            start_gap = math.hypot(pose[0] - self.points[0][0], pose[1] - self.points[0][1])
            advance = min(2.0, max(0.30, start_gap + 0.15))
        else:
            advance = min(1.5, max(0.30, travelled * 1.5 + 0.10))
        start = max(0, bisect_right(self.arc, self.progress) - 1)
        limit = min(self.arc[-1], self.progress + advance)
        best = (float("inf"), self.progress)
        for i in range(start, len(self.points) - 1):
            if self.arc[i] > limit:
                break
            a, b = self.points[i], self.points[i + 1]
            dx, dy = b[0] - a[0], b[1] - a[1]
            length = self.arc[i + 1] - self.arc[i]
            lo = max(0.0, (self.progress - self.arc[i]) / length)
            hi = min(1.0, (limit - self.arc[i]) / length)
            t = max(lo, min(hi, ((pose[0] - a[0]) * dx + (pose[1] - a[1]) * dy) / (length * length)))
            distance = math.hypot(pose[0] - a[0] - t * dx, pose[1] - a[1] - t * dy)
            candidate = (distance, self.arc[i] + t * length)
            if candidate[0] < best[0] - 1e-8:
                best = candidate
        self.progress = max(self.progress, best[1])
        self.last_pose = pose
        return best[0]

    def _stop(self, status, replan=False):
        self.speed = self.yaw_rate = 0.0
        self._reset_spin_compensation()
        if self._phase_follower is not None:
            self._phase_follower.speed = self._phase_follower.yaw_rate = 0.0
        self.replan_pending = self.replan_pending or replan
        return Command(status=status, replan=replan, progress=self.progress,
                       remaining=max(0.0, self.arc[-1] - self.progress) if self.arc else 0.0,
                       phase='STOP', direction=0)

    def stop(self, status="WAIT_INPUT"):
        return self._stop(status)

    def _route_free(self, grid, pose, distance):
        previous = (pose[0], pose[1])
        end = min(self.arc[-1], self.progress + distance)
        step = max(0.01, grid.resolution * 0.45)
        count = max(1, math.ceil((end - self.progress) / step))
        for i in range(count + 1):
            point = self.at(self.progress + (end - self.progress) * i / count)
            if not grid.segment_free(previous, point):
                return False
            previous = point
        return True

    @staticmethod
    def _advance(pose, speed, yaw_rate, duration):
        angle = pose[2] + yaw_rate * duration
        if abs(yaw_rate) < 1e-7:
            return (pose[0] + speed * duration * math.cos(pose[2]),
                    pose[1] + speed * duration * math.sin(pose[2]), wrap(angle))
        return (pose[0] + speed / yaw_rate * (math.sin(angle) - math.sin(pose[2])),
                pose[1] - speed / yaw_rate * (math.cos(angle) - math.cos(pose[2])), wrap(angle))

    def _tracking_command(self, pose, progress, dt, old_speed, old_yaw, lookahead, speed_scale=1.0):
        c = self.config
        target = self.at(progress + lookahead)
        dx, dy = target[0] - pose[0], target[1] - pose[1]
        local_x = math.cos(pose[2]) * dx + math.sin(pose[2]) * dy
        local_y = -math.sin(pose[2]) * dx + math.cos(pose[2]) * dy
        if local_x <= min(0.01, .2 * c.goal_tolerance):
            return None
        curvature = 2.0 * local_y / max(0.0025, dx * dx + dy * dy)
        desired = c.max_speed * speed_scale
        if abs(curvature) > 1e-6:
            desired = min(desired, c.max_yaw_rate / abs(curvature),
                          math.sqrt(c.max_lateral_acceleration / abs(curvature)))
        remaining = max(0., self.arc[-1] - progress)
        goal_distance = math.hypot(self.points[-1][0] - pose[0], self.points[-1][1] - pose[1])
        stop_margin = c.goal_tolerance * .5
        braking_distance = max(0., min(remaining, goal_distance) - stop_margin)
        desired = min(desired, math.sqrt(2.0 * c.max_deceleration * braking_distance))
        if self._terminal_stop:
            # Intermediate gear changes need accurate position, including
            # delayed feedback. Approach the cusp with a continuous position
            # envelope instead of retaining full speed until a sqrt braking
            # boundary. At the acceptance radius the residual speed is small.
            desired = min(desired, braking_distance / .8)
        speed = max(old_speed - c.max_deceleration * dt,
                    min(desired, old_speed + c.max_acceleration * dt))
        desired_yaw = max(-c.max_yaw_rate, min(c.max_yaw_rate, curvature * speed))
        yaw_rate = max(old_yaw - c.max_yaw_acceleration * dt,
                       min(desired_yaw, old_yaw + c.max_yaw_acceleration * dt))
        return speed, yaw_rate

    def _rollout_free(self, grid, pose, command, dt, lookahead, speed_scale):
        """Predict the same changing-curvature controller, not a frozen 1 s arc.

        The first interval applies exactly the command being considered. Later
        intervals recompute its carrot, progress and acceleration-limited rate.
        Check every intervening grid cell and stop at the goal. Each predicted
        interval gets its own lookahead; the first carrot is never extrapolated
        into a constant-curvature arc beyond the point it was meant to track.
        """
        if not grid.free(pose[0], pose[1]):
            return False
        predicted = HybridFollower(self.config)
        predicted.points, predicted.arc = self.points, self.arc
        predicted.progress, predicted.last_pose = self.progress, pose
        speed, yaw_rate = command
        elapsed = 0.0
        first = True
        while elapsed < self.config.collision_horizon - 1e-9:
            interval = min(dt if first else 0.05, self.config.collision_horizon - elapsed)
            next_pose = self._advance(pose, speed, yaw_rate, interval)
            # Intermediate samples also cover a curved interval rather than
            # assuming its endpoint chord alone proves the motion is clear.
            count = max(1, math.ceil(speed * interval / (grid.resolution * 0.4)))
            previous = pose
            for i in range(1, count + 1):
                sample = self._advance(pose, speed, yaw_rate, interval * i / count)
                if not grid.segment_free(previous, sample):
                    return False
                previous = sample
            elapsed += interval
            pose = next_pose
            deviation = predicted._project(pose)
            if deviation > self.config.max_path_deviation:
                return False
            remaining = self.arc[-1] - predicted.progress
            goal_distance = math.hypot(self.points[-1][0] - pose[0], self.points[-1][1] - pose[1])
            if remaining <= self.config.goal_tolerance + .20 and goal_distance <= self.config.goal_tolerance:
                return True
            future = self._tracking_command(pose, predicted.progress, .05, speed, yaw_rate,
                                            lookahead, speed_scale)
            if future is None:
                return False
            speed, yaw_rate = future
            first = False
        return True

    def _phase_output(self, speed, yaw_rate, lookahead=0.0, phase_name=None):
        self.speed, self.yaw_rate = speed, yaw_rate
        ratio = self.config.yaw_ratio_left if yaw_rate >= 0.0 else self.config.yaw_ratio_right
        direction = (self._phases[self._phase_index]['direction']
                     if self._phase_index < len(self._phases) else 0)
        phase_name = phase_name or {1: 'FORWARD', -1: 'REVERSE', 0: 'SPIN'}[direction]
        if phase_name in ('CUSP_STOP', 'CUSP_ALIGN'):
            direction = 0
        elif phase_name == 'SWITCH_BRAKE':
            direction = 1 if speed > 0.0 else -1 if speed < 0.0 else 0
        return Command(speed, yaw_rate / ratio, yaw_rate, 'TRACKING', False,
                       self.progress, max(0.0, self.arc[-1] - self.progress),
                       lookahead, phase_name, direction)

    def _finish_phase(self):
        self._phase_start_progress += self._phases[self._phase_index]['length']
        self.progress = self._phase_start_progress
        self._phase_index += 1
        self._phase_follower = None
        self._spin_remaining = self._spin_last_yaw = None
        self._cusp_alignment = False
        self._reset_spin_compensation()
        # Every cusp emits a zero command before the next direction begins.
        # No time lock is needed: the preceding phase already brakes to zero.
        self.speed = self.yaw_rate = 0.0
        if self._phase_index == len(self._phases):
            self.finished = True
            return self._stop('GOAL_REACHED')
        return self._phase_output(0.0, 0.0, phase_name='CUSP_STOP')

    def _brake_before_phase(self, pose, dt, costmap):
        c = self.config
        speed = math.copysign(max(0.0, abs(self.speed) - c.max_deceleration * dt), self.speed)
        yaw = math.copysign(max(0.0, abs(self.yaw_rate) - c.max_yaw_acceleration * dt), self.yaw_rate)
        if costmap is not None:
            end = self._advance(pose, speed, yaw, dt)
            if not costmap.segment_free(pose, end):
                return self._stop('REPLAN_PATH_BLOCKED', replan=True)
        return self._phase_output(speed, yaw, phase_name='SWITCH_BRAKE')

    def _step_phases(self, pose, dt, costmap):
        c = self.config
        phase = self._phases[self._phase_index]
        direction = phase['direction']
        if (self._phase_follower is None and self._spin_remaining is None and
                (abs(self.speed) > 1e-6 and
                 (direction == 0 or math.copysign(1., self.speed) != direction))):
            return self._brake_before_phase(pose, dt, costmap)
        if direction == 0 or self._cusp_alignment:
            start = phase['points'][-1] if self._cusp_alignment else phase['points'][0]
            if math.hypot(pose[0] - start[0], pose[1] - start[1]) > c.max_path_deviation:
                return self._stop('REPLAN_PATH_DEVIATION', replan=True)
            # The supplied footprint is circular; its occupied area is the
            # same at every yaw. This checks the real centre and raw circles.
            if costmap is not None and not costmap.free(pose[0], pose[1]):
                return self._stop('REPLAN_PATH_BLOCKED', replan=True)
            if self._spin_remaining is None:
                rotation = 0.0 if self._cusp_alignment else phase['rotation']
                self._spin_remaining = rotation + wrap(start[2] - pose[2])
            elif self._spin_last_yaw is not None:
                rotation = wrap(pose[2] - self._spin_last_yaw)
                self._spin_remaining -= rotation
                self._spin_observed_rotation += rotation
            self._spin_last_yaw = pose[2]
            error = self._spin_remaining
            if abs(error) <= c.spin_tolerance:
                desired = 0.0
            else:
                desired = math.copysign(min(c.max_spin_yaw_rate or c.max_yaw_rate, 1.5 * abs(error),
                    math.sqrt(2.0 * c.max_yaw_acceleration *
                              max(0.0, abs(error) - c.spin_tolerance*.5))), error)
            if c.min_spin_command_yaw_rate > 0.0:
                ratio = c.yaw_ratio_left if error >= 0.0 else c.yaw_ratio_right
                minimum = c.min_spin_command_yaw_rate * ratio
                if desired != 0.0:
                    desired = math.copysign(max(abs(desired), minimum), desired)
                if abs(self.yaw_rate) >= minimum - 1e-6 and error*self.yaw_rate > 0.0:
                    self._spin_minimum_elapsed += dt
                else:
                    self._spin_minimum_elapsed = 0.0
                # Small turn commands can fall below the chassis deadband.
                # Retry an ineffective pulse long enough for the 20 Hz bridge;
                # real arrival/overshoot still overrides predictive braking.
                stopping_angle = (abs(self.yaw_rate) * c.spin_prediction_time +
                                  self.yaw_rate**2 / (2.0 * c.max_yaw_acceleration))
                executed = (not self._spin_hold_required or
                    self._spin_minimum_elapsed + 1e-9 >= c.min_spin_hold_time or
                    (self._spin_observed_rotation*self.yaw_rate > 0.0 and
                     abs(self._spin_observed_rotation) >= c.spin_tolerance*.25))
                if not self._spin_braking and (
                        (abs(self.yaw_rate) > 1e-9 and
                         (abs(error) <= c.spin_tolerance or error*self.yaw_rate < 0.0)) or
                        (executed and abs(self.yaw_rate) >= minimum - 1e-6 and
                         error*self.yaw_rate > 0.0 and
                         abs(error) <= c.spin_tolerance*.5 + stopping_angle)):
                    self._spin_braking = True
                if self._spin_braking:
                    desired = 0.0
                    if abs(self.yaw_rate) < 1e-9:
                        self._spin_settle_elapsed += dt
                        if self._spin_settle_elapsed >= c.spin_settle_time:
                            hold_required = abs(self._spin_observed_rotation) < c.spin_tolerance*.25
                            self._reset_spin_compensation()
                            self._spin_hold_required = hold_required
            yaw = max(self.yaw_rate - c.max_yaw_acceleration*dt,
                      min(desired, self.yaw_rate + c.max_yaw_acceleration*dt))
            if abs(error) <= c.spin_tolerance and abs(yaw) < 1e-9 and not self._spin_braking:
                if (costmap is not None and direction == 0 and
                        0 < self._phase_index < len(self._phases) - 1 and
                        self._phases[self._phase_index-1]['direction'] == 1 and
                        self._phases[self._phase_index+1]['direction'] == 1 and
                        abs(phase['rotation']) <= math.pi + 1e-9 and
                        math.hypot(pose[0]-start[0], pose[1]-start[1]) > c.cusp_tolerance):
                    following = HybridFollower(c)
                    following.set_path(self._phases[self._phase_index+1]['points'], self.route_id)
                    # Progress along the next leg is fine; only a lateral miss needs a new route.
                    if following._project(pose) > c.cusp_tolerance:
                        return self._stop('REPLAN_AFTER_TURN', replan=True)
                return self._finish_phase()
            return self._phase_output(0.0, yaw,
                phase_name='CUSP_ALIGN' if self._cusp_alignment else None)

        if self._phase_follower is None:
            last = self._phase_index == len(self._phases) - 1
            # A cusp is an SE(2) transition, not an ordinary point goal. A
            # short reverse primitive must not fit wholly inside its tolerance.
            # Honour the base's tolerance without requesting millimetre-scale
            # creeping; even the shortest primitive must mostly be executed.
            tolerance = min(c.cusp_tolerance, .4 * phase['length'])
            cfg = replace(c, goal_tolerance=c.goal_tolerance if last else tolerance)
            self._phase_follower = HybridFollower(cfg)
            reverse_yaw = math.pi if direction < 0 else 0.0
            points = [(p[0], p[1], wrap(p[2] + reverse_yaw)) for p in phase['points']]
            self._phase_follower.set_path(points, self.route_id)
            self._phase_follower._terminal_stop = not last
            self._phase_follower.speed = abs(self.speed)
            self._phase_follower.yaw_rate = self.yaw_rate
        follower = self._phase_follower
        virtual_pose = (pose[0], pose[1], wrap(pose[2] + (math.pi if direction < 0 else 0.0)))
        output = follower.step(virtual_pose, dt, costmap)
        self.progress = self._phase_start_progress + follower.progress
        if output.replan:
            return self._stop(output.status, replan=True)
        if (costmap is not None and output.status == 'TRACKING' and direction == 1 and
                self._phase_index + 2 < len(self._phases) and
                self._phases[self._phase_index+1]['direction'] == 0 and
                abs(self._phases[self._phase_index+1]['rotation']) <= math.pi + 1e-9 and
                self._phases[self._phase_index+2]['direction'] == 1 and
                follower.arc[-1] - follower.progress <= c.goal_tolerance):
            projected = follower.at(follower.progress)
            if math.hypot(pose[0]-projected[0], pose[1]-projected[1]) > c.cusp_tolerance:
                # Replan before a missed corner demands a sharp correction toward its old endpoint.
                return self._stop('REPLAN_CORNER_APPROACH', replan=True)
        if output.status == 'GOAL_REACHED':
            self.speed = self.yaw_rate = 0.0
            # A following explicit spin already absorbs the incoming yaw error.
            if (self._phase_index < len(self._phases) - 1 and
                    self._phases[self._phase_index+1]['direction'] != 0 and
                    abs(wrap(phase['points'][-1][2] - pose[2])) > c.spin_tolerance):
                # Match the planned body yaw before changing gear. The
                # circular-footprint spin check above still uses real geometry.
                self._cusp_alignment = True
                self._spin_remaining = self._spin_last_yaw = None
                self._reset_spin_compensation()
                return self._step_phases(pose, dt, costmap)
            return self._finish_phase()
        return self._phase_output(direction * output.speed, output.actual_yaw_rate,
                                  output.selected_lookahead)

    def step(self, pose, dt, costmap=None):
        if not self.points:
            return self._stop("WAIT_PATH")
        if len(pose) < 3 or not all(math.isfinite(v) for v in pose[:3]):
            return self._stop("INVALID_POSE")
        if self.finished:
            return self._stop("GOAL_REACHED")
        if self.replan_pending:
            return self._stop("WAIT_REPLAN", replan=True)
        c = self.config
        dt = max(0.001, min(0.2, dt)) if math.isfinite(dt) else 0.05
        if self._phases:
            return self._step_phases(pose, dt, costmap)
        deviation = self._project(pose)
        remaining = max(0.0, self.arc[-1] - self.progress)
        goal_distance = math.hypot(self.points[-1][0] - pose[0], self.points[-1][1] - pose[1])
        near_goal = remaining <= c.goal_tolerance + .20 and goal_distance <= c.goal_tolerance
        if self._terminal_stop and (near_goal or self._terminal_braking):
            # Once at a cusp, finish braking rather than seeking a carrot
            # coincident with/just behind the base and requesting another path.
            self._terminal_braking = True
            if (self.speed > c.max_deceleration * dt + 1e-8 or
                    abs(self.yaw_rate) > c.max_yaw_acceleration * dt + 1e-8):
                return self._brake_before_phase(pose, dt, costmap)
        if near_goal or self._terminal_braking:
            self.finished = True
            return self._stop("GOAL_REACHED")
        if deviation > c.max_path_deviation:
            return self._stop("REPLAN_PATH_DEVIATION", replan=True)
        tangent = self.at(self.progress)[2]
        if abs(wrap(tangent - pose[2])) > c.max_heading_deviation:
            return self._stop("REPLAN_HEADING_DEVIATION", replan=True)
        lookahead = max(c.minimum_lookahead,
                        min(c.max_lookahead, c.lookahead + c.speed_lookahead_time * self.speed))
        dt = max(0.001, min(0.2, dt)) if math.isfinite(dt) else 0.05
        command = self._tracking_command(pose, self.progress, dt, self.speed, self.yaw_rate, lookahead)
        selected_lookahead = lookahead
        if command is None:
            return self._stop("REPLAN_TARGET_BEHIND", replan=True)
        if costmap is not None:
            horizon = max(0.25, command[0] * c.collision_horizon)
            if not self._route_free(costmap, pose, horizon):
                return self._stop("REPLAN_PATH_BLOCKED", replan=True)
        # Projection can exhaust braking distance while lateral error still
        # misses the endpoint. Replan from the real pose instead of holding zero.
        if remaining <= c.goal_tolerance*.5 + 1e-9 and goal_distance > c.goal_tolerance:
            return self._stop("REPLAN_ENDPOINT_MISSED", replan=True)
        if costmap is not None:
            selected = None
            # Stay on the same route. First shorten its carrot to avoid cutting
            # an inside corner; then try braking while steering if necessary.
            # These are executable acceleration-limited commands, not a route
            # switch, a zero-speed spin or an exemption from collision checks.
            candidates = [lookahead, max(.12, lookahead*.75),
                          max(.12, lookahead*.50), max(.12, lookahead*.25),
                          max(.06, lookahead*.10)]
            candidates = list(dict.fromkeys(max(c.minimum_lookahead, value) for value in candidates))
            for scale in (1.0, 0.5):
                for candidate_lookahead in candidates:
                    candidate = self._tracking_command(pose, self.progress, dt, self.speed,
                                                       self.yaw_rate, candidate_lookahead, scale)
                    if candidate is not None and self._rollout_free(costmap, pose, candidate, dt,
                                                                    candidate_lookahead, scale):
                        selected = candidate
                        selected_lookahead = candidate_lookahead
                        break
                if selected is not None:
                    break
            if selected is None:
                return self._stop("REPLAN_COMMAND_ARC_BLOCKED", replan=True)
            command = selected
        speed, yaw_rate = command
        self.speed, self.yaw_rate = speed, yaw_rate
        ratio = c.yaw_ratio_left if yaw_rate >= 0.0 else c.yaw_ratio_right
        return Command(speed, yaw_rate / ratio, yaw_rate, "TRACKING", False,
                       self.progress, remaining, selected_lookahead, 'FORWARD', 1)

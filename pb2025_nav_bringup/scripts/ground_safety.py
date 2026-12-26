"""SC-09 near-field geometry and motion evidence. Units: metres, radians, seconds."""
from collections import deque
import math

import numpy as np


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def relative(pose, point):
    x, y, yaw = pose
    dx, dy = point[0] - x, point[1] - y
    c, s = math.cos(yaw), math.sin(yaw)
    return c * dx + s * dy, c * dy - s * dx


def to_base(pose, points):
    x, y, yaw = pose
    delta = points - (x, y)
    c, s = math.cos(yaw), math.sin(yaw)
    return delta @ np.array([[c, -s], [s, c]])


def to_world(pose, points):
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return points @ np.array([[c, s], [-s, c]]) + (x, y)


def braking(speed, delay, decel):
    return abs(speed) * delay + speed * speed / (2 * decel)


class Envelope:
    def __init__(self, extents, margin):
        self.front, self.rear, self.left, self.right = extents
        self.margin = margin
        if (not all(math.isfinite(v) and v > 0 for v in (*extents, margin))
                or self.front + self.rear < .52999 or self.left + self.right < .39999):
            raise ValueError('Invalid SC-09 footprint')
        self.radius = math.hypot(max(self.front, self.rear), max(self.left, self.right))

    def hits(self, xy, travel=0., extra=0.):
        # Include the full strip swept to a stop, even for negative travel.
        x, y = xy.T
        pad = self.margin + extra
        return bool(np.any((x <= self.front + pad + max(0., travel))
                           & (x >= -self.rear - pad + min(0., travel))
                           & (y <= self.left + pad) & (y >= -self.right - pad)))

    def turn_hits(self, xy, angle, extra=0.):
        if not len(xy):
            return False
        steps = max(1, math.ceil(abs(angle) / .06))
        pad = (self.radius + 1.415 * self.margin) * abs(angle) / (2 * steps)
        for i in range(steps + 1):
            if self.hits(to_base((0., 0., angle * i / steps), xy), extra=extra + pad):
                return True
        return False

    def rear_seen(self, floor, travel):
        # Require actual low returns across the reverse corridor. Missing
        # returns, a roof echo or old free map cells are NOT evidence of clearance.
        width = self.left + self.right + 2 * self.margin
        length = max(.12, travel + self.margin)
        nx, ny = math.ceil(length / .08), math.ceil(width / .08)
        x, y = floor.T
        i = np.floor((-x - self.rear) * nx / length).astype(int)
        j = np.floor((y + self.right + self.margin) * ny / width).astype(int)
        good = (i >= 0) & (i < nx) & (j >= 0) & (j < ny)
        return len(np.unique(i[good] * ny + j[good])) == nx * ny

    def visible(self, samples, turning):
        # Reject a missing sector even if the overall point-cloud topic is live.
        # This is a freshness check, not proof of detection at all heights.
        x, y = samples.T
        bins = np.mod(np.floor((np.arctan2(y, x) + math.pi/8) / (math.pi/4)), 8)
        seen = set(bins.astype(int))
        required = set(range(8)) if turning else {0, 1, 7}
        return required.issubset(seen)


class MotionHistory:
    """Time-ordered observations; retain only the latest continuous forward leg."""
    def __init__(self):
        self.poses = deque(maxlen=256)
        self.trail = deque(maxlen=800)

    def add(self, stamp, pose, driving):
        if self.poses:
            last_stamp, last = self.poses[-1]
            if stamp == last_stamp:
                return
            if (not 0 < stamp - last_stamp < .25 or math.dist(last[:2], pose[:2]) > .12
                    or abs(wrap(pose[2] - last[2])) > .38):
                self.poses.clear()
                self.trail.clear()
        # Decimate only the standstill evidence, not the most recent ROS pose.
        if self.poses and stamp - self.poses[-1][0] < .010:
            return
        self.poses.append((stamp, pose))
        while len(self.poses) > 2 and stamp - self.poses[1][0] > .45:
            self.poses.popleft()
        if not driving:
            return
        if self.trail:
            old = self.trail[-1]
            dx, dy = relative(old, pose)
            if (abs(wrap(old[2] - pose[2])) > .12 or abs(dy) > .04
                    or dx < -.03 or dx > .15):
                self.trail.clear()
            elif dx < .015:
                return
        self.trail.append(pose)

    def stable(self):
        if not self.poses:
            return False
        stamp, last = self.poses[-1]
        for t, p in reversed(self.poses):
            if math.dist(last[:2], p[:2]) > .006 or abs(wrap(last[2] - p[2])) > .016:
                return False
            if stamp - t >= .22:
                return True
        return False

    def return_path(self, pose, max_distance):
        # Only a recorded, straight, aligned segment can be traversed in reverse.
        # Never improvise a reverse curve or turn inside the blocked corridor.
        path = []
        previous = 0.
        for p in reversed(self.trail):
            dx, dy = relative(pose, p)
            back = -dx
            if (abs(dy) > .035 or abs(wrap(p[2] - pose[2])) > .10 or
                    back > max_distance or back < previous - .025 or back - previous > .14):
                break
            if back > previous + .005:
                path.append(p)
                previous = back
        return path

#!/usr/bin/env python3
"""Last velocity gate for the SC-09 ground launch. No hardware writes here."""
from collections import deque
import math
import time

import numpy as np
import rclpy
from rclpy.time import Time
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import BackUp
from nav2_msgs.msg import Costmap
from nav_msgs.msg import Odometry
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.task import Future
from sensor_msgs.msg import PointCloud2, PointField
from tf2_ros import Buffer, TransformException, TransformListener

from ground_safety import Envelope, MotionHistory, braking, relative, to_base, to_world, wrap


def seconds(stamp):
    return stamp.sec + 1e-9 * stamp.nanosec


def xyz(msg):
    fields = {f.name: f for f in msg.fields}
    coords = [fields[k] for k in ('x', 'y', 'z')]
    if (not msg.width or msg.height < 1 or msg.point_step < 12 or
            msg.row_step < msg.point_step * msg.width or
            any(f.datatype != PointField.FLOAT32 or f.offset + 4 > msg.point_step for f in coords)):
        raise ValueError("Invalid raw point fields")
    fmt = '>f4' if msg.is_bigendian else '<f4'
    return np.column_stack([
        np.ndarray((msg.height, msg.width), dtype=fmt, buffer=msg.data, offset=f.offset,
                   strides=(msg.row_step, msg.point_step)).ravel() for f in coords])


def matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    if not abs(x*x + y*y + z*z + w*w - 1) < .01:
        raise ValueError('Invalid quaternion')
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


class GroundGuard(Node):
    def __init__(self):
        super().__init__('ground_guard')

        def param(key, default):
            return self.declare_parameter(key, default).value

        self.body = Envelope(param('extents', [.265, .265, .20, .20]), param('margin', .035))
        self.turn_sign = param('turn_sign', -1.0)
        self.rear_verified = param('rear_coverage_verified', False)
        self.delay = param('reaction_time', .30)
        self.decel = param('brake_deceleration', .5)
        self.min_z = param('min_height', .035)
        self.max_z = param('max_height', .50)
        if (abs(self.turn_sign) != 1. or not 0 < self.min_z < self.max_z < 5
                or not 0 < self.delay < 5 or not 0 < self.decel < 10):
            raise ValueError('Invalid ground guard parameters')
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.history = MotionHistory()
        self.pose = None
        self.grid = None
        self.clouds = deque(maxlen=8)
        self.last_input = self.last_moving = -math.inf
        self.pending_scan = None
        self.last_good_pose = -math.inf
        self.input = Twist()
        self.output = Twist()
        self.axis = None
        self.map_pose = None
        self.reserved = False
        self.recovery = None
        self.recent_forward = -math.inf
        self.after_retreat = -math.inf
        self.reason = ''
        self.out = self.create_publisher(Twist, 'cmd_vel', 1)
        self.still = self.create_publisher(PoseStamped, 'ground_still', 1)
        self.obstacles = self.create_publisher(PointCloud2, 'ground_obstacles', 1)
        self.create_subscription(Twist, 'ground_cmd', self.on_input, 1)
        self.create_subscription(Odometry, 'lidar_odometry', self.on_pose, qos_profile_sensor_data)
        self.create_subscription(Costmap, 'local_costmap/costmap_raw', self.on_map, 1)
        self.create_subscription(PointCloud2, 'livox/lidar/pointcloud', self.on_cloud,
                                 qos_profile_sensor_data)
        self.action = ActionServer(
            self, BackUp, 'ground_retreat', self.execute, goal_callback=self.reserve,
            cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=ReentrantCallbackGroup())
        self.create_timer(.025, self.tick)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_input(self, msg):
        if not self.reserved and time.monotonic() > self.after_retreat:
            self.input = msg
            self.last_input = time.monotonic()

    def on_pose(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        stamp = seconds(msg.header.stamp)
        if (msg.header.frame_id != 'odom' or msg.child_frame_id != 'base_footprint' or
                not -.05 <= self.now() - stamp <= .20 or
                not all(math.isfinite(a) for a in (p.x, p.y, q.x, q.y, q.z, q.w)) or
                abs(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w - 1) > .01):
            self.pose = None
            self.history = MotionHistory()
            return
        yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))
        pose = (p.x, p.y, yaw)
        if self.pose is not None and stamp < self.pose_time:
            self.pose = None
            self.history = MotionHistory()
            self.clouds.clear()
            return
        self.history.add(stamp, pose, self.output.linear.x > 0)
        if len(self.history.poses) < 2:
            self.clouds.clear()
            self.axis = None
            self.last_input = -math.inf
        self.last_good_pose = time.monotonic()
        self.pose = pose
        self.pose_msg = msg
        self.pose_time = stamp

    def on_map(self, msg):
        m = msg.metadata
        if (msg.header.frame_id != 'odom' or not 0 < m.resolution <= .10 or
                not m.size_x or not m.size_y or len(msg.data) != m.size_x * m.size_y or
                abs(m.origin.orientation.w) < .9999):
            self.grid = None
            return
        self.map_time = seconds(msg.header.stamp)
        j, i = np.nonzero(np.frombuffer(msg.data, dtype=np.uint8).reshape(m.size_y, m.size_x) >= 254)
        ox, oy = m.origin.position.x, m.origin.position.y
        self.grid = np.column_stack((ox + (i + .5)*m.resolution, oy + (j + .5)*m.resolution))
        self.bounds = (ox, oy, ox+m.size_x*m.resolution, oy+m.size_y*m.resolution)
        self.half_cell = .708 * m.resolution

    def on_cloud(self, msg):
        # TF for the last lidar packet can arrive after the cloud. Keep one
        # bounded pending packet rather than blocking the command timer.
        self.process_scan()
        if self.pending_scan is not None:
            return
        self.pending_scan = msg
        self.process_scan()

    def process_scan(self):
        msg = self.pending_scan
        if msg is None:
            return
        stamp = seconds(msg.header.stamp)
        if self.pose is None or not -.05 <= self.now() - stamp <= .18:
            self.pending_scan = None
            return
        try:
            # Static mounting TF. Obtain the pose at acquisition time separately
            # so that old hits stay in odom while the robot turns.
            mount = self.tf.lookup_transform('base_footprint', msg.header.frame_id,
                                             Time()).transform
            scan_pose = self.tf.lookup_transform(
                'odom', 'base_footprint', Time.from_msg(msg.header.stamp)).transform
            self.pending_scan = None
            mat = matrix(scan_pose.rotation)
            origin = (scan_pose.translation.x, scan_pose.translation.y, math.atan2(mat[1, 0], mat[0, 0]))
            cloud = xyz(msg)
            cloud = cloud[np.isfinite(cloud).all(axis=1)]
            p = mount.translation
            pts = cloud @ matrix(mount.rotation).T + (p.x, p.y, p.z)
            pts = pts[np.max(np.abs(pts), axis=1) < 1.6]
            x, y, z = pts.T
            b = self.body
            outside = (x > b.front) | (x < -b.rear) | (y > b.left) | (y < -b.right)
            if not np.any(outside):
                self.clouds.clear()
                return
            hits = pts[outside & (z >= self.min_z) & (z <= self.max_z)]
            floor = pts[outside & (np.abs(z) < self.min_z * .7), :2]
            if not self.clouds or stamp > self.clouds[-1][0]:
                self.clouds.append((stamp, to_world(origin, hits[:, :2]), to_world(origin, floor)))
                self.send_obstacles(msg.header.stamp, hits)
        except (TransformException, ValueError, KeyError, TypeError, BufferError) as error:
            self.get_logger().warn(f'Near-field observation unavailable: {error}', throttle_duration_sec=3.)

    def send_obstacles(self, stamp, hits):
        # Dedicated XYZI stream, independent of Point-LIO's 0.5 m blind filter.
        # Intensity is a marking flag for the existing IntensityVoxelLayer.
        cloud = PointCloud2()
        cloud.header.frame_id = 'base_footprint'
        cloud.header.stamp = stamp
        # Avoid a zero-length PointCloud2 iterator in older obstacle plugins.
        # Intensity zero cannot mark an obstacle on either configured layer.
        data = np.column_stack((hits, np.ones(len(hits)))) if len(hits) else np.zeros((1, 4))
        cloud.height, cloud.width = 1, len(data)
        cloud.fields = [PointField(name=k, offset=i*4, datatype=PointField.FLOAT32, count=1)
                        for i, k in enumerate(('x', 'y', 'z', 'intensity'))]
        cloud.point_step, cloud.row_step = 16, 16 * len(data)
        cloud.data = data.astype('<f4').tobytes()
        self.obstacles.publish(cloud)

    def healthy(self):
        now = self.now()
        try:
            tf = self.tf.lookup_transform('map', 'odom', Time())
            stamp = seconds(tf.header.stamp)
            if stamp and not -.20 <= now - stamp <= .5:
                return False
            p = tf.transform.translation
            rot = matrix(tf.transform.rotation)
            map_pose = (p.x, p.y, math.atan2(rot[1, 0], rot[0, 0]))
            if not all(math.isfinite(value) for value in map_pose):
                return False
            last, self.map_pose = self.map_pose, map_pose
            if last is not None and (math.dist(last[:2], map_pose[:2]) > .12 or
                                     abs(wrap(last[2] - map_pose[2])) > .15):
                self.history = MotionHistory()
                self.clouds.clear()
                return False
        except (TransformException, ValueError):
            return False
        return (self.pose is not None and self.grid is not None and len(self.history.poses) >= 2
                and time.monotonic() - self.last_good_pose <= .20
                and -.05 <= now - self.pose_time <= .20
                and -.05 <= now - self.map_time <= .45 and bool(self.clouds)
                and -.05 <= now - self.clouds[-1][0] <= .18)

    def observations(self):
        now = self.now()
        fresh = [c for c in self.clouds if -.05 <= now - c[0] <= .19]
        if not fresh:
            fresh = [self.clouds[-1]]
        return (to_base(self.pose, np.vstack([c[1] for c in fresh])),
                to_base(self.pose, np.vstack([c[2] for c in fresh])),
                to_base(self.pose, self.grid))

    def inside_map(self, pose, travel):
        r = self.body.radius + self.body.margin + abs(travel)
        x, y = pose[:2]
        x0, y0, x1, y1 = self.bounds
        return x0 + r < x < x1 - r and y0 + r < y < y1 - r

    def settled(self):
        return time.monotonic() - self.last_moving >= .24 and self.history.stable()

    def publish(self, v=0., w=0., reason=''):
        if reason and self.reason != reason:
            self.get_logger().warn(reason, throttle_duration_sec=1.)
        self.reason = reason
        cmd = Twist()
        cmd.linear.x, cmd.angular.z = float(v), float(w)
        self.out.publish(cmd)
        self.output = cmd
        if v or w:
            self.last_moving = time.monotonic()
            self.axis = 'turn' if w else ('forward' if v > 0 else 'reverse')
            if v > 0:
                self.recent_forward = self.last_moving
            if w:
                self.history.trail.clear()

    def reserve(self, goal):
        if (self.reserved or not .035 <= goal.speed <= .10
                or not -3.0 <= goal.target.x < 0 or goal.target.y or goal.target.z):
            return GoalResponse.REJECT
        self.reserved = True
        self.last_input = -math.inf
        self.publish()
        return GoalResponse.ACCEPT

    async def execute(self, handle):
        # One executor thread. The timer advances the action so that point
        # clouds, odometry and cancel requests are still processed while moving.
        self.publish()
        done = Future()
        now = time.monotonic()
        self.recovery = dict(handle=handle, done=done, start=now, path=None)
        ok = await done
        try:
            if handle.is_cancel_requested:
                handle.canceled()
            elif ok:
                handle.succeed()
            else:
                handle.abort()
        finally:
            self.reserved = False
        return BackUp.Result()

    def finish(self, ok, reason=''):
        self.publish(reason=reason)
        r, self.recovery = self.recovery, None
        self.last_input = -math.inf
        self.after_retreat = time.monotonic() + .10
        if r['path'] is not None:
            self.history.trail.clear()
        r['done'].set_result(ok)

    def retreat(self, now):
        r = self.recovery
        goal = r['handle'].request
        limit = seconds(goal.time_allowance)
        if r['handle'].is_cancel_requested or now - r['start'] >= min(45., limit):
            return self.finish(False, 'Retreat canceled or timed out')
        if not self.rear_verified or not self.healthy():
            return self.finish(False, 'Retreat requires verified live rear coverage')
        if r.get('braking'):
            self.publish()
            if self.settled():
                self.finish(True)
            return
        hits, floor, cells = self.observations()
        speed = min(.08, goal.speed)
        stop = braking(speed, self.delay, self.decel) + .06
        if (not self.inside_map(self.pose, stop) or not self.body.rear_seen(floor, stop)
                or self.body.hits(hits, -stop) or self.body.hits(cells, -stop, self.half_cell)):
            return self.finish(False, 'Rear or side blocked or insufficient floor observations')
        if r['path'] is None:
            if not self.settled():
                self.publish()
                return
            # A failed navigation action alone is not permission to back up.
            # Require an actual obstruction ahead and insufficient turning space.
            blocked = (self.body.hits(hits, .85) or self.body.hits(cells, .85, self.half_cell))
            if not blocked or now - self.recent_forward > 20.:
                return self.finish(False, 'No recent blocked forward leg')
            if not self.body.turn_hits(cells, math.pi, self.half_cell) and not self.body.turn_hits(hits, math.pi):
                return self.finish(False, 'Turning space available; replan in place')
            path = self.history.return_path(self.pose, abs(goal.target.x))
            if not path or math.dist(path[-1][:2], self.pose[:2]) < .15:
                return self.finish(False, 'No continuous return path')
            r.update(path=path, origin=self.pose, progress=0., progress_time=now)

        dx, dy = relative(r['origin'], self.pose)
        progress = -dx
        last = r['path'][-1]
        remaining = -relative(self.pose, last)[0]
        nearest = min(math.dist(p[:2], self.pose[:2]) for p in r['path'])
        if (not self.history.trail or abs(dy) > .035 or progress < -.02 or
                abs(wrap(r['origin'][2] - self.pose[2])) > .10 or nearest > .12 or
                progress < r['progress'] - .03 or now - r['progress_time'] > 2.):
            return self.finish(False, 'Lost reverse path or no progress')
        if progress > r['progress'] + .015:
            r.update(progress=progress, progress_time=now)
        # Leave enough space for planning and the first step out of a dead end.
        room = (progress >= .15 and
                not self.body.turn_hits(cells, math.pi, self.half_cell + .08) and
                not self.body.turn_hits(hits, math.pi, .08))
        if remaining <= .045 or room:
            r['braking'] = True
            self.publish()
            return
        ramp = abs(self.output.linear.x) + .015
        self.publish(-min(speed, max(.035, remaining * .5), max(.035, ramp)))

    def tick(self):
        self.process_scan()
        now = time.monotonic()
        if self.recovery:
            self.retreat(now)
            return
        if self.reserved or not self.healthy():
            self.axis = None
            self.last_input = -math.inf
            self.publish(reason='Waiting for valid odometry, map and raw lidar')
            return
        if (self.settled() and not self.output.linear.x and not self.output.angular.z
                and not self.input.linear.x and not self.input.angular.z):
            pose = PoseStamped()
            pose.header = self.pose_msg.header
            pose.pose = self.pose_msg.pose.pose
            self.still.publish(pose)

        if now - self.last_input > .16:
            self.publish()
            return
        v, w = self.input.linear.x, self.input.angular.z
        if (not 0. <= v <= .300001 or not abs(w) <= 1.000001 or
                self.input.linear.y or (v and w)):
            self.publish(reason='Unexpected ground command')
            return
        if not v and not w:
            self.publish()
            return
        axis = 'turn' if w else 'forward'
        if self.axis != axis and not self.settled():
            self.publish(reason='Waiting for measured standstill')
            return
        hits, floor, cells = self.observations()
        if not self.body.visible(np.vstack((hits, floor)), bool(w)):
            self.axis = None
            self.publish(reason='Missing observation sector for ground motion')
            return
        if w:
            rotation = self.turn_sign * math.copysign(.12 + abs(w) * self.delay + w*w/6., w)
            blocked = (not self.inside_map(self.pose, 0.) or self.body.turn_hits(hits, rotation)
                       or self.body.turn_hits(cells, rotation, self.half_cell))
        else:
            distance = braking(max(v, self.output.linear.x), self.delay, self.decel)
            blocked = (not self.inside_map(self.pose, distance) or self.body.hits(hits, distance)
                       or self.body.hits(cells, distance, self.half_cell))
        if blocked:
            self.axis = None
            self.publish(reason='Insufficient near-field clearance')
            return
        self.publish(v, w)


def main():
    rclpy.init()
    guard = GroundGuard()
    try:
        rclpy.spin(guard)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            guard.publish()
        guard.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

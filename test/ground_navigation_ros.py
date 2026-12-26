"""ROS 2 Humble integration test. Only synthetic TF, odometry and a grid map.

Run on an isolated ROS domain with no hardware. Use production Nav2 plugins,
BT, controller settings and velocity smoother. A private pseudo-terminal connects the bridge to a synthetic base.
"""
import math
import os
import pathlib
import signal
import subprocess
import tempfile
import time

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
from lifecycle_msgs.srv import ChangeState, GetState
from lifecycle_msgs.msg import State
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, DurabilityPolicy
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster
from sensor_msgs.msg import PointCloud2, PointField
from virtual_ground import SerialPlant, footprint_gap, synthetic_scan


SHARE = pathlib.Path(get_package_share_directory('pb2025_nav_bringup'))
CONFIG = yaml.safe_load((SHARE / 'config/reality/nav2_params.yaml').read_text())
SCENARIO = os.getenv('SCENARIO', 'box')
CORRIDOR = SCENARIO in ('retreat', 'blind', 'rear_block', 'cancel')
LATE_BOX = SCENARIO != 'box'
EXPECT_STOP = SCENARIO in ('blind', 'rear_block', 'cancel')
ROOT = pathlib.Path(__file__).resolve().parents[1]
TRIAL = int(os.getenv('GROUND_TRIAL', '0'))
if not 0 <= TRIAL < 20:
    raise ValueError('GROUND_TRIAL must be in [0, 19]')


def parameters():
    # Replace physical sensors only. Use a static obstacle map with a known origin.
    cfg = {key: CONFIG[key] for key in (
        'controller_server', 'velocity_smoother', 'planner_server', 'bt_navigator',
        'local_costmap', 'global_costmap', 'ground_guard')}
    cfg['ground_guard']['ros__parameters']['rear_coverage_verified'] = True
    for key in ('local_costmap', 'global_costmap'):
        params = cfg[key][key]['ros__parameters']
        params['plugins'] = ['static_layer', 'inflation_layer']
        del params['intensity_voxel_layer']
        params['static_layer']['map_topic'] = '/map'
    bt = cfg['bt_navigator']['ros__parameters']
    # Allow DDS discovery on a cold container. This is the startup service
    # deadline, not the action timeout, tolerances or controller frequency.
    bt['wait_for_service_timeout'] = 8000
    for key in ('default_nav_to_pose_bt_xml', 'default_nav_through_poses_bt_xml'):
        bt[key] = bt[key].replace('$(find-pkg-share pb2025_nav_bringup)', str(SHARE))
    cfg['behavior_server'] = {'ros__parameters': {
        # Humble also loads the unused multi-goal tree at activation. It
        # requires a backup server even when only NavigateToPose is sent.
        'behavior_plugins': ['wait', 'backup'], 'wait': {'plugin': 'nav2_behaviors/Wait'},
        'backup': {'plugin': 'nav2_behaviors/BackUp'},
        'robot_base_frame': 'base_footprint', 'global_frame': 'odom'}}
    return cfg


def rotation(q, yaw):
    q.z = math.sin(yaw / 2)
    q.w = math.cos(yaw / 2)


class Harness:
    def __init__(self):
        self.node = rclpy.create_node('ground_navigation_synthetic_base')
        self.x, self.y, self.yaw = (-1.65 if CORRIDOR else -1.25), 0.0, math.pi / 2
        self.yaw += (TRIAL % 5) * .035
        self.base = SerialPlant(skew=(.001 if CORRIDOR else .003) * (-1 if TRIAL % 2 else 1),
                                delay=.04 + (TRIAL % 4)*.008, braking=.9 - (TRIAL % 5)*.045)
        self.rear_block = False
        self.lost_at = None
        self.csv = open(f'/tmp/trajectory-{TRIAL}.csv', 'w', encoding='utf-8')
        self.csv.write('timestamp,x,y,yaw,cmd_v,cmd_w,plant_v,plant_w,min_gap,plans,serial_frames\n')
        self.last_scan = 0.
        self.boxes = []
        self.reverse_start = None
        self.rear_added_at = None
        self.v, self.w = 0., 0.
        self.last = time.monotonic()
        self.actions = []
        self.plan_count = 0
        self.box_present = not LATE_BOX
        self.saw_direct = self.saw_detour = False
        self.max_y = 0.
        self.min_clearance = 999.
        self.states = []
        self.trace = []
        self.command_counts = [0, 0]
        self.static = StaticTransformBroadcaster(self.node)
        self.dynamic = TransformBroadcaster(self.node)
        t = TransformStamped()
        t.header.stamp = self.node.get_clock().now().to_msg()
        t.header.frame_id = 'map'
        t.child_frame_id = 'odom'
        t.transform.rotation.w = 1.
        self.static.sendTransform(t)
        self.odom = self.node.create_publisher(Odometry, '/lidar_odometry', 10)
        self.cloud = self.node.create_publisher(PointCloud2, '/livox/lidar/pointcloud', 2)
        self.grid = self.node.create_publisher(
            OccupancyGrid, '/map', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.node.create_subscription(Twist, '/cmd_vel', lambda m: self.command(m, 1), 10)
        self.node.create_subscription(Twist, '/cmd_vel_controller', lambda m: self.command(m, 0), 10)
        self.node.create_subscription(Path, '/plan', self.on_plan, 10)
        self.node.create_timer(0.02, self.tick)
        self.send_map()

    def send_map(self):
        grid = OccupancyGrid()
        grid.header.frame_id = 'map'
        grid.header.stamp = self.node.get_clock().now().to_msg()
        grid.info.width = grid.info.height = 120
        grid.info.resolution = .05
        grid.info.origin.position.x = grid.info.origin.position.y = -3.
        grid.info.origin.orientation.w = 1.
        self.boxes = [(-1., .30, .75, .45), (-1., -.45, .75, -.30)] if CORRIDOR else []
        if self.box_present:
            self.boxes.append((.20 if CORRIDOR else -.20, -.30, .20 if not CORRIDOR else .4, .30))
        if self.rear_block:
            self.boxes.append((self.x-.53, -.12, self.x-.43, .12))
        grid.data = [100 if any(a <= -3+(i+.5)*.05 < d and b <= -3+(j+.5)*.05 < e
                                for a, b, d, e in self.boxes) else 0
                     for j in range(120) for i in range(120)]
        self.grid.publish(grid)

    def on_plan(self, path):
        if path.poses:
            end = path.poses[-1].pose.position
            assert math.hypot(end.x - 1.25, end.y) < 1e-5, 'path misses requested goal'
            lateral = max(abs(p.pose.position.y) for p in path.poses)
            self.saw_direct |= lateral < .08
            self.saw_detour |= lateral > .49
            self.plan_count += 1

    def command(self, msg, stage):
        v, w = msg.linear.x, msg.angular.z
        assert math.isfinite(v) and math.isfinite(w)
        assert (-.081 if stage and CORRIDOR else -1e-6) <= v <= .300001 and abs(w) <= 1.000001 and abs(msg.linear.y) < 1e-6
        assert abs(v) < 1e-6 or abs(w) < 1e-6, ('mixed command', stage, v, w)
        self.command_counts[stage] += 1
        if not stage:
            return
        self.v, self.w = v, w
        state = 'reverse' if v < -1e-6 else ('drive' if v > 1e-6 else (
            'turn' if abs(w) > 1e-6 else 'stop'))
        if not self.states or state != self.states[-1]:
            if state != 'stop':
                assert not self.states or self.states[-1] == 'stop'
                self.actions.append(state)
            self.states.append(state)
            print(f'at {self.x:.2f},{self.y:.2f} yaw={self.yaw:.2f} {state}', flush=True)

    def tick(self):
        now = time.monotonic()
        dt = min(now - self.last, .05)
        self.last = now
        v, w = self.base.update(dt)
        self.x += v * dt * math.cos(self.yaw)
        self.y += v * dt * math.sin(self.yaw)
        self.yaw += w * dt
        if v < -.01 and self.reverse_start is None:
            self.reverse_start = self.x
        if (SCENARIO == 'rear_block' and self.reverse_start is not None and
                self.reverse_start - self.x > .10 and not self.rear_block):
            self.rear_block = True
            self.rear_added_at = self.x
            self.send_map()
        if not self.trace or math.hypot(self.x - self.trace[-1][0], self.y - self.trace[-1][1]) > .10:
            self.trace.append((self.x, self.y))
        if not self.box_present and self.x >= (-.48 if CORRIDOR else -1.05):
            if CORRIDOR:
                assert abs(self.y) < .10 and self.saw_direct, 'robot never entered the corridor'
            self.box_present = True
            self.send_map()
            print('Obstacle added during navigation', self.x, flush=True)
        self.max_y = max(self.max_y, abs(self.y))
        for obstacle in self.boxes:
            gap = footprint_gap(self.x, self.y, self.yaw, obstacle)
            self.min_clearance = min(self.min_clearance, gap)
            assert gap > 0, ('rectangular footprint collision', obstacle, self.x, self.y, self.yaw)
        self.csv.write(f'{now},{self.x},{self.y},{self.yaw},{self.v},{self.w},{v},{w},'
                       f'{self.min_clearance},{self.plan_count},{self.base.frames}\n')
        if SCENARIO.startswith('stale_') and self.x > -.92 and self.lost_at is None:
            self.lost_at = (now, self.x, self.y)
        lost = self.lost_at is not None and now-self.lost_at[0] < 1.2
        if lost and now-self.lost_at[0] > .7:
            assert self.v == self.w == v == w == 0., 'motion after observation timeout'
            assert math.dist((self.x, self.y), self.lost_at[1:]) < .20
        t = TransformStamped()
        t.header.stamp = self.node.get_clock().now().to_msg()
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_footprint'
        t.transform.translation.x, t.transform.translation.y = self.x, self.y
        rotation(t.transform.rotation, self.yaw)
        self.dynamic.sendTransform(t)
        odom = Odometry()
        odom.header, odom.child_frame_id = t.header, t.child_frame_id
        odom.pose.pose.position.x, odom.pose.pose.position.y = self.x, self.y
        odom.pose.pose.orientation = t.transform.rotation
        if not (lost and SCENARIO == 'stale_pose'):
            self.odom.publish(odom)
        if now-self.last_scan >= .04 and not (lost and SCENARIO == 'stale_scan'):
            self.last_scan = now
            cloud = PointCloud2()
            cloud.header.frame_id = 'base_footprint'
            cloud.header.stamp = t.header.stamp
            points = synthetic_scan(self.x, self.y, self.yaw, self.boxes, SCENARIO != 'blind')
            cloud.height, cloud.width = 1, len(points)
            cloud.fields = [PointField(name=name, offset=4*i, datatype=PointField.FLOAT32, count=1)
                            for i, name in enumerate(('x', 'y', 'z'))]
            cloud.point_step, cloud.row_step = 12, 12*len(points)
            cloud.data = points.tobytes()
            self.cloud.publish(cloud)

    def wait(self, done, seconds, label):
        end = time.monotonic() + seconds
        while not done():
            if time.monotonic() > end:
                raise TimeoutError(f'{label}, pose={self.x:.2f},{self.y:.2f}, plans={self.plan_count}')
            rclpy.spin_once(self.node, timeout_sec=.02)

    def activate(self, name):
        client = self.node.create_client(ChangeState, '/' + name + '/change_state')
        state = self.node.create_client(GetState, '/' + name + '/get_state')
        self.wait(client.service_is_ready, 15, name + ' missing')
        self.wait(state.service_is_ready, 15, name + ' state service missing')
        # DDS discovery of the reply reader may lag the request writer on
        # a cold runner. Confirm a complete round trip before changing state.
        def current():
            for _ in range(3):
                response = state.call_async(GetState.Request())
                try:
                    self.wait(response.done, 3, name + ' get_state')
                except TimeoutError:
                    response.cancel()
                    continue
                return response.result().current_state.id
            raise TimeoutError(name + ' get_state unreachable')

        assert current() == State.PRIMARY_STATE_UNCONFIGURED
        for tid, expected in ((1, State.PRIMARY_STATE_INACTIVE), (3, State.PRIMARY_STATE_ACTIVE)):
            req = ChangeState.Request()
            req.transition.id = tid
            future = client.call_async(req)
            try:
                self.wait(future.done, 25, name + ' transition timeout')
            except TimeoutError:
                future.cancel()
                print('Lost transition reply; querying actual state:', name, tid, flush=True)
            else:
                assert future.result().success, (name, tid)
            assert current() == expected, (name, tid, 'unexpected lifecycle state')
        self.node.destroy_client(state)
        self.node.destroy_client(client)
        print('Active:', name, flush=True)

    def navigate(self):
        client = ActionClient(self.node, NavigateToPose, 'navigate_to_pose')
        self.wait(client.server_is_ready, 10, 'NavigateToPose server')
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.node.get_clock().now().to_msg()
        goal.pose.pose.position.x = 1.25
        goal.pose.pose.orientation.w = 1.
        request = client.send_goal_async(goal)
        self.wait(request.done, 5, 'goal acceptance')
        assert request.result().accepted
        result = request.result().get_result_async()
        if SCENARIO == 'cancel':
            self.wait(lambda: self.base.reverse, 60, 'no reverse before cancellation')
            cancel = request.result().cancel_goal_async()
            self.wait(cancel.done, 4, 'cancel failed')
        self.wait(result.done, 135, 'goal not reached')
        self.wait(lambda: self.v == self.w == self.base.v == self.base.w == 0., 2, 'stop at goal')
        stopped = (self.x, self.y)
        deadline = time.monotonic() + .50
        self.wait(lambda: time.monotonic() >= deadline, 1., 'stationary interval')
        assert math.dist(stopped, (self.x, self.y)) < .006
        assert self.base.frames > 10 and self.box_present
        assert math.dist((self.x, self.y), (-1.65 if CORRIDOR else -1.25, 0)) > .1
        print('Trace ' + ' '.join(f'{x:.2f},{y:.2f}' for x, y in self.trace + [(self.x, self.y)]))
        print(f'Actions turns={self.actions.count("turn")}, drives={self.actions.count("drive")}')
        print(f'Nav2 result={result.result().status}, case={SCENARIO}, trial={TRIAL}, '
              f'final={self.x:.3f},{self.y:.3f}, error={math.hypot(self.x-1.25, self.y):.4f}, '
              f'plans={self.plan_count}, max lateral distance={self.max_y:.3f}, '
              f'minimum axis gap={self.min_clearance:.3f}, commands={self.command_counts}', flush=True)
        if EXPECT_STOP:
            assert result.result().status == (GoalStatus.STATUS_CANCELED if SCENARIO == 'cancel'
                                              else GoalStatus.STATUS_ABORTED)
            assert self.base.reverse == (SCENARIO != 'blind')
            if SCENARIO == 'rear_block':
                assert self.rear_block and self.rear_added_at - self.x < .09
            return
        assert self.base.reverse == CORRIDOR
        if SCENARIO.startswith('stale_'):
            assert self.lost_at is not None
        assert result.result().status == GoalStatus.STATUS_SUCCEEDED
        assert self.actions[:2] == ['turn', 'drive'] and self.actions.count('turn') >= 2
        assert self.plan_count > 1 and all(self.command_counts)
        assert self.saw_detour and self.max_y > .49
        assert not LATE_BOX or self.saw_direct
        assert math.hypot(self.x - 1.25, self.y) <= .10


def main():
    if (os.getenv('ROS_LOCALHOST_ONLY') != '1' or os.getenv('GITHUB_ACTIONS') != 'true'
            or os.getenv('ROS_DOMAIN_ID') not in {str(i) for i in range(93, 101)}):
        raise RuntimeError('Requires isolated CI ROS domain 93-100 with no hardware')
    rclpy.init()
    base = Harness()
    servers = [
        ('nav2_controller', 'controller_server', []),
        ('nav2_velocity_smoother', 'velocity_smoother', ['-r', 'cmd_vel_smoothed:=ground_cmd']),
        ('nav2_planner', 'planner_server', []),
        ('nav2_behaviors', 'behavior_server', ['-r', 'cmd_vel:=ground_cmd']),
        ('nav2_bt_navigator', 'bt_navigator', []),
    ]
    procs = []
    with tempfile.TemporaryDirectory() as temp:
        cfg = pathlib.Path(temp) / 'nav.yaml'
        cfg.write_text(yaml.safe_dump(parameters()))
        try:
            for argv in (
                    ['ros2', 'run', 'pb2025_nav_bringup', 'ground_guard.py', '--ros-args',
                     '--params-file', str(cfg)],
                    ['python3', str(ROOT/'src/serial_bridge/serial_bridge.py'), '--ros-args',
                     '-p', 'serial_port:=' + base.base.port]):
                procs.append(subprocess.Popen(argv, start_new_session=True))
            for package, exe, remap in servers:
                if exe in ('controller_server', 'velocity_smoother'):
                    remap += ['-r', 'cmd_vel:=cmd_vel_controller']
                proc = subprocess.Popen(
                    ['ros2', 'run', package, exe, '--ros-args', '--params-file', str(cfg)] + remap,
                    start_new_session=True)
                procs.append(proc)
                base.activate(exe)
            base.navigate()
        finally:
            for proc in procs:
                if proc.poll() is None:
                    os.killpg(proc.pid, signal.SIGINT)
            for proc in procs:
                try:
                    proc.wait(timeout=4)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid, signal.SIGKILL)
            base.base.close()
            base.csv.close()
            base.node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()

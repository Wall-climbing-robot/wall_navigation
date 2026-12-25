"""ROS 2 Humble integration test. Only synthetic TF, odometry and a grid map.

Run on an isolated ROS domain with no hardware. Use production Nav2 plugins,
BT, controller settings and velocity smoother. No serial devices are opened.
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
from lifecycle_msgs.srv import ChangeState
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, DurabilityPolicy
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster


SHARE = pathlib.Path(get_package_share_directory('pb2025_nav_bringup'))
CONFIG = yaml.safe_load((SHARE / 'config/reality/nav2_params.yaml').read_text())
SIGN = CONFIG['controller_server']['ros__parameters']['FollowPath']['turn_sign']
LATE_BOX = os.getenv('LATE_BOX') == '1'


def parameters():
    # Replace physical sensors only. Use a static obstacle map with a known origin.
    cfg = {key: CONFIG[key] for key in (
        'controller_server', 'velocity_smoother', 'planner_server', 'bt_navigator',
        'local_costmap', 'global_costmap')}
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
        self.x, self.y, self.yaw = -1.25, 0.0, math.pi / 2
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
        grid.data = [100 if self.box_present and 56 <= x < 64 and 54 <= y < 66 else 0
                     for y in range(120) for x in range(120)]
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
        assert -1e-6 <= v <= .300001 and abs(w) <= 1.000001 and abs(msg.linear.y) < 1e-6
        assert abs(v) < 1e-6 or abs(w) < 1e-6, ('mixed command', stage, v, w)
        self.command_counts[stage] += 1
        if not stage:
            return
        self.v, self.w = v, w
        state = 'drive' if v > 1e-6 else ('turn' if abs(w) > 1e-6 else 'stop')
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
        # Match the configured vehicle sign. This cannot verify real wiring.
        self.x += self.v * dt * math.cos(self.yaw)
        self.y += self.v * dt * math.sin(self.yaw)
        self.yaw += self.w * dt * SIGN
        if not self.trace or math.hypot(self.x - self.trace[-1][0], self.y - self.trace[-1][1]) > .10:
            self.trace.append((self.x, self.y))
        if not self.box_present and self.x >= -1.05:
            self.box_present = True
            self.send_map()
            print('Obstacle added after first 20 cm of motion', flush=True)
        self.max_y = max(self.max_y, abs(self.y))
        self.min_clearance = min(self.min_clearance,
                                 math.hypot(max(0., abs(self.x) - .2), max(0., abs(self.y) - .3)))
        assert self.min_clearance > .19, 'virtual robot entered the box'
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
        self.odom.publish(odom)

    def wait(self, done, seconds, label):
        end = time.monotonic() + seconds
        while not done():
            if time.monotonic() > end:
                raise TimeoutError(f'{label}, pose={self.x:.2f},{self.y:.2f}, plans={self.plan_count}')
            rclpy.spin_once(self.node, timeout_sec=.02)

    def activate(self, name):
        client = self.node.create_client(ChangeState, '/' + name + '/change_state')
        self.wait(client.service_is_ready, 15, name + ' missing')
        for tid in (1, 3):
            req = ChangeState.Request()
            req.transition.id = tid
            future = client.call_async(req)
            self.wait(future.done, 25, name + ' transition timeout')
            assert future.result().success, (name, tid)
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
        self.wait(result.done, 75, 'goal not reached')
        self.wait(lambda: self.v == self.w == 0.0, 2, 'stop at goal')
        print('Trace ' + ' '.join(f'{x:.2f},{y:.2f}' for x, y in self.trace + [(self.x, self.y)]))
        print(f'Actions turns={self.actions.count("turn")}, drives={self.actions.count("drive")}')
        print(f'Nav2 result={result.result().status}, late_box={LATE_BOX}, final={self.x:.3f},{self.y:.3f}, '
              f'plans={self.plan_count}, max lateral distance={self.max_y:.3f}, '
              f'min center-to-box={self.min_clearance:.3f}, commands={self.command_counts}', flush=True)
        assert result.result().status == GoalStatus.STATUS_SUCCEEDED
        assert self.actions[:2] == ['turn', 'drive'] and self.actions.count('turn') >= 2
        assert self.plan_count > 1 and all(self.command_counts)
        assert self.saw_detour and self.max_y > .49
        assert not LATE_BOX or self.saw_direct
        assert math.hypot(self.x - 1.25, self.y) <= .10


def main():
    if os.getenv('ROS_LOCALHOST_ONLY') != '1' or os.getenv('ROS_DOMAIN_ID') != '93':
        raise RuntimeError('Requires isolated CI ROS domain 93 with no hardware')
    rclpy.init()
    base = Harness()
    servers = [
        ('nav2_controller', 'controller_server', []),
        ('nav2_velocity_smoother', 'velocity_smoother', ['-r', 'cmd_vel_smoothed:=cmd_vel']),
        ('nav2_planner', 'planner_server', []),
        ('nav2_behaviors', 'behavior_server', []),
        ('nav2_bt_navigator', 'bt_navigator', []),
    ]
    procs = []
    with tempfile.TemporaryDirectory() as temp:
        cfg = pathlib.Path(temp) / 'nav.yaml'
        cfg.write_text(yaml.safe_dump(parameters()))
        try:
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
            base.node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()

"""Run on the isolated Humble runner. No device permissions required."""
import math
from pathlib import Path
import sys
import unittest

import numpy as np
import yaml

from virtual_ground import footprint_gap, synthetic_scan

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'pb2025_nav_bringup/scripts'))
from ground_safety import Envelope, MotionHistory, braking, to_base, to_world


class TestGroundSafety(unittest.TestCase):
    def setUp(self):
        self.body = Envelope([.265, .265, .20, .20], .035)

    def test_width_and_sweep(self):
        # Both endpoint poses fit. The intermediate corner hits the wall.
        wall = (-1., .28, 1., .40)
        self.assertGreater(footprint_gap(0, 0, 0, wall), 0)
        self.assertGreater(footprint_gap(0, 0, math.pi/2, wall), 0)
        self.assertLess(footprint_gap(0, 0, math.radians(53), wall), 0)
        self.assertTrue(self.body.turn_hits(np.array([[0, .28]]), math.pi/2))
        self.assertTrue(self.body.hits(np.array([[.60, .195]]), .4))
        self.assertTrue(self.body.hits(np.array([[-.37, -.21]]), -.15))
        self.assertFalse(self.body.hits(np.array([[-.37, -.21]]), .15))

    def test_fresh_rear_required(self):
        scan = synthetic_scan(0., 0., 0., [])
        floor = scan[:, :2]
        self.assertTrue(self.body.rear_seen(floor, .10))
        self.assertFalse(self.body.rear_seen(floor[floor[:, 0] > 0], .10))
        self.assertFalse(self.body.rear_seen(floor[floor[:, 1] < .13], .10))
        self.assertFalse(self.body.rear_seen(np.empty((0, 2)), .10))

    def test_turn_center_offset_and_frames(self):
        asymmetric = Envelope([.30, .23, .2, .2], .035)
        self.assertTrue(asymmetric.hits(np.array([[.32, 0.]])))
        self.assertFalse(asymmetric.hits(np.array([[-.32, 0.]])))
        points = np.array([[.45, .33], [-.42, .27]])
        pose = (2.5, -9., 2.4)
        np.testing.assert_allclose(to_base(pose, to_world(pose, points)), points)

    def test_braking(self):
        self.assertAlmostEqual(braking(.3, .30, .50), .18)
        self.assertGreater(braking(-.1, .50, .50), braking(-.1, .30, .50))

    def test_standstill_and_lost_pose(self):
        h = MotionHistory()
        for i in range(30):
            h.add(i*.02, (.005*i, 0., 0.), True)
        self.assertFalse(h.stable())
        for i in range(30, 46):
            h.add(i*.02, (.15, 0., 0.), False)
        self.assertTrue(h.stable())
        self.assertGreater(len(h.return_path((.15, 0., 0.), 2)), 5)
        self.assertEqual(h.return_path((.15, .08, 0.), 2), [])
        self.assertEqual(h.return_path((.15, 0., .5), 2), [])
        h.add(1.6, (.15, 0., 0.), False)
        self.assertFalse(h.stable())
        self.assertFalse(h.trail)

    def test_real_parameters_match(self):
        cfg = yaml.safe_load((ROOT / 'pb2025_nav_bringup/config/reality/nav2_params.yaml').read_text())
        guard = cfg['ground_guard']['ros__parameters']
        self.assertFalse(guard['rear_coverage_verified'])
        front, rear, left, right = guard['extents']
        for name in ('local_costmap', 'global_costmap'):
            params = cfg[name][name]['ros__parameters']
            self.assertEqual(yaml.safe_load(params['footprint']),
                             [[front, left], [front, -right], [-rear, -right], [-rear, left]])
            self.assertIn('near_field', params['intensity_voxel_layer']['observation_sources'])
        control = cfg['controller_server']['ros__parameters']
        drive = control['FollowPath']
        for k in ('turn_sign', 'brake_deceleration', 'reaction_time'):
            self.assertEqual(guard[k], drive[k])
        self.assertLessEqual(drive['goal_stop_radius'], control['general_goal_checker']['xy_goal_tolerance'])
        self.assertLessEqual(control['general_goal_checker']['xy_goal_tolerance'], .1)
        self.assertAlmostEqual(drive['execution_margin'] + params['footprint_padding'], guard['margin'])
        self.assertGreater(cfg['planner_server']['ros__parameters']['GridBased']['planning_margin'],
                           drive['execution_margin'])


if __name__ == '__main__':
    unittest.main(verbosity=2)

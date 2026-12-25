"""Data regression for the saved map-bound route; no ROS nodes or motion."""
import math
from pathlib import Path
import unittest

import yaml
from mission import Patrol, PatrolMap, REPO


class LabRouteTests(unittest.TestCase):
    def test_five_points_then_original_position_and_heading(self):
        root = REPO/'maps/real'
        reference = yaml.safe_load((root/'labmap_start_pose.yaml').read_text())
        points = PatrolMap(root/'labmap.yaml').load(root/'labmap_patrol_points.yaml')
        self.assertEqual(len(points), 6)
        self.assertEqual([(p['x'], p['y']) for p in points[:5]],
                         [(1.992889, -.054446), (5.051260, -.267037), (.005389, -.679273),
                          (1.771475, -1.424250), (4.998127, -1.619914)])
        self.assertEqual(points[-1]['x'], reference['start']['x'])
        self.assertEqual(points[-1]['y'], reference['start']['y'])
        self.assertAlmostEqual(points[-1]['yaw'], math.radians(reference['start']['yaw_deg']))
        patrol = Patrol()
        token, point = patrol.start(points)
        received = [point]
        while patrol.running:
            next_goal = patrol.advance(token, True)
            if next_goal:
                received.append(next_goal[1])
        self.assertEqual(received, points)
        token, _ = patrol.start(points)
        self.assertIsNone(patrol.advance(token, False))
        self.assertFalse(patrol.running)


if __name__ == '__main__':
    unittest.main()

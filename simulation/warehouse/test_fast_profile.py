import json
import math
import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
import xml.etree.ElementTree as ET
import yaml

from fast_lab import configure, safe_waypoints, fixed_segment_tree
from prepare import prepare, nav_params


class FastProfileTests(unittest.TestCase):
    def test_fixed_segment_start_matches_nav2_pose_input(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            source = Path(__file__).resolve().parents[2]/'src/origincar_strategy/config/lab_patrol_through_poses.xml'
            output = fixed_segment_tree(source, root/'segment.xml', dict(x=2., y=-.3, yaw=math.pi))
            fields = ET.parse(output).find('.//ComputePathThroughPoses').get('start').split(';')
            self.assertEqual(fields[:7], ['0', 'map', '2.0', '-0.3', '0', '0', '0'])
            self.assertAlmostEqual(float(fields[7]), 1.)
            self.assertAlmostEqual(float(fields[8]), 0.)

    def test_projection_preserves_original_route_and_exact_return(self):
        import sys
        repo = Path(__file__).resolve().parents[2]
        sys.path.insert(0, str(repo/'touchscreen'))
        from mission import PatrolMap
        map_data = PatrolMap(repo/'maps/real/labmap.yaml')
        points = map_data.load(repo/'maps/real/labmap_patrol_points.yaml')
        before = [dict(p) for p in points]
        result = safe_waypoints(map_data, points)
        self.assertEqual(points, before)
        self.assertEqual(result[-1], points[-1])
        self.assertTrue(all(math.hypot(a['x']-b['x'], a['y']-b['y']) <= .120001
                            for a, b in zip(points, result)))

    def test_profile_requires_simulation_domain_before_writing(self):
        with patch.dict(os.environ, ROS_DOMAIN_ID='0', ROS_LOCALHOST_ONLY='0'):
            with self.assertRaises(RuntimeError):
                configure('/does/not/exist')

    def test_fast_profile_changes_only_generated_simulation_files(self):
        repo = Path(__file__).resolve().parents[2]
        physical = repo/'touchscreen/real_navigation.launch.py'
        before = physical.read_bytes()
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            summary = prepare(repo/'maps/real/labmap.yaml', root)
            nav_params('/opt/ros/humble/share/nav2_bringup/params/nav2_params.yaml', root,
                       summary['spawn'], lab_tracking=True)
            with patch.dict(os.environ, ROS_DOMAIN_ID='84', ROS_LOCALHOST_ONLY='1',
                            IGN_PARTITION='digua_warehouse_sim_84'):
                configure(root)
            config = yaml.safe_load((root/'nav2.yaml').read_text())
            follow = config['controller_server']['ros__parameters']['FollowPath']
            self.assertEqual(follow['desired_linear_vel'], 1.0)
            self.assertFalse(config['amcl']['ros__parameters']['tf_broadcast'])
            self.assertTrue(follow['use_collision_detection'])
            self.assertEqual(follow['cost_scaling_gain'], .65)
            self.assertTrue(follow['use_velocity_scaled_lookahead_dist'])
            self.assertEqual(follow['min_lookahead_dist'], .65)
            self.assertEqual(follow['max_lookahead_dist'], 1.0)
            self.assertEqual(follow['lookahead_time'], .80)
            self.assertEqual(config['velocity_smoother']['ros__parameters']['max_decel'][0], -6.)
            self.assertFalse(follow['allow_reversing'])
            self.assertTrue(follow['use_rotate_to_heading'])
            self.assertEqual(config['velocity_smoother']['ros__parameters']['min_velocity'][0], 0.)
            self.assertEqual(config['local_costmap']['local_costmap']['ros__parameters']['robot_radius'], .3)
            self.assertEqual(config['local_costmap']['local_costmap']['ros__parameters']['plugins'],
                             ['static_layer', 'voxel_layer', 'inflation_layer'])
            self.assertEqual(config['global_costmap']['global_costmap']['ros__parameters']['plugins'],
                             ['static_layer', 'inflation_layer'])
            for name in ('local_costmap', 'global_costmap'):
                params = config[name][name]['ros__parameters']
                self.assertEqual(params['robot_radius'], .30)
                self.assertEqual(params['inflation_layer']['inflation_radius'], .60)
                self.assertEqual(params['inflation_layer']['cost_scaling_factor'],
                                 follow['inflation_cost_scaling_factor'])
            view = yaml.safe_load((root/'fast_view.rviz').read_text())
            inflation = next(d for d in view['Visualization Manager']['Displays']
                             if d['Name'] == 'Obstacle inflation (0.60 m)')
            self.assertTrue(inflation['Enabled'])
            self.assertEqual(inflation['Topic']['Value'], '/local_costmap/costmap')
            self.assertEqual(config['smoother_server']['ros__parameters']['robot_base_frame'], 'base_footprint')
            world = ET.parse(root/'world.sdf')
            self.assertEqual(world.find('.//physics/real_time_factor').text, '1')
            drive = world.find(".//plugin[@name='ignition::gazebo::systems::DiffDrive']")
            self.assertEqual(float(drive.find('max_linear_velocity').text), 1.0)
            self.assertEqual(float(drive.find('min_linear_velocity').text), 0.)
            self.assertEqual(drive.find('odom_topic').text, '/wheel_odom')
            self.assertIsNotNone(world.find(".//plugin[@name='ignition::gazebo::systems::OdometryPublisher']"))
            tree = ET.parse(root/'fast_patrol.xml')
            self.assertEqual(tree.find('.//SmoothPath').get('check_for_collisions'), 'true')
            self.assertEqual(tree.find('.//RemovePassedGoals').get('radius'), '0.20')
            self.assertIsNone(tree.find('.//RateController'))
            self.assertIsNone(tree.find('.//PipelineSequence'))
            self.assertIsNone(tree.find('.//BackUp'))
            self.assertEqual(json.loads((root/'fast_profile.json').read_text())['domain'], 84)
            summary['map'] = str(repo/'maps/real/cangkumap.yaml')
            (root/'summary.json').write_text(json.dumps(summary))
            with patch.dict(os.environ, ROS_DOMAIN_ID='84', ROS_LOCALHOST_ONLY='1',
                            IGN_PARTITION='digua_warehouse_sim_84'):
                with self.assertRaises(ValueError):
                    configure(root)
        self.assertEqual(physical.read_bytes(), before)


if __name__ == '__main__':
    unittest.main()

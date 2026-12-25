import importlib.util
import math
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from PIL import Image, ImageDraw
import yaml
from mission import Patrol, PatrolMap


def fixture(root):
    root = Path(root)
    Image.new('L', (60, 60), 254).save(root/'map.pgm')
    path = root/'map.yaml'
    path.write_text(yaml.safe_dump(dict(image='map.pgm', resolution=.1, origin=[0., 0., 0.],
                                      negate=0, occupied_thresh=.65, free_thresh=.196)))
    return path


class MissionTests(unittest.TestCase):
    def test_lab_imu_bias_override_does_not_change_warehouse_launch(self):
        spec = importlib.util.spec_from_file_location('lab_imu_nav', Path(__file__).with_name('real_navigation.launch.py'))
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        with patch.dict('os.environ', ROS_DOMAIN_ID='0', ROS_LOCALHOST_ONLY='1'):
            lab = module.generate_launch_description('labmap')
            warehouse = module.generate_launch_description()
        self.assertEqual(dict(lab.entities[0].launch_arguments),
                         {'calibrate_gyros': 'true', 'estimate_imu_bias': 'false'})
        self.assertEqual(dict(warehouse.entities[0].launch_arguments), {})

    def test_pixel_world_roundtrip_and_obstacle_clearance(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = fixture(tmp)
            image = Image.open(path.with_suffix('.pgm')).convert('L')
            image.putpixel((30, 30), 0)
            image.save(path.with_suffix('.pgm'))
            m = PatrolMap(path)
            self.assertEqual(m.world(*m.pixel(2., 2.)), (2., 2.))
            m.validate([dict(x=2., y=2., yaw=0.)])
            for x, y in [(3., 3.), (.01, 2.), (float('nan'), 2.)]:
                with self.assertRaises(ValueError):
                    m.validate([dict(x=x, y=y, yaw=0.)])

    def test_shelf_and_unknown_points_rejected(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = fixture(tmp)
            image = Image.open(path.with_suffix('.pgm')).convert('L')
            image.putpixel((10, 10), 205)
            image.save(path.with_suffix('.pgm'))
            mask = Image.new('L', image.size, 255)
            ImageDraw.Draw(mask).rectangle((28, 28, 32, 32), fill=0)
            mask.save(Path(tmp)/'mask.pgm')
            meta = yaml.safe_load(path.read_text())
            meta['image'] = 'mask.pgm'
            path.with_name('map_keepout.yaml').write_text(yaml.safe_dump(meta))
            m = PatrolMap(path)
            for xy in [(3., 3.), m.world(10.5, 10.5)]:
                with self.assertRaises(ValueError):
                    m.validate([dict(x=xy[0], y=xy[1], yaw=0.)])

    def test_atomic_save_validation_and_map_binding(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = fixture(tmp)
            m = PatrolMap(path)
            route = Path(tmp)/'patrol.yaml'
            points = [dict(x=2., y=2., yaw=0.)]
            m.save(route, points)
            self.assertEqual(m.load(route), points)
            original = route.read_bytes()
            with self.assertRaises(ValueError):
                m.save(route, [dict(x=-10., y=2., yaw=0.)])
            self.assertEqual(route.read_bytes(), original)
            image = Image.open(path.with_suffix('.pgm')).convert('L')
            image.putpixel((0, 0), 0)
            image.save(path.with_suffix('.pgm'))
            with self.assertRaisesRegex(ValueError, '当前地图'):
                PatrolMap(path).load(route)

    def test_sequence_only_advances_on_success_and_stop_invalidates_callbacks(self):
        p = Patrol()
        points = [dict(x=1., y=2., yaw=0.), dict(x=2., y=2., yaw=0.)]
        token, point = p.start(points)
        self.assertEqual(point, points[0])
        with self.assertRaises(ValueError):
            p.start(points)
        self.assertEqual(p.advance(token, True), (token, points[1]))
        p.stop()
        self.assertIsNone(p.advance(token, True))
        new_token, _ = p.start(points)
        self.assertIsNone(p.advance(token, True))
        self.assertTrue(p.running)
        self.assertIsNone(p.advance(new_token, False))
        self.assertFalse(p.running)
        token, _ = p.start(points)
        p.advance(token, True)
        self.assertIsNone(p.advance(token, True))
        self.assertFalse(p.running)

    def test_lab_navigation_is_low_speed_and_has_no_warehouse_mask(self):
        spec = importlib.util.spec_from_file_location('lab_nav', Path(__file__).with_name('real_navigation.launch.py'))
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        with tempfile.TemporaryDirectory() as tmp:
            default = Path('/opt/ros/humble/share/nav2_bringup/params/nav2_params.yaml')
            module.prepare_real(default, tmp)
            config = module.prepare_real(default, tmp, 'labmap')
            meta = yaml.safe_load((Path(tmp)/'map.yaml').read_text())
            self.assertTrue(meta['image'].endswith('/labmap.pgm'))
            self.assertFalse((Path(tmp)/'keepout.yaml').exists())
            amcl = config['amcl']['ros__parameters']
            self.assertTrue(amcl['set_initial_pose'])
            start = yaml.safe_load((module.REPO/'maps/real/labmap_start_pose.yaml').read_text())['start']
            self.assertEqual(amcl['initial_pose'], dict(x=start['x'], y=start['y'], z=0.,
                                                      yaw=math.radians(start['yaw_deg'])))
            self.assertEqual(amcl['update_min_d'], .02)
            self.assertEqual(amcl['update_min_a'], .02)
            self.assertEqual(amcl['max_beams'], 120)
            self.assertEqual(amcl['sigma_hit'], .08)
            self.assertEqual(amcl['z_hit'] + amcl['z_rand'], 1.)
            follow = config['controller_server']['ros__parameters']['FollowPath']
            self.assertEqual(follow['plugin'], 'origincar_sim_bypass/LabRPP')
            self.assertEqual(follow['desired_linear_vel'], .24)
            self.assertEqual(follow['lookahead_dist'], .60)
            self.assertTrue(follow['use_velocity_scaled_lookahead_dist'])
            self.assertEqual(follow['min_lookahead_dist'], .55)
            self.assertEqual(follow['max_lookahead_dist'], .80)
            self.assertFalse(follow['allow_reversing'])
            self.assertTrue(follow['use_rotate_to_heading'])
            controller = config['controller_server']['ros__parameters']
            self.assertEqual(controller['progress_checker']['plugin'], 'nav2_controller::PoseProgressChecker')
            self.assertEqual(controller['progress_checker']['required_movement_angle'], .15)
            self.assertEqual(controller['progress_checker']['movement_time_allowance'], 20.)
            checker = controller[controller['goal_checker_plugins'][0]]
            self.assertEqual(checker['xy_goal_tolerance'], .20)
            self.assertEqual(checker['yaw_goal_tolerance'], .15)
            self.assertEqual(follow['max_vel_x'], .24)
            self.assertEqual(follow['max_speed_xy'], .24)
            self.assertTrue(follow['use_collision_detection'])
            self.assertEqual(config['velocity_smoother']['ros__parameters']['max_velocity'], [.24, 0., .4])
            self.assertEqual(config['velocity_smoother']['ros__parameters']['min_velocity'], [0., 0., -.4])
            self.assertEqual(config['velocity_smoother']['ros__parameters']['max_accel'], [.15, 0., .6])
            for name in ('local_costmap', 'global_costmap'):
                params = config[name][name]['ros__parameters']
                self.assertNotIn('keepout_filter', params.get('filters', []))
                self.assertFalse(params['use_sim_time'])
                self.assertEqual(params['robot_radius'], .30)
                self.assertEqual(params['inflation_layer']['inflation_radius'], .60)
            import xml.etree.ElementTree as ET
            self.assertIsNone(ET.parse(Path(tmp)/'lab_navigation.xml').find('.//BackUp'))
            patrol = ET.parse(module.REPO/'src/origincar_strategy/config/lab_patrol_through_poses.xml')
            self.assertIsNone(patrol.find('.//BackUp'))
            self.assertIsNone(patrol.find('.//Spin'))
            with self.assertRaises(ValueError):
                module.prepare_real(default, tmp, '../map')
            slow = module.prepare_real(default, tmp, 'labmap', linear_speed=.10)
            self.assertEqual(slow['controller_server']['ros__parameters']['FollowPath']['desired_linear_vel'], .10)
            self.assertEqual(slow['velocity_smoother']['ros__parameters']['max_velocity'], [.10, 0., .4])
            for bad in (0., -.1, .25, float('nan'), True):
                with self.assertRaises(ValueError):
                    module.prepare_real(default, tmp, 'labmap', linear_speed=bad)

    def test_saved_initial_pose_rejects_wrong_map_and_invalid_coordinates(self):
        spec = importlib.util.spec_from_file_location('saved_pose_nav', Path(__file__).with_name('real_navigation.launch.py'))
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        with tempfile.TemporaryDirectory() as tmp:
            source = fixture(tmp)
            saved = dict(map=source.name, frame_id='map', map_sha256=PatrolMap(source).fingerprint,
                         start=dict(x=2., y=2., yaw_deg=90.))
            path = source.with_name('labmap_start_pose.yaml')
            path.write_text(yaml.safe_dump(saved))
            self.assertAlmostEqual(module.saved_initial_pose(source)['yaw'], math.pi/2)
            for key, value in [('map_sha256', 'wrong'), ('frame_id', 'odom'), ('map', 'other.yaml')]:
                path.write_text(yaml.safe_dump(dict(saved, **{key: value})))
                with self.assertRaises(ValueError):
                    module.saved_initial_pose(source)
            for bad in (float('nan'), True, '90'):
                path.write_text(yaml.safe_dump(dict(saved, start=dict(x=2., y=2., yaw_deg=bad))))
                with self.assertRaises(ValueError):
                    module.saved_initial_pose(source)
            path.write_text(yaml.safe_dump(dict(saved, start=dict(x=-5., y=2., yaw_deg=0.))))
            with self.assertRaises(ValueError):
                module.saved_initial_pose(source)

    def test_real_navigation_uses_wall_time_no_automatic_initial_pose_and_safe_limits(self):
        spec = importlib.util.spec_from_file_location('touch_nav', Path(__file__).with_name('real_navigation.launch.py'))
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        with tempfile.TemporaryDirectory() as tmp:
            default = Path('/opt/ros/humble/share/nav2_bringup/params/nav2_params.yaml')
            config = module.prepare_real(default, tmp)
            amcl = config['amcl']['ros__parameters']
            self.assertFalse(amcl['use_sim_time'])
            self.assertFalse(amcl['set_initial_pose'])
            self.assertEqual(amcl['odom_frame_id'], 'odom_combined')
            self.assertNotIn('initial_pose', amcl)
            follow = config['controller_server']['ros__parameters']['FollowPath']
            self.assertEqual(follow['max_vel_x'], .12)
            self.assertEqual(follow['primary_controller'], 'dwb_core::DWBLocalPlanner')
            self.assertNotIn('default_nav_to_pose_bt_xml', config['bt_navigator']['ros__parameters'])
            self.assertEqual(config['velocity_smoother']['ros__parameters']['max_velocity'][0], .12)
            for name in ('local_costmap', 'global_costmap'):
                params = config[name][name]['ros__parameters']
                self.assertFalse(params['use_sim_time'])
                self.assertEqual(params['filters'], ['keepout_filter', 'inflation_layer'])
                self.assertEqual(params['robot_radius'], .30)
            self.assertEqual(config['local_costmap']['local_costmap']['ros__parameters']['global_frame'], 'odom_combined')
            for name in ('controller_server', 'bt_navigator', 'velocity_smoother'):
                self.assertEqual(config[name]['ros__parameters']['odom_topic'], '/odom_combined')


if __name__ == '__main__':
    unittest.main()

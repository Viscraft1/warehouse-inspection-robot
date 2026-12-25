import tempfile
import unittest
from pathlib import Path
import xml.etree.ElementTree as ET

from PIL import Image, ImageDraw, ImageFilter
import yaml
from prepare import prepare, rectangles, nav_params
from make_keepout import make_keepout, has_shelf_clearance, load_clearance_mask


class MapWorldTests(unittest.TestCase):
    def test_turn_metrics_ignore_noise_and_reset_after_forward_motion(self):
        from test_corner_drive import record_turn
        state = dict(peak_angular_speed=0., turn_sign=0, stationary_turn_reversals=0)
        for speed, angular in [(0., .5), (0., .02), (0., -.4), (0., .3)]:
            record_turn(state, speed, angular)
        self.assertEqual(state['stationary_turn_reversals'], 2)
        self.assertEqual(state['peak_angular_speed'], .5)
        record_turn(state, .12, 0.)
        record_turn(state, 0., -.4)
        self.assertEqual(state['stationary_turn_reversals'], 2)

    def test_named_map_aliases_preserve_timestamped_assets(self):
        maps = Path(__file__).resolve().parents[2]/'maps/real'
        for alias, source in [('cangkumap', 'map_20261016_154335'),
                              ('cangkumap_keepout', 'map_20261016_154335_keepout'),
                              ('labmap', 'map_20261019_161554')]:
            named = yaml.safe_load((maps/(alias+'.yaml')).read_text())
            original = yaml.safe_load((maps/(source+'.yaml')).read_text())
            self.assertEqual(named.pop('image'), alias+'.pgm')
            original.pop('image')
            self.assertEqual(named, original)
            self.assertEqual((maps/(alias+'.pgm')).read_bytes(), (maps/(source+'.pgm')).read_bytes())
        self.assertFalse((maps/'labmap_keepout.yaml').exists())

    def test_unmasked_map_clearance_excludes_unknown_and_obstacles(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            image = Image.new('L', (25, 25), 254)
            image.putpixel((3, 3), 205)
            image.putpixel((5, 5), 0)
            image.save(root/'map.pgm')
            (root/'map.yaml').write_text(yaml.safe_dump(dict(image='map.pgm',
                resolution=.1, origin=[0., 0., 0.], negate=0, free_thresh=.25)))
            meta, mask, kind = load_clearance_mask(root/'map.yaml')
            self.assertEqual(kind, 'map_free_space')
            self.assertEqual(mask.getpixel((3, 3)), 0)
            self.assertEqual(mask.getpixel((5, 5)), 0)
            self.assertEqual(mask.getpixel((10, 10)), 255)
            self.assertFalse(has_shelf_clearance(mask, meta, .55, 1.95))
            self.assertTrue(has_shelf_clearance(mask, meta, 1.5, 1.5))
            image.save(root/'shelf.pgm')
            (root/'shelf.yaml').write_text(yaml.safe_dump(dict(image='shelf.pgm')))
            _, original, kind = load_clearance_mask(root/'map.yaml', root/'shelf.yaml')
            self.assertEqual(kind, 'shelf_mask')
            self.assertEqual(original.getpixel((3, 3)), 205)

    def test_circular_shelf_clearance_does_not_double_inflate_corners(self):
        image = Image.new('L', (20, 20), 255)
        image.putpixel((10, 10), 0)
        metadata = dict(resolution=.1, origin=[0., 0., 0.])
        self.assertTrue(has_shelf_clearance(image, metadata, 1.35, 1.25))
        self.assertFalse(has_shelf_clearance(image, metadata, 1.25, 1.15))
        self.assertTrue(has_shelf_clearance(image, metadata, 1.42, 1.0))
        self.assertFalse(has_shelf_clearance(image, metadata, -1., 1.0))

    def test_annotation_becomes_separate_mask_and_spawn_avoids_it(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            image = Image.new('L', (80, 80), 254)
            image.putpixel((10, 10), 0)
            image.save(root/'map.pgm')
            source = root/'map.yaml'
            source.write_text(yaml.safe_dump(dict(image='map.pgm', mode='trinary',
                resolution=.1, origin=[-4., -4., 0.], negate=0,
                occupied_thresh=.65, free_thresh=.25)))
            original = (root/'map.pgm').read_bytes()
            annotation = image.copy()
            ImageDraw.Draw(annotation).rectangle((30, 30, 50, 50), fill=0)
            annotation.save(root/'annotation.png')
            mask_path = make_keepout(source, root/'annotation.png')
            mask = Image.open(mask_path.with_suffix('.pgm'))
            self.assertEqual(mask.getpixel((10, 10)), 255)
            self.assertEqual(mask.getpixel((40, 40)), 0)
            mask.close()
            result = prepare(source, root/'generated')
            generated = Image.open(root/'generated/keepout.pgm')
            hard = Image.open(mask_path.with_suffix('.pgm')).convert('L').filter(ImageFilter.MinFilter(3))
            self.assertEqual([v == 0 for v in generated.getdata()], [v == 0 for v in hard.getdata()])
            self.assertEqual(generated.getpixel((30, 40)), 0)
            self.assertEqual(generated.getpixel((28, 40)), 255)
            runtime_meta = yaml.safe_load((root/'generated/keepout.yaml').read_text())
            self.assertEqual(runtime_meta['mode'], 'trinary')
            self.assertEqual(runtime_meta['free_thresh'], .196)
            self.assertEqual(runtime_meta['occupied_thresh'], .65)
            x, y = result['spawn']
            self.assertGreater(generated.getpixel((int((x+4)/.1), 79-int((y+4)/.1))), 0)
            generated.close()
            self.assertEqual((root/'map.pgm').read_bytes(), original)
            metadata = yaml.safe_load(mask_path.read_text())
            metadata['origin'][0] = 0
            mask_path.write_text(yaml.safe_dump(metadata))
            with self.assertRaisesRegex(AssertionError, 'origin mismatch'):
                prepare(source, root/'generated')
            mask_path.unlink()
            prepare(source, root/'generated')
            self.assertFalse((root/'generated/keepout.yaml').exists())

    def test_annotation_rejects_resizing_or_missing_marks(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            Image.new('L', (20, 20), 254).save(root/'map.pgm')
            (root/'map.yaml').write_text(yaml.safe_dump(dict(image='map.pgm')))
            Image.new('L', (10, 10), 254).save(root/'bad.png')
            with self.assertRaisesRegex(ValueError, 'dimensions'):
                make_keepout(root/'map.yaml', root/'bad.png')
            with self.assertRaisesRegex(ValueError, 'No newly'):
                make_keepout(root/'map.yaml', root/'map.pgm')

    def test_low_speed_corner_parameters_and_keepout_are_preserved(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            config = {name: {'ros__parameters': {}} for name in (
                'amcl', 'controller_server', 'planner_server', 'bt_navigator',
                'behavior_server', 'velocity_smoother')}
            config['controller_server']['ros__parameters'].update(
                goal_checker_plugins=['checker'], checker={}, progress_checker={}, FollowPath={})
            config['planner_server']['ros__parameters']['GridBased'] = {}
            for name in ('local_costmap', 'global_costmap'):
                config[name] = {name: {'ros__parameters': {
                    'plugins': ['obstacle_layer', 'inflation_layer'], 'inflation_layer': {}}}}
            (root/'default.yaml').write_text(yaml.safe_dump(config))
            (root/'keepout.yaml').write_text('test mask marker')
            nav_params(root/'default.yaml', root, [0., 0.])
            result = yaml.safe_load((root/'nav2.yaml').read_text())
            controller = result['controller_server']['ros__parameters']
            self.assertEqual(controller['progress_checker']['required_movement_radius'], .10)
            self.assertEqual(controller['progress_checker']['movement_time_allowance'], 20.)
            self.assertEqual(controller['FollowPath']['max_vel_x'], .24)
            self.assertEqual(controller['FollowPath']['max_speed_xy'], .24)
            self.assertEqual(result['velocity_smoother']['ros__parameters']['max_velocity'][0], .24)
            self.assertEqual(controller['FollowPath']['plugin'],
                             'nav2_rotation_shim_controller::RotationShimController')
            self.assertEqual(controller['FollowPath']['primary_controller'],
                             'dwb_core::DWBLocalPlanner')
            self.assertEqual(controller['FollowPath']['rotate_to_heading_angular_vel'], .65)
            self.assertEqual(controller['FollowPath']['angular_dist_threshold'], .50)
            self.assertEqual(controller['FollowPath']['angular_disengage_threshold'], .25)
            self.assertEqual(controller['FollowPath']['forward_sampling_distance'], .50)
            self.assertEqual(controller['FollowPath']['max_vel_theta'], .75)
            self.assertEqual(controller['FollowPath']['decel_lim_x'], -.30)
            self.assertEqual(controller['FollowPath']['min_speed_xy'], .08)
            self.assertEqual(controller['FollowPath']['min_speed_theta'], .35)
            smoother = result['velocity_smoother']['ros__parameters']
            self.assertEqual(smoother['max_velocity'][2], .75)
            self.assertEqual(smoother['max_decel'], [-.30, 0., -1.2])
            self.assertEqual(controller['controller_frequency'], 10.)
            self.assertEqual(result['bt_navigator']['ros__parameters']['default_server_timeout'], 1000)
            for name in ('local_costmap', 'global_costmap'):
                params = result[name][name]['ros__parameters']
                self.assertEqual(params['filters'], ['keepout_filter', 'inflation_layer'])
                self.assertNotIn('inflation_layer', params['plugins'])
                self.assertEqual(params['robot_radius'], .30)
                self.assertEqual(params['inflation_layer']['inflation_radius'], .55)
            nav_params(root/'default.yaml', root, [0., 0.], lab_tracking=True)
            lab = yaml.safe_load((root/'nav2.yaml').read_text())
            follow = lab['controller_server']['ros__parameters']['FollowPath']
            self.assertEqual(follow['plugin'],
                             'nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController')
            self.assertEqual(follow['desired_linear_vel'], .24)
            self.assertEqual(follow['lookahead_dist'], .25)
            self.assertTrue(follow['use_collision_detection'])
            self.assertTrue(follow['use_cost_regulated_linear_velocity_scaling'])
            self.assertNotIn('primary_controller', follow)
            self.assertNotIn('critics', follow)
            tree = ET.parse(lab['bt_navigator']['ros__parameters']['default_nav_to_pose_bt_xml'])
            self.assertEqual(tree.findall('.//Spin'), [])
            self.assertIsNotNone(tree.find('.//BackUp'))
            self.assertIsNotNone(tree.find('.//FollowPath'))
            nav_params(root/'default.yaml', root, [0., 0.])
            restored = yaml.safe_load((root/'nav2.yaml').read_text())
            self.assertEqual(restored['controller_server']['ros__parameters']['FollowPath']['primary_controller'],
                             'dwb_core::DWBLocalPlanner')
            self.assertNotIn('default_nav_to_pose_bt_xml', restored['bt_navigator']['ros__parameters'])

    def test_rectangles_preserve_occupied_cells(self):
        rows = [[True, True, False], [True, True, True], [False, False, True]]
        actual = set()
        for x0, x1, y0, y1 in rectangles(rows):
            for y in range(y0, y1):
                for x in range(x0, x1):
                    self.assertNotIn((x, y), actual)
                    actual.add((x, y))
        self.assertEqual(actual, {(x, y) for y, row in enumerate(rows) for x, v in enumerate(row) if v})

    def test_saved_map_has_safe_spawn_and_four_wheel_model(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            image = Image.new('L', (25, 25), 205)
            for y in range(3, 22):
                for x in range(3, 22):
                    image.putpixel((x, y), 254)
            image.putpixel((1, 1), 0)
            image.save(str(root/'test.pgm'))
            metadata = dict(image='test.pgm', mode='trinary', resolution=.1,
                            origin=[-1.25, -1.25, 0], negate=0,
                            occupied_thresh=.65, free_thresh=.25)
            path = root/'test.yaml'
            path.write_text(yaml.safe_dump(metadata))
            original = path.read_bytes()
            result = prepare(path, root/'generated')
            self.assertEqual(path.read_bytes(), original)
            self.assertAlmostEqual(result['spawn'][0], 0)
            self.assertAlmostEqual(result['spawn'][1], 0)
            tree = ET.parse(str(root/'generated/world.sdf'))
            self.assertAlmostEqual(float(tree.findtext('.//physics/max_step_size')), .02)
            self.assertEqual(float(tree.findtext('.//sensor/update_rate')), 5.)
            self.assertEqual(int(tree.findtext('.//sensor/lidar/scan/horizontal/samples')), 540)
            for link in tree.findall('.//link'):
                names = [child.attrib['name'] for child in link if 'name' in child.attrib]
                self.assertEqual(len(names), len(set(names)))
            drive = tree.find(".//plugin[@name='ignition::gazebo::systems::DiffDrive']")
            self.assertEqual(len(drive.findall('left_joint')), 2)
            self.assertEqual(len(drive.findall('right_joint')), 2)
            self.assertAlmostEqual(float(drive.findtext('wheel_separation')), .343)
            self.assertAlmostEqual(float(drive.findtext('max_linear_velocity')), .24)
            self.assertAlmostEqual(float(drive.findtext('max_angular_velocity')), .75)
            self.assertAlmostEqual(float(drive.findtext('max_angular_acceleration')), 1.2)
            self.assertAlmostEqual(float(drive.findtext('min_linear_acceleration')), -.30)
            self.assertEqual(result['wall_boxes'], 1)
            mesh = (root/'generated/walls.obj').read_text().splitlines()
            vertices = [[float(v) for v in line.split()[1:]] for line in mesh if line.startswith('v ')]
            self.assertEqual(len(vertices), 8)
            self.assertEqual(sum(line.startswith('f ') for line in mesh), 12)
            self.assertEqual(sum(line.startswith('vn ') for line in mesh), 6)
            for line in mesh:
                if line.startswith('f '):
                    self.assertTrue(all('//' in vertex for vertex in line.split()[1:]))
            self.assertAlmostEqual(min(v[0] for v in vertices), -1.15)
            self.assertAlmostEqual(max(v[1] for v in vertices), 1.15)
            generated = yaml.safe_load((root/'generated/map.yaml').read_text())
            self.assertLess(1-205/255, generated['occupied_thresh'])
            self.assertGreater(1-205/255, generated['free_thresh'])

    def test_all_unknown_map_cannot_spawn_robot(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            Image.new('L', (25, 25), 205).save(str(root/'unknown.pgm'))
            path = root/'unknown.yaml'
            path.write_text(yaml.safe_dump(dict(image='unknown.pgm', resolution=.1,
                            origin=[0, 0, 0], occupied_thresh=.65, free_thresh=.25)))
            with self.assertRaisesRegex(AssertionError, 'No free spawn'):
                prepare(path, root/'generated')


if __name__ == '__main__':
    unittest.main()

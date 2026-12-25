import json
from pathlib import Path
import tempfile
import unittest

from PIL import Image
import yaml
from original_navigation import prepare_original


class OriginalNavigationTests(unittest.TestCase):
    def test_original_stack_adapts_map_and_speed_without_mutating_sources(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            runtime, here, standalone, mapping = [root/name for name in ('runtime', 'view', 'standalone', 'mapping')]
            for folder in (runtime, here, standalone/'config', mapping/'config'):
                folder.mkdir(parents=True)
            source = Image.new('L', (3, 3), 254)
            source.putpixel((0, 0), 205)
            source.save(root/'source.pgm')
            mask = Image.new('L', (3, 3), 255)
            mask.putpixel((2, 2), 0)
            mask.save(root/'mask.pgm')
            metadata = dict(image=str(root/'source.pgm'), resolution=.03, origin=[0., 0., 0.],
                            occupied_thresh=.65, free_thresh=.196, negate=0)
            (runtime/'map.yaml').write_text(yaml.safe_dump(metadata))
            metadata['image'] = 'mask.pgm'
            (root/'mask.yaml').write_text(yaml.safe_dump(metadata))
            (runtime/'summary.json').write_text(json.dumps(dict(keepout=str(root/'mask.yaml'), spawn=[.1, .2])))
            original_config = {'pure_pursuit_node': {'ros__parameters': {'pure_pursuit': {
                'max_linear_velocity': 1.3, 'wheelbase': .143}}}}
            (standalone/'config/standalone_params.yaml').write_text(yaml.safe_dump(original_config))
            (mapping/'config/laser_predictive_localizer.yaml').write_text(yaml.safe_dump(
                {'laser_predictive_localizer': {'ros__parameters': {'odom_frame_id': 'odom_combined'}}}))
            view = {'Panels': [{'Class': 'nav2_rviz_plugins/Navigation 2'}], 'Visualization Manager': {
                'Tools': [{'Class': 'nav2_rviz_plugins/GoalTool'}], 'Displays': [
                    {'Name': 'Global plan', 'Topic': {'Value': '/plan'}}]}}
            (here/'view.rviz').write_text(yaml.safe_dump(view))
            before = (root/'source.pgm').read_bytes()
            prepare_original(runtime, here, standalone, mapping)
            self.assertEqual((root/'source.pgm').read_bytes(), before)
            params = yaml.safe_load((runtime/'original_params.yaml').read_text())
            pursuit = params['pure_pursuit_node']['ros__parameters']['pure_pursuit']
            self.assertEqual(pursuit['max_linear_velocity'], .12)
            self.assertEqual(pursuit['max_reverse_velocity'], .10)
            self.assertEqual(pursuit['wheelbase'], .143)
            with Image.open(runtime/'original_map.pgm') as exported:
                self.assertEqual(exported.getpixel((0, 0)), 127)
                self.assertEqual(exported.getpixel((1, 1)), 254)
            self.assertEqual(yaml.safe_load((runtime/'original_map.yaml').read_text())['image'], 'original_map.pgm')
            pose = yaml.safe_load((runtime/'original_localizer.yaml').read_text())['laser_predictive_localizer']['ros__parameters']
            self.assertEqual(pose['odom_frame_id'], 'odom')
            self.assertEqual(pose['initial_origin_x'], .1)
            result_view = yaml.safe_load((runtime/'original_view.rviz').read_text())
            self.assertEqual(result_view['Panels'], [])
            self.assertEqual(result_view['Visualization Manager']['Tools'][-1]['Topic']['Value'], '/goal_pose')


if __name__ == '__main__':
    unittest.main()

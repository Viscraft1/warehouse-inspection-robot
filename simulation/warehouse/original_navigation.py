"""Run the original one-click navigation nodes, without robot/camera/mission launchers."""
import copy
import json
import math
from pathlib import Path

from PIL import Image, ImageChops, ImageFilter
import yaml


def prepare_original(runtime, here, standalone_share, mapping_share):
    runtime, here = Path(runtime), Path(here)
    standalone_share, mapping_share = Path(standalone_share), Path(mapping_share)
    config = yaml.safe_load((standalone_share/'config/standalone_params.yaml').read_text())
    for node in config.values():
        node['ros__parameters']['use_sim_time'] = True
    pursuit = config['pure_pursuit_node']['ros__parameters']['pure_pursuit']
    # Keep the original controller and steering geometry; bound the comparison speed.
    pursuit['max_linear_velocity'] = .12
    pursuit['max_reverse_velocity'] = .10
    (runtime/'original_params.yaml').write_text(yaml.safe_dump(config))
    metadata = yaml.safe_load((runtime/'map.yaml').read_text())
    image = Image.open(metadata['image']).convert('L')
    # The original PGM loader interprets 205 as free; 127 is unknown in both loaders.
    image.point(lambda value: 127 if value == 205 else value).save(runtime/'original_map.pgm')
    metadata['image'] = 'original_map.pgm'
    (runtime/'original_map.yaml').write_text(yaml.safe_dump(metadata))
    # The original controller checks path points, not a full robot footprint.
    occupied = image.point(lambda value: 0 if value < 64 else 255)
    walls = occupied.filter(ImageFilter.MinFilter(2*math.ceil(.30/metadata['resolution'])+1))
    ImageChops.darker(image.point(lambda value: 127 if value == 205 else value), walls).save(
        runtime/'original_costmap.pgm')
    costmap_metadata = dict(metadata, image='original_costmap.pgm')
    (runtime/'original_costmap.yaml').write_text(yaml.safe_dump(costmap_metadata))
    summary = json.loads((runtime/'summary.json').read_text())
    mask_path = Path(summary['keepout'])
    mask_metadata = yaml.safe_load(mask_path.read_text())
    shelf = Image.open(mask_path.parent/mask_metadata['image']).convert('L')
    shelf.filter(ImageFilter.MinFilter(2*math.ceil(.35/mask_metadata['resolution'])+1)).save(
        runtime/'original_keepout.pgm')
    mask_metadata['image'] = 'original_keepout.pgm'
    (runtime/'original_keepout.yaml').write_text(yaml.safe_dump(mask_metadata))
    localization = yaml.safe_load((mapping_share/'config/laser_predictive_localizer.yaml').read_text())
    params = localization['laser_predictive_localizer']['ros__parameters']
    params.update(use_sim_time=True, odom_frame_id='odom',
                  initial_origin_x=summary['spawn'][0], initial_origin_y=summary['spawn'][1])
    (runtime/'original_localizer.yaml').write_text(yaml.safe_dump(localization))
    view = yaml.safe_load((here/'view.rviz').read_text())
    view['Panels'] = [p for p in view['Panels'] if p['Class'] != 'nav2_rviz_plugins/Navigation 2']
    manager = view['Visualization Manager']
    manager['Tools'][-1] = dict(Class='rviz_default_plugins/SetGoal', Topic={'Value': '/goal_pose'})
    for display in list(manager['Displays']):
        if display.get('Topic', {}).get('Value') == '/keepout_mask':
            display['Name'] = 'Original navigation costmap'
            display['Topic'].update(Value='/costmap', **{'Durability Policy': 'Volatile'})
        if display['Name'] == 'Global plan':
            display['Topic']['Value'] = '/global_path'
            tracking = copy.deepcopy(display)
            tracking.update(Name='Original tracking path', Color='255; 180; 0')
            tracking['Topic']['Value'] = '/tracking_path'
            manager['Displays'].append(tracking)
    (runtime/'original_view.rviz').write_text(yaml.safe_dump(view))


def original_navigation(runtime, here):
    from ament_index_python.packages import get_package_share_directory
    from launch.actions import IncludeLaunchDescription, TimerAction
    from launch.launch_description_sources import PythonLaunchDescriptionSource
    from launch_ros.actions import Node
    standalone = Path(get_package_share_directory('origincar_nav_standalone'))
    mapping = Path(get_package_share_directory('origincar_mapping'))
    prepare_original(runtime, here, standalone, mapping)
    common = {'use_sim_time': True}
    actions = [
        Node(package='nav2_map_server', executable='map_server', name='map_server',
             parameters=[{**common, 'yaml_filename': str(runtime/'original_map.yaml')}], output='screen'),
        Node(package='origincar_mapping', executable='laser_predictive_localizer',
             name='laser_predictive_localizer', parameters=[str(runtime/'original_localizer.yaml')], output='screen'),
        Node(package='origincar_mapping', executable='localization_lifecycle_bringup.py',
             name='localization_lifecycle_bringup', parameters=[common], output='screen'),
        TimerAction(period=5., actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(standalone/'launch/standalone_navigation.launch.py')),
            launch_arguments={'use_sim_time': 'true', 'params_file': str(runtime/'original_params.yaml'),
                'map': str(runtime/'original_costmap.yaml'), 'keepout_yaml': str(runtime/'original_keepout.yaml'),
                'global_planner_executable': 'costmap_global_planner_node',
                'local_planner_mode': 'rollout',
                'costmap_routes_file': str(here.parents[1]/'maps/real/costmap_global_routes.yaml')}.items())]),
    ]
    return actions, runtime/'original_view.rviz'

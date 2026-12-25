"""New warehouse map + standard Nav2; never starts a patrol automatically."""
import os
import math
from pathlib import Path
import sys
import tempfile
import xml.etree.ElementTree as ET

from PIL import Image, ImageFilter
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO/'simulation/warehouse'))
from prepare import nav_params
sys.path.insert(0, str(REPO/'touchscreen'))
from mission import PatrolMap


def saved_initial_pose(source):
    map_data = PatrolMap(source)
    saved = yaml.safe_load(source.with_name('labmap_start_pose.yaml').read_text())
    if (saved.get('map') != source.name or saved.get('frame_id') != 'map'
            or saved.get('map_sha256') != map_data.fingerprint):
        raise ValueError('Saved initial pose does not belong to labmap')
    start = saved['start']
    if not all(type(start[k]) in (float, int) and math.isfinite(start[k])
               for k in ('x', 'y', 'yaw_deg')):
        raise ValueError('Saved initial pose must contain finite numeric coordinates')
    pose = dict(x=start['x'], y=start['y'], yaw=math.radians(start['yaw_deg']))
    map_data.validate([pose])
    return dict(**pose, z=0.)


def prepare_real(default, output, map_name='map_20261016_154335', linear_speed=None):
    output = Path(output)
    if map_name not in ('map_20261016_154335', 'labmap'):
        raise ValueError('Unsupported physical navigation map')
    lab = map_name == 'labmap'
    if linear_speed is not None and (not lab or type(linear_speed) not in (int, float)
            or not math.isfinite(linear_speed) or not .05 <= linear_speed <= .24):
        raise ValueError('Lab speed must be between 0.05 and 0.24 m/s')
    lab_speed = .24 if linear_speed is None else float(linear_speed)
    source = REPO/'maps/real'/f'{map_name}.yaml'
    meta = yaml.safe_load(source.read_text())
    meta.update(image=str(source.parent/meta['image']), free_thresh=.196)
    (output/'map.yaml').write_text(yaml.safe_dump(meta))
    mask_path = source.with_name(source.stem+'_keepout.yaml')
    if not lab and not mask_path.exists():
        raise RuntimeError('Required warehouse shelf mask is missing')
    if not lab:
        mask_meta = yaml.safe_load(mask_path.read_text())
        mask = Image.open(mask_path.parent/mask_meta['image']).convert('L')
        margin = 2*math.ceil(.05/meta['resolution'])+1
        mask.filter(ImageFilter.MinFilter(margin)).save(output/'keepout.pgm')
        mask_meta['image'] = str(output/'keepout.pgm')
        (output/'keepout.yaml').write_text(yaml.safe_dump(mask_meta))
    elif (output/'keepout.yaml').exists():
        (output/'keepout.yaml').unlink()
    nav_params(default, output, [0., 0.], lab_tracking=lab)
    config = yaml.safe_load((output/'nav2.yaml').read_text())

    def real_time(value):
        if isinstance(value, dict):
            for key, child in value.items():
                if key == 'use_sim_time':
                    value[key] = False
                else:
                    real_time(child)
    real_time(config)
    amcl = config['amcl']['ros__parameters']
    amcl.update(set_initial_pose=False, odom_frame_id='odom_combined',
                robot_model_type='nav2_amcl::DifferentialMotionModel')
    amcl.pop('initial_pose', None)
    if lab:
        amcl.update(set_initial_pose=True, initial_pose=saved_initial_pose(source))
        # Skid-steer odometry needs frequent laser correction after turns and wheel slip.
        amcl.update(update_min_d=.02, update_min_a=.02, max_beams=120,
                    sigma_hit=.08, z_hit=.9, z_rand=.1,
                    alpha1=.3, alpha2=.2, alpha3=.3, alpha4=.3)
    config['local_costmap']['local_costmap']['ros__parameters']['global_frame'] = 'odom_combined'
    config['behavior_server']['ros__parameters']['global_frame'] = 'odom_combined'
    for name in ('controller_server', 'bt_navigator', 'velocity_smoother'):
        config[name]['ros__parameters']['odom_topic'] = '/odom_combined'
    # Physical acceleration and turning limits remain below the simulator settings.
    follow = config['controller_server']['ros__parameters']['FollowPath']
    follow.update(max_vel_x=.12, max_speed_xy=.12, max_vel_theta=.5,
                  rotate_to_heading_angular_vel=.4, max_angular_accel=.6,
                  acc_lim_theta=.6, decel_lim_theta=-.6,
                  min_speed_xy=.02, min_speed_theta=.15)
    if lab:
        follow.update(plugin='origincar_sim_bypass/LabRPP',
                      desired_linear_vel=lab_speed, max_vel_x=lab_speed, max_speed_xy=lab_speed,
                      max_vel_theta=.4, lookahead_dist=.60, use_velocity_scaled_lookahead_dist=True,
                      min_lookahead_dist=.55, max_lookahead_dist=.80, lookahead_time=2.5,
                      allow_reversing=False, use_rotate_to_heading=True,
                      min_approach_linear_velocity=.03)
        controller = config['controller_server']['ros__parameters']
        controller['controller_frequency'] = 20.
        controller['progress_checker'].update(plugin='nav2_controller::PoseProgressChecker',
            required_movement_radius=.10, required_movement_angle=.15, movement_time_allowance=20.)
        checker = controller[controller['goal_checker_plugins'][0]]
        checker.update(xy_goal_tolerance=.20, yaw_goal_tolerance=.15)
        for name in ('local_costmap', 'global_costmap'):
            config[name][name]['ros__parameters']['inflation_layer'].update(
                inflation_radius=.60, cost_scaling_factor=3.)
        tree = ET.parse(REPO/'simulation/warehouse/lab_navigation.xml')
        recovery = tree.find('.//RoundRobin')
        recovery.remove(recovery.find('BackUp'))
        tree.write(output/'lab_navigation.xml', encoding='utf-8', xml_declaration=True)
        config['bt_navigator']['ros__parameters']['default_nav_to_pose_bt_xml'] = str(output/'lab_navigation.xml')
    config['velocity_smoother']['ros__parameters'].update(
        max_velocity=[.12, 0., .5], min_velocity=[-.08, 0., -.5],
        max_accel=[.15, 0., .6], max_decel=[-.30, 0., -.6])
    if lab:
        config['velocity_smoother']['ros__parameters'].update(
            max_velocity=[lab_speed, 0., .4], min_velocity=[0., 0., -.4], smoothing_frequency=20.)
    config['behavior_server']['ros__parameters'].update(
        max_rotational_vel=.5, rotational_acc_lim=.6)
    (output/'nav2.yaml').write_text(yaml.safe_dump(config))
    return config


def generate_launch_description(map_name='map_20261016_154335', linear_speed=None):
    allowed_localhost = ('0', '1') if map_name == 'labmap' else ('1',)
    if os.environ.get('ROS_DOMAIN_ID') != '0' or os.environ.get('ROS_LOCALHOST_ONLY') not in allowed_localhost:
        raise RuntimeError('Physical navigation requires domain 0; warehouse touchscreen remains localhost-only')
    runtime = Path(tempfile.mkdtemp(prefix='digua-touch-nav-'))
    bringup = Path(get_package_share_directory('nav2_bringup'))
    prepare_real(bringup/'params/nav2_params.yaml', runtime, map_name, linear_speed)
    # Learn stationary bias once; continuous learning can swallow slow skid-steer turns.
    imu_args = {'calibrate_gyros': 'true', 'estimate_imu_bias': 'false'} if map_name == 'labmap' else {}
    robot = IncludeLaunchDescription(PythonLaunchDescriptionSource(str(
        Path(get_package_share_directory('origincar_bringup'))/'launch/real_robot.launch.py')),
        launch_arguments=imu_args.items())
    nav = IncludeLaunchDescription(PythonLaunchDescriptionSource(str(bringup/'launch/bringup_launch.py')),
        launch_arguments={'map': str(runtime/'map.yaml'), 'params_file': str(runtime/'nav2.yaml'),
                          'use_sim_time': 'false', 'autostart': 'true',
                          'use_composition': 'False', 'slam': 'False'}.items())
    masks = [
        Node(package='nav2_map_server', executable='map_server', name='keepout_mask_server',
             parameters=[{'use_sim_time': False, 'yaml_filename': str(runtime/'keepout.yaml'),
                          'topic_name': '/keepout_mask', 'frame_id': 'map'}]),
        Node(package='nav2_map_server', executable='costmap_filter_info_server',
             name='keepout_filter_info_server', parameters=[{'use_sim_time': False, 'type': 0,
                 'filter_info_topic': '/keepout_filter_info', 'mask_topic': '/keepout_mask',
                 'base': 0., 'multiplier': 1.}]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_keepout', parameters=[{'use_sim_time': False,
                 'autostart': True, 'node_names': ['keepout_mask_server', 'keepout_filter_info_server']}]),
    ]
    return LaunchDescription([robot, *(masks if (runtime/'keepout.yaml').exists() else []),
                              TimerAction(period=5., actions=[nav])])

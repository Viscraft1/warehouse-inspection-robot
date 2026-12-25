#!/usr/bin/env python3

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup_pkg = get_package_share_directory('origincar_bringup')
    sim_pkg = get_package_share_directory('origincar_sim')
    mapping_pkg = get_package_share_directory('origincar_mapping')
    nav_pkg = get_package_share_directory('origincar_navigation')
    nav_standalone_pkg = get_package_share_directory('origincar_nav_standalone')
    strategy_pkg = get_package_share_directory('origincar_strategy')

    workspace_root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(bringup_pkg))))
    default_cone_poses = os.path.join(workspace_root, 'maps', 'sim', 'cone_poses.yaml')

    map_file = LaunchConfiguration('map')
    routes_file = LaunchConfiguration('routes_file')
    costmap_routes_file = LaunchConfiguration('costmap_routes_file')
    keepout_yaml = LaunchConfiguration('keepout_yaml')
    use_sim_time = LaunchConfiguration('use_sim_time')
    params_file = LaunchConfiguration('params_file')
    standalone_params_file = LaunchConfiguration('standalone_params_file')
    localizer_params_file = LaunchConfiguration('localizer_params_file')
    strategy_params_file = LaunchConfiguration('strategy_params_file')
    use_rviz = LaunchConfiguration('use_rviz')
    sim_x = LaunchConfiguration('x')
    sim_y = LaunchConfiguration('y')
    sim_z = LaunchConfiguration('z')
    sim_yaw = LaunchConfiguration('yaw')
    spawn_saved_cones = LaunchConfiguration('spawn_saved_cones')
    cone_poses_file = LaunchConfiguration('cone_poses_file')
    use_standalone_nav = LaunchConfiguration('use_standalone_nav')

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(sim_pkg, 'launch', 'sim_world.launch.py')
        ),
        launch_arguments={
            'x': sim_x,
            'y': sim_y,
            'z': sim_z,
            'yaw': sim_yaw,
            'spawn_saved_cones': spawn_saved_cones,
            'cone_poses_file': cone_poses_file,
        }.items()
    )
    map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'yaml_filename': map_file,
        }],
    )
    laser_localizer = Node(
        package='origincar_mapping',
        executable='laser_predictive_localizer',
        name='laser_predictive_localizer',
        output='screen',
        parameters=[localizer_params_file, {
            'use_sim_time': use_sim_time,
            # 仿真车默认出生在 sim_world.launch.py 的 x/y；首次定位若仍固定搜 (0, 0)，
            # 会导致 map -> odom_combined 一直无法建立。
            'initial_origin_x': sim_x,
            'initial_origin_y': sim_y,
        }],
    )
    lifecycle_bringup = Node(
        package='origincar_mapping',
        executable='localization_lifecycle_bringup.py',
        name='localization_lifecycle_bringup',
        output='screen',
    )
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav_pkg, 'launch', 'navigation.launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'params_file': params_file,
            'routes_file': routes_file,
        }.items(),
        condition=UnlessCondition(use_standalone_nav)
    )
    standalone_navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav_standalone_pkg, 'launch', 'standalone_navigation.launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'params_file': standalone_params_file,
            'map': map_file,
            'routes_file': routes_file,
            'costmap_routes_file': costmap_routes_file,
            'keepout_yaml': keepout_yaml,
        }.items(),
        condition=IfCondition(use_standalone_nav)
    )
    strategy = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(strategy_pkg, 'launch', 'route_strategy.launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'params_file': strategy_params_file,
            'routes_file': routes_file,
        }.items()
    )
    rviz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav_pkg, 'launch', 'view_navigation.launch.py')
        ),
        condition=IfCondition(use_rviz)
    )

    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=os.path.join(workspace_root, 'maps', 'sim', 'map.yaml')),
        DeclareLaunchArgument(
            'routes_file',
            default_value=os.path.join(workspace_root, 'maps', 'sim', 'global_routes.yaml')
        ),
        DeclareLaunchArgument(
            'costmap_routes_file',
            default_value=os.path.join(workspace_root, 'maps', 'sim', 'costmap_global_routes.yaml')
        ),
        DeclareLaunchArgument(
            'keepout_yaml',
            default_value=os.path.join(workspace_root, 'maps', 'sim', 'local_keepout_mask.yaml')
        ),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('x', default_value='-2.25'),
        DeclareLaunchArgument('y', default_value='-2.25'),
        DeclareLaunchArgument('z', default_value='0.04'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument('spawn_saved_cones', default_value='true'),
        DeclareLaunchArgument('cone_poses_file', default_value=default_cone_poses),
        DeclareLaunchArgument(
            'params_file',
            default_value=os.path.join(nav_pkg, 'config', 'nav2_params.yaml')
        ),
        DeclareLaunchArgument(
            'standalone_params_file',
            default_value=os.path.join(nav_standalone_pkg, 'config', 'standalone_params.yaml')
        ),
        DeclareLaunchArgument(
            'localizer_params_file',
            default_value=os.path.join(mapping_pkg, 'config', 'laser_predictive_localizer.yaml')
        ),
        DeclareLaunchArgument(
            'strategy_params_file',
            default_value=os.path.join(strategy_pkg, 'config', 'strategy_params.yaml')
        ),
        DeclareLaunchArgument('use_rviz', default_value='false'),
        DeclareLaunchArgument('use_standalone_nav', default_value='false'),
        sim,
        TimerAction(period=4.0, actions=[
            map_server,
            laser_localizer,
            TimerAction(period=3.0, actions=[lifecycle_bringup]),
        ]),
        TimerAction(period=10.0, actions=[navigation, standalone_navigation]),
        TimerAction(period=11.0, actions=[strategy]),
        TimerAction(period=11.0, actions=[rviz]),
    ])

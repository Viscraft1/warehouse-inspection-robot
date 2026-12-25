#!/usr/bin/env python3

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    bringup_pkg = get_package_share_directory('origincar_bringup')
    mapping_pkg = get_package_share_directory('origincar_mapping')
    nav_pkg = get_package_share_directory('origincar_navigation')
    nav_standalone_pkg = get_package_share_directory('origincar_nav_standalone')
    strategy_pkg = get_package_share_directory('origincar_strategy')

    workspace_root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(bringup_pkg))))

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
    use_camera = LaunchConfiguration('use_camera')
    use_standalone_nav = LaunchConfiguration('use_standalone_nav')

    robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_pkg, 'launch', 'real_robot.launch.py')
        )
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
        parameters=[localizer_params_file, {'use_sim_time': use_sim_time}],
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

    # ============ Aurora 相机 + YOLOv5 感知 ============
    aurora_perception = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare('aurora930_yolov5'), 'launch', 'aurora_yolov5.launch.py'])
        ),
        condition=IfCondition(use_camera),
    )

    # ============ 二维码解码 + 语音播报 + 图生文 ============
    # （已摘出，单独调试：ros2 launch qr_and_voice_broadcast voice_qr_caption.launch.py）

    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=os.path.join(workspace_root, 'maps', 'real', 'map.yaml')),
        DeclareLaunchArgument(
            'routes_file',
            default_value=os.path.join(workspace_root, 'maps', 'real', 'global_routes.yaml')
        ),
        DeclareLaunchArgument(
            'costmap_routes_file',
            default_value=os.path.join(workspace_root, 'maps', 'real', 'costmap_global_routes.yaml')
        ),
        DeclareLaunchArgument(
            'keepout_yaml',
            default_value=os.path.join(workspace_root, 'maps', 'real', 'local_keepout_mask.yaml')
        ),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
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
        DeclareLaunchArgument('use_camera', default_value='false'),
        DeclareLaunchArgument('use_standalone_nav', default_value='false'),
        robot,
        aurora_perception,
        TimerAction(period=4.0, actions=[
            map_server,
            laser_localizer,
            TimerAction(period=3.0, actions=[lifecycle_bringup]),
        ]),
        TimerAction(period=10.0, actions=[navigation, standalone_navigation]),
        TimerAction(period=11.0, actions=[strategy]),
        TimerAction(period=11.0, actions=[rviz]),
    ])

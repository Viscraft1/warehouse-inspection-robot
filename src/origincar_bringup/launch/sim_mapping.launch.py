#!/usr/bin/env python3

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    sim_pkg = get_package_share_directory('origincar_sim')
    mapping_pkg = get_package_share_directory('origincar_mapping')
    workspace_root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(sim_pkg))))
    default_cone_poses = os.path.join(workspace_root, 'maps', 'sim', 'cone_poses.yaml')
    spawn_saved_cones = LaunchConfiguration('spawn_saved_cones')
    cone_poses_file = LaunchConfiguration('cone_poses_file')

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(sim_pkg, 'launch', 'sim_world.launch.py')
        ),
        launch_arguments={
            'spawn_saved_cones': spawn_saved_cones,
            'cone_poses_file': cone_poses_file,
        }.items()
    )
    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(mapping_pkg, 'launch', 'online_slam.launch.py')
        ),
        launch_arguments={'use_sim_time': 'true'}.items()
    )

    return LaunchDescription([
        DeclareLaunchArgument('spawn_saved_cones', default_value='true'),
        DeclareLaunchArgument('cone_poses_file', default_value=default_cone_poses),
        sim,
        TimerAction(period=5.0, actions=[slam]),
    ])

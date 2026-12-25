#!/usr/bin/env python3

import os

import yaml
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _first_available_package(*names):
    for name in names:
        try:
            return name, get_package_share_directory(name)
        except PackageNotFoundError:
            continue
    raise PackageNotFoundError('No Gazebo create package found')


def _is_enabled(value: str) -> bool:
    return value.strip().lower() in ('1', 'true', 'yes', 'on')


def _load_cone_nodes(context):
    enabled = LaunchConfiguration('enabled').perform(context)
    if not _is_enabled(enabled):
        return []

    poses_file = LaunchConfiguration('poses_file').perform(context)
    if not poses_file:
        return []

    poses_file = os.path.abspath(os.path.expanduser(poses_file))
    if not os.path.exists(poses_file):
        return [LogInfo(msg=f'Cone poses file not found, skipping restore: {poses_file}')]

    with open(poses_file, 'r', encoding='utf-8') as stream:
        data = yaml.safe_load(stream) or {}

    cones = data if isinstance(data, list) else data.get('cones', [])
    if not isinstance(cones, list) or not cones:
        return [LogInfo(msg=f'No cone poses found in {poses_file}, skipping restore.')]

    pkg_share = get_package_share_directory('origincar_sim')
    sim_pkg, _ = _first_available_package('ros_gz_sim', 'ros_ign_gazebo')
    model_path = os.path.join(pkg_share, 'models', 'traffic_cone', 'model.sdf')

    actions = [LogInfo(msg=f'Restoring {len(cones)} cone pose(s) from {poses_file}')]
    for index, cone in enumerate(cones):
        if not isinstance(cone, dict):
            continue
        name = str(cone.get('name') or f'traffic_cone_{index}')
        actions.append(Node(
            package=sim_pkg,
            executable='create',
            arguments=[
                '-name', name,
                '-file', model_path,
                '-x', str(float(cone.get('x', 0.0) or 0.0)),
                '-y', str(float(cone.get('y', 0.0) or 0.0)),
                '-z', str(float(cone.get('z', 0.0) or 0.0)),
                '-Y', str(float(cone.get('yaw', 0.0) or 0.0)),
            ],
            output='screen',
        ))
    return actions


def generate_launch_description():
    pkg_share = get_package_share_directory('origincar_sim')
    model_dir = os.path.join(pkg_share, 'models')

    return LaunchDescription([
        DeclareLaunchArgument('poses_file', default_value=''),
        DeclareLaunchArgument('enabled', default_value='true'),
        SetEnvironmentVariable(
            name='IGN_GAZEBO_RESOURCE_PATH',
            value=[model_dir, ':', os.environ.get('IGN_GAZEBO_RESOURCE_PATH', '')],
        ),
        OpaqueFunction(function=_load_cone_nodes),
    ])

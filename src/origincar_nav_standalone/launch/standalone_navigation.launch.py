#!/usr/bin/env python3

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('origincar_nav_standalone')
    workspace_root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(pkg_share))))

    default_params = os.path.join(pkg_share, 'config', 'standalone_params.yaml')
    rollout_params = os.path.join(pkg_share, 'config', 'rollout_params.yaml')
    default_routes = os.path.join(pkg_share, 'config', 'global_routes.yaml')
    default_costmap_routes = os.path.join(workspace_root, 'maps', 'sim', 'costmap_global_routes.yaml')
    default_keepout = os.path.join(pkg_share, 'config', 'local_keepout_mask.yaml')
    default_map = os.path.join(workspace_root, 'maps', 'real', 'map.yaml')

    params_file = LaunchConfiguration('params_file')
    use_sim_time = LaunchConfiguration('use_sim_time')
    map_yaml = LaunchConfiguration('map')
    routes_file = LaunchConfiguration('routes_file')
    costmap_routes_file = LaunchConfiguration('costmap_routes_file')
    global_planner_executable = LaunchConfiguration('global_planner_executable')
    keepout_yaml = LaunchConfiguration('keepout_yaml')
    local_planner_mode = LaunchConfiguration('local_planner_mode')

    common_overrides = {'use_sim_time': use_sim_time}
    legacy_global_planner = IfCondition(PythonExpression([
        "'", global_planner_executable, "' == 'global_planner_node'"]))
    costmap_global_planner = IfCondition(PythonExpression([
        "'", global_planner_executable, "' == 'costmap_global_planner_node'"]))
    segment_only = IfCondition(PythonExpression(["'", local_planner_mode, "' == 'segment'"]))
    rollout_only = IfCondition(PythonExpression(["'", local_planner_mode, "' == 'rollout'"]))
    chained_planners = IfCondition(PythonExpression(["'", local_planner_mode, "' == 'chain'"]))

    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=default_params),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('map', default_value=default_map),
        DeclareLaunchArgument('routes_file', default_value=default_routes),
        DeclareLaunchArgument('costmap_routes_file', default_value=default_costmap_routes),
        DeclareLaunchArgument('global_planner_executable', default_value='global_planner_node'),
        DeclareLaunchArgument('keepout_yaml', default_value=default_keepout),
        DeclareLaunchArgument(
            'local_planner_mode',
            default_value='chain',
            choices=['segment', 'rollout', 'chain'],
            description='Local planner topology: segment, rollout, or chain'),

        Node(
            package='origincar_nav_standalone',
            executable='navigation_supervisor_node',
            name='navigation_supervisor_node',
            parameters=[params_file, common_overrides],
            output='screen'),
        Node(
            package='origincar_nav_standalone',
            executable='global_planner_node',
            name='global_planner_node',
            condition=legacy_global_planner,
            parameters=[params_file, common_overrides, {
                'global_planner.routes_file': routes_file,
            }],
            output='screen'),
        Node(
            package='origincar_nav_standalone',
            executable='costmap_global_planner_node',
            name='costmap_global_planner_node',
            condition=costmap_global_planner,
            parameters=[params_file, common_overrides, {
                'global_planner.routes_file': routes_file,
                'global_planner.costmap_routes_file': costmap_routes_file,
            }],
            output='screen'),
        Node(
            package='origincar_nav_standalone',
            executable='local_avoidance_node',
            name='local_avoidance_node',
            condition=segment_only,
            parameters=[params_file, common_overrides],
            output='screen'),
        Node(
            package='origincar_nav_standalone',
            executable='rollout_avoidance_node',
            name='rollout_avoidance_node',
            condition=rollout_only,
            parameters=[rollout_params, common_overrides],
            output='screen'),
        Node(
            package='origincar_nav_standalone',
            executable='local_avoidance_node',
            name='local_avoidance_node',
            condition=chained_planners,
            parameters=[params_file, common_overrides],
            remappings=[
                ('/tracking_path', '/segment_bypass_path'),
            ],
            output='screen'),
        Node(
            package='origincar_nav_standalone',
            executable='rollout_avoidance_node',
            name='rollout_avoidance_node',
            condition=chained_planners,
            parameters=[rollout_params, common_overrides],
            remappings=[
                ('/global_path', '/segment_bypass_path'),
            ],
            output='screen'),
        Node(
            package='origincar_nav_standalone',
            executable='pure_pursuit_node',
            name='pure_pursuit_node',
            parameters=[params_file, common_overrides],
            output='screen'),
        Node(
            package='origincar_nav_standalone',
            executable='costmap_node',
            name='costmap_node',
            parameters=[params_file, common_overrides, {
                'map_yaml': map_yaml,
                'keepout_yaml': keepout_yaml,
            }],
            output='screen'),
    ])

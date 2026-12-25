#!/usr/bin/env python3

# 在线建图启动入口。
# slam_toolbox 会订阅激光 /scan、里程计/TF，并实时生成 /map。
# 建图完成后可以用 save_map.launch.py 保存地图到 maps/ 目录。
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # 找到本包安装后的默认 SLAM 参数文件。
    pkg_share = get_package_share_directory('origincar_mapping')
    default_params = os.path.join(pkg_share, 'config', 'slam_toolbox.yaml')

    # params_file 和 use_sim_time 都可被命令行覆盖。
    params_file = LaunchConfiguration('params_file')
    use_sim_time = LaunchConfiguration('use_sim_time')

    return LaunchDescription([
        # slam_toolbox.yaml 中配置坐标系、扫描匹配、回环检测和地图分辨率等。
        DeclareLaunchArgument('params_file', default_value=default_params),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        # async_slam_toolbox_node 是异步模式 SLAM，适合一边移动一边持续优化地图。
        Node(
            package='slam_toolbox',
            executable='async_slam_toolbox_node',
            name='slam_toolbox',
            output='screen',
            parameters=[params_file, {'use_sim_time': use_sim_time}],
        ),
    ])

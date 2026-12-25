#!/usr/bin/env python3

# 地图保存入口。
# 运行在线 SLAM 后，map_saver_cli 会把当前 /map 保存成 <map_name>.yaml 和 <map_name>.pgm。
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    # map_name 是文件名前缀，不需要写 .yaml 或 .pgm 后缀。
    map_name = LaunchConfiguration('map_name')

    return LaunchDescription([
        # 默认保存到当前工作目录下的 maps/sim_5m_map，避免绑定某台设备的绝对路径。
        DeclareLaunchArgument(
            'map_name',
            default_value='maps/sim_5m_map'
        ),
        # ExecuteProcess 直接调用命令行工具，相当于手动执行：
        # ros2 run nav2_map_server map_saver_cli -f <map_name>
        ExecuteProcess(
            cmd=['ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f', map_name],
            output='screen'
        ),
    ])

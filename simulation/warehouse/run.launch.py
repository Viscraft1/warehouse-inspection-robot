"""Isolated Gazebo + AMCL + Nav2; no hardware drivers are started."""
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess, IncludeLaunchDescription, RegisterEventHandler, TimerAction
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    if os.environ.get('ROS_DOMAIN_ID') != '84' or os.environ.get('IGN_PARTITION') != 'digua_warehouse_sim_84':
        raise RuntimeError('Start with bash simulation/warehouse/start.sh to isolate simulation from hardware')
    runtime = Path('/tmp/digua-warehouse-sim')
    here = Path(__file__).resolve().parent
    urdf = '''<robot name="warehouse_robot">
      <link name="base_footprint"><visual><origin xyz="0 0 .14"/>
      <geometry><box size=".40 .28 .10"/></geometry>
      <material name="blue"><color rgba=".1 .35 .7 1"/></material></visual></link>
      <link name="laser_link"/>
      <joint name="laser_joint" type="fixed"><parent link="base_footprint"/>
      <child link="laser_link"/><origin xyz="-.15 0 .45" rpy="0 0 3.141592653589793"/></joint>
    </robot>'''
    nav = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(Path(get_package_share_directory('nav2_bringup'))/'launch/bringup_launch.py')),
        launch_arguments={'map': str(runtime/'map.yaml'), 'params_file': str(runtime/'nav2.yaml'),
                          'use_sim_time': 'true', 'autostart': 'true',
                          'use_composition': 'False', 'slam': 'False'}.items())
    server = ExecuteProcess(cmd=['ign', 'gazebo', '-s', '-r', '-v', '2',
                                 '--render-engine-server', 'ogre', str(runtime/'world.sdf')], output='screen')
    navigation_actions = [nav]
    rviz_file = here/'view.rviz'
    if os.environ.get('DIGUA_SIM_PROFILE') == 'lab-fast':
        rviz_file = runtime/'fast_view.rviz'
    if os.environ.get('DIGUA_SIM_ORIGINAL_NAV') == '1':
        import sys
        sys.path.insert(0, str(here))
        from original_navigation import original_navigation
        navigation_actions, rviz_file = original_navigation(runtime, here)
    keepout_nodes = []
    if (runtime/'keepout.yaml').exists():
        keepout_nodes = [
            Node(package='nav2_map_server', executable='map_server', name='keepout_mask_server',
                 parameters=[{'use_sim_time': True, 'yaml_filename': str(runtime/'keepout.yaml'),
                              'topic_name': '/keepout_mask', 'frame_id': 'map'}], output='screen'),
            Node(package='nav2_map_server', executable='costmap_filter_info_server',
                 name='keepout_filter_info_server', parameters=[{'use_sim_time': True, 'type': 0,
                     'filter_info_topic': '/keepout_filter_info', 'mask_topic': '/keepout_mask',
                     'base': 0., 'multiplier': 1.}], output='screen'),
            Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                 name='lifecycle_manager_keepout', parameters=[{'use_sim_time': True,
                     'autostart': True, 'node_names': ['keepout_mask_server',
                                                     'keepout_filter_info_server']}], output='screen'),
        ]
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true', description='Open RViz'),
        DeclareLaunchArgument('gui', default_value='false', description='Also open the Gazebo 3D window'),
        RegisterEventHandler(OnProcessExit(target_action=server,
            on_exit=[EmitEvent(event=Shutdown(reason='Gazebo simulation server stopped'))])),
        server,
        *([Node(package='tf2_ros', executable='static_transform_publisher',
                name='simulation_world_map', arguments=['--frame-id', 'map', '--child-frame-id', 'odom'],
                parameters=[{'use_sim_time': True}], output='screen')]
          if os.environ.get('DIGUA_SIM_PROFILE') == 'lab-fast' else []),
        *keepout_nodes,
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='simulation_bridge',
             arguments=['/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock',
                        '/scan@sensor_msgs/msg/LaserScan[ignition.msgs.LaserScan',
                        '/odom@nav_msgs/msg/Odometry[ignition.msgs.Odometry',
                        '/tf@tf2_msgs/msg/TFMessage[ignition.msgs.Pose_V',
                        '/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist',
                        *(['/world/warehouse/dynamic_pose/info@tf2_msgs/msg/TFMessage[ignition.msgs.Pose_V']
                          if os.environ.get('DIGUA_SIM_PROFILE') == 'lab-fast' else [])],
             parameters=[{'use_sim_time': True}], output='screen'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': urdf, 'use_sim_time': True}], output='screen'),
        TimerAction(period=5., actions=navigation_actions),
        TimerAction(period=8., actions=[
            Node(package='rviz2', executable='rviz2', arguments=['-d', str(rviz_file)],
                 condition=IfCondition(LaunchConfiguration('rviz')),
                 respawn=True, respawn_delay=2.,
                 parameters=[{'use_sim_time': True}], output='screen'),
            ExecuteProcess(cmd=['ign', 'gazebo', '-g', '--render-engine-gui', 'ogre'], output='screen',
                           condition=IfCondition(LaunchConfiguration('gui'))),
        ]),
    ])

"""Low-speed labmap navigation; initializes from the saved fixed start, never sends goals."""
import importlib.util
import os
from pathlib import Path

from ament_index_python.packages import get_package_prefix
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration


def start_navigation(context):
    conflicts = []
    for path in Path('/proc').glob('[0-9]*/cmdline'):
        try:
            args = path.read_bytes().split(b'\0')
            name = Path(os.fsdecode(args[0])).name if args[0] else ''
            if name in {'origincar_base_node', 'lslidar_driver_node', 'amcl', 'map_server',
                        'controller_server', 'bt_navigator'}:
                conflicts.append(f'{name} PID={path.parent.name}')
        except (OSError, ValueError):
            pass
    if conflicts:
        raise RuntimeError('Stop previous simulation/map/localization/navigation first: '+', '.join(conflicts))
    workspace = Path(get_package_prefix('origincar_bringup')).parents[1]
    spec = importlib.util.spec_from_file_location(
        'physical_lab_navigation', workspace/'touchscreen/real_navigation.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    speed = float(LaunchConfiguration('speed').perform(context))
    return module.generate_launch_description('labmap', linear_speed=speed).entities


def generate_launch_description():
    if os.environ.get('ROS_DOMAIN_ID', '0') != '0':
        raise RuntimeError('Use ROS_DOMAIN_ID=0 for the physical robot; never reuse domain 84')
    os.environ['ROS_DOMAIN_ID'] = '0'
    os.environ['ROS_LOCALHOST_ONLY'] = '0'
    return LaunchDescription([
        DeclareLaunchArgument('speed', default_value='0.24',
                              description='Physical forward speed limit, 0.05 to 0.24 m/s'),
        OpaqueFunction(function=start_navigation),
    ])

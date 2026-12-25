"""Opt-in high-speed lab simulation. Never imported by physical navigation."""
import json
import math
import os
from pathlib import Path
import sys
import xml.etree.ElementTree as ET
import yaml


def fixed_segment_tree(source, output, start):
    tree = ET.parse(source)
    fields = [0, 'map', start['x'], start['y'], 0, 0, 0,
              math.sin(start['yaw']/2), math.cos(start['yaw']/2)]
    tree.find('.//ComputePathThroughPoses').set('start', ';'.join(map(str, fields)))
    tree.write(output, encoding='utf-8', xml_declaration=True)
    return Path(output)


def safe_waypoints(map_data, points):
    from make_keepout import has_shelf_clearance
    result = [dict(p) for p in points]
    for point in result[:-1]:
        if has_shelf_clearance(map_data.safe, map_data.meta, point['x'], point['y'], radius=.40):
            continue
        candidates = []
        for ix in range(-4, 5):
            for iy in range(-4, 5):
                dx, dy = ix*.03, iy*.03
                if math.hypot(dx, dy) <= .12 and has_shelf_clearance(map_data.safe, map_data.meta,
                        point['x']+dx, point['y']+dy, radius=.40):
                    candidates.append((math.hypot(dx, dy), dx, dy))
        if candidates:
            _, dx, dy = min(candidates)
            point['x'] += dx
            point['y'] += dy
    map_data.validate(result)
    return result


def configure(runtime):
    if (os.environ.get('ROS_DOMAIN_ID') != '84' or os.environ.get('ROS_LOCALHOST_ONLY') != '1'
            or os.environ.get('IGN_PARTITION') != 'digua_warehouse_sim_84'):
        raise RuntimeError('Fast profile is restricted to isolated simulation domain 84')
    runtime = Path(runtime)
    summary = json.loads((runtime/'summary.json').read_text())
    if Path(summary['map']).name != 'labmap.yaml':
        raise ValueError('Fast benchmark requires the saved labmap')
    config = yaml.safe_load((runtime/'nav2.yaml').read_text())
    controller = config['controller_server']['ros__parameters']
    controller['controller_frequency'] = 30.
    controller['FollowPath'].update(plugin='origincar_sim_bypass/BypassRPP', desired_linear_vel=1.0, lookahead_dist=.65,
        use_velocity_scaled_lookahead_dist=True, lookahead_time=.80,
        min_lookahead_dist=.65, max_lookahead_dist=1.0,
        allow_reversing=False, use_rotate_to_heading=True,
        rotate_to_heading_angular_vel=1.2, rotate_to_heading_min_angle=.35, max_angular_accel=3.,
        min_approach_linear_velocity=.08, approach_velocity_scaling_dist=.60,
        cost_scaling_dist=.45, cost_scaling_gain=.65, regulated_linear_scaling_min_radius=1.2)
    controller['general_goal_checker'].update(xy_goal_tolerance=.20, yaw_goal_tolerance=math.pi)
    config['velocity_smoother']['ros__parameters'].update(smoothing_frequency=30., max_velocity=[1.0, 0., 2.4],
        min_velocity=[0., 0., -2.4], max_accel=[3., 0., 6.], max_decel=[-6., 0., -6.])
    config['amcl']['ros__parameters'].update(update_min_d=.02, update_min_a=.02,
        min_particles=100, max_particles=100, max_beams=60, sigma_hit=.08, z_hit=.9, z_rand=.1,
        alpha1=0., alpha2=0., alpha3=0., alpha4=0., tf_broadcast=False)
    config['smoother_server']['ros__parameters']['robot_base_frame'] = 'base_footprint'
    # Keep the global route stable; live laser collision avoidance remains in the local costmap.
    config['global_costmap']['global_costmap']['ros__parameters']['plugins'] = ['static_layer', 'inflation_layer']
    for costmap in ('local_costmap', 'global_costmap'):
        params = config[costmap][costmap]['ros__parameters']
        params['footprint_padding'] = 0.
        params['inflation_layer'].update(inflation_radius=.60, cost_scaling_factor=3.)
    local = config['local_costmap']['local_costmap']['ros__parameters']
    local.update(global_frame='map', width=8, height=8, track_unknown_space=True)
    local['plugins'] = ['static_layer', 'voxel_layer', 'inflation_layer']
    local['static_layer'] = {'plugin': 'nav2_costmap_2d::StaticLayer',
                             'map_subscribe_transient_local': True}
    config['behavior_server']['ros__parameters']['global_frame'] = 'map'
    config['planner_server']['ros__parameters']['GridBased'].update(tolerance=.05, use_astar=True)
    (runtime/'nav2.yaml').write_text(yaml.safe_dump(config))
    world = ET.parse(runtime/'world.sdf')
    model = world.find(".//model[@name='warehouse_robot']")
    drive = model.find("plugin[@name='ignition::gazebo::systems::DiffDrive']")
    for key, value in dict(max_linear_velocity=1.0, min_linear_velocity=0., max_angular_velocity=2.4,
                           min_angular_velocity=-2.4, max_linear_acceleration=3.,
                           min_linear_acceleration=-6., max_angular_acceleration=6.,
                           min_angular_acceleration=-6.).items():
        drive.find(key).text = str(value)
    # Use Gazebo's world-motion odometry, not slipping wheel encoders, for this idealized benchmark.
    drive.find('odom_topic').text = '/wheel_odom'
    drive.find('tf_topic').text = '/wheel_tf'
    odometry = ET.SubElement(model, 'plugin', filename='ignition-gazebo-odometry-publisher-system',
                             name='ignition::gazebo::systems::OdometryPublisher')
    for key, value in dict(odom_frame='odom', robot_base_frame='base_footprint', dimensions='2',
                          odom_publish_frequency='50', odom_topic='/odom', tf_topic='/tf').items():
        ET.SubElement(odometry, key).text = value
    # High-speed benchmark assumes higher tire grip; this is not a measured real-car calibration.
    for friction in model.findall('.//surface/friction/ode'):
        friction.find('mu').text = '1.2'
        friction.find('mu2').text = '0.4'
    model.find('.//sensor/update_rate').text = '8'
    model.find('.//sensor/lidar/scan/horizontal/samples').text = '360'
    scenario = os.environ.get('DIGUA_SIM_OBSTACLE', 'none')
    if scenario not in ('none', 'box', 'wall'):
        raise ValueError('Unknown simulation obstacle scenario')
    obstacles = []
    if scenario != 'none':
        from prepare import element, box
        width, height = .25, (.25 if scenario == 'box' else 16.)
        obstacle = element(world.getroot().find('world'), 'model', name='benchmark_obstacle')
        element(obstacle, 'static', 'true')
        obstacle_y = .25 if scenario == 'box' else -.13
        element(obstacle, 'pose', f'3 {obstacle_y} 0 0 0 0')
        link = element(obstacle, 'link', name='body')
        box(link, 'obstacle', f'{width} {height} .8', '0 0 .4 0 0 0', '.8 .2 .1 1')
        obstacles = [dict(x=3., y=obstacle_y, width=width, height=height)]
    world.write(runtime/'world.sdf', encoding='utf-8', xml_declaration=True)
    source = Path(__file__).resolve().parents[2]/'src/origincar_strategy/config/lab_patrol_through_poses.xml'
    tree = ET.parse(source)
    # Forward-only patrol must not reverse even during a recovery action.
    recovery = tree.find('.//RoundRobin')
    backup = recovery.find('BackUp')
    if backup is not None:
        recovery.remove(backup)
    # Like Digua's fixed-route planner, compute once per non-reversing segment, replan on failure.
    pipeline = tree.find('.//PipelineSequence')
    pipeline.tag = 'Sequence'
    rate = tree.find('.//RateController')
    rate.tag = 'Sequence'
    rate.attrib.clear()
    sequence = tree.find('.//ReactiveSequence')
    # Remember the completed planning action while asynchronous smoothing is running.
    sequence.tag = 'Sequence'
    sequence.find('ComputePathThroughPoses').set('path', '{raw_path}')
    ET.SubElement(sequence, 'SmoothPath', unsmoothed_path='{raw_path}', smoothed_path='{path}',
                  smoother_id='simple_smoother', max_smoothing_duration='0.05', check_for_collisions='true')
    tree.write(runtime/'fast_patrol.xml', encoding='utf-8', xml_declaration=True)
    view = yaml.safe_load(Path(__file__).with_name('view.rviz').read_text())
    displays = view['Visualization Manager']['Displays']
    for display in displays:
        if display['Name'] == 'Saved warehouse map':
            display['Name'] = 'Labmap (isolated fast simulation)'
        if display['Name'].startswith('Shelf geometry'):
            display['Enabled'] = False
    displays.append({'Class': 'rviz_default_plugins/Map', 'Name': 'Obstacle inflation (0.60 m)',
        'Enabled': True, 'Topic': {'Value': '/local_costmap/costmap',
        'Reliability Policy': 'Reliable', 'Durability Policy': 'Transient Local',
        'History Policy': 'Keep Last', 'Depth': 1},
        'Update Topic': {'Value': '/local_costmap/costmap_updates'},
        'Color Scheme': 'costmap', 'Alpha': .35})
    displays.append({'Class': 'rviz_default_plugins/Path', 'Name': 'Digua local bypass',
        'Enabled': True, 'Topic': {'Value': '/FollowPath/bypass_tracking_path',
        'Reliability Policy': 'Reliable', 'Durability Policy': 'Volatile'},
        'Color': '255; 140; 0', 'Line Style': 'Lines', 'Line Width': .04})
    (runtime/'fast_view.rviz').write_text(yaml.safe_dump(view))
    (runtime/'fast_profile.json').write_text(json.dumps(dict(profile='lab-fast',
        domain=84, target_wall_seconds=45., max_linear_velocity=1.0, max_angular_velocity=2.4,
        forward_only=True,
        lookahead_range_m=[.65, 1.0], velocity_scaled_lookahead=True,
        inflation_radius_m=.60, robot_radius_m=.30,
        near_obstacle_cost_gain=.65, linear_accel_limit_mps2=3., linear_decel_limit_mps2=6.,
        odometry='Gazebo world motion; zero modeled odometry noise', clock_real_time_factor=1,
        localization='Fixed map-to-world-odometry transform; Gazebo ground-truth localization',
        obstacle_scenario=scenario, obstacles=obstacles, tire_grip=[1.2, .4],
        bypass='Digua SegmentBypassPlanner + Nav2 RPP with proportional heading control')))


if __name__ == '__main__':
    configure(sys.argv[1])

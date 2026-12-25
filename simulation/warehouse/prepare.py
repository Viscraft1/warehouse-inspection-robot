#!/usr/bin/env python3
"""Build a Fortress world and low-speed Nav2 config from the saved occupancy map."""
import argparse
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

from PIL import Image, ImageChops, ImageFilter
import yaml


def element(parent, tag, value=None, **attrs):
    node = ET.SubElement(parent, tag, attrs)
    if value is not None:
        node.text = str(value)
    return node


def rectangles(rows):
    """Merge identical occupied runs across consecutive image rows, without rounding."""
    active = {}
    result = []
    for y, row in enumerate(rows):
        runs = []
        start = None
        for x, occupied in enumerate(list(row) + [False]):
            if occupied and start is None:
                start = x
            elif not occupied and start is not None:
                runs.append((start, x))
                start = None
        current = set(runs)
        for run in list(active):
            if run not in current:
                result.append((*run, active.pop(run), y))
        for run in runs:
            active.setdefault(run, y)
    result.extend((*run, y0, len(rows)) for run, y0 in active.items())
    return result


def box(link, name, size, pose, color='0.65 0.68 0.72 1'):
    for kind in ('collision', 'visual'):
        node = element(link, kind, name=name+'_'+kind)
        element(node, 'pose', pose)
        element(element(element(node, 'geometry'), 'box'), 'size', size)
        if kind == 'visual':
            mat = element(node, 'material')
            element(mat, 'ambient', color)
            element(mat, 'diffuse', color)


def wall_mesh(walls, width, height, resolution, ox, oy, output):
    """Use one static mesh instead of thousands of render/collision objects."""
    lines = ['vn 0 0 -1\n', 'vn 0 0 1\n', 'vn 0 -1 0\n',
             'vn 1 0 0\n', 'vn 0 1 0\n', 'vn -1 0 0\n']
    faces = [(0, 2, 1), (0, 3, 2), (4, 5, 6), (4, 6, 7),
             (0, 1, 5), (0, 5, 4), (1, 2, 6), (1, 6, 5),
             (2, 3, 7), (2, 7, 6), (3, 0, 4), (3, 4, 7)]
    for i, (x0, x1, y0, y1) in enumerate(walls):
        left, right = ox+x0*resolution, ox+x1*resolution
        bottom, top = oy+(height-y1)*resolution, oy+(height-y0)*resolution
        vertices = [(left, bottom, 0), (right, bottom, 0),
                    (right, top, 0), (left, top, 0),
                    (left, bottom, 1), (right, bottom, 1),
                    (right, top, 1), (left, top, 1)]
        lines.extend('v {} {} {}\n'.format(*v) for v in vertices)
        for face_id, face in enumerate(faces):
            indices = ['{}//{}'.format(8*i+n+1, face_id//2+1) for n in face]
            lines.append('f ' + ' '.join(indices) + '\n')
    path = Path(output)/'walls.obj'
    path.write_text(''.join(lines))
    return path.as_uri()


def robot(world, spawn):
    model = element(world, 'model', name='warehouse_robot')
    element(model, 'pose', f'{spawn[0]} {spawn[1]} 0.005 0 0 0')
    base = element(model, 'link', name='base_footprint')
    inertia = element(base, 'inertial')
    element(inertia, 'pose', '0 0 0.14 0 0 0')
    element(inertia, 'mass', 10)
    tensor = element(inertia, 'inertia')
    for key, val in (('ixx', .12), ('iyy', .2), ('izz', .25)):
        element(tensor, key, val)
    box(base, 'chassis', '.40 .28 .10', '0 0 .14 0 0 0', '.1 .35 .7 1')
    drive = element(model, 'plugin', filename='ignition-gazebo-diff-drive-system',
                    name='ignition::gazebo::systems::DiffDrive')
    for end, x in (('front', .1575), ('rear', -.1575)):
        for side, y in (('left', .1715), ('right', -.1715)):
            name = f'{end}_{side}_wheel'
            wheel = element(model, 'link', name=name)
            element(wheel, 'pose', f'{x} {y} .065 0 0 0')
            inertial = element(wheel, 'inertial')
            element(inertial, 'mass', .3)
            tensor = element(inertial, 'inertia')
            for axis in ('ixx', 'iyy', 'izz'):
                element(tensor, axis, .001)
            for kind in ('collision', 'visual'):
                shape = element(wheel, kind, name=name+'_'+kind)
                element(shape, 'pose', '0 0 0 1.5707963267948966 0 0')
                cyl = element(element(shape, 'geometry'), 'cylinder')
                element(cyl, 'radius', .065)
                element(cyl, 'length', .035)
                if kind == 'collision':
                    ode = element(element(element(shape, 'surface'), 'friction'), 'ode')
                    element(ode, 'mu', .8)
                    element(ode, 'mu2', .1)
                    element(ode, 'fdir1', '1 0 0')
            joint = element(model, 'joint', name=name+'_joint', type='revolute')
            element(joint, 'parent', 'base_footprint')
            element(joint, 'child', name)
            axis = element(joint, 'axis')
            element(axis, 'xyz', '0 1 0')
            limit = element(axis, 'limit')
            element(limit, 'lower', -1e16)
            element(limit, 'upper', 1e16)
            element(drive, side+'_joint', name+'_joint')
    for key, value in {
        'wheel_separation': .343, 'wheel_radius': .065,
        'topic': '/cmd_vel', 'odom_topic': '/odom', 'tf_topic': '/tf',
        'frame_id': 'odom', 'child_frame_id': 'base_footprint',
        'odom_publish_frequency': 30, 'max_linear_velocity': .24,
        'min_linear_velocity': -.1, 'max_angular_velocity': .75,
        'min_angular_velocity': -.75, 'max_linear_acceleration': .25,
        'min_linear_acceleration': -.30, 'max_angular_acceleration': 1.2,
        'min_angular_acceleration': -1.2,
    }.items():
        element(drive, key, value)
    # The planar offset/yaw matches the measured rear-facing real sensor.
    laser = element(model, 'link', name='laser_link')
    element(laser, 'pose', '-.15 0 .45 0 0 3.141592653589793')
    inertial = element(laser, 'inertial')
    element(inertial, 'mass', .1)
    tensor = element(inertial, 'inertia')
    for axis in ('ixx', 'iyy', 'izz'):
        element(tensor, axis, .001)
    box(laser, 'sensor', '.07 .07 .05', '0 0 0 0 0 0', '.1 .1 .1 1')
    joint = element(model, 'joint', name='laser_joint', type='fixed')
    element(joint, 'parent', 'base_footprint')
    element(joint, 'child', 'laser_link')
    sensor = element(laser, 'sensor', name='laser', type='gpu_lidar')
    element(sensor, 'topic', '/scan')
    element(sensor, 'ignition_frame_id', 'laser_link')
    element(sensor, 'update_rate', 5)
    element(sensor, 'always_on', 'true')
    lidar = element(sensor, 'lidar')
    horizontal = element(element(lidar, 'scan'), 'horizontal')
    for key, value in {'samples': 540, 'resolution': 1,
                       'min_angle': -math.pi, 'max_angle': math.pi}.items():
        element(horizontal, key, value)
    limits = element(lidar, 'range')
    for key, value in {'min': .2, 'max': 8, 'resolution': .01}.items():
        element(limits, key, value)


def prepare(map_path, output):
    map_path, output = Path(map_path).resolve(), Path(output).resolve()
    output.mkdir(parents=True, exist_ok=True)
    metadata = yaml.safe_load(map_path.read_text())
    assert metadata.get('mode', 'trinary') == 'trinary', 'Only trinary occupancy maps are supported'
    assert abs(metadata['origin'][2]) < 1e-9, 'Rotated map origins need an explicit world transform'
    image_path = map_path.parent / metadata['image']
    image = Image.open(image_path).convert('L')
    width, height = image.size
    res = float(metadata['resolution'])
    ox, oy, _ = metadata['origin']
    pixels = list(image.getdata())
    occupancy = [(v/255 if metadata.get('negate', 0) else 1-v/255) for v in pixels]
    occupied = [v > metadata['occupied_thresh'] for v in occupancy]
    # map_saver's 205 gray is unknown, not traversable white free space.
    free = [p != 205 and v < metadata['free_thresh'] for p, v in zip(pixels, occupancy)]
    mask = Image.new('L', image.size)
    mask.putdata([255 if v else 0 for v in free])
    eroded = mask.filter(ImageFilter.MinFilter(2*math.ceil(.40/res)+1))
    keepout_path = map_path.with_name(map_path.stem + '_keepout.yaml')
    keepout_enabled = keepout_path.exists()
    if keepout_enabled:
        keepout_meta = yaml.safe_load(keepout_path.read_text())
        keepout = Image.open(keepout_path.parent / keepout_meta['image']).convert('L')
        assert keepout.size == image.size, 'Keepout dimensions must match the map'
        assert keepout_meta['resolution'] == metadata['resolution'], 'Keepout resolution mismatch'
        assert keepout_meta['origin'] == metadata['origin'], 'Keepout origin mismatch'
        assert keepout_meta.get('negate', 0) == 0, 'Keepout must use black for forbidden cells'
        # Keep physical shelf geometry: Nav2 inflates it once, after the filter.
        keepout = keepout.filter(ImageFilter.MinFilter(2*math.ceil(.05/res)+1))
        spawn_clearance = keepout.filter(ImageFilter.MinFilter(2*math.ceil(.30/res)+1))
        eroded = ImageChops.darker(eroded, spawn_clearance)
        keepout.save(output/'keepout.pgm')
        keepout_meta['image'] = str(output/'keepout.pgm')
        (output/'keepout.yaml').write_text(yaml.safe_dump(keepout_meta))
    else:
        # A previous map's mask must not leak into a subsequent unmasked launch.
        if (output/'keepout.yaml').exists():
            (output/'keepout.yaml').unlink()
    safe = [i for i, v in enumerate(eroded.getdata()) if v]
    assert safe, 'No free spawn with 0.40 m clearance was found'
    pixel = min(safe, key=lambda i: (ox+(i % width+.5)*res)**2 +
                (oy+(height-i//width-.5)*res)**2)
    spawn = [ox+(pixel % width+.5)*res, oy+(height-pixel//width-.5)*res]
    rows = [occupied[y*width:(y+1)*width] for y in range(height)]
    walls = rectangles(rows)
    root = ET.Element('sdf', version='1.8')
    world = element(root, 'world', name='warehouse')
    for filename, name in [('physics', 'Physics'), ('user-commands', 'UserCommands'),
                           ('scene-broadcaster', 'SceneBroadcaster'), ('sensors', 'Sensors')]:
        plugin = element(world, 'plugin', filename=f'ignition-gazebo-{filename}-system',
                         name=f'ignition::gazebo::systems::{name}')
        if name == 'Sensors':
            element(plugin, 'render_engine', 'ogre')
    physics = element(world, 'physics', name='physics', type='ignored')
    element(physics, 'max_step_size', .02)
    element(physics, 'real_time_factor', 1)
    element(world, 'gravity', '0 0 -9.81')
    light = element(world, 'light', name='sun', type='directional')
    element(light, 'pose', '0 0 10 0 0 0')
    element(light, 'diffuse', '.9 .9 .9 1')
    element(light, 'direction', '-.5 .2 -1')
    floor = element(world, 'model', name='floor')
    element(floor, 'static', 'true')
    box(element(floor, 'link', name='floor'), 'floor',
        f'{width*res+2} {height*res+2} .1',
        f'{ox+width*res/2} {oy+height*res/2} -.05 0 0 0', '.8 .8 .8 1')
    building = element(world, 'model', name='map_walls')
    element(building, 'static', 'true')
    link = element(building, 'link', name='walls')
    uri = wall_mesh(walls, width, height, res, ox, oy, output)
    for kind in ('collision', 'visual'):
        shape = element(link, kind, name='walls_'+kind)
        element(element(element(shape, 'geometry'), 'mesh'), 'uri', uri)
        if kind == 'visual':
            material = element(shape, 'material')
            element(material, 'ambient', '.65 .68 .72 1')
            element(material, 'diffuse', '.65 .68 .72 1')
    robot(world, spawn)
    ET.ElementTree(root).write(output/'world.sdf', encoding='utf-8', xml_declaration=True)
    # Preserve the source map; only generated simulation metadata is normalized.
    metadata['image'] = str(image_path)
    if 205 in pixels and not metadata.get('negate', 0):
        metadata['free_thresh'] = min(metadata['free_thresh'], .196)
    (output/'map.yaml').write_text(yaml.safe_dump(metadata))
    (output/'spawn.json').write_text(json.dumps({'x': spawn[0], 'y': spawn[1], 'yaw': 0}))
    summary = {'map': str(map_path), 'pixels': image.size, 'wall_boxes': len(walls),
               'spawn': spawn, 'track': .343, 'wheelbase': .315,
               'nominal_wheel_radius': .065, 'simulation_domain': 84,
               'keepout': str(keepout_path) if keepout_enabled else None}
    (output/'summary.json').write_text(json.dumps(summary, indent=2))
    return summary


def nav_params(default_path, output, spawn, lab_tracking=False):
    config = yaml.safe_load(Path(default_path).read_text())
    for node in config.values():
        if isinstance(node, dict) and 'ros__parameters' in node:
            node['ros__parameters']['use_sim_time'] = True
    amcl = config['amcl']['ros__parameters']
    amcl.update(base_frame_id='base_footprint', set_initial_pose=True,
                initial_pose={'x': spawn[0], 'y': spawn[1], 'z': 0., 'yaw': 0.},
                update_min_d=.05, update_min_a=.05, laser_max_range=8.)
    controller = config['controller_server']['ros__parameters']
    controller['controller_frequency'] = 10.
    checker = controller[controller['goal_checker_plugins'][0]]
    checker['xy_goal_tolerance'] = .20
    checker['yaw_goal_tolerance'] = .30
    controller['progress_checker']['movement_time_allowance'] = 20.
    controller['progress_checker']['required_movement_radius'] = .10
    controller['FollowPath'].update(
                                  plugin='nav2_rotation_shim_controller::RotationShimController',
                                  primary_controller='dwb_core::DWBLocalPlanner',
                                  angular_dist_threshold=.50, angular_disengage_threshold=.25,
                                  forward_sampling_distance=.50, rotate_to_heading_angular_vel=.65,
                                  max_angular_accel=1.2, simulate_ahead_time=1.,
                                  min_vel_x=0., max_vel_x=.24, max_vel_theta=.75,
                                  min_speed_xy=.08, max_speed_xy=.24, min_speed_theta=.35,
                                  acc_lim_x=.20, acc_lim_theta=1.2, decel_lim_x=-.30,
                                  decel_lim_theta=-1.2, trans_stopped_velocity=.02,
                                  vx_samples=12, vtheta_samples=20)
    if lab_tracking:
        # One heading target avoids switching between DWB tangent and shim chord headings.
        controller['FollowPath'] = dict(
            plugin='nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController',
            desired_linear_vel=.24, lookahead_dist=.25,
            use_velocity_scaled_lookahead_dist=False, use_interpolation=True,
            use_rotate_to_heading=True, rotate_to_heading_min_angle=.50,
            rotate_to_heading_angular_vel=.50, max_angular_accel=.8,
            allow_reversing=False, use_collision_detection=True,
            max_allowed_time_to_collision_up_to_carrot=1.,
            use_regulated_linear_velocity_scaling=True,
            regulated_linear_scaling_min_radius=.75, regulated_linear_scaling_min_speed=.05,
            use_cost_regulated_linear_velocity_scaling=True,
            cost_scaling_dist=.45, cost_scaling_gain=1., inflation_cost_scaling_factor=3.,
            min_approach_linear_velocity=.04, approach_velocity_scaling_dist=.50)
        config['bt_navigator']['ros__parameters']['default_nav_to_pose_bt_xml'] = str(
            Path(__file__).resolve().with_name('lab_navigation.xml'))
    for name in ('local_costmap', 'global_costmap'):
        params = config[name][name]['ros__parameters']
        params.update(use_sim_time=True, robot_base_frame='base_footprint', robot_radius=.30)
        params['inflation_layer'].update(inflation_radius=.55, cost_scaling_factor=3.)
        if name == 'local_costmap':
            params['resolution'] = .03
        if Path(output, 'keepout.yaml').exists():
            params['plugins'] = [plugin for plugin in params['plugins'] if plugin != 'inflation_layer']
            params['filters'] = ['keepout_filter', 'inflation_layer']
            params['keepout_filter'] = dict(plugin='nav2_costmap_2d::KeepoutFilter',
                enabled=True, filter_info_topic='/keepout_filter_info', transform_tolerance=.2)
    config['global_costmap']['global_costmap']['ros__parameters']['track_unknown_space'] = True
    config['planner_server']['ros__parameters']['GridBased']['allow_unknown'] = False
    config['bt_navigator']['ros__parameters']['robot_base_frame'] = 'base_footprint'
    config['bt_navigator']['ros__parameters']['default_server_timeout'] = 1000
    behavior = config['behavior_server']['ros__parameters']
    behavior.update(robot_base_frame='base_footprint', max_rotational_vel=.75,
                    min_rotational_vel=.08, rotational_acc_lim=1.2)
    config['velocity_smoother']['ros__parameters'].update(
        max_velocity=[.24, 0., .75], min_velocity=[-.1, 0., -.75],
        max_accel=[.20, 0., 1.2], max_decel=[-.30, 0., -1.2])
    Path(output, 'nav2.yaml').write_text(yaml.safe_dump(config))


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('map')
    parser.add_argument('output')
    parser.add_argument('--nav2-default', default='/opt/ros/humble/share/nav2_bringup/params/nav2_params.yaml')
    args = parser.parse_args()
    summary = prepare(args.map, args.output)
    nav_params(args.nav2_default, args.output, summary['spawn'],
               lab_tracking=Path(args.map).stem in ('labmap', 'map_20261019_161554'))
    print(json.dumps(summary, indent=2))

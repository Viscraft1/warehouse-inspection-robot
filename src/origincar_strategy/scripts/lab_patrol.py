#!/usr/bin/env python3
"""Explicitly authorized, map-bound lab patrol. Default mode only checks readiness."""
import argparse
import fcntl
import math
import os
from pathlib import Path
import signal
import sys
import time

from ament_index_python.packages import get_package_prefix, get_package_share_directory
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from nav2_msgs.action import NavigateThroughPoses
from lifecycle_msgs.srv import GetState
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener
import yaml

REPO = Path(get_package_prefix('origincar_strategy')).parents[1]
sys.path.insert(0, str(REPO/'touchscreen'))
from mission import PatrolMap


def validate_mode(sim):
    domain = os.environ.get('ROS_DOMAIN_ID', '0')
    if domain != ('84' if sim else '0') or (sim and os.environ.get('ROS_LOCALHOST_ONLY') != '1'):
        raise ValueError('Physical: domain 0. Simulation: --sim with domain 84 and localhost-only=1.')


def load_route(repo):
    root = Path(repo)/'maps/real'
    map_data = PatrolMap(root/'labmap.yaml')
    points = map_data.load(root/'labmap_patrol_points.yaml')
    start = yaml.safe_load((root/'labmap_start_pose.yaml').read_text())
    if start['map_sha256'] != map_data.fingerprint or len(points) != 6:
        raise ValueError('Expected the map-bound five-point lab route plus return')
    target = start['start']
    expected = dict(x=target['x'], y=target['y'], yaw=math.radians(target['yaw_deg']))
    if any(not math.isclose(points[-1][key], value, abs_tol=1e-9) for key, value in expected.items()):
        raise ValueError('Last goal must be the saved start position and heading')
    return map_data, points


def occupancy_cells(map_data):
    width, height = map_data.image.size
    pixels = list(map_data.image.getdata())
    # OccupancyGrid starts at the bottom-left; image rows start at the top-left.
    return [100 if 1-value/255 > map_data.meta['occupied_thresh'] else
            (0 if 1-value/255 < .196 else -1)
            for row in range(height-1, -1, -1) for value in pixels[row*width:(row+1)*width]]


def route_segments(points):
    segments, segment = [], []
    for i, point in enumerate(points):
        segment.append(dict(point))
        previous = points[i-1] if i else points[-1]
        incoming = (point['x']-previous['x'], point['y']-previous['y'])
        last = i == len(points)-1
        outgoing = None if last else (points[i+1]['x']-point['x'], points[i+1]['y']-point['y'])
        if last or incoming[0]*outgoing[0]+incoming[1]*outgoing[1] < 0:
            # Stop only where the route reverses; do not align to intermediate inspection headings.
            if not last:
                segment[-1]['yaw'] = math.atan2(incoming[1], incoming[0])
            segments.append(segment)
            segment = []
    return segments


class LabPatrol(Node):
    def __init__(self, repo=REPO, sim=False, node_name='lab_patrol'):
        super().__init__(node_name)
        self.set_parameters([Parameter('use_sim_time', value=sim)])
        self.map_data, self.points = load_route(repo)
        self.expected_cells = occupancy_cells(self.map_data)
        self.last_scan = self.last_odom = -math.inf
        self.scan_stamp = self.odom_stamp = 0.
        self.scan_frame = 'laser_link'
        self.scan = None
        self.map_ok = self.covariance_ok = False
        self.speed = [0., 0.]
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        durable = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.subscriptions_ = [
            self.create_subscription(LaserScan, '/scan', self.receive_scan, qos_profile_sensor_data),
            self.create_subscription(Odometry, '/odom_combined', self.receive_odom, qos_profile_sensor_data),
            self.create_subscription(OccupancyGrid, '/map', self.receive_map, durable),
            self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.receive_pose, durable),
        ]
        if sim:
            self.subscriptions_.append(self.create_subscription(
                Odometry, '/odom', self.receive_odom, qos_profile_sensor_data))
        self.navigator = ActionClient(self, NavigateThroughPoses, '/navigate_through_poses')
        self.remaining = None
        self.behavior_tree = Path(get_package_share_directory('origincar_strategy'))/'config/lab_patrol_through_poses.xml'
        self.goal_handle = self.pending = self.cancel = None
        self.velocity = None
        self.stopping = False

    @staticmethod
    def stamp(message):
        return message.header.stamp.sec+message.header.stamp.nanosec/1e9

    def receive_scan(self, message):
        if len(message.ranges) >= 2:
            self.scan = message
            self.last_scan, self.scan_stamp = time.monotonic(), self.stamp(message)
            self.scan_frame = message.header.frame_id

    def receive_odom(self, message):
        values = [message.twist.twist.linear.x, message.twist.twist.angular.z]
        if all(math.isfinite(v) for v in values):
            self.last_odom, self.odom_stamp = time.monotonic(), self.stamp(message)
            self.speed = values

    def receive_map(self, message):
        info, expected = message.info, self.map_data.meta
        self.map_ok = (message.header.frame_id == 'map' and
            (info.width, info.height) == self.map_data.image.size and
            abs(info.resolution-expected['resolution']) < 1e-6 and
            abs(info.origin.position.x-expected['origin'][0]) < 1e-5 and
            abs(info.origin.position.y-expected['origin'][1]) < 1e-5 and
            abs(info.origin.orientation.w-1.) < 1e-5 and list(message.data) == self.expected_cells)

    def receive_pose(self, message):
        self.covariance_ok = message.header.frame_id == 'map' and all(
            math.isfinite(message.pose.covariance[i]) and -1e-9 <= message.pose.covariance[i] <= .25
            for i in (0, 7, 35))

    def pose(self, frame='base_footprint'):
        try:
            msg = self.buffer.lookup_transform('map', frame, rclpy.time.Time())
            age = (self.get_clock().now()-rclpy.time.Time.from_msg(msg.header.stamp)).nanoseconds/1e9
            q, p = msg.transform.rotation, msg.transform.translation
            values = [p.x, p.y, math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))]
            return values if -.5 <= age <= 2. and all(map(math.isfinite, values)) else None
        except Exception:
            return None

    def health_errors(self):
        now, clock = time.monotonic(), self.get_clock().now().nanoseconds/1e9
        checks = {'scan': now-self.last_scan < 2 and -.1 <= clock-self.scan_stamp < 2,
                  'odometry': now-self.last_odom < 2 and -.1 <= clock-self.odom_stamp < 2,
                  'labmap content': self.map_ok,
                  'AMCL covariance': self.covariance_ok,
                  'map/base TF': self.pose() is not None,
                  'map/laser TF': self.pose(self.scan_frame) is not None,
                  'navigation action': self.navigator.server_is_ready()}
        return [name for name, ok in checks.items() if not ok]

    def wait_active(self, name, timeout=60.):
        client = self.create_client(GetState, f'/{name}/get_state')
        deadline, status = time.monotonic()+timeout, 'service unavailable'
        self.get_logger().info(f'Waiting for {name} active (up to {timeout:g}s)')
        try:
            while time.monotonic() < deadline:
                if not client.wait_for_service(timeout_sec=min(1., max(0., deadline-time.monotonic()))):
                    continue
                future = client.call_async(GetState.Request())
                rclpy.spin_until_future_complete(self, future,
                    timeout_sec=min(3., max(0., deadline-time.monotonic())))
                if not future.done():
                    client.remove_pending_request(future)
                    status = 'state query timed out'
                else:
                    response = future.result()
                    status = f'{response.current_state.label} (id={response.current_state.id})'
                    if response.current_state.id == 3:
                        return
                pause = min(deadline, time.monotonic()+.25)
                while time.monotonic() < pause:
                    rclpy.spin_once(self, timeout_sec=.05)
            raise RuntimeError(f'{name} did not become active within {timeout:g}s: {status}; inspect navigation launch logs')
        finally:
            self.destroy_client(client)

    def preflight(self):
        deadline = time.monotonic()+30
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=.05)
            if not self.health_errors():
                break
        errors = self.health_errors()
        if errors:
            raise RuntimeError('Not ready: '+', '.join(errors)+'; verify manual initial pose and sensor health')
        for name in ('bt_navigator', 'controller_server'):
            self.wait_active(name)
        errors = self.health_errors()
        if errors:
            raise RuntimeError('Not ready after navigation activation: '+', '.join(errors))
        start, current = self.points[-1], self.pose()
        if current is None or math.hypot(current[0]-start['x'], current[1]-start['y']) > .3:
            raise RuntimeError('Place and localize the robot near the saved start before patrol')
        angle = math.atan2(math.sin(current[2]-start['yaw']), math.cos(current[2]-start['yaw']))
        if abs(angle) > .35 or abs(self.speed[0]) > .03 or abs(self.speed[1]) > .08:
            raise RuntimeError('Robot must be stopped and facing the confirmed start heading')
        self.get_logger().info(f'CHECK PASSED: 5 inspection points + return; estimated pose {current}')

    def accepted(self, future):
        try:
            handle = future.result()
        except Exception as error:
            self.get_logger().error('Goal response failed: '+str(error))
            return
        if handle.accepted:
            self.goal_handle = handle
            if self.stopping:
                self.cancel = handle.cancel_goal_async()

    def feedback(self, message):
        remaining = message.feedback.number_of_poses_remaining
        if remaining != self.remaining:
            self.remaining = remaining
            self.get_logger().info(f'CONTINUOUS SEGMENT: {remaining} poses remaining')

    def run_route(self):
        if self.health_errors():
            raise RuntimeError('Health lost before route: '+', '.join(self.health_errors()))
        self.velocity = self.create_publisher(Twist, '/cmd_vel', 10)
        # Split reversals to avoid looking through a U-turn or treating the closed loop as reached.
        segments = route_segments(self.points)
        route_started = time.monotonic()
        for index, points in enumerate(segments):
            self.prepare_segment(index)
            tree = self.behavior_tree
            if not tree.is_file():
                raise RuntimeError('Continuous patrol behavior tree is not installed; rebuild origincar_strategy')
            if self.health_errors():
                raise RuntimeError('Health lost before route segment: '+', '.join(self.health_errors()))
            goal = NavigateThroughPoses.Goal()
            goal.behavior_tree = str(tree)
            for point in points:
                pose = PoseStamped()
                pose.header.frame_id = 'map'
                pose.header.stamp = self.get_clock().now().to_msg()
                pose.pose.position.x, pose.pose.position.y = point['x'], point['y']
                pose.pose.orientation.z = math.sin(point['yaw']/2)
                pose.pose.orientation.w = math.cos(point['yaw']/2)
                goal.poses.append(pose)
            self.remaining = None
            segment_started = time.monotonic()
            self.get_logger().info(f'SEGMENT {index+1}/{len(segments)}: {len(points)} poses'+
                                   (' RETURN TO START' if index == len(segments)-1 else ''))
            self.pending = self.navigator.send_goal_async(goal, feedback_callback=self.feedback)
            self.pending.add_done_callback(self.accepted)
            rclpy.spin_until_future_complete(self, self.pending, timeout_sec=10)
            if not self.pending.done() or not self.pending.result().accepted:
                raise RuntimeError('Navigation route timed out or was rejected')
            self.goal_handle = self.pending.result()
            result = self.goal_handle.get_result_async()
            deadline = time.monotonic()+180*len(points)
            while not result.done():
                rclpy.spin_once(self, timeout_sec=.05)
                if self.health_errors() or time.monotonic() > deadline:
                    raise RuntimeError('Route stopped: sensor/TF loss or route segment timeout')
            success = result.result().status == 4
            self.goal_handle = self.pending = None
            if not success:
                raise RuntimeError('Navigation failed; route stopped, no retry or return will be sent')
            self.get_logger().info(f'SEGMENT {index+1}/{len(segments)} DONE: '
                                   f'{time.monotonic()-segment_started:.2f} seconds')
        self.get_logger().info('COMPLETED: returned to the saved start position and heading; stopping; '
                               f'route_elapsed={time.monotonic()-route_started:.2f} seconds '
                               '(excludes startup and final stop confirmation)')

    def prepare_segment(self, index):
        """Simulation benchmarks may tune segment parameters; physical patrol leaves them unchanged."""
        pass

    def stop(self):
        self.stopping = True
        if self.goal_handle and self.cancel is None:
            self.cancel = self.goal_handle.cancel_goal_async()
        if self.velocity is None:
            return
        deadline, zero_until = time.monotonic()+10, time.monotonic()+2
        while time.monotonic() < deadline:
            self.velocity.publish(Twist())
            rclpy.spin_once(self, timeout_sec=.05)
            pending_done = self.pending is None or self.pending.done()
            cancel_done = self.cancel is None or self.cancel.done()
            if pending_done and cancel_done and time.monotonic() >= zero_until:
                break
        if ((self.pending and not self.pending.done()) or
                (self.cancel and (not self.cancel.done() or self.cancel.exception() is not None
                                 or self.cancel.result() is None or self.cancel.result().return_code != 0))):
            self.get_logger().error('STOP NOT CONFIRMED: use the physical emergency stop')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--check', action='store_true', help='Read-only readiness check (default)')
    mode.add_argument('--execute', action='store_true', help='Authorize motion after manually verifying localization and clear space')
    parser.add_argument('--sim', action='store_true', help='Simulation only, requires domain 84 / localhost-only')
    args = parser.parse_args()
    try:
        validate_mode(args.sim)
    except ValueError as error:
        parser.error(str(error))
    lock = open('/tmp/digua-lab-patrol-'+os.environ.get('ROS_DOMAIN_ID', '0')+'.lock', 'a')
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        raise SystemExit('Another lab patrol/check is already running; do not start a duplicate')
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    def interrupt(*unused):
        raise KeyboardInterrupt
    signal.signal(signal.SIGINT, interrupt)
    signal.signal(signal.SIGTERM, interrupt)
    node = None
    code = 0
    try:
        node = LabPatrol(sim=args.sim)
        node.preflight()
        if args.execute:
            node.run_route()
        else:
            print('CHECK ONLY: no goals or velocities published. Use --execute only after operator safety confirmation.')
    except KeyboardInterrupt:
        code = 130
    except Exception as error:
        print('STOPPED:', error, file=sys.stderr)
        code = 1
    finally:
        if node:
            node.stop()
            node.destroy_node()
        rclpy.shutdown()
        lock.close()
    return code


if __name__ == '__main__':
    sys.exit(main())

"""45-second lab benchmark; only domain 84, normal-speed clock, Gazebo ground truth."""
import json
import math
import os
from pathlib import Path
import sys
import time

assert os.environ.get('ROS_DOMAIN_ID') == '84'
assert os.environ.get('ROS_LOCALHOST_ONLY') == '1'
sys.path.insert(0, str(Path(__file__).resolve().parents[2]/'src/origincar_strategy/scripts'))
import rclpy
from rclpy.parameter import Parameter
from rcl_interfaces.srv import SetParametersAtomically
from tf2_msgs.msg import TFMessage
from std_msgs.msg import String
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import QoSProfile, DurabilityPolicy
from lab_patrol import LabPatrol, route_segments
from make_keepout import has_shelf_clearance
from fast_lab import safe_waypoints, fixed_segment_tree


class Benchmark(LabPatrol):
    def __init__(self):
        super().__init__(sim=True, node_name='lab_fast_benchmark')
        self.behavior_tree = Path('/tmp/digua-warehouse-sim/fast_patrol.xml')
        self.profile = None
        self.reference_points = [dict(p) for p in self.points]
        self.points = safe_waypoints(self.map_data, self.reference_points)
        self.truth = None
        self.health_since = {}
        self.bypass_statuses = []
        self.samples, self.visits, self.commands = [], [], []
        self.started = None
        self.costmap_ready = False
        self.costmap_sub = self.create_subscription(OccupancyGrid, '/global_costmap/costmap',
            self.receive_costmap, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.truth_sub = self.create_subscription(TFMessage, '/world/warehouse/dynamic_pose/info', self.receive_truth, 20)
        self.bypass_sub = self.create_subscription(String, '/FollowPath/bypass_status',
            lambda msg: self.bypass_statuses.append(msg.data), 20)
        self.command_sub = self.create_subscription(Twist, '/cmd_vel',
            lambda msg: self.commands.append(msg.linear.x) if self.started is not None else None, 100)
        self.timeout_timer = self.create_timer(.1, self.check_timeout)

    def receive_costmap(self, message):
        info = message.info
        self.costmap_ready = False
        if message.header.frame_id != 'map' or info.resolution <= 0:
            return
        for point in self.points:
            x = int((point['x']-info.origin.position.x)/info.resolution)
            y = int((point['y']-info.origin.position.y)/info.resolution)
            if not (0 <= x < info.width and 0 <= y < info.height):
                return
            index = y*info.width+x
            if index >= len(message.data) or not 0 <= message.data[index] < 99:
                return
        self.costmap_ready = True

    def preflight(self):
        super().preflight()
        for name in ('planner_server', 'smoother_server', 'velocity_smoother'):
            self.wait_active(name)
        deadline = time.monotonic()+20
        while not self.costmap_ready and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=.05)
        assert self.costmap_ready, 'Global costmap has not initialized the saved route'

    def load_profile(self):
        self.profile = json.loads(self.behavior_tree.with_name('fast_profile.json').read_text())
        assert self.profile['profile'] == 'lab-fast' and self.profile['domain'] == 84
        assert 'obstacles' in self.profile and 'obstacle_scenario' in self.profile

    def prepare_segment(self, index):
        segments = route_segments(self.points)
        start = segments[index-1][-1] if index else self.points[-1]
        runtime = Path('/tmp/digua-warehouse-sim')
        self.behavior_tree = fixed_segment_tree(runtime/'fast_patrol.xml',
            runtime/f'fast_patrol_{index}.xml', start)
        final = index == 3
        client = self.create_client(SetParametersAtomically, '/controller_server/set_parameters_atomically')
        try:
            assert client.wait_for_service(timeout_sec=3), 'Controller parameter service unavailable'
            values = {'FollowPath.allow_reversing': False,
                      'FollowPath.use_rotate_to_heading': True,
                      'FollowPath.align_goal_heading': final,
                      'general_goal_checker.xy_goal_tolerance': .20,
                      'general_goal_checker.stateful': not final,
                      'general_goal_checker.yaw_goal_tolerance': .06 if final else math.pi}
            request = SetParametersAtomically.Request()
            request.parameters = [Parameter(k, value=v).to_parameter_msg() for k, v in values.items()]
            future = client.call_async(request)
            rclpy.spin_until_future_complete(self, future, timeout_sec=3)
            assert future.done() and future.result().result.successful, 'Segment tuning rejected'
        finally:
            self.destroy_client(client)

    def check_timeout(self):
        if self.started is not None and time.monotonic()-self.started > 90:
            raise RuntimeError('Fast benchmark exceeded 90 wall seconds; canceling')

    def health_errors(self):
        errors = super().health_errors()
        if self.started is not None:
            now = time.monotonic()
            transient = {'AMCL covariance', 'map/base TF', 'map/laser TF'}
            active = set(errors)
            for name in transient:
                if name in active:
                    self.health_since.setdefault(name, now)
                else:
                    self.health_since.pop(name, None)
            errors = [name for name in errors if name not in transient or
                      now-self.health_since[name] >= 5.]
        if self.started is not None and errors:
            print('BENCHMARK HEALTH LOSS', errors, flush=True)
        return errors

    def receive_truth(self, message):
        for tf in message.transforms:
            if tf.child_frame_id != 'warehouse_robot':
                continue
            p, q = tf.transform.translation, tf.transform.rotation
            yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
            self.truth = [p.x, p.y, yaw]
            if self.started is None:
                return
            elapsed = time.monotonic()-self.started
            clearance = .30 if has_shelf_clearance(self.map_data.safe, self.map_data.meta, p.x, p.y) else 0.
            for obstacle in self.profile['obstacles']:
                dx = max(abs(p.x-obstacle['x'])-obstacle['width']/2, 0.)
                dy = max(abs(p.y-obstacle['y'])-obstacle['height']/2, 0.)
                if math.hypot(dx, dy) < .30:
                    clearance = 0.
            self.samples.append([elapsed, self.get_clock().now().nanoseconds/1e9,
                                 p.x, p.y, yaw, *self.speed, clearance])
            if len(self.visits) < len(self.points):
                target = self.reference_points[len(self.visits)]
                if math.hypot(p.x-target['x'], p.y-target['y']) < .30:
                    self.visits.append(elapsed)
            if clearance < .30:
                raise RuntimeError(f'Simulated footprint clearance below 0.30 m: {clearance:.3f}')


def main():
    rclpy.init()
    node = Benchmark()
    report = {'passed': False, 'odometry_source': 'Gazebo world-motion (idealized simulation)',
              'localization_source': 'Gazebo world motion with fixed map-to-odom transform',
              'timing': 'First route submission through return and 2-second stop confirmation; excludes simulator startup',
              'map_sha256': node.map_data.fingerprint}
    report.update(original_points=node.reference_points, simulation_planning_points=node.points,
                  maximum_planning_point_offset_m=.12, original_point_visit_tolerance_m=.30)
    try:
        node.preflight()
        node.load_profile()
        report['profile'] = node.profile
        deadline = time.monotonic()+5
        while node.truth is None and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.05)
        assert node.truth is not None, 'Gazebo ground-truth pose unavailable'
        node.started = time.monotonic()
        sim_start = node.get_clock().now().nanoseconds/1e9
        node.run_route()
        node.stop()
        wall_elapsed = time.monotonic()-node.started
        sim_elapsed = node.get_clock().now().nanoseconds/1e9-sim_start
        start = node.points[-1]
        pose = node.truth
        error = math.hypot(pose[0]-start['x'], pose[1]-start['y'])
        yaw_error = abs(math.atan2(math.sin(pose[2]-start['yaw']), math.cos(pose[2]-start['yaw'])))
        report.update(wall_seconds=wall_elapsed, simulation_seconds=sim_elapsed,
            minimum_commanded_linear_velocity_mps=min(node.commands) if node.commands else None,
            bypass_count=sum('segment replaced' in status for status in node.bypass_statuses),
            ordered_visit_times=node.visits, final_ground_truth=pose, return_error_m=error,
            return_yaw_error_deg=math.degrees(yaw_error), validated_clearance_lower_bound_m=min(s[7] for s in node.samples),
            maximum_speed_mps=max(abs(s[5]) for s in node.samples), final_speed=node.speed,
            samples=list(node.samples))
        assert len(node.visits) == 6, 'Did not visit five points and return in order'
        assert node.commands and min(node.commands) >= -1e-6, 'Forward-only patrol issued a reverse command'
        report['turnarounds'] = []
        for index in (1, 2, 4):
            turn = [s for s in node.samples if node.visits[index] <= s[0] <= node.visits[index+1]]
            angle = max(abs(math.atan2(math.sin(s[4]-turn[0][4]),
                                      math.cos(s[4]-turn[0][4]))) for s in turn)
            report['turnarounds'].append(dict(after_point=index+1, heading_change_deg=math.degrees(angle)))
            assert angle >= math.radians(120), 'Route reversal did not turn the robot around'
        assert error < .20 and yaw_error < .15, 'Return position/heading outside tolerance'
        assert all(abs(v) < .01 for v in node.speed), 'Robot did not stop'
        tail = [s for s in node.samples if s[0] >= node.samples[-1][0]-1.]
        assert math.hypot(tail[-1][2]-tail[0][2], tail[-1][3]-tail[0][3]) < .01, 'Stopped robot is still drifting'
        if node.profile['obstacle_scenario'] == 'none':
            report['straight_segments'] = []
            for index in (0, 3):
                a, b = node.reference_points[index:index+2]
                heading = math.atan2(b['y']-a['y'], b['x']-a['x'])
                straight = [s for s in node.samples if a['x']+.3 < s[2] < b['x']-.5
                            and abs(s[5]) > .3 and node.visits[index] < s[0] < node.visits[index+1]]
                assert straight, 'No straight-line tracking samples recorded'
                errors = [math.atan2(math.sin(s[4]-heading-(math.pi if s[5] < 0 else 0)),
                                     math.cos(s[4]-heading-(math.pi if s[5] < 0 else 0))) for s in straight]
                metrics = dict(from_point=index+1, to_point=index+2,
                    max_error_deg=math.degrees(max(map(abs, errors))),
                    rms_error_deg=math.degrees(math.sqrt(sum(e*e for e in errors)/len(errors))))
                report['straight_segments'].append(metrics)
            report.update(straight_heading_max_error_deg=report['straight_segments'][0]['max_error_deg'],
                          straight_heading_rms_error_deg=report['straight_segments'][0]['rms_error_deg'])
            for metrics in report['straight_segments']:
                assert metrics['rms_error_deg'] <= 6., 'Straight tracking RMS heading error exceeds 6 degrees'
                assert metrics['max_error_deg'] <= 12., 'Straight tracking heading excursion exceeds 12 degrees'
            assert wall_elapsed <= 45 and sim_elapsed <= 45, 'Complete route exceeds 45 seconds'
        else:
            assert node.profile['obstacle_scenario'] == 'box' and report['bypass_count'] > 0, 'Obstacle was not bypassed'
        report['passed'] = True
        print('FAST LAB PASSED', {k: v for k, v in report.items() if k != 'samples'}, flush=True)
    except Exception as error:
        report.update(error=str(error), ordered_visit_times=node.visits,
                      final_map_pose=node.pose(), final_laser_pose=node.pose('laser_link'),
                      bypass_statuses=node.bypass_statuses, samples=list(node.samples))
        raise
    finally:
        node.started = None
        node.stop()
        Path('/tmp/codex-fast-lab-report.json').write_text(json.dumps(report))
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

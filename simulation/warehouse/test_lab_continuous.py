"""Run the continuous lab route only in the isolated simulator; record pass-through speeds."""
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
from rcl_interfaces.srv import SetParameters
from lab_patrol import LabPatrol


class RecordedPatrol(LabPatrol):
    def __init__(self):
        self.samples = []
        super().__init__(sim=True)

    def receive_odom(self, message):
        super().receive_odom(message)
        pose = self.pose()
        if pose is not None:
            self.samples.append([time.monotonic(), *pose, *self.speed])


rclpy.init()
node = RecordedPatrol()
report = {}
try:
    node.preflight()
    changes = {
        'controller_server': {'FollowPath.desired_linear_vel': .24,
            'FollowPath.lookahead_dist': .45, 'FollowPath.rotate_to_heading_angular_vel': .4,
            'FollowPath.max_angular_accel': .6, 'general_goal_checker.xy_goal_tolerance': .1,
            'general_goal_checker.yaw_goal_tolerance': .1},
        'velocity_smoother': {'max_velocity': [.24, 0., .4],
            'max_accel': [.15, 0., .6], 'max_decel': [-.3, 0., -.6]},
    }
    for name, values in changes.items():
        client = node.create_client(SetParameters, '/'+name+'/set_parameters')
        assert client.wait_for_service(timeout_sec=30), name
        request = SetParameters.Request()
        request.parameters = [Parameter(k, value=v).to_parameter_msg() for k, v in values.items()]
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=10)
        assert future.done() and all(r.successful for r in future.result().results), (name, future.result())
        node.destroy_client(client)
    node.samples.clear()
    node.run_route()
    node.stop()
    pose = node.pose()
    distances = [[math.hypot(s[1]-p['x'], s[2]-p['y']) for s in node.samples] for p in node.points]
    # Points 1 and 4 are on straight-through legs, not the necessary reversing turns.
    passing = {str(i+1): [s[4] for s, d in zip(node.samples, distances[i]) if d < .15]
               for i in (0, 3)}
    start = node.points[-1]
    error = math.hypot(pose[0]-start['x'], pose[1]-start['y'])
    yaw_error = abs(math.atan2(math.sin(pose[2]-start['yaw']), math.cos(pose[2]-start['yaw'])))
    report = dict(final_pose=pose, return_error_m=error, return_yaw_error_rad=yaw_error,
                  minimum_point_distances=[min(d) for d in distances],
                  straight_point_speeds=passing, samples=node.samples)
    assert all(min(d) < .30 for d in distances), 'Did not pass every route point'
    assert error < .20 and yaw_error < .15, 'Did not return close to saved position/heading'
    assert all(v and min(v) > .02 for v in passing.values()), 'Stopped at a straight intermediate point'
    assert max(abs(s[4]) for s in node.samples) <= .26, 'Forward speed exceeds requested limit'
    print('CONTINUOUS SIM PASSED', dict(final_pose=pose, return_error_m=error,
        return_yaw_error_rad=yaw_error, minimum_point_distances=report['minimum_point_distances'],
        straight_point_speed_ranges={k: [min(v), max(v)] for k, v in passing.items()}))
finally:
    node.stop()
    Path('/tmp/codex-lab-continuous-sim.json').write_text(json.dumps(report))
    node.destroy_node()
    rclpy.shutdown()

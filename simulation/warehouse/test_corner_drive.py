"""Drive the shelf-entry route in ROS domain 84 and preserve a stalled scene."""
import json
import math
import os
from pathlib import Path
import sys
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from nav_msgs.msg import Path as NavPath
from nav_msgs.msg import Odometry
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import GetCostmap
from tf2_ros import Buffer, TransformListener
from make_keepout import has_shelf_clearance, load_clearance_mask


def record_turn(state, speed, angular):
    state['peak_angular_speed'] = max(state['peak_angular_speed'], abs(angular))
    if abs(speed) >= .03:
        state['turn_sign'] = 0
    elif abs(speed) < .02 and abs(angular) > .10:
        sign = 1 if angular > 0 else -1
        if state['turn_sign'] and sign != state['turn_sign']:
            state['stationary_turn_reversals'] += 1
        state['turn_sign'] = sign


def main():
    assert os.environ.get('ROS_DOMAIN_ID') == '84'
    assert os.environ.get('ROS_LOCALHOST_ONLY') == '1'
    if len(sys.argv) not in (2, 4, 5):
        raise SystemExit('Usage: test_corner_drive.py REPORT.json [GOAL_X GOAL_Y [GOAL_YAW_RAD]]')
    rclpy.init()
    node = rclpy.create_node('shelf_corner_drive_test')
    node.set_parameters([Parameter('use_sim_time', value=True)])
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    state = dict(recoveries=0, distance=None, cmd=[0., 0.], plan=[], odom_speed=0., peak_odom_speed=0.,
                 peak_angular_speed=0., turn_sign=0, stationary_turn_reversals=0)

    def receive_odometry(message):
        speed = message.twist.twist.linear.x
        state.update(odom_speed=speed, peak_odom_speed=max(state['peak_odom_speed'], abs(speed)))
        record_turn(state, speed, message.twist.twist.angular.z)

    def receive_feedback(message):
        feedback = message.feedback
        state.update(recoveries=feedback.number_of_recoveries, distance=feedback.distance_remaining)

    subscriptions = [
        node.create_subscription(Odometry, '/odom', receive_odometry, qos_profile_sensor_data),
        node.create_subscription(Twist, '/cmd_vel', lambda msg: state.update(cmd=[msg.linear.x, msg.angular.z]), qos_profile_sensor_data),
        node.create_subscription(NavPath, '/plan', lambda msg: state.update(plan=[
            [p.pose.position.x, p.pose.position.y] for p in msg.poses]), 1),
    ]

    def pose():
        try:
            tf = buffer.lookup_transform('map', 'base_footprint', rclpy.time.Time()).transform
            q = tf.rotation
            return [tf.translation.x, tf.translation.y,
                    math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))]
        except Exception:
            return None

    deadline = time.monotonic()+20
    while pose() is None and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=.1)
    assert pose() is not None, 'No map-to-base transform'
    runtime = Path('/tmp/digua-warehouse-sim')
    summary = json.loads((runtime/'summary.json').read_text())
    metadata, mask, clearance_source = load_clearance_mask(summary['map'], summary['keepout'])
    client = ActionClient(node, NavigateToPose, '/navigate_to_pose')
    assert client.wait_for_server(timeout_sec=15)
    goal = NavigateToPose.Goal()
    goal.pose.header.frame_id = 'map'
    goal.pose.pose.position.x = float(sys.argv[2]) if len(sys.argv)>2 else 11.21
    goal.pose.pose.position.y = float(sys.argv[3]) if len(sys.argv)>3 else 1.52
    goal_yaw = float(sys.argv[4]) if len(sys.argv) == 5 else 0.
    goal.pose.pose.orientation.z = math.sin(goal_yaw/2)
    goal.pose.pose.orientation.w = math.cos(goal_yaw/2)
    future = client.send_goal_async(goal, feedback_callback=receive_feedback)
    rclpy.spin_until_future_complete(node, future, timeout_sec=15)
    assert future.done() and future.result().accepted, 'Goal not accepted'
    handle = future.result()
    result = handle.get_result_async()
    started = time.monotonic()
    anchor = pose()
    last_movement = started
    last_print = started-10
    last_sample = started-1
    samples = []
    last_clearance_check = started
    reason = 'complete'
    safety_stop = None
    print('START', anchor, 'GOAL', goal.pose.pose.position.x, goal.pose.pose.position.y, flush=True)
    while not result.done():
        rclpy.spin_once(node, timeout_sec=.1)
        now = time.monotonic()
        current = pose()
        if current is None:
            continue
        if math.hypot(current[0]-anchor[0], current[1]-anchor[1]) > .08:
            anchor, last_movement = current, now
        if now-last_sample >= .2:
            samples.append(dict(seconds=round(now-started, 2), pose=current, cmd=list(state['cmd']), odom_speed=state['odom_speed'],
                                recoveries=state['recoveries'], distance=state['distance']))
            last_sample = now
        if now-last_print >= 10:
            print('PROGRESS', samples[-1] if samples else current, flush=True)
            last_print = now
        unsafe = False
        if now-last_clearance_check >= .2:
            unsafe = not has_shelf_clearance(mask, metadata, current[0], current[1])
            last_clearance_check = now
        if unsafe or now-last_movement > 30 or now-started > 230:
            reason = 'clearance_violation' if unsafe else ('stalled' if now-last_movement > 30 else 'timeout')
            if unsafe:
                safety_stop = dict(seconds=now-started, pose=current)
            cancel = handle.cancel_goal_async()
            rclpy.spin_until_future_complete(node, cancel, timeout_sec=5)
            rclpy.spin_until_future_complete(node, result, timeout_sec=5)
            break
    report = dict(reason=reason, status=result.result().status if result.done() else None,
                  peak_odom_speed=state['peak_odom_speed'],
                  peak_angular_speed=state['peak_angular_speed'],
                  stationary_turn_reversals=state['stationary_turn_reversals'],
                  safety_stop=safety_stop,
                  elapsed_seconds=time.monotonic()-started, final_pose=pose(),
                  recoveries=state['recoveries'], goal=[goal.pose.pose.position.x, goal.pose.pose.position.y, goal_yaw],
                  samples=samples, plan=state['plan'])
    violations = []
    for sample in samples:
        x, y, _ = sample['pose']
        if not has_shelf_clearance(mask, metadata, x, y):
            violations.append(sample['seconds'])
    if report['final_pose'] and not has_shelf_clearance(mask, metadata, *report['final_pose'][:2]):
        violations.append(report['elapsed_seconds'])
    report.update(map=summary['map'], clearance_source=clearance_source,
                  clearance_checked_m=.30, clearance_violations=violations)
    if summary['keepout']:
        report['shelf_clearance_checked_m'] = .30
    service = node.create_client(GetCostmap, '/local_costmap/get_costmap')
    if service.wait_for_service(timeout_sec=3):
        future = service.call_async(GetCostmap.Request())
        rclpy.spin_until_future_complete(node, future, timeout_sec=10)
        if future.done():
            grid = future.result().map
            report['local_costmap'] = dict(resolution=grid.metadata.resolution,
                origin=[grid.metadata.origin.position.x, grid.metadata.origin.position.y],
                width=grid.metadata.size_x, height=grid.metadata.size_y, data=list(grid.data))
    Path(sys.argv[1]).write_text(json.dumps(report, indent=2))
    print('RESULT', {key: value for key, value in report.items() if key not in ('samples', 'plan', 'local_costmap')}, flush=True)
    node.destroy_node()
    rclpy.shutdown()
    assert report['status'] == 4 and reason == 'complete' and not violations, 'Corner drive or shelf-clearance check failed'


if __name__ == '__main__':
    main()

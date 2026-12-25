"""Isolated ROS domain 85 tests. Fake sensors and action server; no physical nodes."""
import math
import os
from pathlib import Path
import sys
import subprocess
import threading
import tempfile
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch
from ament_index_python.packages import get_package_prefix

assert os.environ.get('ROS_DOMAIN_ID') == '85'
assert os.environ.get('ROS_LOCALHOST_ONLY') == '1'
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
import lab_patrol as entry
import rclpy
from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from rclpy.task import Future
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from nav2_msgs.action import NavigateThroughPoses
from sensor_msgs.msg import LaserScan
from lifecycle_msgs.srv import GetState
from tf2_ros import TransformBroadcaster
from PIL import Image


class FakeWorld(Node):
    def __init__(self, fail_at=None, lose_scan_at=None, activation_delay=0.):
        super().__init__('fake_lab_patrol_world')
        self.fail_at, self.lose_scan_at = fail_at, lose_scan_at
        self.activation_time = time.monotonic()+activation_delay
        self.inactive_responses = 0
        self.goals, self.commands, self.canceled = [], [], 0
        self.map_data, self.points = entry.load_route(entry.REPO)
        durable = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.scan = self.create_publisher(LaserScan, '/scan', 10)
        self.odom = self.create_publisher(Odometry, '/odom_combined', 10)
        self.map_pub = self.create_publisher(OccupancyGrid, '/map', durable)
        self.pose_pub = self.create_publisher(PoseWithCovarianceStamped, '/amcl_pose', durable)
        self.tf = TransformBroadcaster(self)
        self.velocity = self.create_subscription(Twist, '/cmd_vel', self.commands.append, 10)
        self.lifecycle_services = [self.create_service(GetState, '/'+name+'/get_state', self.active)
                         for name in ('bt_navigator', 'controller_server')]
        self.action = ActionServer(self, NavigateThroughPoses, '/navigate_through_poses', self.execute,
                                   cancel_callback=lambda request: CancelResponse.ACCEPT,
                                   callback_group=ReentrantCallbackGroup())
        self.map_sent = False
        self.timer = self.create_timer(.05, self.publish)

    def active(self, request, response):
        active = time.monotonic() >= self.activation_time
        self.inactive_responses += not active
        response.current_state.id = 3 if active else 2
        response.current_state.label = 'active' if active else 'inactive'
        return response

    def publish(self):
        stamp = self.get_clock().now().to_msg()
        if self.lose_scan_at is None or len(self.goals) < self.lose_scan_at:
            scan = LaserScan()
            scan.header.stamp, scan.header.frame_id = stamp, 'laser_link'
            scan.ranges = [2.] * 36
            self.scan.publish(scan)
        odom = Odometry()
        odom.header.stamp = stamp
        self.odom.publish(odom)
        pose = PoseWithCovarianceStamped()
        pose.header.stamp, pose.header.frame_id = stamp, 'map'
        pose.pose.covariance[0] = pose.pose.covariance[7] = pose.pose.covariance[35] = .01
        self.pose_pub.publish(pose)
        if not self.map_sent:
            grid = OccupancyGrid()
            grid.header.stamp, grid.header.frame_id = stamp, 'map'
            grid.info.width, grid.info.height = self.map_data.image.size
            grid.info.resolution = self.map_data.meta['resolution']
            grid.info.origin.position.x, grid.info.origin.position.y = self.map_data.meta['origin'][:2]
            grid.info.origin.orientation.w = 1.
            grid.data = entry.occupancy_cells(self.map_data)
            self.map_pub.publish(grid)
            self.map_sent = True
        transforms = []
        for frame in ('base_footprint', 'laser_link'):
            tf = TransformStamped()
            tf.header.stamp, tf.header.frame_id, tf.child_frame_id = stamp, 'map', frame
            tf.transform.translation.x = self.points[-1]['x']
            tf.transform.translation.y = self.points[-1]['y']
            tf.transform.rotation.z = math.sin(self.points[-1]['yaw']/2)
            tf.transform.rotation.w = math.cos(self.points[-1]['yaw']/2)
            transforms.append(tf)
        self.tf.sendTransform(transforms)

    def execute(self, goal):
        self.goals.append([(p.pose.position.x, p.pose.position.y, p.pose.orientation.z,
                            p.pose.orientation.w) for p in goal.request.poses])
        self.tree = goal.request.behavior_tree
        index = len(self.goals)
        deadline = time.monotonic()+(6 if index == self.lose_scan_at else .1)
        while time.monotonic() < deadline:
            if goal.is_cancel_requested:
                self.canceled += 1
                goal.canceled()
                return NavigateThroughPoses.Result()
            time.sleep(.01)
        if index == self.fail_at:
            goal.abort()
        else:
            goal.succeed()
        return NavigateThroughPoses.Result()


class PatrolEntryTests(unittest.TestCase):
    def test_installed_entry_executes_help_with_linux_shebang(self):
        installed = Path(get_package_prefix('origincar_strategy'))/'lib/origincar_strategy/lab_patrol'
        self.assertEqual(installed.read_bytes().splitlines(keepends=True)[0], b'#!/usr/bin/env python3\n')
        result = subprocess.run([str(installed), '--help'], capture_output=True, text=True, timeout=30)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn('--execute', result.stdout)

    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def scenario(self, fail_at=None, lose_scan_at=None, check_only=False, activation_delay=0.):
        world = FakeWorld(fail_at, lose_scan_at, activation_delay)
        executor = MultiThreadedExecutor(num_threads=3)
        executor.add_node(world)
        thread = threading.Thread(target=executor.spin, daemon=True)
        thread.start()
        client = entry.LabPatrol()
        error = None
        try:
            client.preflight()
            if not check_only:
                client.run_route()
        except RuntimeError as caught:
            error = str(caught)
        finally:
            client.stop()
            client.destroy_node()
            executor.shutdown()
            thread.join(timeout=3)
            world.destroy_node()
        return world, error

    def test_check_only_never_sends_goals_or_velocities(self):
        world, error = self.scenario(check_only=True)
        self.assertIsNone(error)
        self.assertEqual(world.goals, [])
        self.assertEqual(world.commands, [])

    def test_check_waits_for_navigation_activation_without_motion(self):
        world, error = self.scenario(check_only=True, activation_delay=3.)
        self.assertIsNone(error)
        self.assertGreater(world.inactive_responses, 0)
        self.assertEqual(world.goals, [])
        self.assertEqual(world.commands, [])

    def test_inactive_navigation_times_out_without_motion(self):
        wait_active = entry.LabPatrol.wait_active
        with patch.object(entry.LabPatrol, 'wait_active',
                          lambda node, name: wait_active(node, name, timeout=.5)):
            world, error = self.scenario(check_only=True, activation_delay=999.)
        self.assertIn('did not become active', error)
        self.assertIn('inactive (id=2)', error)
        self.assertEqual(world.goals, [])
        self.assertEqual(world.commands, [])

    def test_success_passes_straight_points_and_splits_only_reversals(self):
        world, error = self.scenario()
        self.assertIsNone(error)
        self.assertEqual([len(g) for g in world.goals], [2, 1, 2, 1])
        sent = [p for segment in world.goals for p in segment]
        self.assertEqual([(p[0], p[1]) for p in sent], [(p['x'], p['y']) for p in world.points])
        self.assertEqual(sent[-1][2:], (math.sin(world.points[-1]['yaw']/2),
                                       math.cos(world.points[-1]['yaw']/2)))
        self.assertEqual(world.points, entry.load_route(entry.REPO)[1])
        self.assertTrue(Path(world.tree).is_file())
        import xml.etree.ElementTree as ET
        tree = ET.parse(world.tree)
        self.assertEqual(tree.find('.//RateController').get('hz'), '0.2')
        self.assertEqual(tree.find('.//RemovePassedGoals').get('radius'), '0.20')
        self.assertEqual(tree.find('.//RemovePassedGoals').get('robot_base_frame'), 'base_footprint')
        self.assertEqual(len(tree.findall('.//FollowPath')), 1)
        self.assertTrue(world.commands)
        self.assertTrue(all(m.linear.x == m.angular.z == 0 for m in world.commands))

    def test_failure_never_resends_route_or_separate_return(self):
        world, error = self.scenario(fail_at=1)
        self.assertIn('Navigation failed', error)
        self.assertEqual(len(world.goals), 1)

    def test_segment_tree_override_reaches_navigation_action(self):
        source = entry.REPO/'src/origincar_strategy/config/lab_patrol_through_poses.xml'
        with tempfile.TemporaryDirectory() as tmp:
            paths = [Path(tmp)/f'segment-{i}.xml' for i in range(4)]
            for path in paths:
                path.write_bytes(source.read_bytes())
            seen = []
            def prepare(node, index):
                seen.append(index)
                node.behavior_tree = paths[index]
            with patch.object(entry.LabPatrol, 'prepare_segment', prepare):
                world, error = self.scenario()
            self.assertIsNone(error)
            self.assertEqual(seen, [0, 1, 2, 3])
            self.assertEqual(world.tree, str(paths[-1]))

    def test_scan_loss_cancels_and_stops_sequence(self):
        world, error = self.scenario(lose_scan_at=1)
        self.assertIn('sensor/TF loss', error)
        self.assertEqual(len(world.goals), 1)
        self.assertGreater(world.canceled, 0)
        self.assertTrue(world.commands)

    def test_late_accepted_goal_is_canceled(self):
        client = entry.LabPatrol()
        try:
            pose = PoseWithCovarianceStamped()
            pose.header.frame_id = 'map'
            pose.pose.covariance[35] = -2.5e-14
            client.receive_pose(pose)
            self.assertTrue(client.covariance_ok)
            pose.pose.covariance[35] = -0.01
            client.receive_pose(pose)
            self.assertFalse(client.covariance_ok)
            canceled = Future()
            canceled.set_result(SimpleNamespace(return_code=0))
            handle = SimpleNamespace(accepted=True, cancel_goal_async=Mock(return_value=canceled))
            accepted = Future()
            accepted.set_result(handle)
            client.stopping = True
            client.accepted(accepted)
            handle.cancel_goal_async.assert_called_once()
        finally:
            client.destroy_node()

    def test_domain_guard_and_occupancy_row_order(self):
        with patch.dict(os.environ, ROS_DOMAIN_ID='84', ROS_LOCALHOST_ONLY='1'):
            entry.validate_mode(True)
            with self.assertRaises(ValueError):
                entry.validate_mode(False)
        with patch.dict(os.environ, ROS_DOMAIN_ID='0'):
            entry.validate_mode(False)
            with self.assertRaises(ValueError):
                entry.validate_mode(True)
        image = Image.new('L', (2, 2))
        image.putdata([0, 255, 205, 0])
        data = SimpleNamespace(image=image, meta={'occupied_thresh': .65})
        self.assertEqual(entry.occupancy_cells(data), [-1, 100, 100, 0])


if __name__ == '__main__':
    unittest.main()

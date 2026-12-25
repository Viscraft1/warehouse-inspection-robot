"""Touchscreen workflow tests in isolated domain 85; all process launches are mocked."""
from concurrent.futures import Future
import os
import time
import unittest
from unittest.mock import MagicMock, patch

from PyQt5 import QtWidgets
import rclpy
from rclpy.signals import SignalHandlerOptions
import lab_panel
from lab_panel import LabPanel


class LabPanelTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if os.environ.get('ROS_DOMAIN_ID') != '85' or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
            raise RuntimeError('GUI tests must be isolated in domain 85')
        cls.app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.process_patch = patch('lab_panel.subprocess.Popen')
        self.process = self.process_patch.start()
        self.kill_patch = patch('lab_panel.os.killpg')
        self.kill = self.kill_patch.start()
        self.panel = LabPanel()
        self.panel.timer.stop()
        self.panel.cancel_clients = []
        self.panel.node.navigator.server_is_ready = MagicMock(return_value=False)

    def tearDown(self):
        self.panel.node.destroy_node()
        self.panel.deleteLater()
        self.app.processEvents()
        self.kill_patch.stop()
        self.process_patch.stop()

    @staticmethod
    def child():
        process = MagicMock(pid=999999)
        process.poll.return_value = None
        return process

    def arm(self):
        self.panel.state = 'starting'
        self.panel.start_deadline = time.monotonic()+120
        self.panel.settle_until = time.monotonic()-1
        self.panel.ready_since = time.monotonic()-11

    def test_open_displays_labmap_route_without_starting_hardware(self):
        self.assertEqual(self.panel.map.path.name, 'labmap.yaml')
        self.assertEqual(len(self.panel.points), 6)
        self.assertIsNone(self.panel.map.mask)
        self.assertEqual(self.panel.state, 'idle')
        self.assertIsNone(self.panel.task)
        self.process.assert_not_called()

    def test_lost_ros_context_does_not_keep_spinning_or_claim_stop(self):
        with patch('lab_panel.rclpy.ok', return_value=False), \
                patch('lab_panel.rclpy.spin_once') as spin, \
                patch.object(self.panel.velocity, 'publish') as publish:
            self.panel.tick()
        spin.assert_not_called()
        publish.assert_not_called()
        self.assertFalse(self.panel.timer.isActive())
        self.assertFalse(self.panel.start_button.isEnabled())
        self.assertEqual(self.panel.state, 'stopping')
        self.assertIn('无法确认停车', self.panel.message)
        self.process.assert_not_called()

    def test_stop_with_lost_context_still_interrupts_owned_patrol(self):
        self.panel.task = self.child()
        with patch('lab_panel.rclpy.ok', return_value=False), \
                patch.object(self.panel.velocity, 'publish') as publish:
            self.panel.stop('stop')
        self.kill.assert_called_once()
        publish.assert_not_called()
        self.assertTrue(self.panel.stop_latched)

    def test_faulted_panel_cannot_close_without_physical_stop_confirmation(self):
        event = MagicMock()
        with patch('lab_panel.rclpy.ok', return_value=False), \
                patch('lab_panel.QtWidgets.QMessageBox.question', return_value=QtWidgets.QMessageBox.No), \
                patch.object(self.panel.node, 'destroy_node') as destroy:
            self.panel.closeEvent(event)
        event.ignore.assert_called_once()
        event.accept.assert_not_called()
        destroy.assert_not_called()

    def test_faulted_panel_closes_without_restarting_after_confirmed_physical_stop(self):
        event = MagicMock()
        self.panel.navigation = self.child()
        with patch('lab_panel.rclpy.ok', return_value=False), \
                patch('lab_panel.QtWidgets.QMessageBox.question', return_value=QtWidgets.QMessageBox.Yes), \
                patch.object(self.panel.node, 'destroy_node') as destroy:
            self.panel.closeEvent(event)
        event.accept.assert_called_once()
        self.kill.assert_called_once()
        destroy.assert_called_once()
        self.process.assert_not_called()

    def test_qt_closes_before_ros_shutdown_on_process_signals(self):
        with patch.dict(os.environ, ROS_DOMAIN_ID='0', ROS_LOCALHOST_ONLY='0'), \
                patch('lab_panel.QtWidgets.QApplication') as app, \
                patch('lab_panel.QtCore.QLockFile') as lock, \
                patch('lab_panel.LabPanel') as panel, \
                patch('lab_panel.rclpy.init') as init, \
                patch('lab_panel.rclpy.shutdown'), \
                patch('lab_panel.QtCore.QTimer.singleShot') as defer, \
                patch('lab_panel.signal.signal') as register:
            lock.return_value.tryLock.return_value = True
            app.return_value.exec_.return_value = 0
            with self.assertRaises(SystemExit) as result:
                lab_panel.main()
            self.assertEqual(result.exception.code, 0)
            init.assert_called_once_with(signal_handler_options=SignalHandlerOptions.NO)
            self.assertEqual(len(register.call_args_list), 2)
            for call in register.call_args_list:
                call.args[1](call.args[0], None)
            panel.return_value.close.assert_not_called()
            for call in defer.call_args_list:
                self.assertEqual(call.args[0], 0)
                call.args[1]()
            self.assertEqual(panel.return_value.close.call_count, 2)
        self.process.assert_not_called()

    def test_declining_start_never_launches_anything(self):
        with patch('lab_panel.QtWidgets.QMessageBox.question', return_value=QtWidgets.QMessageBox.No):
            self.panel.start_patrol()
        self.assertEqual(self.panel.state, 'idle')
        self.process.assert_not_called()

    def test_confirmed_start_launches_lab_navigation_not_patrol_yet(self):
        with patch('lab_panel.QtWidgets.QMessageBox.question', return_value=QtWidgets.QMessageBox.Yes), \
                patch.object(self.panel, 'spawn', return_value=self.child()) as spawn:
            self.panel.start_patrol()
        self.assertEqual(self.panel.state, 'starting')
        self.assertIn('lab_navigation.launch.py', spawn.call_args.args[0])
        self.assertIn('speed:=0.24', spawn.call_args.args[0])
        self.assertIsNone(self.panel.task)

    def test_external_navigation_is_not_killed_or_reused(self):
        self.panel.node.navigator.server_is_ready.return_value = True
        with patch('lab_panel.QtWidgets.QMessageBox.question', return_value=QtWidgets.QMessageBox.Yes), \
                patch.object(self.panel, 'spawn') as spawn:
            self.panel.start_patrol()
        spawn.assert_not_called()
        self.kill.assert_not_called()
        self.assertEqual(self.panel.state, 'idle')
        self.assertIn('外部', self.panel.message)

    def test_each_start_stops_owned_navigation_before_spawning_replacement(self):
        old = self.child()
        self.panel.navigation = old
        self.panel.node.map_ok = self.panel.node.covariance_ok = True
        self.panel.node.last_scan = self.panel.node.last_odom = time.monotonic()
        with patch('lab_panel.QtWidgets.QMessageBox.question', return_value=QtWidgets.QMessageBox.Yes), \
                patch.object(self.panel, 'spawn', return_value=self.child()) as spawn, \
                patch.object(self.panel.node, 'health_errors', return_value=[]):
            self.panel.start_patrol()
            self.assertEqual(self.panel.state, 'restarting')
            self.assertTrue(self.panel.waiting_navigation_exit)
            self.kill.assert_called_once_with(old.pid, lab_panel.signal.SIGINT)
            self.panel.tick()
            spawn.assert_not_called()
            old.poll.return_value = 0
            self.panel.tick()
            spawn.assert_called_once()
        self.assertEqual(self.panel.state, 'starting')
        self.assertFalse(self.panel.waiting_navigation_exit)
        self.assertFalse(self.panel.node.map_ok)
        self.assertFalse(self.panel.node.covariance_ok)
        self.assertEqual(self.panel.node.last_scan, -float('inf'))
        self.assertEqual(self.panel.node.last_odom, -float('inf'))
        self.assertIsNone(self.panel.ready_since)
        self.assertGreater(self.panel.settle_until, time.monotonic()+11)
        self.assertIsNone(self.panel.task)

    def test_stop_while_old_navigation_exits_cancels_pending_restart(self):
        old = self.child()
        self.panel.navigation = old
        client = MagicMock()
        client.service_is_ready.return_value = True
        self.panel.cancel_clients = [client]
        with patch('lab_panel.QtWidgets.QMessageBox.question', return_value=QtWidgets.QMessageBox.Yes), \
                patch.object(self.panel, 'spawn') as spawn, \
                patch.object(self.panel.node, 'health_errors', return_value=[]):
            self.panel.start_patrol()
            self.panel.stop('stop')
            self.panel.zero_until = time.monotonic()-1
            self.panel.tick()
            self.assertEqual(self.panel.state, 'stopping')
            client.call_async.assert_not_called()
            old.poll.return_value = 0
            self.panel.tick()
            self.panel.tick()
            spawn.assert_not_called()
        self.assertEqual(self.panel.state, 'idle')
        self.assertIsNone(self.panel.task)

    def test_restart_timeout_keeps_start_locked_until_old_process_exits(self):
        self.panel.navigation = self.child()
        with patch('lab_panel.QtWidgets.QMessageBox.question', return_value=QtWidgets.QMessageBox.Yes), \
                patch.object(self.panel, 'spawn') as spawn, \
                patch.object(self.panel.node, 'health_errors', return_value=[]):
            self.panel.start_patrol()
            self.panel.restart_deadline = time.monotonic()-1
            self.panel.tick()
            self.panel.zero_until = time.monotonic()-1
            self.panel.tick()
            spawn.assert_not_called()
        self.assertEqual(self.panel.state, 'stopping')
        self.assertTrue(self.panel.waiting_navigation_exit)
        self.assertFalse(self.panel.start_button.isEnabled())

    def test_moving_car_cannot_restart_navigation(self):
        self.panel.node.last_odom = time.monotonic()
        self.panel.node.speed = [.10, 0.]
        with patch('lab_panel.QtWidgets.QMessageBox.question') as dialog, \
                patch.object(self.panel, 'spawn') as spawn:
            self.panel.start_patrol()
        dialog.assert_not_called()
        spawn.assert_not_called()
        self.kill.assert_not_called()
        self.assertEqual(self.panel.state, 'idle')

    def test_restart_waits_for_fresh_odometry_instead_of_using_old_speed(self):
        self.arm()
        self.panel.node.last_odom = -float('inf')
        self.panel.node.speed = [.10, 0.]
        with patch.object(self.panel.node, 'health_errors', return_value=['odometry']), \
                patch.object(self.panel, 'spawn') as spawn:
            self.panel.tick()
        self.assertEqual(self.panel.state, 'starting')
        spawn.assert_not_called()

    def test_fresh_motion_during_calibration_aborts_before_patrol(self):
        self.arm()
        self.panel.node.last_odom = time.monotonic()
        self.panel.node.speed = [.10, 0.]
        with patch.object(self.panel.node, 'health_errors', return_value=[]), \
                patch.object(self.panel, 'spawn') as spawn:
            self.panel.tick()
        self.assertEqual(self.panel.state, 'stopping')
        spawn.assert_not_called()

    def test_ready_countdown_launches_shared_cli_exactly_once(self):
        self.arm()
        with patch.object(self.panel.node, 'health_errors', return_value=[]), \
                patch.object(self.panel, 'spawn', return_value=self.child()) as spawn:
            self.panel.tick()
            self.panel.tick()
            self.panel.start_patrol()
        spawn.assert_called_once()
        self.assertEqual(spawn.call_args.args[0],
                         ['ros2', 'run', 'origincar_strategy', 'lab_patrol', '--execute'])
        self.assertEqual(self.panel.state, 'running')

    def test_countdown_does_not_skip_visual_check_window(self):
        self.arm()
        self.panel.ready_since = None
        with patch.object(self.panel.node, 'health_errors', return_value=[]), \
                patch.object(self.panel, 'spawn') as spawn:
            self.panel.tick()
        spawn.assert_not_called()
        self.assertGreater(self.panel.settle_until, time.monotonic()+9)

    def test_stop_during_startup_never_launches_patrol(self):
        self.arm()
        self.panel.stop('stop')
        with patch.object(self.panel.node, 'health_errors', return_value=[]), \
                patch.object(self.panel, 'spawn') as spawn:
            self.panel.tick()
        spawn.assert_not_called()
        self.assertEqual(self.panel.state, 'stopping')

    def test_startup_failure_or_timeout_never_authorizes_motion(self):
        self.arm()
        with patch.object(self.panel.node, 'health_errors', return_value=['scan']), \
                patch.object(self.panel, 'spawn') as spawn:
            self.panel.tick()
            self.panel.start_deadline = time.monotonic()-1
            self.panel.tick()
        spawn.assert_not_called()
        self.assertEqual(self.panel.state, 'stopping')

    def test_sensor_loss_interrupts_cli_and_latches_stop(self):
        self.panel.state = 'running'
        self.panel.task = self.child()
        with patch.object(self.panel.node, 'health_errors', return_value=['scan']):
            self.panel.tick()
        self.kill.assert_called_once()
        self.assertEqual(self.panel.state, 'stopping')
        self.assertTrue(self.panel.stop_latched)

    def test_unconfirmed_cancellation_keeps_start_locked(self):
        self.panel.stop('stop')
        self.panel.zero_until = time.monotonic()-1
        failed = Future()
        failed.set_exception(RuntimeError('cancel failed'))
        self.panel.cancel_futures = [failed]
        with patch.object(self.panel.node, 'health_errors', return_value=[]):
            self.panel.tick()
        self.assertEqual(self.panel.state, 'stopping')
        self.assertFalse(self.panel.start_button.isEnabled())

    def test_other_active_goal_blocks_start(self):
        self.panel.active_goals['navigate_to_pose'] = True
        with patch('lab_panel.QtWidgets.QMessageBox.question') as dialog:
            self.panel.start_patrol()
        dialog.assert_not_called()
        self.process.assert_not_called()

    def test_stale_odometry_cannot_confirm_stop_after_authorized_motion(self):
        self.panel.require_odom_stop = True
        self.panel.stop('stop')
        self.panel.zero_until = time.monotonic()-1
        with patch.object(self.panel.node, 'health_errors', return_value=[]):
            self.panel.tick()
            self.assertEqual(self.panel.state, 'stopping')
            self.panel.node.last_odom = time.monotonic()
            self.panel.tick()
        self.assertEqual(self.panel.state, 'idle')

    def test_isolated_test_domain_cannot_launch_hardware(self):
        with self.assertRaises(RuntimeError):
            self.panel.spawn(['ros2', 'launch', 'origincar_bringup', 'lab_navigation.launch.py'], '/tmp/unused')
        self.process.assert_not_called()


if __name__ == '__main__':
    unittest.main()

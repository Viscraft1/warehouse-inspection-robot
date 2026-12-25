"""GUI tests use isolated ROS domain 85, never the real robot domain."""
from concurrent.futures import Future
import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import MagicMock, patch

from PyQt5 import QtWidgets
import rclpy
from panel import Panel
from test_mission import fixture


class PanelTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if os.environ.get('ROS_DOMAIN_ID') != '85' or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
            raise RuntimeError('GUI tests must be isolated in local domain 85')
        cls.app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.panel = Panel(fixture(self.tmp.name), Path(self.tmp.name)/'patrol.yaml')
        self.panel.timer.stop()

    def tearDown(self):
        self.panel.node.destroy_node()
        self.panel.deleteLater()
        self.app.processEvents()
        self.tmp.cleanup()

    def test_unready_start_does_not_send_goal_or_launch_hardware(self):
        with patch('panel.subprocess.Popen') as process:
            self.panel.navigator = MagicMock()
            self.panel.navigator.server_is_ready.return_value = False
            self.panel.tick()
            self.assertFalse(self.panel.start_button.isEnabled())
            self.panel.start_patrol()
            self.panel.navigator.send_goal_async.assert_not_called()
            process.assert_not_called()
            self.assertTrue(self.panel.stop_button.isEnabled())

    def test_stop_cancels_goal_accepted_after_stop(self):
        future = Future()
        navigator = MagicMock()
        navigator.send_goal_async.return_value = future
        self.panel.navigator = navigator
        point = dict(x=2., y=2., yaw=0.)
        self.panel.send_point(*self.panel.patrol.start([point]))
        self.panel.stop('stop test')
        self.assertIs(self.panel.goal_future, future)
        handle = MagicMock(accepted=True)
        future.set_result(handle)
        handle.cancel_goal_async.assert_called_once()
        handle.get_result_async.assert_not_called()
        self.assertIsNone(self.panel.goal_future)
        self.assertTrue(self.panel.stop_latched)
        self.assertFalse(self.panel.patrol.running)

    def test_two_taps_add_a_point_without_any_motion(self):
        self.panel.navigator = MagicMock()
        self.panel.set_mode('point')
        self.panel.tap_map(*self.panel.map.pixel(2., 2.))
        self.panel.tap_map(*self.panel.map.pixel(3., 2.))
        self.assertEqual(self.panel.points, [dict(x=2., y=2., yaw=0.)])
        self.assertTrue(self.panel.save())
        self.panel.navigator.send_goal_async.assert_not_called()

    def test_failed_cancel_does_not_unlock_start(self):
        self.panel.navigator = MagicMock()
        self.panel.cancel_future = Future()
        self.panel.cancel_future.set_exception(RuntimeError('cancel transport failed'))
        self.assertFalse(self.panel.cancellation_confirmed())
        self.panel.confirm_pose.setChecked(True)
        with patch.object(self.panel, 'readiness', return_value={'ready': True}):
            self.panel.start_patrol()
        self.panel.navigator.send_goal_async.assert_not_called()


if __name__ == '__main__':
    unittest.main()

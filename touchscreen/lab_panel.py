"""Fixed labmap touchscreen. Opening the panel never starts hardware or motion."""
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

from PyQt5 import QtCore, QtGui, QtWidgets
import rclpy
from rclpy.signals import SignalHandlerOptions
from action_msgs.msg import GoalStatusArray
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import Twist
from rclpy.qos import QoSProfile, DurabilityPolicy

from mission import REPO
from panel import MapView
sys.path.insert(0, str(REPO/'src/origincar_strategy/scripts'))
from lab_patrol import LabPatrol


class LabPanel(QtWidgets.QWidget):
    def __init__(self):
        super().__init__()
        self.node = LabPatrol(node_name='digua_lab_touchscreen')
        self.map, self.points = self.node.map_data, self.node.points
        self.navigation = self.task = None
        self.state = 'idle'
        self.message = '请放到绿色起点并保持相同朝向；点击开始后将自动启动并巡检。'
        self.settle_until = self.start_deadline = self.zero_until = 0.
        self.restart_deadline = 0.
        self.waiting_navigation_exit = False
        self.ready_since = None
        self.stop_latched = False
        self.require_odom_stop = False
        self.cancel_futures = []
        self.active_goals = {}
        self.task_log_offset = 0
        self.last_draw = 0.
        self.velocity = self.node.create_publisher(Twist, '/cmd_vel', 10)
        durable = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status_subscriptions, self.cancel_clients = [], []
        for action in ('navigate_to_pose', 'navigate_through_poses'):
            self.active_goals[action] = False
            self.status_subscriptions.append(self.node.create_subscription(GoalStatusArray,
                f'/{action}/_action/status', lambda msg, name=action: self.receive_status(name, msg), durable))
            self.cancel_clients.append(self.node.create_client(CancelGoal, f'/{action}/_action/cancel_goal'))
        self.build_ui()
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.start(50)

    def build_ui(self):
        self.setWindowTitle('labmap 实验室巡检')
        self.resize(1024, 600)
        self.setStyleSheet('''QWidget {background:#102033;color:#eef5ff;font-family:"Noto Sans CJK SC";font-size:17px;}
            QPushButton {background:#23425e;border:1px solid #476681;border-radius:8px;min-height:48px;}
            QPushButton:pressed {background:#3c708e;} QPushButton:disabled {color:#778898;}
            QMessageBox QPushButton {min-width:120px;min-height:55px;}''')
        outer = QtWidgets.QVBoxLayout(self)
        title = QtWidgets.QLabel('实验室巡检  /  labmap  /  实车')
        title.setStyleSheet('font-size:25px;font-weight:bold;')
        outer.addWidget(title)
        row = QtWidgets.QHBoxLayout()
        outer.addLayout(row, 1)
        left = QtWidgets.QVBoxLayout()
        row.addLayout(left, 1)
        self.scene = QtWidgets.QGraphicsScene(self)
        self.view = MapView(self.scene)
        self.view.setSceneRect(0, 0, *self.map.image.size)
        self.pixmap = QtGui.QPixmap.fromImage(QtGui.QImage(self.map.image.tobytes(),
            self.map.image.width, self.map.image.height, self.map.image.width,
            QtGui.QImage.Format_Grayscale8).copy())
        left.addWidget(self.view, 1)
        zoom = QtWidgets.QHBoxLayout()
        for text, action in [('放大', lambda: self.view.scale(1.4, 1.4)),
                             ('缩小', lambda: self.view.scale(1/1.4, 1/1.4)), ('全图', self.fit_map)]:
            button = QtWidgets.QPushButton(text)
            button.clicked.connect(action)
            zoom.addWidget(button)
        left.addLayout(zoom)
        side = QtWidgets.QVBoxLayout()
        row.addLayout(side)
        self.health = QtWidgets.QLabel()
        self.health.setFixedWidth(290)
        self.health.setWordWrap(True)
        side.addWidget(self.health)
        self.start_button = QtWidgets.QPushButton('开始巡检')
        self.start_button.setStyleSheet('background:#147859;font-size:25px;min-height:68px;')
        self.start_button.clicked.connect(self.start_patrol)
        side.addWidget(self.start_button)
        self.stop_button = QtWidgets.QPushButton('停止任务')
        self.stop_button.setStyleSheet('background:#ad303c;font-size:25px;min-height:75px;')
        self.stop_button.clicked.connect(lambda: self.stop('已请求停止；请确认车轮停稳。'))
        side.addWidget(self.stop_button)
        side.addWidget(QtWidgets.QLabel('固定路线：1 → 2 → 3 → 4 → 5\n自动返程，恢复起点朝向停车\n默认速度上限：0.24 m/s'))
        side.addStretch()
        close = QtWidgets.QPushButton('关闭面板')
        close.clicked.connect(self.close)
        side.addWidget(close)
        self.notice = QtWidgets.QLabel(self.message)
        self.notice.setWordWrap(True)
        self.notice.setMinimumHeight(50)
        outer.addWidget(self.notice)
        footer = QtWidgets.QLabel('绿色：保存起点  蓝色：巡检点  橙色：定位车位  红色：激光  |  软件停止不能代替物理急停')
        footer.setStyleSheet('font-size:14px;')
        outer.addWidget(footer)
        self.draw_map()
        QtCore.QTimer.singleShot(100, self.fit_map)

    def fit_map(self):
        self.view.fitInView(self.view.sceneRect(), QtCore.Qt.KeepAspectRatio)

    def receive_status(self, name, message):
        self.active_goals[name] = any(item.status in (1, 2, 3) for item in message.status_list)

    def spawn(self, command, log_path):
        if os.environ.get('ROS_DOMAIN_ID') != '0' or os.environ.get('ROS_LOCALHOST_ONLY') != '0':
            raise RuntimeError('实车面板仅允许通信域 0；隔离测试不能启动硬件。')
        env = dict(os.environ, PYTHONUNBUFFERED='1')
        with open(log_path, 'wb') as log:
            return subprocess.Popen(command, stdin=subprocess.DEVNULL, stdout=log,
                stderr=subprocess.STDOUT, start_new_session=True, env=env)

    def prepare_navigation(self):
        if self.navigation is not None and self.navigation.poll() is None:
            self.stop_latched = True
            self.velocity.publish(Twist())
            try:
                os.killpg(self.navigation.pid, signal.SIGINT)
            except ProcessLookupError:
                pass
            self.waiting_navigation_exit = True
            self.state = 'restarting'
            self.restart_deadline = time.monotonic()+30.
            self.message = '正在关闭旧导航；确认全部退出后重新启动，请保持小车静止。'
            return
        self.navigation = None
        if (self.node.navigator.server_is_ready() or
                time.monotonic()-max(self.node.last_scan, self.node.last_odom) < 2.):
            raise RuntimeError('检测到外部导航/传感器；请先关闭外部程序，再由面板重新启动。')
        self.launch_navigation()

    def launch_navigation(self):
        # Old localization must not satisfy the new startup's readiness checks.
        self.node.buffer.clear()
        self.node.last_scan = self.node.last_odom = -math.inf
        self.node.map_ok = self.node.covariance_ok = False
        self.node.scan = None
        self.navigation = self.spawn(['ros2', 'launch', 'origincar_bringup',
            'lab_navigation.launch.py', 'speed:=0.24'], '/tmp/digua-touch-navigation.log')
        self.waiting_navigation_exit = False
        self.stop_latched = False
        self.state = 'starting'
        self.ready_since = None
        self.settle_until = time.monotonic()+12.
        self.start_deadline = time.monotonic()+120.
        self.message = '新导航启动中：请保持小车静止，正在重新校零和初始化保存的起点。'

    def start_patrol(self):
        if self.state != 'idle' or self.task is not None or any(self.active_goals.values()):
            self.message = '已有任务或停止尚未确认，不能重复启动。'
            return
        if time.monotonic()-self.node.last_odom < 2. and any(
                abs(v) > limit for v, limit in zip(self.node.speed, (.03, .08))):
            self.message = '小车尚未停稳，请先停车，不能重启导航或开始巡检。'
            return
        answer = QtWidgets.QMessageBox.question(self, '确认开始实车巡检',
            '请确认：车已放在保存的起点且朝向一致，通道无人，能随时物理停车。\n'
            '每次先关闭旧导航并重新启动、静止校零，再执行五点巡检及返程，速度上限 0.24 m/s。',
            QtWidgets.QMessageBox.Yes | QtWidgets.QMessageBox.No, QtWidgets.QMessageBox.No)
        if answer != QtWidgets.QMessageBox.Yes:
            return
        try:
            self.prepare_navigation()
        except (OSError, RuntimeError) as error:
            self.message = '无法启动：'+str(error)
            return

    def launch_patrol(self):
        self.task = self.spawn(['ros2', 'run', 'origincar_strategy', 'lab_patrol', '--execute'],
                               '/tmp/digua-touch-patrol.log')
        self.require_odom_stop = True
        self.task_log_offset = 0
        self.state = 'running'
        self.message = '正在检查起点和导航状态；全部通过后自动巡检。'

    def read_task_log(self):
        path = Path('/tmp/digua-touch-patrol.log')
        try:
            with path.open(encoding='utf-8', errors='replace') as stream:
                stream.seek(self.task_log_offset)
                lines = stream.read().splitlines()
                self.task_log_offset = stream.tell()
            if lines:
                self.message = lines[-1][-240:]
        except OSError:
            pass

    def cancellation_confirmed(self):
        return all(f.done() and f.exception() is None and f.result() is not None
                   and f.result().return_code == 0 for f in self.cancel_futures)

    def stop(self, message):
        restarting = self.state == 'restarting'
        self.state = 'stopping'
        self.stop_latched = True
        self.require_odom_stop = self.require_odom_stop or any(self.active_goals.values())
        self.zero_until = time.monotonic()+2.
        self.message = message
        if self.task is not None and self.task.poll() is None:
            try:
                os.killpg(self.task.pid, signal.SIGINT)
            except ProcessLookupError:
                pass
        if not rclpy.ok():
            self.message = 'ROS通信已失效，无法确认停车。请先物理停车；面板需重新打开。'
            self.health.setText('状态：通信失效 / 无法确认停车')
            self.notice.setText(self.message)
            self.start_button.setEnabled(False)
            self.timer.stop()
            return
        self.node.get_logger().warn('STOP REQUESTED: '+message)
        if restarting and self.task is None and not any(self.active_goals.values()) and not self.require_odom_stop:
            # No motion was authorized; wait for old process exit, not a disappearing cancel service.
            self.cancel_futures = []
        else:
            self.cancel_futures = [c.call_async(CancelGoal.Request()) for c in self.cancel_clients
                                   if c.service_is_ready()]
        self.velocity.publish(Twist())

    def tick(self):
        if not rclpy.ok():
            self.stop('ROS通信失效')
            return
        for _ in range(8):
            rclpy.spin_once(self.node, timeout_sec=0)
        now = time.monotonic()
        errors = self.node.health_errors()
        labels = {'scan': '雷达', 'odometry': '里程计', 'labmap content': '地图',
                  'AMCL covariance': '定位置信度', 'map/base TF': '车体坐标',
                  'map/laser TF': '雷达坐标', 'navigation action': '导航接口'}
        error_text = '、'.join(labels.get(k, k) for k in errors)
        if self.stop_latched:
            self.velocity.publish(Twist())
        if self.navigation is not None and self.navigation.poll() is not None:
            self.navigation = None
            self.waiting_navigation_exit = False
            if self.state in ('starting', 'running'):
                self.stop('导航退出，已中止；请检查 /tmp/digua-touch-navigation.log')
        if self.task is not None:
            self.read_task_log()
            code = self.task.poll()
            if code is not None:
                self.task = None
                if self.state != 'stopping':
                    self.stop('巡检完成，已返回起点停车。' if code == 0 else
                              '巡检中止：'+self.message)
        if self.state == 'restarting':
            if now >= self.restart_deadline:
                self.stop('旧导航退出超时，未启动新导航；请检查设备并保持停车。')
            elif self.navigation is None:
                try:
                    self.launch_navigation()
                except (OSError, RuntimeError) as error:
                    self.stop('重启导航失败：'+str(error))
        elif self.state == 'starting':
            if any(self.active_goals.values()):
                self.stop('发现其他导航任务，已停止自动启动；请先确认车轮停稳。')
            elif now-self.node.last_odom < 2. and any(
                    abs(v) > limit for v, limit in zip(self.node.speed, (.03, .08))):
                self.stop('校零期间小车未停稳，已中止；请停车后重启导航。')
            elif now >= self.start_deadline:
                self.stop('启动超时：'+error_text+'；未发巡检目标。')
            elif errors:
                self.ready_since = None
                self.message = '等待导航 / 定位就绪，请保持静止：'+error_text
            else:
                if self.ready_since is None:
                    self.ready_since = now
                    self.settle_until = max(self.settle_until, now+10.)
                if now < self.settle_until:
                    self.message = f'设备已连接，{math.ceil(self.settle_until-now)} 秒后自动检查并巡检；请核对红色激光贴图，不符立即停止。'
                else:
                    try:
                        self.launch_patrol()
                    except (OSError, RuntimeError) as error:
                        self.stop('无法开始巡检：'+str(error))
        elif self.state == 'running' and errors:
            self.stop('传感器、定位或导航异常，已中止：'+error_text)
        if (self.state == 'stopping' and self.task is None and self.cancellation_confirmed()
                and not self.waiting_navigation_exit
                and not any(self.active_goals.values())
                and (not self.require_odom_stop or now-self.node.last_odom < 2.)
                and now >= self.zero_until and all(abs(v) <= limit for v, limit in zip(self.node.speed, (.03, .08)))):
            self.state = 'idle'
            self.require_odom_stop = False
        state_text = {'idle': '待命', 'restarting': '重启 / 等待旧导航退出', 'starting': '启动 / 校零中',
                      'running': '检查 / 巡检中', 'stopping': '停止锁定中'}[self.state]
        self.health.setText(f'状态：{state_text}\n地图：labmap\n'+
            ('等待：'+error_text if errors else '传感器 / 地图 / 定位已连接'))
        self.start_button.setEnabled(self.state == 'idle' and not any(self.active_goals.values()))
        self.notice.setText(self.message)
        if now-self.last_draw > .5:
            self.draw_map()
            self.last_draw = now

    def draw_pose(self, x, y, yaw, color, label):
        px, py = self.map.pixel(x, y)
        pen = QtGui.QPen(QtGui.QColor(color), 3)
        self.scene.addEllipse(px-5, py-5, 10, 10, pen, QtGui.QBrush(QtGui.QColor(color)))
        self.scene.addLine(px, py, px+20*math.cos(yaw), py-20*math.sin(yaw), pen)
        text = self.scene.addSimpleText(label, QtGui.QFont('Noto Sans CJK SC', 12))
        text.setBrush(QtGui.QColor(color))
        text.setPos(px+7, py-20)

    def draw_map(self):
        self.scene.clear()
        self.scene.addPixmap(self.pixmap)
        for i, point in enumerate(self.points):
            self.draw_pose(point['x'], point['y'], point['yaw'], '#15834c' if i == 5 else '#1674d8',
                           '起点' if i == 5 else str(i+1))
        robot = self.node.pose()
        if robot:
            self.draw_pose(*robot, '#ef7e20', '车')
        scan = self.node.scan
        laser = self.node.pose(scan.header.frame_id) if scan else None
        if laser and time.monotonic()-self.node.last_scan < 2.:
            x, y, yaw = laser
            pen = QtGui.QPen(QtGui.QColor('#e83d36'), 2)
            for i in range(0, len(scan.ranges), 5):
                distance = scan.ranges[i]
                if math.isfinite(distance) and scan.range_min < distance < scan.range_max:
                    angle = yaw+scan.angle_min+i*scan.angle_increment
                    px, py = self.map.pixel(x+distance*math.cos(angle), y+distance*math.sin(angle))
                    self.scene.addLine(px, py, px+.5, py+.5, pen)

    def closeEvent(self, event):
        if not rclpy.ok():
            answer = QtWidgets.QMessageBox.question(self, '通信失效，先物理停车',
                '软件无法确认停车。只有使用实体急停或断电，并确认车轮停稳后，才能关闭面板。\n'
                '是否已完成物理停车，关闭面板？',
                QtWidgets.QMessageBox.Yes | QtWidgets.QMessageBox.No, QtWidgets.QMessageBox.No)
            if answer != QtWidgets.QMessageBox.Yes:
                event.ignore()
                return
            for child in (self.task, self.navigation):
                if child is not None and child.poll() is None:
                    try:
                        os.killpg(child.pid, signal.SIGINT)
                    except ProcessLookupError:
                        pass
            self.timer.stop()
            self.node.destroy_node()
            event.accept()
            return
        if self.state in ('restarting', 'starting', 'running') or any(self.active_goals.values()):
            self.stop('正在停止任务；确认车轮停稳后再次关闭。')
            event.ignore()
            return
        if self.state == 'stopping' or self.task is not None:
            self.message = '停止尚未确认，请先物理停车；停止锁定期间不能关闭。'
            event.ignore()
            return
        if self.navigation is not None and self.navigation.poll() is None:
            try:
                os.killpg(self.navigation.pid, signal.SIGINT)
            except ProcessLookupError:
                pass
        self.timer.stop()
        self.node.destroy_node()
        event.accept()


def main():
    if os.environ.get('ROS_DOMAIN_ID') != '0' or os.environ.get('ROS_LOCALHOST_ONLY') != '0':
        raise SystemExit('Use touchscreen/start.sh (physical LAN domain 0)')
    app = QtWidgets.QApplication(sys.argv)
    lock = QtCore.QLockFile('/tmp/digua-touchscreen-0.lock')
    if not lock.tryLock(0):
        raise SystemExit('Touchscreen panel is already running')
    # Qt owns shutdown; ROS signal handlers otherwise leave a live window with a dead context.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    panel = LabPanel()
    def shutdown_panel(_signum, _frame):
        QtCore.QTimer.singleShot(0, panel.close)
    signal.signal(signal.SIGINT, shutdown_panel)
    signal.signal(signal.SIGTERM, shutdown_panel)
    panel.showFullScreen()
    result = app.exec_()
    if rclpy.ok():
        rclpy.shutdown()
    sys.exit(result)


if __name__ == '__main__':
    main()

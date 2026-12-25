"""Local, touch-friendly ROS 2 patrol panel. Opening it never starts hardware."""
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import yaml

from PyQt5 import QtCore, QtGui, QtWidgets
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from nav2_msgs.action import NavigateToPose
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

from mission import Patrol, PatrolMap, REPO

MAP = REPO/'maps/real/map_20261016_154335.yaml'
ROUTE = REPO/'touchscreen/patrol_points.yaml'


class MapView(QtWidgets.QGraphicsView):
    tapped = QtCore.pyqtSignal(float, float)

    def mouseReleaseEvent(self, event):
        if event.button() == QtCore.Qt.LeftButton:
            point = self.mapToScene(event.pos())
            self.tapped.emit(point.x(), point.y())
        super().mouseReleaseEvent(event)


class Panel(QtWidgets.QWidget):
    def __init__(self, map_path=MAP, route_path=ROUTE):
        super().__init__()
        self.map = PatrolMap(map_path)
        self.route_path = Path(route_path)
        self.points = []
        self.patrol = Patrol()
        self.child = None
        self.goal_handle = None
        self.goal_future = None
        self.last_scan = self.last_odom = 0.
        self.scan = None
        self.odom_speed = [0., 0.]
        self.map_ok = False
        self.covariance_ok = False
        self.mode = None
        self.anchor = None
        self.zero_until = 0.
        self.stop_latched = False
        self.cancel_future = None
        self.last_draw = 0.
        self.message = '先添加巡检点；实车准备好后再启动导航。'
        try:
            self.points = self.map.load(self.route_path)
        except (ValueError, KeyError, OSError, yaml.YAMLError) as error:
            self.message = str(error)
        self.node = rclpy.create_node('digua_touchscreen')
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self.node)
        self.navigator = ActionClient(self.node, NavigateToPose, '/navigate_to_pose')
        self.cancel_all = self.node.create_client(CancelGoal, '/navigate_to_pose/_action/cancel_goal')
        self.velocity = self.node.create_publisher(Twist, '/cmd_vel', 1)
        self.initial_pose = self.node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 1)
        durable = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.subscriptions = [
            self.node.create_subscription(LaserScan, '/scan', self.receive_scan, qos_profile_sensor_data),
            self.node.create_subscription(Odometry, '/odom', self.receive_odom, qos_profile_sensor_data),
            self.node.create_subscription(OccupancyGrid, '/map', self.receive_map, durable),
            self.node.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.receive_pose, durable),
        ]
        self.build_ui()
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.start(50)

    def build_ui(self):
        self.setWindowTitle('仓库巡检机器人 · 触控面板')
        self.resize(1024, 600)
        self.setStyleSheet('''QWidget {background:#102033;color:#eef5ff;font-family:"Noto Sans CJK SC";font-size:16px;}
            QPushButton {background:#23425e;border:1px solid #476681;border-radius:8px;min-height:42px;}
            QPushButton:pressed {background:#3c708e;} QPushButton:disabled {background:#26333f;color:#778898;}
            QCheckBox {font-size:14px;} QCheckBox::indicator {width:25px;height:25px;}
            QMessageBox QPushButton {min-width:120px;min-height:52px;}''')
        outer = QtWidgets.QVBoxLayout(self)
        title = QtWidgets.QLabel('仓库巡检  /  实车模式')
        title.setStyleSheet('font-size:24px;font-weight:bold;')
        outer.addWidget(title)
        row = QtWidgets.QHBoxLayout()
        outer.addLayout(row, 1)
        left = QtWidgets.QVBoxLayout()
        self.scene = QtWidgets.QGraphicsScene(self)
        self.view = MapView(self.scene)
        self.view.setBackgroundBrush(QtGui.QColor('#53616a'))
        self.view.tapped.connect(self.tap_map)
        self.view.setSceneRect(0, 0, self.map.image.width, self.map.image.height)
        self.view.setHorizontalScrollBarPolicy(QtCore.Qt.ScrollBarAsNeeded)
        self.view.setVerticalScrollBarPolicy(QtCore.Qt.ScrollBarAsNeeded)
        self.pixmap = QtGui.QPixmap.fromImage(QtGui.QImage(self.map.image.tobytes(),
            self.map.image.width, self.map.image.height, self.map.image.width,
            QtGui.QImage.Format_Grayscale8).copy())
        self.mask_pixmap = None
        if self.map.mask:
            rgba = self.map.mask.convert('RGBA')
            rgba.putdata([(215, 70, 180, 115) if v < 128 else (0, 0, 0, 0)
                          for v in self.map.mask.getdata()])
            self.mask_pixmap = QtGui.QPixmap.fromImage(QtGui.QImage(rgba.tobytes(),
                rgba.width, rgba.height, rgba.width*4, QtGui.QImage.Format_RGBA8888).copy())
        left.addWidget(self.view, 1)
        zoom = QtWidgets.QHBoxLayout()
        for label, action in [('放大', lambda: self.view.scale(1.4, 1.4)),
                              ('缩小', lambda: self.view.scale(1/1.4, 1/1.4)),
                              ('全图', self.fit_map)]:
            button = QtWidgets.QPushButton(label)
            button.clicked.connect(action)
            zoom.addWidget(button)
        left.addLayout(zoom)
        row.addLayout(left, 1)
        side = QtWidgets.QVBoxLayout()
        row.addLayout(side)
        self.health = QtWidgets.QLabel()
        self.health.setFixedWidth(270)
        self.health.setWordWrap(True)
        side.addWidget(self.health)
        self.prepare_button = QtWidgets.QPushButton('① 启动导航系统')
        self.prepare_button.clicked.connect(self.prepare_navigation)
        side.addWidget(self.prepare_button)
        self.edit_buttons = []
        for label, action in [('② 设置小车位置', lambda: self.set_mode('pose')),
                              ('③ 添加巡检点', lambda: self.set_mode('point'))]:
            button = QtWidgets.QPushButton(label)
            button.clicked.connect(action)
            self.edit_buttons.append(button)
            side.addWidget(button)
        buttons = QtWidgets.QHBoxLayout()
        for label, action in [('撤销末点', self.undo), ('保存路线', self.save)]:
            button = QtWidgets.QPushButton(label)
            button.clicked.connect(action)
            self.edit_buttons.append(button)
            buttons.addWidget(button)
        side.addLayout(buttons)
        self.confirm_pose = QtWidgets.QCheckBox('已核对定位、朝向与实物一致')
        side.addWidget(self.confirm_pose)
        self.start_button = QtWidgets.QPushButton('开始巡检')
        self.start_button.setMinimumHeight(54)
        self.start_button.setStyleSheet('background:#147859;font-size:22px;')
        self.start_button.clicked.connect(self.start_patrol)
        side.addWidget(self.start_button)
        self.stop_button = QtWidgets.QPushButton('停止任务')
        self.stop_button.setMinimumHeight(62)
        self.stop_button.setStyleSheet('background:#ad303c;font-size:25px;font-weight:bold;')
        self.stop_button.clicked.connect(lambda: self.stop('已发送停止；请确认车轮停稳。'))
        side.addWidget(self.stop_button)
        side.addStretch()
        close = QtWidgets.QPushButton('关闭面板')
        close.clicked.connect(self.close)
        side.addWidget(close)
        self.notice = QtWidgets.QLabel(self.message)
        self.notice.setWordWrap(True)
        self.notice.setMinimumHeight(46)
        outer.addWidget(self.notice)
        outer.addWidget(QtWidgets.QLabel('新地图：20261016_154335  ·  实车上限 0.12m/s  ·  软件停止不能代替物理急停'))
        QtCore.QTimer.singleShot(100, self.fit_map)

    def fit_map(self):
        self.view.fitInView(self.view.sceneRect(), QtCore.Qt.KeepAspectRatio)

    def receive_scan(self, msg):
        self.last_scan, self.scan = time.monotonic(), msg

    def receive_odom(self, msg):
        self.last_odom = time.monotonic()
        self.odom_speed = [msg.twist.twist.linear.x, msg.twist.twist.angular.z]

    def receive_map(self, msg):
        meta = msg.info
        self.map_ok = (meta.width == self.map.image.width and meta.height == self.map.image.height
            and abs(meta.resolution-self.map.meta['resolution']) < 1e-6
            and abs(meta.origin.position.x-self.map.meta['origin'][0]) < 1e-5
            and abs(meta.origin.position.y-self.map.meta['origin'][1]) < 1e-5
            and abs(meta.origin.orientation.w-1.) < 1e-5)
        if self.map_ok:
            expected = [100 if 1-p/255 > self.map.meta['occupied_thresh']
                        else (0 if 1-p/255 < .196 else -1) for p in self.map.image.getdata()]
            self.map_ok = list(msg.data) == expected

    def receive_pose(self, msg):
        values = [msg.pose.covariance[i] for i in (0, 7, 35)]
        self.covariance_ok = all(math.isfinite(v) and 0 <= v <= .25 for v in values)

    def transform(self, frame):
        try:
            msg = self.buffer.lookup_transform('map', frame, rclpy.time.Time())
            age = (self.node.get_clock().now()-rclpy.time.Time.from_msg(msg.header.stamp)).nanoseconds/1e9
            if not -.5 <= age <= 2.:
                return None
            q = msg.transform.rotation
            t = msg.transform.translation
            return t.x, t.y, math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        except Exception:
            return None

    def readiness(self):
        now = time.monotonic()
        return {'雷达': now-self.last_scan < 2., '里程计': now-self.last_odom < 2.,
                '新地图': self.map_ok, '定位': self.covariance_ok and self.transform('base_footprint') is not None,
                '导航': self.navigator.server_is_ready()}

    def cancellation_confirmed(self):
        future = self.cancel_future
        return (future is None or (future.done() and future.exception() is None
                and future.result() is not None and future.result().return_code == 0))

    def tick(self):
        for _ in range(8):
            rclpy.spin_once(self.node, timeout_sec=0)
        now = time.monotonic()
        ready = self.readiness()
        if self.patrol.running and not all(ready.values()):
            self.stop('传感器、定位或导航失联，已取消任务。')
        if self.stop_latched:
            self.velocity.publish(Twist())
        if self.child and self.child.poll() is not None:
            self.child = None
            self.message = '导航进程已退出；请检查 /tmp/digua-touch-navigation.log'
        self.health.setText('  '.join(k+(' ✓' if v else ' ×') for k, v in ready.items())
                            + '\n巡检点：'+str(len(self.points))
                            + (f'  执行中 {self.patrol.index+1}/{len(self.patrol.points)}' if self.patrol.running else '  待命'))
        self.start_button.setEnabled(all(ready.values()) and bool(self.points) and not self.patrol.running
            and self.confirm_pose.isChecked() and now >= self.zero_until
            and self.goal_future is None
            and self.cancellation_confirmed())
        self.prepare_button.setEnabled(not self.child and not ready['导航'] and not self.patrol.running)
        for button in self.edit_buttons:
            button.setEnabled(not self.patrol.running)
        self.confirm_pose.setEnabled(not self.patrol.running)
        self.notice.setText(self.message)
        if now-self.last_draw > .5:
            self.draw_map()
            self.last_draw = now

    def draw_map(self):
        self.scene.clear()
        self.scene.addPixmap(self.pixmap)
        if self.mask_pixmap:
            self.scene.addPixmap(self.mask_pixmap)
        for i, p in enumerate(self.points):
            self.draw_pose(p['x'], p['y'], p['yaw'], '#1674d8', str(i+1))
        robot = self.transform('base_footprint')
        if robot:
            self.draw_pose(*robot, '#ef7e20', '车')
        if self.anchor:
            px, py = self.map.pixel(*self.anchor)
            self.scene.addEllipse(px-6, py-6, 12, 12, QtGui.QPen(QtGui.QColor('#ff9900'), 3))
        laser_pose = self.transform(self.scan.header.frame_id) if self.scan else None
        if laser_pose and time.monotonic()-self.last_scan < 2.:
            x, y, yaw = laser_pose
            pen = QtGui.QPen(QtGui.QColor('#e83d36'), 2)
            for i in range(0, len(self.scan.ranges), 5):
                r = self.scan.ranges[i]
                if math.isfinite(r) and self.scan.range_min < r < self.scan.range_max:
                    a = yaw+self.scan.angle_min+i*self.scan.angle_increment
                    px, py = self.map.pixel(x+r*math.cos(a), y+r*math.sin(a))
                    self.scene.addLine(px, py, px+.5, py+.5, pen)

    def draw_pose(self, x, y, yaw, color, text):
        px, py = self.map.pixel(x, y)
        pen = QtGui.QPen(QtGui.QColor(color), 3)
        self.scene.addEllipse(px-6, py-6, 12, 12, pen, QtGui.QBrush(QtGui.QColor(color)))
        self.scene.addLine(px, py, px+22*math.cos(yaw), py-22*math.sin(yaw), pen)
        label = self.scene.addSimpleText(text, QtGui.QFont('Noto Sans CJK SC', 12))
        label.setBrush(QtGui.QColor(color))
        label.setPos(px+7, py-20)

    def set_mode(self, mode):
        self.mode, self.anchor = mode, None
        self.message = ('设置小车位置' if mode == 'pose' else '添加巡检点')+'：先点位置，再点一下朝向方向。'

    def tap_map(self, px, py):
        if self.patrol.running or not self.mode:
            return
        x, y = self.map.world(px, py)
        if self.anchor is None:
            try:
                self.map.validate([dict(x=x, y=y, yaw=0.)])
            except ValueError as error:
                self.message = str(error)
                return
            self.anchor = (x, y)
            self.message = '位置已选；再点一次前方，设置朝向。'
            return
        ax, ay = self.anchor
        if math.hypot(x-ax, y-ay) < .15:
            self.message = '朝向点离位置太近，请点远一些。'
            return
        point = dict(x=ax, y=ay, yaw=math.atan2(y-ay, x-ax))
        if self.mode == 'pose':
            if not self.navigator.server_is_ready() or time.monotonic()-self.last_scan >= 2.:
                self.message = '请先启动导航并接好雷达，再设置定位。'
                return
            msg = PoseWithCovarianceStamped()
            msg.header.frame_id, msg.header.stamp = 'map', self.node.get_clock().now().to_msg()
            msg.pose.pose.position.x, msg.pose.pose.position.y = ax, ay
            msg.pose.pose.orientation.z = math.sin(point['yaw']/2)
            msg.pose.pose.orientation.w = math.cos(point['yaw']/2)
            msg.pose.covariance[0] = msg.pose.covariance[7] = .25
            msg.pose.covariance[35] = .0685
            self.initial_pose.publish(msg)
            self.confirm_pose.setChecked(False)
            self.message = '已提交初始位置；核对橙色小车、红色激光与墙壁是否重合。'
        else:
            if len(self.points) >= 100:
                self.message = '最多支持 100 个巡检点。'
                return
            self.points.append(point)
            self.message = f'已添加第 {len(self.points)} 个巡检点，请保存路线。'
        self.anchor = None
        if self.mode == 'pose':
            self.mode = None

    def undo(self):
        self.anchor = None
        if self.points:
            self.points.pop()
        self.message = '已撤销末点；请保存路线。'

    def save(self):
        try:
            self.map.save(self.route_path, self.points)
        except (OSError, ValueError) as error:
            self.message = '保存失败：'+str(error)
            return False
        self.message = '路线已保存到本机，重开面板仍会保留。'
        return True

    def prepare_navigation(self):
        if self.child or self.navigator.server_is_ready():
            return
        if time.monotonic()-max(self.last_scan, self.last_odom) < 2.:
            self.message = '已有实车驱动，请先关闭旧启动程序，避免重复启动。'
            return
        ports = ['/dev/serial/by-id/usb-WCH.CN_USB_Single_Serial_0002-if00',
                 '/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B8E668669-if00']
        if not all(Path(port).exists() for port in ports):
            self.message = '串口设备不足：请接好底盘和雷达 USB；当前不会启动实车导航。'
            return
        with open('/tmp/digua-touch-navigation.log', 'ab') as log:
            self.child = subprocess.Popen(['ros2', 'launch', str(REPO/'touchscreen/real_navigation.launch.py')],
                stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        self.message = '正在加载新地图和实车导航；不会自动开始巡检。'

    def start_patrol(self):
        if (not all(self.readiness().values()) or not self.confirm_pose.isChecked()
                or time.monotonic() < self.zero_until
                or self.goal_future is not None
                or not self.cancellation_confirmed()):
            self.message = '条件未就绪，未下发任何巡检目标。'
            return
        if abs(self.odom_speed[0]) > .03 or abs(self.odom_speed[1]) > .08:
            self.message = '请先让小车停稳，再开始巡检。'
            return
        answer = QtWidgets.QMessageBox.question(self, '实车运动确认',
            f'小车将依次执行 {len(self.points)} 个新地图巡检点。\n请确认定位正确、场地清空、物理急停可用。',
            QtWidgets.QMessageBox.Yes | QtWidgets.QMessageBox.No, QtWidgets.QMessageBox.No)
        if answer != QtWidgets.QMessageBox.Yes or not self.save():
            return
        if not all(self.readiness().values()):
            self.message = '确认期间设备失联，请重新检查。'
            return
        try:
            self.stop_latched = False
            self.send_point(*self.patrol.start(self.points))
        except ValueError as error:
            self.message = str(error)

    def send_point(self, generation, point):
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.node.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = point['x'], point['y']
        goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(point['yaw']/2), math.cos(point['yaw']/2)
        future = self.navigator.send_goal_async(goal)
        self.goal_future = future
        future.add_done_callback(lambda f: self.goal_accepted(f, generation))
        self.message = f'正在前往巡检点 {self.patrol.index+1}/{len(self.patrol.points)}'

    def goal_accepted(self, future, generation):
        if self.goal_future is future:
            self.goal_future = None
        try:
            handle = future.result()
            if not handle.accepted:
                if generation == self.patrol.generation:
                    self.stop('导航拒绝目标，任务已停止。')
                return
            # Stop may arrive before goal acceptance; never let a late goal escape cancellation.
            if generation != self.patrol.generation or not self.patrol.running:
                handle.cancel_goal_async()
                return
            self.goal_handle = handle
            handle.get_result_async().add_done_callback(lambda f: self.goal_finished(f, generation))
        except Exception as error:
            if generation == self.patrol.generation:
                self.stop('目标通信失败：'+str(error))

    def goal_finished(self, future, generation):
        if generation != self.patrol.generation:
            return
        self.goal_handle = None
        try:
            success = future.result().status == 4
            next_point = self.patrol.advance(generation, success)
            if not success:
                self.stop('导航未成功到达，已停止后续巡检点。')
            elif next_point:
                if all(self.readiness().values()):
                    self.send_point(*next_point)
                else:
                    self.stop('设备未就绪，已停止后续巡检点。')
            else:
                self.message = '本次巡检完成，小车已到最后一个点。'
        except Exception as error:
            self.stop('导航结果异常：'+str(error))

    def stop(self, message):
        self.patrol.stop()
        if self.goal_handle:
            self.goal_handle.cancel_goal_async()
            self.goal_handle = None
        if self.cancel_all.service_is_ready():
            self.cancel_future = self.cancel_all.call_async(CancelGoal.Request())
        self.stop_latched = True
        self.confirm_pose.setChecked(False)
        self.zero_until = time.monotonic()+2.
        self.velocity.publish(Twist())
        self.message = message

    def closeEvent(self, event):
        if self.patrol.running:
            self.stop('正在停止巡检。')
            self.message = '已发送停止；请确认车轮停稳，再按一次关闭。'
            event.ignore()
            return
        if time.monotonic() < self.zero_until:
            event.ignore()
            return
        if not self.cancellation_confirmed():
            self.message = '停止尚未确认；请使用物理急停并检查导航连接。'
            event.ignore()
            return
        if self.goal_future is not None:
            self.message = '目标响应尚未结束，停止锁定保持中；请确认实车安全。'
            event.ignore()
            return
        if self.child and self.child.poll() is None:
            os.killpg(self.child.pid, signal.SIGINT)
        self.timer.stop()
        self.node.destroy_node()
        event.accept()


def main():
    if os.environ.get('ROS_DOMAIN_ID') != '0' or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
        raise SystemExit('Use touchscreen/start.sh (physical local domain 0)')
    app = QtWidgets.QApplication(sys.argv)
    lock = QtCore.QLockFile('/tmp/digua-touchscreen-0.lock')
    if not lock.tryLock(0):
        raise SystemExit('Touchscreen panel is already running')
    rclpy.init()
    panel = Panel()
    panel.showFullScreen()
    result = app.exec_()
    rclpy.shutdown()
    sys.exit(result)


if __name__ == '__main__':
    main()

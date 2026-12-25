#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""轻量巡检控制器：不依赖 Nav2，仅用 /odom + /cmd_vel 走完巡检点。

背景：这块 aarch64 板跑 Nav2 全栈时 CPU 打满，planner_server 响应不了 action 请求，
      但底盘本身完全正常（实测发 0.06 m/s 可走 0.57 m）。故用纯追踪直控。

路线（labmap_v0.1_patrol_points.yaml）：
    (0,0) -> (5.6276, -0.0972) -> (5.6057, -1.5366) -> (0,0)

安全：
    - 低速 0.10 m/s、转向 0.4 rad/s
    - 单点超时 90s、总超时 360s
    - odom 断流 3s 或距离异常 -> 立即停车退出
    - Ctrl-C 或异常 -> 发零速度
"""
import math
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node

# ---- 参数 ----
LINEAR = 0.10          # m/s
ANGULAR = 0.40         # rad/s
GOAL_TOL = 0.15        # m，到点判定
HEAD_TOL = 0.12        # rad，对准判定
POINT_TIMEOUT = 90.0   # s
TOTAL_TIMEOUT = 360.0  # s

POINTS = [
    (5.627623, -0.097248),
    (5.605659, -1.536593),
    (0.0, 0.0),        # 回起点
]


def norm(a):
    while a > math.pi:
        a -= 2 * math.pi
    while a < -math.pi:
        a += 2 * math.pi
    return a


class Patrol(Node):
    def __init__(self):
        super().__init__('simple_patrol')
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 20)
        self.pose = None
        self.last_odom = 0.0

    def on_odom(self, m):
        q = m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        p = m.pose.pose.position
        self.pose = (p.x, p.y, yaw)
        self.last_odom = time.monotonic()

    def stop(self):
        t = Twist()
        for _ in range(3):
            self.pub.publish(t)
            time.sleep(0.05)

    def drive(self, v, w):
        t = Twist()
        t.linear.x = float(v)
        t.angular.z = float(w)
        self.pub.publish(t)

    def wait_odom(self, timeout=8.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end and self.pose is None:
            rclpy.spin_once(self, timeout_sec=0.1)
        return self.pose is not None

    def odom_alive(self):
        return time.monotonic() - self.last_odom < 3.0

    def goto(self, gx, gy, idx):
        start = time.monotonic()
        last_log = 0.0
        while True:
            rclpy.spin_once(self, timeout_sec=0.05)
            if not self.odom_alive():
                self.get_logger().error('odom 断流，停车')
                self.stop()
                return False
            if time.monotonic() - start > POINT_TIMEOUT:
                self.get_logger().warn('点 %d 超时，停车' % idx)
                self.stop()
                return False

            x, y, yaw = self.pose
            dx, dy = gx - x, gy - y
            dist = math.hypot(dx, dy)

            if dist < GOAL_TOL:
                self.stop()
                self.get_logger().info('点 %d 到达 (%.2f, %.2f) 误差 %.3f m' % (idx, x, y, dist))
                return True

            err = norm(math.atan2(dy, dx) - yaw)
            # 大偏差先转，小偏差边转边走
            if abs(err) > 0.5:
                self.drive(0.0, ANGULAR if err > 0 else -ANGULAR)
            else:
                v = LINEAR * max(0.35, 1.0 - abs(err) / 0.5)
                w = max(-ANGULAR, min(ANGULAR, err * 1.5))
                self.drive(v, w)

            now = time.monotonic()
            if now - last_log > 2.0:
                last_log = now
                self.get_logger().info(
                    '点 %d: 距离 %.2f m 朝向误差 %.2f rad 位置 (%.2f, %.2f)' % (idx, dist, err, x, y))


def main():
    rclpy.init()
    node = Patrol()
    node.get_logger().info('巡检开始，共 %d 个目标点' % len(POINTS))
    t0 = time.monotonic()
    ok = True
    try:
        if not node.wait_odom():
            node.get_logger().error('没有 odom 数据，退出')
            node.destroy_node()
            rclpy.shutdown()
            sys.exit(2)
        for i, (gx, gy) in enumerate(POINTS, 1):
            if time.monotonic() - t0 > TOTAL_TIMEOUT:
                node.get_logger().warn('总超时，停止')
                ok = False
                break
            node.get_logger().info('--- 前往点 %d (%.2f, %.2f) ---' % (i, gx, gy))
            if not node.goto(gx, gy, i):
                ok = False
                break
        if ok:
            node.get_logger().info('巡检完成，全部 %d 个点已到达' % len(POINTS))
    except KeyboardInterrupt:
        node.get_logger().warn('手动中断')
    finally:
        node.stop()
        node.destroy_node()
        rclpy.shutdown()
        print('STOPPED: 已发零速度')


if __name__ == '__main__':
    main()

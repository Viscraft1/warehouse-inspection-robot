#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""轻量 scan 降频转发：/scan_raw (10Hz) -> /scan (5Hz)

替代 scan_self_filter（Python + numpy 过滤，占 ~23% CPU）。
每 2 帧转发 1 帧，把 amcl / local_costmap / global_costmap 的处理负担减半，
解决 "queue is full" 与 "timestamp earlier than transform cache" 的连锁丢包。
"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan


class ScanThrottle(Node):
    def __init__(self):
        super().__init__('scan_throttle')
        self.declare_parameter('ratio', 2)          # 每 N 帧转发 1 帧
        self.ratio = max(1, int(self.get_parameter('ratio').value))
        self.pub = self.create_publisher(LaserScan, '/scan', 10)
        self.sub = self.create_subscription(LaserScan, '/scan_raw', self.cb, 5)
        self.count = 0
        self.sent = 0
        self.get_logger().info('scan_throttle: 1/%d 转发 (%s -> /scan)' % (self.ratio, '/scan_raw'))

    def cb(self, msg):
        self.count += 1
        if self.count % self.ratio:
            return
        self.pub.publish(msg)
        self.sent += 1
        if self.sent % 50 == 0:
            self.get_logger().info('已转发 %d 帧' % self.sent)


def main():
    rclpy.init()
    node = ScanThrottle()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

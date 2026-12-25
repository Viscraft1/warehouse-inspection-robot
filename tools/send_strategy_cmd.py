#!/usr/bin/env python3
"""
用法:
  python3 send_strategy_cmd.py start    # 即时启动，无 DDS 发现等待
  python3 send_strategy_cmd.py cancel   # 即时取消
  python3 send_strategy_cmd.py switch 1 # 切换方向 (1/-1)
"""

import rclpy
import sys
import time

from rclpy.node import Node
from std_srvs.srv import Trigger
from std_msgs.msg import Empty, Int32


def main():
    rclpy.init()
    node = Node('strategy_cmd_sender')

    # 预连接 Service 客户端（start/cancel）
    start_cli = node.create_client(Trigger, '/route_strategy/start')
    node.create_client(Trigger, '/route_strategy/cancel')  # 如果有的话

    # 预连接 Topic 发布者（switch_branch）
    switch_pub = node.create_publisher(Int32, '/route_strategy/switch_branch', 1)
    cancel_pub = node.create_publisher(Empty, '/route_strategy/cancel', 1)

    # 等 DDS 发现完成（一次性）
    if not start_cli.wait_for_service(5.0):
        print('ERROR: /route_strategy/start service not available')
        node.destroy_node()
        rclpy.shutdown()
        return

    # 额外 spin 一下确保所有发布端匹配
    for _ in range(20):
        rclpy.spin_once(node, timeout_sec=0.05)

    cmd = sys.argv[1] if len(sys.argv) > 1 else 'start'
    t0 = time.time()

    if cmd == 'start':
        future = start_cli.call_async(Trigger.Request())
        while rclpy.ok() and not future.done():
            rclpy.spin_once(node, timeout_sec=0.01)
        result = future.result()
        t1 = time.time()
        print(f'Start: {result.message} (took {(t1-t0)*1000:.0f}ms)')

    elif cmd == 'switch':
        val = int(sys.argv[2]) if len(sys.argv) > 2 else 1
        msg = Int32()
        msg.data = val
        switch_pub.publish(msg)
        # Give DDS a moment to flush
        rclpy.spin_once(node, timeout_sec=0.05)
        t1 = time.time()
        print(f'Switch to {val} (took {(t1-t0)*1000:.0f}ms)')

    elif cmd == 'cancel':
        cancel_pub.publish(Empty())
        rclpy.spin_once(node, timeout_sec=0.05)
        t1 = time.time()
        print(f'Cancel sent (took {(t1-t0)*1000:.0f}ms)')

    else:
        print(f'Usage: {sys.argv[0]} start|cancel|switch <value>')

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

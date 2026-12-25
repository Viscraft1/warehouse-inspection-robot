#!/usr/bin/env python3
"""
后台常驻的命令中继。DDS 发现只在启动时做一次，后续命令通过 FIFO 即时送达。

启动（在一个终端里）:
  python3 /root/digua/tools/strategy_cmd_daemon.py

发命令（在另一个终端）:
  echo start  > /tmp/strategy_cmd
  echo cancel > /tmp/strategy_cmd
  echo switch 1  > /tmp/strategy_cmd
  echo switch -1 > /tmp/strategy_cmd

查看响应:
  cat /tmp/strategy_cmd_response
"""

import os
import sys
import time
import threading

import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger
from std_msgs.msg import Empty, Int32

FIFO_PATH = '/tmp/strategy_cmd'
RESPONSE_PATH = '/tmp/strategy_cmd_response'


def main():
    # 清理旧 FIFO
    if os.path.exists(FIFO_PATH):
        os.unlink(FIFO_PATH)
    os.mkfifo(FIFO_PATH)

    rclpy.init()
    node = Node('strategy_cmd_daemon')

    # 预连接 — 只做一次
    start_cli = node.create_client(Trigger, '/route_strategy/start')
    switch_pub = node.create_publisher(Int32, '/route_strategy/switch_branch', 1)
    cancel_pub = node.create_publisher(Empty, '/route_strategy/cancel', 1)

    print('Connecting to /route_strategy/start service...')
    if not start_cli.wait_for_service(10.0):
        print('FATAL: service not available')
        rclpy.shutdown()
        return

    # 确保所有 DDS 端点匹配完成
    for _ in range(50):
        rclpy.spin_once(node, timeout_sec=0.05)

    print('Daemon ready. Send commands via: echo <cmd> > /tmp/strategy_cmd')
    print('  start / cancel / switch <1|-1>')

    def write_response(msg):
        with open(RESPONSE_PATH, 'w') as f:
            f.write(msg + '\n')

    def spin_thread():
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)

    threading.Thread(target=spin_thread, daemon=True).start()

    while True:
        # 阻塞等待命令
        with open(FIFO_PATH, 'r') as fifo:
            for line in fifo:
                line = line.strip()
                if not line:
                    continue

                parts = line.split()
                cmd = parts[0].lower()
                t0 = time.time()

                if cmd == 'start':
                    future = start_cli.call_async(Trigger.Request())
                    start = time.time()
                    while not future.done() and time.time() - start < 5.0:
                        time.sleep(0.001)
                    if future.done():
                        result = future.result()
                        t1 = time.time()
                        msg = f'OK ({(t1-t0)*1000:.0f}ms): {result.message}'
                    else:
                        msg = 'TIMEOUT'
                    print(msg)
                    write_response(msg)

                elif cmd == 'switch':
                    val = int(parts[1]) if len(parts) > 1 else 1
                    switch_pub.publish(Int32(data=val))
                    time.sleep(0.01)
                    msg = f'OK ({(time.time()-t0)*1000:.0f}ms): switch to {val}'
                    print(msg)
                    write_response(msg)

                elif cmd == 'cancel':
                    cancel_pub.publish(Empty())
                    time.sleep(0.01)
                    msg = f'OK ({(time.time()-t0)*1000:.0f}ms): cancel sent'
                    print(msg)
                    write_response(msg)

                elif cmd == 'quit' or cmd == 'exit':
                    write_response('daemon shutting down')
                    rclpy.shutdown()
                    return
                else:
                    msg = f'ERROR: unknown command "{cmd}"'
                    print(msg)
                    write_response(msg)


if __name__ == '__main__':
    main()

#!/usr/bin/env python3

# Nav2 的 map_server 是 lifecycle node（生命周期节点）。
# 它们启动后不会立刻工作，而是会经历 unconfigured -> inactive -> active 等状态。
# 这个脚本的职责就是在 localization.launch.py 启动 map_server 后，
# 主动调用它的 lifecycle 服务，把地图服务器配置并激活。
#
# 为什么不用 nav2_lifecycle_manager？这里采用一个小脚本单独管理定位相关节点，
# 这样在仿真、定位和导航分阶段启动时更直观，也便于从日志里看到每个节点的状态变化。
import time

import rclpy
from lifecycle_msgs.msg import State, Transition
from lifecycle_msgs.srv import ChangeState, GetState
from rclpy.node import Node


class LocalizationLifecycleBringup(Node):
    def __init__(self):
        # 节点名用于日志和 ros2 node list 显示。
        super().__init__('localization_lifecycle_bringup')

        # 激活 map_server 发布 /map，普通 C++ 激光定位节点会订阅 /map 和 /scan。
        self.nodes = ['map_server']

        # 整个等待/重试窗口。仿真启动较慢时，服务可能几秒后才出现。
        self.timeout_sec = 60.0
        self.retry_period_sec = 0.5

    def get_state(self, node_name):
        # lifecycle 节点都会暴露 /<node>/get_state 服务，用来查询当前状态。
        client = self.create_client(GetState, f'/{node_name}/get_state')
        if not client.wait_for_service(timeout_sec=2.0):
            return None

        # 异步调用服务，再在当前节点上短暂 spin，等待服务返回。
        future = client.call_async(GetState.Request())
        rclpy.spin_until_future_complete(self, future, timeout_sec=2.0)
        if future.done() and future.result() is not None:
            # 返回的是 lifecycle_msgs/State.id，例如 PRIMARY_STATE_ACTIVE。
            return future.result().current_state.id
        return None

    def change_state(self, node_name, transition_id):
        # /<node>/change_state 服务用于触发 CONFIGURE、ACTIVATE 等状态转换。
        client = self.create_client(ChangeState, f'/{node_name}/change_state')
        if not client.wait_for_service(timeout_sec=2.0):
            return False

        # request.transition.id 指定要执行的转换，常用值来自 lifecycle_msgs/Transition。
        request = ChangeState.Request()
        request.transition.id = transition_id
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=2.0)
        if future.done() and future.result() is not None:
            # success 只表示转换请求被节点接受并执行成功，不代表后续状态一定已经稳定，
            # 因此调用方还会继续 wait_for_state。
            return future.result().success
        return False

    def wait_for_state(self, node_name, expected_state):
        # 某些生命周期转换不是瞬时完成的，因此轮询直到节点进入期望状态或超时。
        deadline = time.monotonic() + self.timeout_sec
        while rclpy.ok() and time.monotonic() < deadline:
            state = self.get_state(node_name)
            if state == expected_state:
                return True
            time.sleep(self.retry_period_sec)
        return False

    def ensure_active(self, node_name):
        # 把指定生命周期节点推进到 active。不同初始状态分别处理：
        # - active：已经可用，直接返回；
        # - unconfigured：先 configure，变成 inactive；
        # - inactive：再 activate，变成 active；
        # - 其他/未知：继续等待，例如服务尚未准备好时 get_state 返回 None。
        deadline = time.monotonic() + self.timeout_sec
        while rclpy.ok() and time.monotonic() < deadline:
            state = self.get_state(node_name)
            if state == State.PRIMARY_STATE_ACTIVE:
                self.get_logger().info(f'{node_name} is active')
                return True

            if state == State.PRIMARY_STATE_UNCONFIGURED:
                # CONFIGURE 会让节点读取参数、创建发布订阅、加载地图等。
                self.get_logger().info(f'Configuring {node_name}')
                self.change_state(node_name, Transition.TRANSITION_CONFIGURE)
                self.wait_for_state(node_name, State.PRIMARY_STATE_INACTIVE)
                continue

            if state == State.PRIMARY_STATE_INACTIVE:
                # ACTIVATE 后节点才真正发布/处理数据，例如 map_server 开始提供 /map。
                self.get_logger().info(f'Activating {node_name}')
                self.change_state(node_name, Transition.TRANSITION_ACTIVATE)
                self.wait_for_state(node_name, State.PRIMARY_STATE_ACTIVE)
                continue

            self.get_logger().warn(f'Waiting for {node_name}, current state id: {state}')
            time.sleep(self.retry_period_sec)

        self.get_logger().error(f'Failed to activate {node_name}')
        return False

    def run(self):
        # 顺序激活所有定位节点；任意一个失败就返回非零退出码，便于 launch 日志发现问题。
        for node_name in self.nodes:
            if not self.ensure_active(node_name):
                return 1
        self.get_logger().info('Localization lifecycle nodes are active')
        return 0


def main():
    # 脚本式节点：执行完激活流程后即可退出，不需要长期 spin。
    rclpy.init()
    node = LocalizationLifecycleBringup()
    try:
        result = node.run()
    except KeyboardInterrupt:
        result = 0
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    raise SystemExit(result)


if __name__ == '__main__':
    main()

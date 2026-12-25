#!/usr/bin/env python3
"""监听二维码和图生文结果，驱动语音模块与串口屏。"""

import queue
import threading

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from serial_display import SerialDisplay
from yuying import VTX316


class SpeakResultNode(Node):
    def __init__(self):
        super().__init__("speak_result")

        self.declare_parameter("serial_port", "/dev/ttyS3")
        self.declare_parameter("baudrate", 115200)
        self.declare_parameter("volume", 9)
        self.declare_parameter("voice_tx_only", True)
        self.declare_parameter("screen_port", "/dev/ttyS1")
        self.declare_parameter("screen_baudrate", 9600)
        self.declare_parameter("chars_per_line", 8)
        self.declare_parameter("image_fallback_text", "黄色通道尽头的卡片上是一个人")

        self.voice_port = str(self.get_parameter("serial_port").value)
        self.voice_baudrate = int(self.get_parameter("baudrate").value)
        self.voice_volume = int(self.get_parameter("volume").value)
        self.voice_tx_only = bool(
            self.get_parameter("voice_tx_only").value)
        self.screen_port = str(self.get_parameter("screen_port").value)
        self.screen_baudrate = int(
            self.get_parameter("screen_baudrate").value)
        self.chars_per_line = int(
            self.get_parameter("chars_per_line").value)
        self.image_fallback_text = str(
            self.get_parameter("image_fallback_text").value)

        self.last_number = None
        self.last_qr_text = None
        self.voice = None
        self.display = None
        self.voice_events = queue.Queue()
        self.display_events = queue.Queue()
        self.stop_workers = threading.Event()

        self.initialize_devices()

        self.voice_worker = threading.Thread(
            target=self.run_voice_worker,
            name="voice_worker",
            daemon=True,
        )
        self.display_worker = threading.Thread(
            target=self.run_display_worker,
            name="display_worker",
            daemon=True,
        )
        self.voice_worker.start()
        self.display_worker.start()

        self.number_sub = self.create_subscription(
            String, "/number", self.on_number, 10)
        self.image_sub = self.create_subscription(
            String, "/image_string", self.on_image_string, 10)

        self.get_logger().info("等待 /number 和 /image_string ...")
        self.get_logger().info(
            f"语音={self.voice_port}@{self.voice_baudrate} "
            f"屏幕={self.screen_port}@{self.screen_baudrate}")

    def initialize_devices(self):
        threads = [
            threading.Thread(
                target=self.initialize_voice,
                name="voice_initializer",
            ),
            threading.Thread(
                target=self.initialize_display,
                name="display_initializer",
            ),
        ]
        for thread in threads:
            thread.start()
        for thread in threads:
            thread.join()

    def initialize_voice(self):
        try:
            self.voice = VTX316(
                port=self.voice_port,
                baudrate=self.voice_baudrate,
                volume=self.voice_volume,
                tx_only=self.voice_tx_only,
                logger=self.get_logger(),
            )
            self.get_logger().info("语音串口保持打开，后续仅发送文本")
        except Exception as exc:
            self.voice = None
            self.get_logger().warn(f"语音模块初始化失败: {exc}")

    def initialize_display(self):
        try:
            self.display = SerialDisplay(
                port=self.screen_port,
                baudrate=self.screen_baudrate,
                logger=self.get_logger(),
            )
            self.get_logger().info("屏幕串口保持打开，后续仅发送文本")
        except Exception as exc:
            self.display = None
            self.get_logger().warn(f"串口屏初始化失败: {exc}")

    def on_number(self, msg: String):
        value = msg.data.strip()
        if not value:
            return
        try:
            number = int(value)
        except ValueError:
            self.get_logger().warn(f"无法解析二维码数字: {value!r}")
            return
        if number == self.last_number:
            return

        self.last_number = number
        direction = "顺时针" if number % 2 else "逆时针"
        self.last_qr_text = f"QR: {number} -> {direction}"
        voice_text = f"{number}，{direction}"
        self.get_logger().info(f"二维码结果: {number} -> {direction}")
        self.display_events.put(
            ("number", self.last_qr_text, self.image_fallback_text))
        self.voice_events.put(voice_text)

    def on_image_string(self, msg: String):
        text = self.clean_text(msg.data)
        if not text:
            return
        self.get_logger().info(f"图生文结果: {text}")
        self.display_events.put(("image", self.last_qr_text, text))
        self.voice_events.put(text)

    def run_voice_worker(self):
        while not self.stop_workers.is_set():
            try:
                text = self.voice_events.get(timeout=0.2)
            except queue.Empty:
                continue
            try:
                if self.voice is None:
                    self.get_logger().warn(f"语音串口不可用，丢弃播报: {text}")
                else:
                    self.voice.bobo(
                        text,
                        encoding="gb2312",
                        read_feedback=not self.voice_tx_only,
                    )
            except Exception as exc:
                self.get_logger().error(f"语音发送失败: {exc}")
            finally:
                self.voice_events.task_done()

    def run_display_worker(self):
        while not self.stop_workers.is_set():
            try:
                event, first_text, second_text = self.display_events.get(
                    timeout=0.2)
            except queue.Empty:
                continue
            try:
                if self.display is None:
                    self.get_logger().warn("屏幕串口不可用，丢弃显示任务")
                elif event == "number":
                    self.display_qr(first_text, second_text)
                elif event == "image":
                    self.display_image_result(first_text, second_text)
            except Exception as exc:
                self.get_logger().error(f"屏幕发送失败: {exc}")
            finally:
                self.display_events.task_done()

    def display_qr(self, text, fallback_text):
        self.display.clear()
        self.display.println(text)
        self.display.println("---")
        self.display.show_lines(
            fallback_text,
            chars_per_line=self.chars_per_line,
        )

    def display_image_result(self, qr_text, image_text):
        self.display.clear()
        if qr_text:
            self.display.println(qr_text)
        self.display.println("---")
        self.display.show_lines(
            image_text,
            chars_per_line=self.chars_per_line,
        )

    @staticmethod
    def clean_text(text):
        lines = [line.strip().strip("，。,") for line in text.splitlines()]
        lines = [line for line in lines if line]
        return lines[-1][:35] if lines else ""

    def shutdown_workers(self):
        self.stop_workers.set()
        self.voice_worker.join(timeout=2.0)
        self.display_worker.join(timeout=2.0)
        if self.voice is not None:
            self.voice.close()
            self.voice = None
        if self.display is not None:
            self.display.close()
            self.display = None


def main(args=None):
    rclpy.init(args=args)
    node = SpeakResultNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown_workers()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

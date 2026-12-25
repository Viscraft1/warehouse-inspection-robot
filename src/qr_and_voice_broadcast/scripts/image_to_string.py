#!/usr/bin/env python3
"""监听 /daoda，并行调用本地 Ollama 和云端豆包生成图像描述。"""

import base64
import json
import os
import queue
import threading
import time
from urllib import error, request

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Empty, String

try:
    from volcenginesdkarkruntime import Ark
except ImportError:
    Ark = None


DEFAULT_IMAGE_TOPIC = "/aurora/rgb/image_raw"
DEFAULT_RESULT_TOPIC = "/image_string"
DEFAULT_OLLAMA_URL = "http://192.168.208.159:11434/v1/chat/completions"
DEFAULT_OLLAMA_MODEL = "minicpm-v:latest"
DEFAULT_ARK_BASE_URL = "https://ark.cn-beijing.volces.com/api/v3"
DEFAULT_ARK_MODEL = "doubao-seed-2-0-pro-260215"
DEFAULT_ARK_API_KEY = os.getenv(
    "ARK_API_KEY", "")
DEFAULT_PROMPT = (
    "描述黄色通道尽头图中卡片上的内容，中文，不超过15个字。"
    "只输出一句完整描述。"
)


class ImageToStringNode(Node):
    def __init__(self):
        super().__init__("image_to_string")

        self.declare_parameter("image_topic", DEFAULT_IMAGE_TOPIC)
        self.declare_parameter("result_topic", DEFAULT_RESULT_TOPIC)
        self.declare_parameter("ollama_url", DEFAULT_OLLAMA_URL)
        self.declare_parameter("ollama_model", DEFAULT_OLLAMA_MODEL)
        self.declare_parameter("ark_api_key", DEFAULT_ARK_API_KEY)
        self.declare_parameter("ark_base_url", DEFAULT_ARK_BASE_URL)
        self.declare_parameter("ark_model", DEFAULT_ARK_MODEL)
        self.declare_parameter("caption_prompt", DEFAULT_PROMPT)
        self.declare_parameter("max_tokens", 50)
        self.declare_parameter("request_timeout", 180.0)
        self.declare_parameter("max_image_side", 336)
        self.declare_parameter("jpeg_quality", 60)

        image_topic = str(self.get_parameter("image_topic").value)
        result_topic = str(self.get_parameter("result_topic").value)
        self.ollama_url = str(self.get_parameter("ollama_url").value)
        self.ollama_model = str(self.get_parameter("ollama_model").value)
        self.ark_api_key = str(self.get_parameter("ark_api_key").value)
        self.ark_base_url = str(self.get_parameter("ark_base_url").value)
        self.ark_model = str(self.get_parameter("ark_model").value)
        self.caption_prompt = str(self.get_parameter("caption_prompt").value)
        self.max_tokens = int(self.get_parameter("max_tokens").value)
        self.request_timeout = float(self.get_parameter("request_timeout").value)
        self.max_image_side = int(self.get_parameter("max_image_side").value)
        self.jpeg_quality = int(self.get_parameter("jpeg_quality").value)

        self.latest_image = None
        self.image_lock = threading.Lock()
        self.request_lock = threading.Lock()
        self.request_in_progress = False

        self.image_sub = self.create_subscription(
            Image, image_topic, self.on_image, 10)
        self.trigger_sub = self.create_subscription(
            Empty, "/daoda", self.on_daoda, 10)
        self.result_pub = self.create_publisher(String, result_topic, 10)

        self.get_logger().info(
            f"图生文节点启动: trigger=/daoda image={image_topic} result={result_topic}")
        self.get_logger().info(
            f"本地模型: {self.ollama_model} @ {self.ollama_url}")
        self.get_logger().info(
            f"云端模型: {self.ark_model} @ {self.ark_base_url}")
        if not self.ark_api_key:
            self.get_logger().warn(
                "未配置 ark_api_key/ARK_API_KEY，云端模型将不可用")
        if Ark is None:
            self.get_logger().warn(
                "未安装 volcenginesdkarkruntime，云端模型将不可用")

    def on_image(self, msg: Image):
        try:
            channels = 3
            row = np.frombuffer(msg.data, dtype=np.uint8).reshape(
                msg.height, msg.step)
            image = row[:, :msg.width * channels].reshape(
                msg.height, msg.width, channels)
            if msg.encoding == "rgb8":
                image = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
            elif msg.encoding != "bgr8":
                self.get_logger().warn(
                    f"暂不支持图像编码 {msg.encoding}，按 BGR8 处理")
            with self.image_lock:
                self.latest_image = image.copy()
        except Exception as exc:
            self.get_logger().warn(f"图像缓存失败: {exc}")

    def on_daoda(self, _msg: Empty):
        with self.request_lock:
            if self.request_in_progress:
                self.get_logger().warn("已有图生文请求正在处理，忽略本次 /daoda")
                return
            with self.image_lock:
                image = None if self.latest_image is None else self.latest_image.copy()
            if image is None:
                self.get_logger().warn("收到 /daoda，但尚未收到相机图像")
                return
            self.request_in_progress = True

        self.get_logger().info("收到 /daoda，开始本地/云端模型竞速")
        threading.Thread(
            target=self.run_race,
            args=(image,),
            name="caption_race",
            daemon=True,
        ).start()

    def run_race(self, image):
        try:
            jpeg = self.encode_image(image)
            results = queue.Queue()
            workers = [
                threading.Thread(
                    target=self.run_model,
                    args=("本地 Ollama", self.call_ollama, jpeg, results),
                    daemon=True,
                ),
                threading.Thread(
                    target=self.run_model,
                    args=("云端豆包", self.call_doubao, jpeg, results),
                    daemon=True,
                ),
            ]
            for worker in workers:
                worker.start()

            failures = 0
            while failures < len(workers):
                source, result, elapsed, exc = results.get()
                if exc is not None:
                    failures += 1
                    self.get_logger().error(
                        f"{source}请求失败，耗时 {elapsed:.2f}秒: {exc}")
                    continue

                self.get_logger().info(
                    f"[竞速胜出: {source} | 耗时: {elapsed:.2f}秒] 结果: {result}")
                msg = String()
                msg.data = result
                self.result_pub.publish(msg)
                self.get_logger().info("已发布图生文结果到 /image_string")
                return

            self.get_logger().error("本地和云端模型均请求失败，未发布结果")
        except Exception as exc:
            self.get_logger().error(f"图生文竞速异常: {exc}")
        finally:
            with self.request_lock:
                self.request_in_progress = False

    def run_model(self, source, callback, jpeg, results):
        started = time.monotonic()
        try:
            result = self.clean_result(callback(jpeg))
            if not result:
                raise ValueError("模型返回空结果")
            results.put((source, result, time.monotonic() - started, None))
        except Exception as exc:
            results.put((source, None, time.monotonic() - started, exc))

    def encode_image(self, image):
        height, width = image.shape[:2]
        max_side = max(height, width)
        if max_side > self.max_image_side:
            scale = self.max_image_side / max_side
            image = cv2.resize(
                image,
                (max(1, int(width * scale)), max(1, int(height * scale))),
                interpolation=cv2.INTER_AREA,
            )
        ok, jpeg = cv2.imencode(
            ".jpg", image,
            [int(cv2.IMWRITE_JPEG_QUALITY), self.jpeg_quality],
        )
        if not ok:
            raise ValueError("JPEG 编码失败")
        return jpeg.tobytes()

    def call_ollama(self, jpeg):
        image_b64 = base64.b64encode(jpeg).decode("ascii")
        payload = {
            "model": self.ollama_model,
            "max_tokens": self.max_tokens,
            "temperature": 0,
            "stream": False,
            "messages": [{
                "role": "user",
                "content": [
                    {
                        "type": "image_url",
                        "image_url": {
                            "url": f"data:image/jpeg;base64,{image_b64}"
                        },
                    },
                    {"type": "text", "text": self.caption_prompt},
                ],
            }],
        }
        req = request.Request(
            self.ollama_url,
            data=json.dumps(payload).encode("utf-8"),
            headers={
                "Content-Type": "application/json",
                "Authorization": "Bearer ollama",
            },
            method="POST",
        )
        try:
            with request.urlopen(req, timeout=self.request_timeout) as response:
                body = json.loads(response.read().decode("utf-8"))
        except error.HTTPError as exc:
            detail = exc.read().decode("utf-8", errors="replace")
            raise RuntimeError(f"HTTP {exc.code}: {detail[:300]}") from exc
        message = body["choices"][0]["message"]
        return message.get("content") or message.get("reasoning") or ""

    def call_doubao(self, jpeg):
        if Ark is None:
            raise RuntimeError("缺少 volcenginesdkarkruntime")
        if not self.ark_api_key:
            raise RuntimeError("缺少 ark_api_key/ARK_API_KEY")

        image_b64 = base64.b64encode(jpeg).decode("ascii")
        client = Ark(base_url=self.ark_base_url, api_key=self.ark_api_key)
        response = client.chat.completions.create(
            model=self.ark_model,
            max_tokens=self.max_tokens,
            temperature=0,
            timeout=self.request_timeout,
            extra_body={"thinking": {"type": "disabled"}},
            messages=[
                {
                    "role": "system",
                    "content": (
                        "你是图像描述助手，只输出一句中文描述，"
                        "禁止编号、列表和多行。"
                    ),
                },
                {
                    "role": "user",
                    "content": [
                        {
                            "type": "image_url",
                            "image_url": {
                                "url": f"data:image/jpeg;base64,{image_b64}"
                            },
                        },
                        {"type": "text", "text": self.caption_prompt},
                    ],
                },
            ],
        )
        return response.choices[0].message.content or ""

    @staticmethod
    def clean_result(text):
        lines = [line.strip().strip("，。,") for line in text.splitlines()]
        lines = [line for line in lines if line]
        if not lines:
            return ""
        result = lines[-1]
        if "：" in result:
            result = result.rsplit("：", 1)[-1].strip()
        elif ":" in result:
            result = result.rsplit(":", 1)[-1].strip()
        return result[:35]


def main(args=None):
    rclpy.init(args=args)
    node = ImageToStringNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

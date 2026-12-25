#!/usr/bin/env python3
"""二维码解码、双模型图生文竞速、语音播报与串口屏。"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    serial_port = LaunchConfiguration("serial_port")
    baudrate = LaunchConfiguration("baudrate")
    volume = LaunchConfiguration("volume")
    voice_tx_only = LaunchConfiguration("voice_tx_only")
    screen_port = LaunchConfiguration("screen_port")
    screen_baudrate = LaunchConfiguration("screen_baudrate")
    ollama_url = LaunchConfiguration("ollama_url")
    ollama_model = LaunchConfiguration("ollama_model")
    caption_prompt = LaunchConfiguration("caption_prompt")
    max_tokens = LaunchConfiguration("max_tokens")
    request_timeout = LaunchConfiguration("request_timeout")

    return LaunchDescription([
        DeclareLaunchArgument("serial_port", default_value="/dev/ttyS3",
                              description="VTX316 语音模块 UART3 串口"),
        DeclareLaunchArgument("baudrate", default_value="115200",
                              description="串口波特率"),
        DeclareLaunchArgument("volume", default_value="9",
                              description="语音音量 (0-9)"),
        DeclareLaunchArgument("voice_tx_only", default_value="true",
                              description="语音串口仅使用 UART3 TX"),
        DeclareLaunchArgument("screen_port", default_value="/dev/ttyS1",
                              description="串口屏设备"),
        DeclareLaunchArgument("screen_baudrate", default_value="9600",
                              description="串口屏波特率"),
        DeclareLaunchArgument("ollama_url",
                              default_value="http://192.168.208.159:11434/v1/chat/completions",
                              description="Ollama 地址"),
        DeclareLaunchArgument("ollama_model", default_value="minicpm-v:latest",
                              description="Ollama 视觉模型"),
        DeclareLaunchArgument("caption_prompt",
                              default_value="描述黄色通道尽头图中卡片上的内容，中文，25个字。请你按照如下规则进行描述：（）的（）在（），第一个空格填写图片颜色，第二个空格填写人或者物体或者其他什么，第三个空格填写这个图片上东西的动作。",
                              description="图生文提示词"),
        DeclareLaunchArgument("max_tokens", default_value="50",
                              description="最大输出 token 数"),
        DeclareLaunchArgument("request_timeout", default_value="180.0",
                              description="LLM HTTP 请求超时秒数"),

        # 二维码解码
        Node(package="qr_and_voice_broadcast", executable="qr_decoder",
             name="qr_decoder", output="screen"),

        # 语音播报与串口屏：订阅 /number 和 /image_string
        Node(package="qr_and_voice_broadcast", executable="speak_result.py",
             name="speak_result", output="screen",
             parameters=[{
                 "serial_port": serial_port,
                 "baudrate": baudrate,
                 "volume": volume,
                 "voice_tx_only": voice_tx_only,
                 "screen_port": screen_port,
                 "screen_baudrate": screen_baudrate,
             }]),

        # 图生文：监听 /daoda，内部并发调用本地 Ollama 和云端豆包
        Node(package="qr_and_voice_broadcast", executable="image_to_string.py",
             name="image_to_string", output="screen",
             parameters=[{
                 "ollama_url": ollama_url,
                 "ollama_model": ollama_model,
                 "caption_prompt": caption_prompt,
                 "max_tokens": max_tokens,
                 "request_timeout": request_timeout,
             }]),
    ])

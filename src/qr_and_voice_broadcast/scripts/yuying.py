#!/usr/bin/env python3

import time

import serial


RESPONSE_NAMES = {
    0x41: "text accepted",
    0x45: "receive/synthesis error",
    0x46: "data incomplete",
    0x47: "frame header error",
    0x4A: "module initialized",
    0x4E: "module busy",
    0x4F: "idle/playback finished",
}

TEXT_ENCODINGS = {
    "gb2312": ("gb2312", 0x01),
    "utf-8": ("utf-8", 0x04),
}


class VTX316:
    """语音模块驱动类，兼容 VTX316 和 SNR9816VR，适配 RDK X5"""

    def __init__(
            self, port='/dev/ttyS3', baudrate=115200, timeout=1, logger=None,
            serial_instance=None, volume=6, tx_only=False):
        """初始化串口和模块"""
        self.logger = logger
        self.baudrate = baudrate
        self.tx_only = tx_only
        self._owns_serial = serial_instance is None
        self.ser = serial_instance or serial.Serial(
            port, baudrate, timeout=timeout)
        time.sleep(0.5)  # 等待模块上电初始化
        mode = "TX-only" if self.tx_only else "TX/RX"
        self._log_info(
            f"语音模块初始化完成: {port}, {baudrate}bps, {mode}")
        self._init_params(volume)

    def _log_info(self, message: str):
        if self.logger is not None:
            self.logger.info(message)
        else:
            print(message)

    def _log_warn(self, message: str):
        if self.logger is not None:
            self.logger.warn(message)
        else:
            print(message)

    def _log_error(self, message: str):
        if self.logger is not None:
            self.logger.error(message)
        else:
            print(message)

    def _send_bytes(self, data: bytes):
        """发送原始字节数据"""
        if not self.ser.is_open:
            raise serial.SerialException("串口未打开")
        written = self.ser.write(data)
        self.ser.flush()
        if written != len(data):
            raise serial.SerialTimeoutException(
                f"串口写入不完整: {written}/{len(data)} bytes")
        time.sleep(0.002)  # 短暂延时保证发送完整

    def _build_frame(self, command: int, payload: bytes = b'', param: int | None = None) -> bytes:
        """Build a VTX316 command frame: FD + 2-byte length + command data."""
        data = bytes([command])
        if param is not None:
            data += bytes([param])
        data += payload

        if len(data) > 0xFFFF:
            raise ValueError("VTX316帧数据太长")

        return bytes([0xFD, (len(data) >> 8) & 0xFF, len(data) & 0xFF]) + data

    def _send_frame(self, command: int, payload: bytes = b'', param: int | None = None):
        frame = self._build_frame(command, payload, param)
        self._send_bytes(frame)
        self._log_info("发送帧: " + frame.hex(" ").upper())

    def read_feedback(self, timeout=0.3) -> bytes:
        """Read returned status bytes such as 41, 45, 4A or 4F."""
        if self.tx_only:
            return b""
        old_timeout = self.ser.timeout
        self.ser.timeout = timeout
        try:
            data = self.ser.read(32)
        finally:
            self.ser.timeout = old_timeout

        if data:
            names = [RESPONSE_NAMES.get(byte, "unknown") for byte in data]
            self._log_info(f"收到回传: {data.hex(' ').upper()} {names}")
        else:
            self._log_warn("未收到语音模块回传；如果TX/RX没有双向连接，但有声音，也可以忽略。")
        return data

    def _init_params(self, volume):
        """初始化默认参数：女声、指定音量、语速4、语调6。"""
        volume = max(0, min(9, int(volume)))
        defaults = ["[m0]", f"[v{volume}]", "[s4]", "[t6]"]
        for cmd in defaults:
            if not self._send_control(cmd):
                self._log_warn(f"初始化参数失败: {cmd}")
            time.sleep(0.05)

    def _send_control(self, control_str: str) -> bool:
        """发送控制标记并等空闲，返回是否成功"""
        if not self.tx_only:
            self.wait_idle(timeout=2.0)
        try:
            msg_bytes = control_str.encode('gb2312')
        except UnicodeEncodeError:
            msg_bytes = control_str.encode('utf-8')
            self._send_frame(0x01, msg_bytes, 0x04)
        else:
            self._send_frame(0x01, msg_bytes, 0x01)
        if self.tx_only:
            return True
        feedback = self.read_feedback(timeout=0.3)
        return 0x41 in feedback

    def bobo(self, message: str, encoding='gb2312', read_feedback=True):
        """文本播报（核心功能）"""
        if not message:
            return False
        try:
            if not self.tx_only and not self.wait_idle(timeout=5.0):
                self._log_warn("等待模块空闲超时，强制发送")
            codec, encoding_param = TEXT_ENCODINGS[encoding]
            msg_bytes = message.encode(codec)
            self._send_frame(0x01, msg_bytes, encoding_param)
            feedback = b""
            if read_feedback and not self.tx_only:
                feedback = self.read_feedback()
                if 0x45 in feedback:
                    self._log_error("语音模块返回接收/合成错误 0x45")
                    return False
            self._log_info(f"已发送播报指令: {message}")
            return True
        except Exception as e:
            self._log_error(f"播报错误: {e}")
            return False

    def set_volume(self, level: int):
        """设置音量（0-9级）"""
        level = max(0, min(9, level))
        self._log_info(f"音量已设置为 {level} 级" if self._send_control(f"[v{level}]") else f"音量设置失败")

    def stop(self):
        """停止当前语音播放"""
        self._send_frame(0x02)
        self._log_info("已停止语音播放")

    def pause(self):
        """暂停当前语音播放"""
        self._send_frame(0x03)
        self._log_info("已暂停语音播放")

    def resume(self):
        """恢复暂停的语音播放"""
        self._send_frame(0x04)
        self._log_info("已恢复语音播放")

    def query_status(self):
        """查询模块状态，返回反馈字节"""
        if self.tx_only:
            return b""
        self._send_frame(0x21)
        return self.read_feedback()

    def is_busy(self) -> bool:
        """返回 True 表示模块正在播放中（收到 0x4E）"""
        feedback = self.query_status()
        return 0x4E in feedback

    def wait_idle(self, timeout=5.0):
        """等待模块空闲（0x4F），超时则返回 False"""
        if self.tx_only:
            return True
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if not self.is_busy():
                return True
            time.sleep(0.1)
        return False

    def set_speaker(self, gender: str = "female"):
        """设置发音人: 'female'=女声 [m0], 'male'=男声 [m1]"""
        cmd_str = "[m1]" if gender == "male" else "[m0]"
        ok = self._send_control(cmd_str)
        self._log_info(f"发言人已设置为 {gender}" if ok else "发言人设置失败")

    def close(self):
        """关闭串口"""
        if self._owns_serial and self.ser.is_open:
            self.ser.close()
            self._log_info("串口已关闭")

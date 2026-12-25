#!/usr/bin/env python3
"""串口屏驱动：与 VTX316 结构一致，去掉帧协议，直接发 GB2312 文本"""

import time
import serial


class SerialDisplay:
    """串口屏驱动类，接口风格对齐 VTX316（yuying.py）"""

    def __init__(
            self, port='/dev/ttyS1', baudrate=9600, timeout=1, logger=None,
            serial_instance=None, init_delay=2.0):
        self.logger = logger
        self._owns_serial = serial_instance is None
        self.ser = serial_instance or serial.Serial(
            port, baudrate, timeout=timeout)
        time.sleep(init_delay)  # ATFC 彩屏上电需要 2 秒初始化
        self._log_info(f"串口屏初始化完成: {port}, {baudrate}bps")

    # ---------- 日志 ----------
    def _log_info(self, msg: str):
        if self.logger:
            self.logger.info(msg)
        else:
            print(msg)

    # ---------- 底层发送 ----------
    def _send(self, text: str, encoding='utf-8'):
        """直接发送文本到串口"""
        if not self.ser.is_open:
            raise serial.SerialException("串口屏串口未打开")
        data = text.encode(encoding)
        written = self.ser.write(data)
        self.ser.flush()
        self._log_info(f"已发送 {written} bytes → {self.ser.port}: {repr(text)}")
        return written == len(data)

    # ---------- 上层接口 ----------
    def println(self, text: str, encoding='utf-8'):
        """显示文本并自动换行（对齐 Arduino Serial.println）"""
        return self._send(text + '\r\n', encoding)

    def show_lines(self, text: str, chars_per_line: int = 8, encoding='utf-8'):
        """显示文本，每 chars_per_line 个字符自动换行"""
        lines = []
        for i in range(0, len(text), chars_per_line):
            lines.append(text[i:i + chars_per_line])
        wrapped = '\r\n'.join(lines)
        return self._send(wrapped, encoding)

    def clear(self):
        """清屏：发送足够空行把旧内容滚出屏幕"""
        return self._send('\r\n' * 20)

    def close(self):
        if self._owns_serial and self.ser.is_open:
            self.ser.close()
            self._log_info("串口屏已关闭")

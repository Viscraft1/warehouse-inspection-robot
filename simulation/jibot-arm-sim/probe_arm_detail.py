#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""细看 ttyUSB0：区分「上电主动上报的 banner」与「对 $GETA! 的响应」。

步骤：
 1. 打开串口、清空缓冲，静默 1.5 秒 -> 记录是否有主动数据（banner）
 2. 发 $GETA!（固件里应返回 AAA）
 3. 发 $DRS!（固件里会打印 module / bias / preCmd，可读出固件状态）
 4. 全程打印原始字节（含不可见字符），不预设任何期望
"""
import sys
import time

try:
    import serial
except ImportError:
    sys.exit('缺少 pyserial')

PORT = '/dev/ttyUSB0'
BAUD = 115200


def dump(tag, data):
    if not data:
        print('%-22s (无数据)' % tag)
        return
    printable = data.decode('utf-8', 'replace').replace('\r', '<CR>').replace('\n', '<LF>')
    print('%-22s len=%-3d %r' % (tag, len(data), printable))


def main():
    try:
        ser = serial.Serial(PORT, BAUD, timeout=0.5, write_timeout=0.5)
    except Exception as e:
        sys.exit('打开 %s 失败：%s' % (PORT, e))

    try:
        # 1. 静默观察
        ser.reset_input_buffer()
        time.sleep(1.5)
        silent = ser.read(256)
        dump('[1] 静默期主动数据', silent)

        # 2. GETA 探针
        ser.reset_input_buffer()
        ser.write(b'$GETA!')
        ser.flush()
        time.sleep(0.5)
        dump('[2] 对 $GETA! 的响应', ser.read(256))

        # 3. DRS：固件会打印 module/bias/preCmd
        ser.reset_input_buffer()
        ser.write(b'$DRS!')
        ser.flush()
        time.sleep(0.8)
        dump('[3] 对 $DRS! 的响应', ser.read(512))

        # 4. 再等一会，看是否有周期数据
        ser.reset_input_buffer()
        time.sleep(1.5)
        dump('[4] 静默期(第二次)', ser.read(256))

    finally:
        ser.close()


if __name__ == '__main__':
    main()

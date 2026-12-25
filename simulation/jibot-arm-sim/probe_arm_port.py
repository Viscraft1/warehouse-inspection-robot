#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""探测哪个串口后面是 Jibot1-32 机械臂。

原理：固件 parse_cmd() 里 $GETA! 是纯回显指令（返回 "AAA"），无任何机械动作。
      另外机械臂上电时 setup_uart1() 会发 "uart1 check ok!"。
      向候选串口发 $GETA!，收到 AAA 即确认是机械臂且波特率正确。

安全：只读+一个无害查询，不会让舵机动作。
"""
import glob
import sys
import time

try:
    import serial
except ImportError:
    sys.exit("缺少 pyserial")

CANDIDATES = sorted(set(
    glob.glob('/dev/ttyUSB*') + glob.glob('/dev/ttyACM*') +
    ['/dev/ttyS1', '/dev/ttyS2']
))

PROBE = b'$GETA!'
EXPECT = b'AAA'


def probe(port, baud=115200):
    """返回 (是否匹配, 收到的原始数据, 备注)"""
    try:
        ser = serial.Serial(port, baud, timeout=0.6, write_timeout=0.6)
    except Exception as e:
        return False, b'', 'open fail: %s' % e

    try:
        ser.reset_input_buffer()
        ser.write(PROBE)
        ser.flush()
        time.sleep(0.4)
        data = ser.read(64)
        return (EXPECT in data), data, ''
    except Exception as e:
        return False, b'', 'rw fail: %s' % e
    finally:
        try:
            ser.close()
        except Exception:
            pass


def main():
    print('候选串口：', ', '.join(CANDIDATES) if CANDIDATES else '(无)')
    print()
    found = []
    for p in CANDIDATES:
        ok, data, note = probe(p)
        raw = data.decode('utf-8', 'replace').strip()
        if ok:
            print('[命中] %-16s 收到 AAA -> 这是 Jibot1 机械臂' % p)
            found.append(p)
        else:
            print('[跳过] %-16s 无响应 %s %s' % (p, ('raw=%r' % raw) if raw else '', note))

    print()
    if found:
        print('结论：机械臂在', found[0])
        print('建议：脚本里用 /dev/serial/by-id/usb-1a86_USB_Serial-if00-port0 更稳（换口也不变）')
    else:
        print('结论：未在本机找到响应的机械臂串口。')
        print('可能原因：①机械臂未上电 ②接线不在这些口 ③波特率不是 115200')
        sys.exit(2)


if __name__ == '__main__':
    main()

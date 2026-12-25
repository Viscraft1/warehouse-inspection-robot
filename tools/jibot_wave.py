#!/usr/bin/env python3
"""Jibot1 continuous right-side wave over a dedicated USB serial adapter."""
import argparse
try:
    import fcntl
except ImportError:  # Allows protocol self-tests on Windows; real control requires Linux.
    fcntl = None
import signal
import sys
import time

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    serial = list_ports = None

BAUD = 115200
STOP = b'$DST!'
STOP_ACK = b'DIGUA_JIBOT_STOP_V1\r\n'


def usb_ports():
    if list_ports is None:
        raise RuntimeError('pyserial is required on RDK X5')
    return sorted(p.device for p in list_ports.comports()
                  if p.device.startswith('/dev/ttyUSB') or '/dev/serial/by-id/' in p.device)


def select_port(requested):
    ports = usb_ports()
    if requested != 'auto':
        if requested not in ports:
            raise RuntimeError(f'{requested} is not an attached USB serial adapter; detected: {ports}')
        return requested
    if len(ports) != 1:
        raise RuntimeError(f'Expected exactly one USB serial adapter, detected: {ports}')
    return ports[0]


def command(channel, pulse, duration_ms):
    if channel not in (0, 1) or not 900 <= pulse <= 2100 or not 500 <= duration_ms <= 5000:
        raise ValueError('Unsafe servo command')
    return f'#{channel:03d}P{pulse:04d}T{duration_ms:04d}!'.encode('ascii')


def write(arm, payload):
    arm.write(payload)
    arm.flush()


def stop(arm):
    arm.reset_input_buffer()
    write(arm, STOP)
    deadline = time.monotonic() + 1.0
    while time.monotonic() < deadline:
        if arm.read_until(b'\n') == STOP_ACK:
            # The MCU clears its one-frame receive flag after sending the ACK.
            time.sleep(.02)
            return
    raise RuntimeError('No verified stop ACK; install jibot_stop_ack.patch firmware before motion')


def run(arm, cycles=None, sleep=time.sleep):
    completed = 0
    try:
        stop(arm)
        write(arm, command(0, 1100, 1800))
        sleep(1.9)
        while cycles is None or completed < cycles:
            write(arm, command(1, 1750, 1000))
            sleep(1.0)
            write(arm, command(1, 1250, 1000))
            sleep(1.0)
            completed += 1
    finally:
        stop(arm)
    return completed


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', default='auto')
    parser.add_argument('--cycles', type=int, help='omit to wave until Ctrl+C')
    parser.add_argument('--list', action='store_true')
    parser.add_argument('--dry-run', action='store_true')
    args = parser.parse_args()
    if args.list:
        print('\n'.join(usb_ports()) or 'No USB serial adapter detected')
        return 0
    if args.cycles is not None and not 1 <= args.cycles <= 10000:
        parser.error('--cycles must be between 1 and 10000')
    if args.dry_run:
        print(*(p.decode() for p in (STOP, command(0, 1100, 1800),
                                     command(1, 1750, 1000), command(1, 1250, 1000), STOP)), sep='\n')
        return 0
    port = select_port(args.port)
    if fcntl is None:
        raise SystemExit('Real arm control requires Linux / RDK X5')
    if serial is None:
        raise SystemExit('Install python3-serial on RDK X5')
    lock = open('/tmp/digua-jibot-arm.lock', 'a')
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        raise SystemExit('Another Jibot controller is already running')
    interrupted = False
    def stop_signal(_signum, _frame):
        nonlocal interrupted
        if interrupted:
            return
        interrupted = True
        raise KeyboardInterrupt
    signal.signal(signal.SIGINT, stop_signal)
    signal.signal(signal.SIGTERM, stop_signal)
    arm = serial.Serial(port, BAUD, timeout=.2, write_timeout=1, exclusive=True)
    try:
        print(f'Checking Jibot stop firmware on {port}', flush=True)
        run(arm, args.cycles)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            stop(arm)
        finally:
            arm.close()
            lock.close()
    print('Jibot stopped', flush=True)
    return 130 if interrupted else 0


if __name__ == '__main__':
    sys.exit(main())

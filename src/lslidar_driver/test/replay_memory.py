"""Offline N10_P regression: no serial device, chassis node, or velocity publisher."""
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile

def packet(degree, invalid=False):
    data = bytearray(108)
    data[:4] = bytes([0xa5, 0x5a, 108, 0])
    data[5:7] = int(degree*100).to_bytes(2, 'big')
    for i in range(16):
        for echo in (0, 3):
            offset = 7+6*i+echo
            data[offset:offset+2] = (65535 if invalid else 2000).to_bytes(2, 'big')
            data[offset+2] = 100
    data[105:107] = int(((degree+15) % 360)*100).to_bytes(2, 'big')
    data[-1] = sum(data[:-1]) & 255
    return data.hex().encode()+b'\r\n'

baseline = sys.argv[2:] == ['--expect-unsafe']
env = dict(os.environ, ROS_DOMAIN_ID='85', ROS_LOCALHOST_ONLY='1',
           ASAN_OPTIONS='detect_leaks=0:halt_on_error=1')
cases = dict(invalid_returns=packet(0, True),
             zero_degree_sweep=b''.join(packet(degree) for degree in range(0, 360, 15)),
             oversized_line=(b'a55a'+b'00'*999+b'\r\n'))
with tempfile.TemporaryDirectory(prefix='lslidar-memory-test-') as directory:
    for name, data in cases.items():
        source = Path(directory)/(name+'.txt')
        source.write_bytes(data)
        log = Path(directory)/(name+'.log')
        args = [sys.argv[1], '--ros-args', '-p', 'interface_selection:=serial',
                '-p', 'lidar_name:=N10_P', '-p', 'in_file_name:='+str(source),
                '-p', 'pubScan:=true', '-p', 'pubPointCloud2:=false',
                '-p', 'use_gps_ts:=false', '-p', 'compensation:=false']
        with log.open('wb') as output:
            process = subprocess.Popen(args, env=env, stdout=output, stderr=subprocess.STDOUT)
            try:
                process.wait(timeout=4)
            except subprocess.TimeoutExpired:
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(timeout=4)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()
                    raise AssertionError(name+': driver did not stop cleanly')
        text = log.read_text(errors='replace')
        (Path('/tmp')/('codex-lslidar-memory-'+name+'.log')).write_text(text)
        unsafe = 'AddressSanitizer' in text or 'runtime error:' in text
        if baseline:
            assert unsafe, name+': expected baseline memory error\n'+text[-3000:]
            print(name, next((line for line in text.splitlines() if 'SUMMARY:' in line), 'ASan error reproduced'), flush=True)
        else:
            assert process.returncode == 0 and not unsafe, name+': failed\n'+text[-4000:]
            print(name, 'PASS (memory-safe replay and clean SIGINT)', flush=True)

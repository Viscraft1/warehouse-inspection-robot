"""Read-only stationary scan check. No velocity or initial-pose publisher."""
import json
import math
from pathlib import Path
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

rclpy.init()
node = rclpy.create_node('stationary_lidar_stream_check')
rows = []
errors = []

def receive(scan):
    count = len(scan.ranges)
    stamp = scan.header.stamp.sec+scan.header.stamp.nanosec/1e9
    if count < 2 or len(scan.intensities) != count:
        errors.append('array lengths')
    if not math.isfinite(scan.angle_increment) or scan.angle_increment <= 0:
        errors.append('angle increment')
    elif abs((scan.angle_max-scan.angle_min)/scan.angle_increment-(count-1)) > .02:
        errors.append('angle metadata differs from array length')
    if not 0 < scan.scan_time < 1 or scan.time_increment <= 0:
        errors.append('scan timing')
    age = time.time()-stamp
    if age < -.1 or age > 1:
        errors.append('stale or future timestamp')
    if rows and stamp <= rows[-1][0]:
        errors.append('non-increasing timestamp')
    finite = sum(math.isfinite(value) and scan.range_min <= value <= scan.range_max for value in scan.ranges)
    rows.append([stamp, count, age, finite])

sub = node.create_subscription(LaserScan, '/scan', receive, qos_profile_sensor_data)
deadline = time.monotonic()+60
print('READ_ONLY_SCAN_CHECK_STARTED', flush=True)
while time.monotonic() < deadline:
    rclpy.spin_once(node, timeout_sec=.1)
report = dict(messages=len(rows), errors=list(set(errors)),
              frequency_hz=(len(rows)-1)/(rows[-1][0]-rows[0][0]) if len(rows)>1 else 0,
              point_count_range=[min(r[1] for r in rows), max(r[1] for r in rows)] if rows else [],
              max_message_age_s=max((r[2] for r in rows), default=None),
              min_finite_returns=min((r[3] for r in rows), default=0))
Path('/tmp/codex-lidar-stream-check.json').write_text(json.dumps(report, indent=2))
print(json.dumps(report, indent=2), flush=True)
assert len(rows) > 300 and not errors and report['min_finite_returns'] > 10
node.destroy_node()
rclpy.shutdown()

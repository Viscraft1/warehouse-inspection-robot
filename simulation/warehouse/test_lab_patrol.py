"""Replay the saved lab route, including return, in simulation domain 84 only."""
import json
import os
from pathlib import Path
import subprocess
import sys

assert os.environ.get('ROS_DOMAIN_ID') == '84', 'Never run this test on the real robot domain'
assert os.environ.get('ROS_LOCALHOST_ONLY') == '1'
repo = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(repo/'touchscreen'))
from mission import PatrolMap

map_path = repo/'maps/real/labmap.yaml'
summary = json.loads(Path('/tmp/digua-warehouse-sim/summary.json').read_text())
assert Path(summary['map']).resolve() == map_path.resolve(), 'Simulator must use labmap'
points = PatrolMap(map_path).load(repo/'maps/real/labmap_patrol_points.yaml')
assert len(points) == 6, 'Expected five inspection goals and one return goal'
output = Path(sys.argv[1]) if len(sys.argv) == 2 else Path('/tmp/digua-lab-patrol-test')
output.mkdir(parents=True, exist_ok=True)
for index, point in enumerate(points, 1):
    print(f'LAB GOAL {index}/{len(points)}: {point}', flush=True)
    subprocess.run([sys.executable, str(Path(__file__).with_name('test_corner_drive.py')),
                    str(output/f'point_{index}.json'), str(point['x']), str(point['y']),
                    str(point['yaw'])], check=True)
print('PASS: five inspection points followed by return to the saved position and heading', flush=True)

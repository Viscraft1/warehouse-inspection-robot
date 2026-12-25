#!/usr/bin/env python3

import argparse
import json
import math
import subprocess
import sys
from pathlib import Path

import yaml


def default_output_path() -> Path:
    cwd = Path.cwd().resolve()
    for candidate in (cwd, *cwd.parents):
        if (candidate / 'src' / 'origincar_sim').exists() and (candidate / 'maps' / 'sim').exists():
            return candidate / 'maps' / 'sim' / 'cone_poses.yaml'
    return cwd / 'cone_poses.yaml'


def quaternion_to_yaw(orientation: dict) -> float:
    x = float(orientation.get('x', 0.0) or 0.0)
    y = float(orientation.get('y', 0.0) or 0.0)
    z = float(orientation.get('z', 0.0) or 0.0)
    w = float(orientation.get('w', 1.0) or 1.0)
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def main() -> int:
    parser = argparse.ArgumentParser(
        description='Save current Gazebo traffic cone poses to a YAML file.'
    )
    parser.add_argument('--world', default='origincar_5m_map_world')
    parser.add_argument('--prefix', default='traffic_cone')
    parser.add_argument('--output', default=str(default_output_path()))
    parser.add_argument('--timeout', type=float, default=5.0)
    args = parser.parse_args()

    topic = f'/world/{args.world}/pose/info'
    cmd = ['ign', 'topic', '-e', '-n', '1', '-t', topic, '--json-output']

    try:
        result = subprocess.run(
            cmd,
            check=False,
            capture_output=True,
            text=True,
            timeout=args.timeout,
        )
    except subprocess.TimeoutExpired:
        print(f'Timed out waiting for Gazebo topic: {topic}', file=sys.stderr)
        return 1

    if result.returncode != 0:
        stderr = result.stderr.strip()
        print(stderr or f'Failed to read Gazebo topic: {topic}', file=sys.stderr)
        return result.returncode

    lines = [line.strip() for line in result.stdout.splitlines() if line.strip()]
    if not lines:
        print(f'No pose data received from topic: {topic}', file=sys.stderr)
        return 1

    try:
        message = json.loads(lines[-1])
    except json.JSONDecodeError as exc:
        print(f'Failed to parse Gazebo pose JSON: {exc}', file=sys.stderr)
        return 1

    cones = []
    for pose in message.get('pose', []):
        name = str(pose.get('name', ''))
        if not name.startswith(args.prefix):
            continue
        position = pose.get('position', {})
        orientation = pose.get('orientation', {})
        cones.append({
            'name': name,
            'x': round(float(position.get('x', 0.0) or 0.0), 6),
            'y': round(float(position.get('y', 0.0) or 0.0), 6),
            'z': round(float(position.get('z', 0.0) or 0.0), 6),
            'yaw': round(quaternion_to_yaw(orientation), 6),
        })

    output_path = Path(args.output).expanduser().resolve()
    output_path.parent.mkdir(parents=True, exist_ok=True)
    payload = {
        'world': args.world,
        'cones': cones,
    }
    with output_path.open('w', encoding='utf-8') as stream:
        yaml.safe_dump(payload, stream, allow_unicode=True, sort_keys=False)

    print(f'Saved {len(cones)} cone pose(s) to {output_path}')
    return 0


if __name__ == '__main__':
    sys.exit(main())

"""Integration check against the running isolated simulation; does not drive the robot."""
import json
import math
import os
from pathlib import Path
import time

import rclpy
from rclpy.action import ActionClient
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose
from nav2_msgs.srv import GetCostmap
from PIL import Image
import yaml
from tf2_ros import Buffer, TransformListener
from make_keepout import has_shelf_clearance


def main():
    assert os.environ.get('ROS_DOMAIN_ID') == '84', 'Use the isolated simulation domain'
    rclpy.init()
    node = rclpy.create_node('shelf_keepout_integration_test')
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    runtime = Path('/tmp/digua-warehouse-sim')
    meta = yaml.safe_load((runtime/'keepout.yaml').read_text())
    mask = Image.open(meta['image']).convert('L')
    res = meta['resolution']
    ox, oy, _ = meta['origin']
    source_meta = yaml.safe_load((runtime/'map.yaml').read_text())
    source = Image.open(source_meta['image']).convert('L')
    summary = json.loads((runtime/'summary.json').read_text())
    raw_meta_path = Path(summary['keepout'])
    raw_meta = yaml.safe_load(raw_meta_path.read_text())
    clearance = Image.open(raw_meta_path.parent/raw_meta['image']).convert('L')

    def world(px, py):
        return ox + (px+.5)*res, oy + (mask.height-py-.5)*res

    def forbidden(x, y):
        px, py = math.floor((x-ox)/res), mask.height-1-math.floor((y-oy)/res)
        return not (0 <= px < mask.width and 0 <= py < mask.height) or mask.getpixel((px, py)) == 0

    maps = {}
    for name in ('global', 'local'):
        service = node.create_client(GetCostmap, f'/{name}_costmap/get_costmap')
        assert service.wait_for_service(timeout_sec=20), f'{name} costmap unavailable'
        future = service.call_async(GetCostmap.Request())
        rclpy.spin_until_future_complete(node, future, timeout_sec=45)
        assert future.done(), f'{name} costmap query timed out'
        costmap = future.result().map
        # Local costmap coordinates are odom, not map; account for AMCL's transform.
        frame = costmap.header.frame_id
        tx, ty, cosine, sine = 0., 0., 1., 0.
        if frame != 'map':
            deadline = time.monotonic()+5
            while not buffer.can_transform('map', frame, rclpy.time.Time()) and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=.1)
            tf = buffer.lookup_transform('map', frame, rclpy.time.Time()).transform
            tx, ty = tf.translation.x, tf.translation.y
            q = tf.rotation
            yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
            cosine, sine = math.cos(yaw), math.sin(yaw)
        marked = 0
        expected = 0
        for y in range(costmap.metadata.size_y):
            for x in range(costmap.metadata.size_x):
                wx = costmap.metadata.origin.position.x + (x+.5)*costmap.metadata.resolution
                wy = costmap.metadata.origin.position.y + (y+.5)*costmap.metadata.resolution
                wx, wy = tx+cosine*wx-sine*wy, ty+sine*wx+cosine*wy
                px, py = math.floor((wx-ox)/res), mask.height-1-math.floor((wy-oy)/res)
                if (0 <= px < mask.width and 0 <= py < mask.height
                        and mask.getpixel((px, py)) == 0 and source.getpixel((px, py)) > 250):
                    expected += 1
                    if costmap.data[y*costmap.metadata.size_x+x] == 254:
                        marked += 1
        assert marked > 0, f'{name} costmap contains no lethal keepout cells'
        assert marked / expected > .95, f'{name} keepout not applied: {marked}/{expected}'
        maps[name] = costmap
        print(name.upper(), 'LETHAL_KEEPOUT_CELLS', marked, flush=True)

    def cost(px, py):
        x, y = world(px, py)
        m = maps['global']
        cx = math.floor((x-m.metadata.origin.position.x)/m.metadata.resolution)
        cy = math.floor((y-m.metadata.origin.position.y)/m.metadata.resolution)
        if not (0 <= cx < m.metadata.size_x and 0 <= cy < m.metadata.size_y):
            return 255
        return m.data[cy*m.metadata.size_x+cx]

    # These bands lie above and below the upper shelf in the user's annotation.
    pairs = [(x, y1, y2) for x in range(420, 581, 10)
             for y1 in range(180, 201, 5) for y2 in range(265, 286, 2)
             if cost(x, y1) < 200 and cost(x, y2) < 200
             and all(not forbidden(*world(x, y)) for y in (y1, y2))
             and any(forbidden(*world(x, y)) for y in range(y1, y2))]
    assert pairs, 'No clear test endpoints on opposite sides of the shelf'
    x, y1, y2 = pairs[len(pairs)//2]
    client = ActionClient(node, ComputePathToPose, '/compute_path_to_pose')
    assert client.wait_for_server(timeout_sec=20)
    request = ComputePathToPose.Goal()
    request.use_start = True
    request.planner_id = 'GridBased'
    for attribute, pixel in [('start', (x, y1)), ('goal', (x, y2))]:
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.pose.position.x, pose.pose.position.y = world(*pixel)
        pose.pose.orientation.w = 1.
        setattr(request, attribute, pose)
    future = client.send_goal_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=15)
    assert future.done() and future.result().accepted, 'Planning request rejected'
    result_future = future.result().get_result_async()
    rclpy.spin_until_future_complete(node, result_future, timeout_sec=45)
    assert result_future.done(), 'Planning timed out'
    result = result_future.result()
    assert result.status == 4, f'Planning failed: {result.status}'
    points = [(p.pose.position.x, p.pose.position.y) for p in result.result.path.poses]
    assert len(points) > 2
    length = 0.
    for a, b in zip(points, points[1:]):
        distance = math.dist(a, b)
        length += distance
        for step in range(math.ceil(distance/(res/2))+1):
            ratio = min(1., step*(res/2)/max(distance, 1e-9))
            wx, wy = a[0]+ratio*(b[0]-a[0]), a[1]+ratio*(b[1]-a[1])
            assert has_shelf_clearance(clearance, raw_meta, wx, wy), f'Path violates 0.30m shelf clearance at {(wx, wy)}'
    direct = math.dist(points[0], points[-1])
    assert length > direct*1.5, 'Expected a detour around the shelf'
    report = dict(status=result.status, path_length=length, direct_distance=direct,
                  start=points[0], goal=points[-1], poses=len(points), crosses_keepout=False,
                  shelf_clearance_checked_m=.30)
    (runtime/'keepout_test_result.json').write_text(json.dumps(report, indent=2))
    print('KEEPOUT_TEST_PASSED', json.dumps(report), flush=True)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

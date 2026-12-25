"""Verify that Digua bypass stops before a fully blocked simulated corridor."""
import json
import math
from pathlib import Path
import time
import rclpy
from test_fast_lab import Benchmark


class ObservationComplete(RuntimeError):
    pass


class BlockedBenchmark(Benchmark):
    def check_timeout(self):
        if self.started is not None and time.monotonic()-self.started > 10:
            raise ObservationComplete()


def main():
    rclpy.init()
    node = BlockedBenchmark()
    report = {'passed': False}
    try:
        node.preflight()
        node.load_profile()
        assert node.profile['obstacle_scenario'] == 'wall'
        node.started = time.monotonic()
        try:
            node.run_route()
            raise AssertionError('Blocked mission must not report success')
        except ObservationComplete:
            pass
        except RuntimeError as error:
            # An aborted navigation action is also acceptable if the car stays stopped.
            report['navigation_error'] = str(error)
            while time.monotonic()-node.started <= 10:
                try:
                    rclpy.spin_once(node, timeout_sec=.05)
                except ObservationComplete:
                    break
        samples = list(node.samples)
        assert samples, 'Ground truth must be observed'
        tail = [s for s in samples if s[0] >= samples[-1][0]-1.]
        assert tail[-1][0]-tail[0][0] >= .8, 'Need a full stationary observation window'
        assert all(abs(s[5]) < .01 and abs(s[6]) < .01 for s in tail), 'Robot did not stop on its own'
        assert math.hypot(tail[-1][2]-tail[0][2], tail[-1][3]-tail[0][3]) < .01, 'Stopped robot is still drifting'
        node.started = None
        node.stop()
        obstacle = node.profile['obstacles'][0]
        maximum_x = max(s[2] for s in samples)
        assert maximum_x <= obstacle['x']-obstacle['width']/2-.30+.02, 'Robot approached wall too closely'
        assert all(abs(v) < .01 for v in node.speed), 'Robot did not stop'
        assert len(node.visits) <= 1, 'Robot must not pass through the wall to the second point'
        assert any('failed' in s for s in node.bypass_statuses), 'No failed-bypass safety decision observed'
        report.update(passed=True, maximum_x=maximum_x, final_ground_truth=node.truth,
                      final_speed=node.speed, statuses=node.bypass_statuses, samples=samples)
        print('BLOCKED SIM PASSED', {k: v for k, v in report.items() if k not in ('samples', 'statuses')})
    finally:
        node.started = None
        node.stop()
        Path('/tmp/codex-blocked-lab-report.json').write_text(json.dumps(report))
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

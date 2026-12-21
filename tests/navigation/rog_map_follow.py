"""Check the local map a map-fixed display can show while the chassis moves."""
import csv
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

from isolation import require_local_domain


def startup_delay_ms(samples, csv_path):
    """Compare initial 10 cm crossings using simulator truth only for scoring."""
    def crossing(points):
        _, origin = next(points)
        for t, xy in points:
            # PointCloud2 float coordinates can lose sub-micrometre precision.
            if math.dist(origin, xy) >= .1 - 1e-5:
                return t
        raise AssertionError('No 10 cm displacement')

    field_time = crossing((t / 1e9, center) for t, _, _, center in samples)
    with csv_path.open() as file:
        chassis_time = crossing(
            (float(r['t_s']), (float(r['chassis_x_m']), float(r['chassis_y_m'])))
            for r in csv.DictReader(file) if float(r['t_s']) >= samples[0][0] / 1e9)
    return round((field_time - chassis_time) * 1000)


def main():
    require_local_domain()
    root = Path(__file__).resolve().parents[2]
    out = root / 'output' / f'rog-map-follow-{time.time_ns()}'
    out.mkdir()
    print(out, flush=True)
    rclpy.init()
    node = rclpy.create_node('rog_map_follow', parameter_overrides=[
        Parameter('use_sim_time', value=True)])
    buffer = Buffer(node=node)
    listener = TransformListener(buffer, node)
    goal = node.create_publisher(PoseStamped, '/sentry/rviz/goal_pose', 10)
    status, grids, fields, pending, samples = {}, {}, {}, [], []
    occupied = set()
    visible = None
    process = None

    def field(msg):
        if not msg.width:
            return
        # The distance field is a dense row-major XYZI raster. Read its two
        # opposite corners using the actual stride (including any padding).
        stamp = Time.from_msg(msg.header.stamp)
        assert msg.header.frame_id == 'camera_init' and msg.height == 1
        assert [(f.name, f.offset) for f in msg.fields[:2]] == [('x', 0), ('y', 4)]
        xy = np.ndarray((msg.width, 2), dtype='<f4', buffer=msg.data,
                        strides=(msg.point_step, 4))
        center = ((xy[0] + xy[-1]) * .5).tolist()
        fields[stamp.nanoseconds] = center
        pending.append((stamp, center))
        del pending[:-10]

    def grid(msg):
        assert msg.header.frame_id == 'camera_init'
        info = msg.info
        origin = info.origin.position
        grids[Time.from_msg(msg.header.stamp).nanoseconds] = (
            origin.x + .5 * info.width * info.resolution,
            origin.y + .5 * info.height * info.resolution)

    def sample():
        nonlocal visible
        if not buffer.can_transform('camera_init', 'base_link', Time()):
            return
        for i in reversed(range(len(pending))):
            stamp, center = pending[i]
            if buffer.can_transform('map', 'camera_init', stamp):
                visible = (stamp.nanoseconds, center)
                del pending[:i + 1]
                break
        if visible is not None:
            p = buffer.lookup_transform('camera_init', 'base_link', Time()).transform.translation
            samples.append((node.get_clock().now().nanoseconds, [p.x, p.y], *visible))

    def until(done, timeout):
        deadline = time.monotonic() + timeout
        while not done():
            if process.poll() is not None or time.monotonic() >= deadline:
                raise RuntimeError(f'No progress, see {out}/console.log, status {status}')
            rclpy.spin_once(node, timeout_sec=.02)

    node.create_subscription(String, '/sentry/navigation/status',
                             lambda m: status.update(json.loads(m.data)),
                             QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    node.create_subscription(PointCloud2, '/rog_map/field', field, qos_profile_sensor_data)
    node.create_subscription(OccupancyGrid, '/rog_map/layer_value', grid, qos_profile_sensor_data)
    node.create_subscription(PointCloud2, '/rog_map/occupied',
                             lambda m: occupied.add(Time.from_msg(m.header.stamp).nanoseconds),
                             qos_profile_sensor_data)
    node.create_timer(.02, sample)
    try:
        deadline = time.monotonic() + .5
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.02)
        if node.count_publishers('/clock') or goal.get_subscription_count():
            raise RuntimeError('DDS domain already in use')
        with (out / 'console.log').open('w') as log:
            process = subprocess.Popen([
                './run.bash', '--scene', 'rmuc-2026', '--phase', 'full', '--headless',
                '--no-gamepad', '--lidar-backend', 'warp', '--duration', '45', '--output', str(out)
            ], cwd=root, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        until(lambda: status.get('executor') == 'active' and status.get('connected')
              and goal.get_subscription_count() and samples, 60)
        target = PoseStamped()
        target.header.frame_id = 'map'
        target.pose.position.x, target.pose.position.y = 9.90, 4.35
        target.pose.orientation.w = 1.
        start = node.get_clock().now().nanoseconds
        goal.publish(target)
        until(lambda: node.get_clock().now().nanoseconds >= start + 10_000_000_000, 35)
    finally:
        if process and process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=15)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()
        node.destroy_node()
        rclpy.shutdown()
        (out / 'samples.json').write_text(json.dumps(samples))

    moving = [s for prev, s in zip(samples, samples[5:])
              if s[0] >= start and math.dist(prev[1], s[1]) > .05]
    assert len(moving) >= 100 and math.dist(moving[0][1], moving[-1][1]) > 3
    errors = [math.dist(s[1], s[3]) for s in moving]
    common = fields.keys() & grids.keys() & occupied
    result = dict(samples=len(moving), matched_frames=len(common),
                  startup_delay_ms=startup_delay_ms(samples, out / 'simulation.csv'),
                  p95_m=float(np.percentile(errors, 95)), peak_m=max(errors),
                  p95_age_ms=float(np.percentile([(s[0] - s[2]) / 1e6 for s in moving], 95)))
    print(result)
    (out / 'result.json').write_text(json.dumps(result, indent=2))
    assert len(common) >= 30 and all(math.dist(grids[t], fields[t]) < 1e-4 for t in common)
    assert abs(result['startup_delay_ms']) < 300, result
    assert result['p95_m'] < .25, result


if __name__ == '__main__':
    main()

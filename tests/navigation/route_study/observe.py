"""Record timestamped ROGMap grids and map transforms alongside one 49 s route study."""

import sys
import time
from pathlib import Path

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from tf2_ros import Buffer, TransformListener

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from isolation import require_local_domain


def observe(out):
    require_local_domain()
    rclpy.init(args=[])
    node = rclpy.create_node(
        "portal_sample", parameter_overrides=[Parameter("use_sim_time", value=True)]
    )
    buf = Buffer(node=node)
    listener = TransformListener(buf, node)
    frames = {}
    samples = {}

    def capture(msg, name):
        t = Time.from_msg(msg.header.stamp).nanoseconds
        if not 7e9 < t < 38e9:
            return
        if msg.header.frame_id != "camera_init":
            raise ValueError("expected camera_init observations")
        frame = frames.setdefault(t, {})
        if isinstance(msg, OccupancyGrid):
            info = msg.info
            origin = info.origin.position
            geometry = (origin.x, origin.y, info.resolution)
            if frame.setdefault("info", geometry) != geometry:
                raise ValueError("inconsistent occupancy origins")
            frame[name] = (
                np.frombuffer(msg.data, dtype=np.int8).reshape(info.height, info.width).copy()
            )
        elif msg.width:
            if (
                msg.is_bigendian
                or msg.height != 1
                or [(f.name, f.offset) for f in msg.fields[:3]] != [("x", 0), ("y", 4), ("z", 8)]
            ):
                raise ValueError("unexpected point cloud format")
            frame[name] = np.ndarray(
                (msg.width, 3), "<f4", msg.data, strides=(msg.point_step, 4)
            ).copy()

    for topic in ["layer_value_static", "layer_value_dynamic", "layer_terrain", "occupied"]:
        node.create_subscription(
            PointCloud2 if topic == "occupied" else OccupancyGrid,
            "/rog_map/" + topic,
            lambda msg, name=topic: capture(msg, name),
            qos_profile_sensor_data,
        )
    deadline = time.monotonic() + 110
    try:
        while time.monotonic() < deadline and node.get_clock().now().nanoseconds < 40e9:
            rclpy.spin_once(node, timeout_sec=0.02)
            for t in list(frames):
                if t + 300_000_000 > node.get_clock().now().nanoseconds:
                    continue
                frame = frames.pop(t)
                stamp = Time(nanoseconds=t, clock_type=node.get_clock().clock_type)
                if not buf.can_transform("map", "camera_init", stamp):
                    continue
                tr = buf.lookup_transform("map", "camera_init", stamp).transform
                a, q = tr.translation, tr.rotation
                frame["tf"] = [a.x, a.y, a.z, q.x, q.y, q.z, q.w]
                for k, v in frame.items():
                    samples[f"{t}_{k}"] = v
        if not samples:
            raise RuntimeError("no synchronized ROGMap frames")
        with out.open("xb") as stream:
            np.savez_compressed(stream, **samples)
    finally:
        listener.unregister()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    observe(Path(sys.argv[1]).with_suffix(".npz"))

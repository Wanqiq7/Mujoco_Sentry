"""Optional read-only, simulation-clock TF sampling for tunnel_localization.py."""
import json
import math

from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener


def planar(transform):
    p = transform.transform.translation
    q = transform.transform.rotation
    return [p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y),
                                  1 - 2 * (q.y * q.y + q.z * q.z))]


def collect(node, out):
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    rows = []

    def sample(message):
        now = Time.from_msg(message.header.stamp).nanoseconds * 1e-9
        if rows and 0 <= now - rows[-1]["observed_s"] < 0.019999:
            return
        row = {"observed_s": now}
        rows.append(row)
        try:
            # tf2 composes the full 3D chain at its latest common stamp. Project
            # to the plane only afterwards, even when the chassis is on a ramp.
            pose = buffer.lookup_transform("map", "base_link", Time())
            stamp = Time.from_msg(pose.header.stamp)
            odom = buffer.lookup_transform("camera_init", "base_link", stamp)
            correction = buffer.lookup_transform("map", "camera_init", stamp)
            row.update(t=stamp.nanoseconds * 1e-9, estimate=planar(pose),
                       odom=planar(odom), map_odom=planar(correction))
        except TransformException as exc:
            row["missing"] = str(exc)

    sub = node.create_subscription(Odometry, "/sim/ground_truth/odom", sample,
                                   qos_profile_sensor_data)

    def finish():
        node.destroy_subscription(sub)
        listener.unregister()
        with (out / "localization.json").open("x") as stream:
            json.dump(rows, stream, allow_nan=False)

    return finish

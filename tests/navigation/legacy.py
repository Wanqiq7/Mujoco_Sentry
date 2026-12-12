"""Exercise the installed adapter callbacks without creating a node or publishing to DDS."""

import logging
import math
from pathlib import Path

from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from sentry_simulation import cmd_vel_adapter
from parameters import literals


class Adapter(cmd_vel_adapter.SentrySimCmdAdapter):
    # Replace ROS transport and the clock, not yaw prediction, timeout, or conversion.
    def __init__(self):
        self._command_timeout = literals(
            Path(cmd_vel_adapter.__file__), "declare_parameter"
        )["command_timeout"]
        self._input_frame = "camera_init"
        self._gimbal_topic = ""
        self._tf_buffer = self
        self._predict_body_yaw = True
        self._sent_timeout_stop = False
        self._last_command_time = self._last_passage_time = None
        self.output = None

    def lookup_transform(self, parent, child, time):
        if (parent, child) != ("camera_init", "base_link"):
            raise ValueError((parent, child))
        return self.transform

    def get_logger(self):
        return logging.getLogger("adapter")

    def _now_seconds(self):
        return self.tick * 1000000 * 1e-9

    def _publish_command(self, msg):
        if self.output is not None:
            raise ValueError("multiple deliveries in one tick")
        self.output = msg

    def advance(self, tick, event, upstream, downstream):
        self.tick = tick
        self.output = None
        self.transform = TransformStamped()
        stamp = self.transform.header.stamp
        stamp.sec, ms = divmod(tick - event.odom, 1000)
        stamp.nanosec = ms * 1000000
        self.transform.transform.rotation.w = math.cos(event.yaw / 2)
        self.transform.transform.rotation.z = math.sin(event.yaw / 2)
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self._input_frame
        odom.child_frame_id = "base_link"
        odom.twist.twist.angular.z = event.rate
        self._odometry_callback(odom)
        if upstream:
            msg = Twist()
            msg.linear.x = math.nan if event.invalid else event.x
            msg.linear.y = event.y
            msg.angular.z = event.w
            self._command_callback(msg)
        if tick % 50 == 0:
            self._watchdog_callback()
        if self.output is None or not downstream:
            return [0, 0, 0, 0, int(event.reset)]
        return [
            1,
            self.output.linear.x,
            self.output.linear.y,
            self.output.angular.z,
            int(event.reset),
        ]


def replay_adapter(name, events):
    adapter = Adapter()
    rows = []
    for t, event in enumerate(events):
        # A stopped source sends no updates; a dropped link still receives upstream samples.
        upstream = event.delivered
        downstream = True
        if name == "upstream":
            upstream = t == 0 or (t >= 310 and event.delivered)
        elif name in ("downstream", "repeat"):
            upstream = t % 10 == 0
            downstream = event.delivered
        rows.append(adapter.advance(t, event, upstream, downstream))
    return rows

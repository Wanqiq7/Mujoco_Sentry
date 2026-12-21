#!/usr/bin/env python3
"""Convert navigation velocities to chassis coordinates and route passage control."""

import math

from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformException, TransformListener

from sentry_sim_runtime.kinematics import adapt_command


YAW_PREDICTION_HORIZON = .25


class SentrySimCmdAdapter(Node):
    def __init__(self):
        super().__init__("sentry_sim_cmd_adapter")
        chassis_type = self.declare_parameter("chassis_type", "omni").value
        if chassis_type not in ("omni", "ackermann", "swerve"):
            raise ValueError("unsupported navigation chassis type")
        self._stamped = chassis_type == "swerve"
        self._input_frame = self.declare_parameter("input_frame", "base_link").value
        self._predict_body_yaw = self.declare_parameter("predict_body_yaw", False).value
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._odometry = None
        self._passage_active = False
        if self._predict_body_yaw:
            self.create_subscription(Odometry, "/chassis/odom", self._odometry_callback, 10)
        if self.declare_parameter("tunnel_passage", False).value:
            self.create_subscription(
                Bool, "/sentry/gimbal/passage_active", self._passage_owner,
                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
            )
            self.create_subscription(Twist, "/sentry/gimbal/passage_cmd_vel", self._passage_callback, 10)
        self._publisher = self.create_publisher(
            TwistStamped if self._stamped else Twist,
            self.declare_parameter("output_topic", "/sim/cmd_vel").value, 10,
        )
        self.create_subscription(
            Twist, self.declare_parameter("input_topic", "/cmd_vel_mpc").value,
            self._command_callback, 10,
        )

    def _now_seconds(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _body_yaw(self):
        if self._input_frame == "base_link":
            return 0.0
        try:
            transform = self._tf_buffer.lookup_transform(
                self._input_frame, "base_link", rclpy.time.Time()
            )
        except TransformException:
            return None
        q = transform.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        if self._predict_body_yaw and self._odometry is not None:
            odometry = self._odometry
            rate = odometry.twist.twist.angular.z
            if odometry.child_frame_id == "base_link" and math.isfinite(rate):
                now = self._now_seconds()
                tf_stamp, odom_stamp = transform.header.stamp, odometry.header.stamp
                elapsed = now - (tf_stamp.sec + tf_stamp.nanosec * 1e-9)
                odometry_age = now - (odom_stamp.sec + odom_stamp.nanosec * 1e-9)
                # Use the measured transform directly when prediction is unavailable.
                if (0. <= elapsed <= YAW_PREDICTION_HORIZON
                        and 0. <= odometry_age <= YAW_PREDICTION_HORIZON):
                    yaw += rate * elapsed
        return yaw

    def _odometry_callback(self, message):
        self._odometry = message

    def _passage_owner(self, message):
        if self._passage_active and not message.data:
            self._publish_command(Twist())
        self._passage_active = message.data

    def _passage_callback(self, message):
        if self._passage_active:
            self._forward(message, 0.)

    def _command_callback(self, message):
        if self._passage_active:
            return
        yaw = self._body_yaw()
        if yaw is not None and math.isfinite(yaw):
            self._forward(message, yaw)

    def _forward(self, message, yaw):
        values = message.linear.x, message.linear.y, message.angular.z
        if not all(map(math.isfinite, values)):
            return
        command = Twist()
        command.linear.x, command.linear.y, command.angular.z = adapt_command("omni", *values, yaw)
        self._publish_command(command)

    def _publish_command(self, message: Twist) -> None:
        if self._stamped:
            stamped = TwistStamped()
            stamped.header.stamp = self.get_clock().now().to_msg()
            stamped.header.frame_id = "base_link"
            stamped.twist = message
            self._publisher.publish(stamped)
        else:
            self._publisher.publish(message)


def main():
    rclpy.init()
    node = SentrySimCmdAdapter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()

"""Check the installed test-only navigation capture. No fallback to a device node."""

from collections import deque
import os
from pathlib import Path
import struct
import subprocess
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import UInt8MultiArray


def main():
    if (
        os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST"
        or int(os.environ.get("ROS_DOMAIN_ID", "0")) <= 0
        or os.getenv("ROS_STATIC_PEERS")
        or os.getenv("ROS_DISCOVERY_SERVER")
    ):
        raise RuntimeError("a dedicated, empty localhost domain is required")
    binary = (
        Path(get_package_prefix("ros2_libxr"))
        / "lib/ros2_libxr/chassis_command_capture"
    )
    rclpy.init()
    node = rclpy.create_node("navigation_frame_test")
    commands = node.create_publisher(Twist, "/cmd_vel_mpc", qos_profile_sensor_data)
    odom = node.create_publisher(Odometry, "/chassis/odom", qos_profile_sensor_data)
    packets = deque(maxlen=3)

    def observe(msg):
        # The test capture wraps a packed ChassisTarget with a 16-byte header and CRC8.
        if len(msg.data) != 30 or msg.data[28] not in (0, 1):
            raise ValueError("unexpected capture format")
        packets.append(struct.unpack("<fff?", bytes(msg.data[16:-1])))

    node.create_subscription(UInt8MultiArray, "/chassis/test/nav_packet", observe, 10)
    try:
        deadline = time.monotonic() + 1
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
        if (
            commands.get_subscription_count()
            or odom.get_subscription_count()
            or packets
        ):
            raise RuntimeError("domain in use")
        with subprocess.Popen([binary], start_new_session=True) as capture:
            try:
                for frame, child, x, valid in [
                    ("camera_init", "base_link", 0.5, True),
                    ("wrong", "base_link", 0.5, False),
                    ("camera_init", "base_link", 0.0, True),
                    ("camera_init", "wrong", 0.5, False),
                    ("camera_init", "base_link", 0.5, True),
                ]:
                    command = Twist()
                    command.linear.x = x
                    reading = Odometry()
                    reading.header.frame_id = frame
                    reading.child_frame_id = child
                    reading.pose.pose.orientation.w = 1.0
                    packets.clear()
                    end = time.monotonic() + 8
                    while len(packets) < 3 or any(
                        p != (x if valid else 0.0, 0.0, 0.0, valid) for p in packets
                    ):
                        if capture.poll() is not None or time.monotonic() > end:
                            raise RuntimeError((frame, child, packets))
                        if (
                            commands.get_subscription_count() > 1
                            or odom.get_subscription_count() > 1
                        ):
                            raise RuntimeError("unexpected consumer")
                        reading.header.stamp = node.get_clock().now().to_msg()
                        odom.publish(reading)
                        commands.publish(command)
                        rclpy.spin_once(node, timeout_sec=0.02)
                    print(frame, child, packets[-1])
            finally:
                capture.terminate()
                try:
                    capture.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    capture.kill()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

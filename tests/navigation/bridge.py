"""Run in a fresh, localhost-only Jazzy domain with a messages-only overlay."""

import argparse
import csv
import json
from pathlib import Path
import subprocess
import time

import rclpy
from isolation import require_local_domain
from rclpy.qos import qos_profile_sensor_data
from ament_index_python.packages import get_packages_with_prefixes
from livox_ros_driver2.msg import CustomMsg
from ros_interfaces.msg import YawJointState
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Bool, Empty


def ns(stamp):
    return stamp.sec * 10**9 + stamp.nanosec


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("launcher", "prefix", "output"):
        parser.add_argument(name, type=Path)
    args = parser.parse_args()
    require_local_domain()
    if {
        "sentry_simulation",
        "point_lio",
        "navi2",
        "minco_planner",
    } & get_packages_with_prefixes().keys():
        parser.error("unexpected navigation overlay")
    out = args.output.resolve()
    out.mkdir(parents=True)
    rclpy.init()
    node = rclpy.create_node("bridge_observer")
    samples = {}
    clocks = []

    def listen(topic, kind, frame):
        def observe(msg):
            stamp = ns(msg.header.stamp)
            if msg.header.frame_id != frame or stamp < 0:
                raise ValueError((topic, msg.header))
            if kind == CustomMsg and (
                stamp != msg.timebase
                or not msg.point_num
                or len(msg.points) != msg.point_num
            ):
                raise ValueError("bad scan")
            if kind == YawJointState and (
                ns(msg.receive_stamp) != stamp
                or msg.child_frame_id != "lidar_yaw_mount"
            ):
                raise ValueError("bad mount feedback")
            if kind == JointState and (
                not msg.name or len(msg.position) != len(msg.name)
            ):
                raise ValueError("missing joints")
            samples.setdefault(topic, []).append(stamp)

        node.create_subscription(kind, topic, observe, qos_profile_sensor_data)

    listen("/sim/imu", Imu, "mid360_imu")
    listen("/livox/lidar", CustomMsg, "mid360")
    listen("/sentry/yaw_joint_state", YawJointState, "base_link")
    listen("/sim/gimbal/joint_states", JointState, "base_link")
    node.create_subscription(Clock, "/clock", lambda m: clocks.append(ns(m.clock)), 10)
    pause = node.create_publisher(Bool, "/sim/pause", 10)
    step = node.create_publisher(Empty, "/sim/step", 10)
    reset = node.create_publisher(Empty, "/sim/reset", 10)
    command = [
        str(args.launcher.resolve()),
        "--phase",
        "bridge",
        "--headless",
        "--scene",
        "slalom",
        "--duration",
        "4",
        "--lidar-backend",
        "cpu",
        "--output",
        str(out),
        "--navigation-prefix",
        str(args.prefix.resolve()),
    ]
    try:
        until = time.monotonic() + 1
        while time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=0.05)
        if (
            clocks
            or samples
            or any(p.get_subscription_count() for p in (pause, step, reset))
        ):
            raise RuntimeError("domain in use")
        with subprocess.Popen(command, start_new_session=True) as child:
            try:
                end = time.monotonic() + 120
                sent = False
                while child.poll() is None:
                    if time.monotonic() > end:
                        raise TimeoutError("bridge did not exit")
                    rclpy.spin_once(node, timeout_sec=0.02)
                    if (
                        not sent
                        and len(samples) == 4
                        and len(samples["/livox/lidar"]) >= 3
                        and clocks
                        and all(
                            p.get_subscription_count() == 1
                            for p in (pause, step, reset)
                        )
                    ):

                        def spin(seconds):
                            until = time.monotonic() + seconds
                            while time.monotonic() < until:
                                rclpy.spin_once(node, timeout_sec=0.01)

                        pause.publish(Bool(data=True))
                        spin(0.3)
                        frozen = clocks[-1]
                        spin(0.4)
                        if clocks[-1] != frozen:
                            raise ValueError("clock advanced while paused")
                        step.publish(Empty())
                        spin(0.25)
                        if clocks[-1] != frozen + 1000000:
                            raise ValueError("expected one 1 ms step")
                        pause.publish(Bool(data=False))
                        spin(0.4)
                        if clocks[-1] <= frozen + 1000000:
                            raise ValueError("resume failed")
                        print("Paused, stepped 1 ms, resumed at", clocks[-1])
                        reset.publish(Empty())
                        sent = True
                if child.returncode != 0 or not sent:
                    raise RuntimeError((child.returncode, list(samples)))
            finally:
                if child.poll() is None:
                    child.terminate()
                    try:
                        child.wait(timeout=10)
                    except subprocess.TimeoutExpired:
                        child.kill()
    finally:
        node.destroy_node()
        rclpy.shutdown()
    for topic, stamps in {**samples, "/clock": clocks}.items():
        drops = [i for i in range(1, len(stamps)) if stamps[i] < stamps[i - 1]]
        if (
            len(drops) != 1
            or stamps[0] >= stamps[drops[0] - 1]
            or stamps[drops[0]] >= stamps[-1]
        ):
            raise ValueError((topic, len(stamps), drops))
        print(topic, len(stamps), "reset at sample", drops[0])
    runs = list(out.rglob("simulation.csv"))
    if (
        len(runs) != 2
        or not json.loads((out / "audit-result.json").read_text())["unchanged"]
    ):
        raise ValueError("reset or dependency audit failed")
    for csv_path in runs:
        if not csv_path.with_name("sensor-contract.yaml").is_file():
            raise ValueError("missing contract")
        with csv_path.open() as stream:
            row = next(csv.DictReader(stream))
        for key, value in [("chassis_x_m", 2), ("chassis_y_m", 1)]:
            if abs(float(row[key]) - value) > 0.001:
                raise ValueError("spawn mismatch")


if __name__ == "__main__":
    main()

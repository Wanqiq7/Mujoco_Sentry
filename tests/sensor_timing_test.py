"""Observe real ROS sensor timestamps, pause/step/reset, optionally with the GL worker."""

import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from livox_ros_driver2.msg import CustomMsg
from ros_interfaces.msg import YawJointState
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Bool, Empty, UInt32


def ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--scene", default="flat")
    parser.add_argument("--lidar-backend", default="cpu", choices=("cpu", "warp"))
    parser.add_argument("--gui", action="store_true")
    args = parser.parse_args()
    if (os.getenv("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST"
            or int(os.getenv("ROS_DOMAIN_ID", "0")) <= 0
            or any(os.getenv(k) for k in ("ROS_STATIC_PEERS", "ROS_DISCOVERY_SERVER"))):
        raise RuntimeError("Use an unused nonzero localhost-only DDS domain without peers")
    root = Path(__file__).resolve().parents[1]
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    rclpy.init()
    node = rclpy.create_node("sensor_timing_regression")
    samples = {name: [] for name in ("clock", "imu", "yaw", "joints", "lidar")}
    firmware_tasks = []
    segmented = (os.getenv("SENTRY_RMUC_AVOIDANCE") == "full"
                 and Path(args.scene).name in ("rmuc-2026", "rmuc_2026.xml"))
    lidar_period = 10_000_000 if segmented else 100_000_000
    expected_offsets = set(range(0, lidar_period, 10_000_000))
    acquisition_offsets = set()
    firmware_subscription = node.create_subscription(
        UInt32, "/sim/firmware/tasks", lambda msg: firmware_tasks.append(msg.data), 100)

    def observe(name, frame):
        def callback(msg):
            if msg.header.frame_id != frame:
                raise AssertionError((name, msg.header.frame_id))
            stamp = ns(msg.header.stamp)
            if name == "yaw" and (ns(msg.receive_stamp) != stamp
                                  or msg.mcu_stamp_us * 1000 != stamp):
                raise AssertionError("Yaw feedback timestamp changed")
            if name == "lidar":
                if stamp != msg.timebase or msg.point_num != len(msg.points) or not msg.point_num:
                    raise AssertionError("Malformed LiDAR frame")
                offsets = tuple(sorted({p.offset_time for p in msg.points}))
                acquisition_offsets.update(offsets)
                if not set(offsets).issubset(expected_offsets):
                    raise AssertionError(("LiDAR acquisition offsets", offsets))
            samples[name].append(stamp)
        return callback

    node.create_subscription(Clock, "/clock", lambda msg: samples["clock"].append(ns(msg.clock)), 100)
    for name, kind, topic, frame in (
        ("imu", Imu, "/sim/imu", "mid360_imu"),
        ("yaw", YawJointState, "/sentry/yaw_joint_state", "base_link"),
        ("joints", JointState, "/sim/gimbal/joint_states", "base_link"),
        ("lidar", CustomMsg, "/livox/lidar", "mid360"),
    ):
        node.create_subscription(kind, topic, observe(name, frame), qos_profile_sensor_data)
    pause = node.create_publisher(Bool, "/sim/pause", 10)
    step = node.create_publisher(Empty, "/sim/step", 10)
    reset = node.create_publisher(Empty, "/sim/reset", 10)

    def spin(seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.01)

    child = None
    try:
        spin(.5)
        if any(samples.values()) or any(p.get_subscription_count() for p in (pause, step, reset)):
            raise RuntimeError("DDS domain already in use")
        command = [str(root / "dist/sentry/libexec/sentry-ros-launch"),
                   "--config", str(root / "config/simulation.yaml"), "--phase", "bridge",
                   "--scene", args.scene, "--duration", "2", "--lidar-backend", args.lidar_backend,
                   "--output", str(output / "run")]
        if args.gui:
            command.append("--gui")
        with (output / "run.log").open("w") as log:
            child = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT,
                                     start_new_session=True)
            deadline = time.monotonic() + 120
            # Three small packets can arrive before firmware startup and DDS discovery finish.
            while (not all(samples.values()) or len(samples["lidar"]) < 3
                   or not firmware_tasks or firmware_tasks[-1] < 10):
                if child.poll() is not None or time.monotonic() > deadline:
                    raise RuntimeError("Sensor startup failed; inspect run.log")
                spin(.01)
            pause.publish(Bool(data=True))
            spin(.3)
            frozen = samples["clock"][-1]
            frozen_counts = {key: len(value) for key, value in samples.items()}
            spin(.25)
            if frozen_counts != {key: len(value) for key, value in samples.items()}:
                raise AssertionError("Sensors or clock advanced while paused")
            step.publish(Empty())
            spin(.25)
            if (samples["clock"][-1] != frozen + 1_000_000
                    or samples["imu"][-1] != frozen + 1_000_000
                    or samples["yaw"][-1] != frozen + 1_000_000):
                raise AssertionError("Single step did not publish exactly one fresh 1 ms sample")
            pause.publish(Bool(data=False))
            spin(.15)
            if samples["clock"][-1] <= frozen + 1_000_000:
                raise AssertionError("Resume failed")
            reset.publish(Empty())
            while child.poll() is None:
                if time.monotonic() > deadline:
                    raise TimeoutError("Reset epoch did not finish")
                spin(.02)
            spin(.1)
            if child.returncode:
                raise RuntimeError(f"Simulator exited with {child.returncode}")
        summary = {}
        if acquisition_offsets != expected_offsets:
            raise AssertionError("Observed scans did not cover every acquisition segment")
        for name, stamps in samples.items():
            drops = [i for i in range(1, len(stamps)) if stamps[i] < stamps[i - 1]]
            period = {"clock": 1_000_000, "imu": 1_000_000, "yaw": 1_000_000,
                      "joints": 5_000_000, "lidar": lidar_period}[name]
            if len(drops) != 1 or not all(t % period == 0 for t in stamps):
                raise AssertionError((name, "wrong period/reset", drops))
            if any(b <= a for a, b in zip(stamps, stamps[1:]) if b >= a):
                raise AssertionError((name, "duplicate sample"))
            summary[name] = {"samples": len(stamps), "period_ns": period, "resets": len(drops)}
        if not any(b - a == lidar_period for a, b in zip(samples["lidar"], samples["lidar"][1:])):
            raise AssertionError("No consecutive LiDAR samples at the expected period")
        for csv in (output / "run").rglob("simulation.csv"):
            contract = csv.with_name("sensor-contract.yaml")
            if not contract.is_file():
                raise AssertionError("Reset epoch lost sensor contract")
        audit = json.loads((output / "run/audit-result.json").read_text())
        if not audit["unchanged"] or len(list((output / "run").rglob("simulation.csv"))) != 2:
            raise AssertionError("Reset or external dependency audit failed")
        (output / "timing.json").write_text(json.dumps(summary, indent=2))
        print(json.dumps(summary, indent=2))
        print(f"1 ms IMU/yaw/clock, 5 ms joints, {lidar_period // 1_000_000} ms LiDAR. "
              "Pause, step and reset passed.")
    finally:
        if child is not None and child.poll() is None:
            os.killpg(child.pid, signal.SIGINT)
            try:
                child.wait(timeout=15)
            except subprocess.TimeoutExpired:
                os.killpg(child.pid, signal.SIGKILL)
                child.wait()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

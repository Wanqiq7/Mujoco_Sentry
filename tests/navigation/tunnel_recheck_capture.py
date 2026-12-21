"""Collect two fresh home_left tasks separated by a full simulator reset."""
import json
import math
import os
from pathlib import Path
import shutil
import signal
import subprocess
import time

import rclpy
import rosbag2_py as bag
import yaml
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from ros_interfaces.msg import LioSession
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu, PointCloud2
from std_msgs.msg import Empty, String

from isolation import require_local_domain
from tunnel_localization_collect import collect
from tunnel_record import digest, save
from tunnel_run import ROOT, WORLD, TERMINAL


def observe(out, process, first, deadline):
    """Destroy this observer, including its TF buffer, at the epoch boundary."""
    node = rclpy.create_node("localization_recheck")
    goal = node.create_publisher(PoseStamped, "/sentry/rviz/goal_pose", 10)
    reset = node.create_publisher(Empty, "/sim/reset", 10)
    finish = collect(node, out)
    state, history, posture, truth, start, imu = {}, [], [], [], [], []
    epochs = []
    transient = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    writer = bag.SequentialWriter()
    writer.open(bag.StorageOptions(uri=str(out / "solver-input"), storage_id="mcap"),
                bag.ConverterOptions("", ""))

    def topic(name, kind, qos=qos_profile_sensor_data):
        typename = kind.__module__.split(".")[0] + "/msg/" + kind.__name__
        writer.create_topic(bag.TopicMetadata(id=0, name=name, type=typename, serialization_format="cdr"))
        # Keep arrival order independently of the payload's own simulation stamp.
        node.create_subscription(kind, name, lambda data: writer.write(name, data, time.monotonic_ns()),
                                 qos, raw=True)

    topic("/clock", Clock, 100)
    topic("/aft_mapped_to_init", Odometry)
    topic("/cloud_registered_full", PointCloud2)
    topic("/point_lio/session", LioSession, transient)

    def status(msg):
        state.update(json.loads(msg.data))
        if not history or history[-1][1] != state["state"]:
            history.append([truth[-1][0] if truth else None, state["state"]])

    def feedback(msg):
        data = json.loads(msg.data)
        epochs.append(data.get("sim_epoch"))
        posture.append([data["sim_time_s"], data["target"], data["ready"]])

    def pose(msg):
        stamp = msg.header.stamp
        t = stamp.sec + stamp.nanosec * 1e-9
        if not truth or t - truth[-1][0] >= .0045:
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            truth.append([t, p.x, p.y, p.z, q.w, q.x, q.y, q.z])

    def inertial(msg):
        stamp = msg.header.stamp
        imu.append((stamp.sec * 10**9 + stamp.nanosec, msg.header.frame_id))

    node.create_subscription(Imu, "/sim/imu", inertial, qos_profile_sensor_data)
    node.create_subscription(String, "/sentry/navigation/status", status, transient)
    node.create_subscription(String, "/sentry/gimbal/status", feedback, 10)
    node.create_subscription(Odometry, "/sim/ground_truth/odom", pose, qos_profile_sensor_data)
    try:
        while process.poll() is None:
            if time.monotonic() > deadline:
                raise TimeoutError("bounded recheck did not finish")
            rclpy.spin_once(node, timeout_sec=.01)
            if not truth:
                continue
            if first and (state.get("state") in TERMINAL or truth[-1][0] >= 33.5):
                reset.publish(Empty())
                return
            if (not start and state.get("executor") == "active" and state.get("connected")
                    and goal.get_subscription_count() == 1):
                target = PoseStamped()
                target.header.frame_id = "map"
                target.pose.position.x, target.pose.position.y = 17.1, 13.41
                target.pose.orientation.w = 1.
                goal.publish(target)
                start.append(truth[-1][0])
    finally:
        writer.close()
        save(out / "obs.json", dict(pos=truth, states=history, start=start, status=state,
                                    posture=posture, posture_epochs=epochs, returncode=process.poll() or 0))
        save(out / "imu.json", imu)
        finish()
        node.destroy_node()


def main():
    require_local_domain()
    rclpy.init()
    check = rclpy.create_node("recheck_domain")
    try:
        for _ in range(10):
            rclpy.spin_once(check, timeout_sec=.05)
        if check.count_publishers("/clock") or check.count_subscribers("/sentry/rviz/goal_pose"):
            raise RuntimeError("domain in use")
    finally:
        check.destroy_node()

    out = ROOT / "output" / f"recheck-{time.time_ns()}"
    out.mkdir(parents=True)
    print(out, flush=True)
    second = out / "epoch-001"
    prefix = Path(os.getenv("NAVIGATION_PREFIX") or Path.home() / "Sentry/navi_minco_bit_jazzy/install").resolve()
    assets = ROOT / "dist/sentry"
    world = assets / "share/sentry" / WORLD
    spawn = [11.25, 13.41, .08, math.pi / 2]
    command = [str(ROOT / "run.bash"), "--headless", "--scene", "rmuc-2026", "--phase", "full",
               "--no-gamepad", "--duration", "34", "--output", str(out),
               "--navigation-prefix", str(prefix), "--rotor-seed", "1"]
    for key, value in zip(("x", "y", "z", "yaw"), spawn):
        command.extend(["--spawn-" + key, str(value)])
    launch = yaml.safe_load((ROOT / "config/launch.yaml").read_text())
    if launch.get("experiment", {}).get("enabled"):
        raise RuntimeError("recheck requires a baseline launch")
    hashes = {str(p.relative_to(assets)): digest(p) for p in
              [assets / "libexec/sentry-ros", *world.iterdir()] if p.is_file()}
    for i, folder in enumerate((out, second)):
        folder.mkdir(exist_ok=True)
        shutil.copyfile(world / "world.yaml", folder / "world.yaml")
        save(folder / "case.json", dict(command=command, scene="rmuc-2026", epoch=i+1, spawn=spawn,
             seed=1, limit=34, run_id=folder.name, tunnel="home_left", direction=1, goal=[17.1, 13.41],
             launch=launch, navigation_prefix=str(prefix), sha256=hashes, overrides={}))
    with (out / "combined.log").open("x") as log:
        process = subprocess.Popen(command, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT,
                                   start_new_session=True)
        deadline = time.monotonic() + 240
        try:
            observe(out, process, True, deadline)
            while not (second / "run.json").exists():
                if process.poll() is not None or time.monotonic() >= deadline:
                    raise RuntimeError("lost reset epoch")
                time.sleep(.02)
            observe(second, process, False, deadline)
        finally:
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
                process.wait(timeout=30)
            rclpy.shutdown()
    before, marker, after = (out / "combined.log").read_text().partition("Restarting owned simulation")
    if not marker or process.returncode:
        raise RuntimeError("failed reset or dependency audit")
    for folder, lines in ((out, before), (second, after)):
        with (folder / "console.log").open("x") as stream:
            stream.write(lines)


if __name__ == "__main__":
    main()

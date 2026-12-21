"""Closed-loop RMUC mission. Never read simulation truth while dispatching goals."""

import argparse
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path as NavPath
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, DurabilityPolicy
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Empty, String, UInt32

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
# Map metres and heading degrees. Video HUD poses are anchors, not goal commands.
GOALS = {
    1: (2.55, 5.15, -32),
    2: (9.30, 4.57, -30),
    3: (9.90, 0.80, -90),  # inferred crossing south of the elevated centre
    4: (17.95, 1.48, 0),  # inferred lower_right exit
    5: (24.9, 9.50, 74),
    6: (19.9, 9.65, 175),
    7: (9.58, 9.63, 165),
    8: (3.30, 9.30, 180),
}
# start/end goal, spawn x/y/z/yaw (radians), maximum simulation seconds
RUNS = {
    "all": (1, 8, (4.60, 6.35, 0.118, -1.8), 240),
    "sw": (1, 2, (4.60, 6.35, 0.118, -1.8), 65),
    "ne": (5, 6, (23.55, 8.95, 0.108, 0.65), 65),
    "nw": (7, 8, (10.7, 11.1, 0.052, -2.1), 65),
}


def execute(args, out):
    start, end, spawn, duration = RUNS[args.scenario]
    command = [
        str(ROOT / "run.bash"),
        "--launch-config",
        str(HERE.parent / "traffic-launch.yaml"),
        "--scene",
        "rmuc-2026",
        "--phase",
        "full",
        "--no-gamepad",
        "--lidar",
        "--lidar-backend",
        "warp",
        "--full-mesh",
        "--duration",
        str(duration),
        "--rate",
        str(args.rate),
        "--output",
        str(out),
    ]
    for key, value in zip(("x", "y", "z", "yaw"), spawn):
        command.extend(["--spawn-" + key, str(value)])
    command += (
        ["--gui", "--rviz", "--width", "940", "--height", "780"]
        if args.gui
        else ["--headless"]
    )
    os.environ.update(
        SENTRY_CONTACT_DIR=str(out),
        ROS_LOG_DIR=str(out / "ros-log"),
        ROS_HOME=str(out / "ros-home"),
    )
    rclpy.init(args=[])
    node = rclpy.create_node(
        "rmuc_convoy", parameter_overrides=[Parameter("use_sim_time", value=True)]
    )
    goal_pub = node.create_publisher(PoseStamped, "/sentry/rviz/goal_pose", 10)
    stage_pub = node.create_publisher(UInt32, "/sim/convoy/goal", 1)
    stop_pub = node.create_publisher(Empty, "/sim/convoy/finish", 1)
    state = {}
    now = 0.0
    mission = {
        "scenario": args.scenario,
        "spawn": spawn,
        "goals": {i: GOALS[i] for i in range(start, end + 1)},
        "sent": {},
        "reached": {},
        "reason": "duration",
        "diagnostics": {},
        "gui": args.gui,
        "rate": args.rate,
    }

    def save():
        (out / "mission.json").write_text(json.dumps(mission, indent=2) + "\n")

    def clock(msg):
        nonlocal now
        now = msg.clock.sec + msg.clock.nanosec * 1e-9

    def status(msg):
        state.update(json.loads(msg.data))
        print(now, msg.data, file=events, flush=True)

    def path(msg):
        print(
            json.dumps(
                [
                    now,
                    msg.header.frame_id,
                    [[p.pose.position.x, p.pose.position.y] for p in msg.poses],
                ]
            ),
            file=paths,
        )

    node.create_subscription(Clock, "/clock", clock, 1)
    node.create_subscription(
        String,
        "/sentry/navigation/status",
        status,
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
    )
    node.create_subscription(NavPath, "/opt_path_vis", path, 1)
    if args.gui:
        from tf2_ros import Buffer, TransformListener, TransformException
        from visualization_msgs.msg import MarkerArray

        buf = Buffer(node=node)
        listener = TransformListener(buf, node)
        driven = node.create_publisher(NavPath, "/sentry/convoy/driven", 1)
        trail = NavPath()
        trail.header.frame_id = "map"

        def trace():
            try:
                transform = buf.lookup_transform("map", "base_link", rclpy.time.Time())
            except TransformException:
                return
            pose = PoseStamped()
            pose.header = transform.header
            pose.pose.orientation = transform.transform.rotation
            xyz = transform.transform.translation
            pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = (
                xyz.x,
                xyz.y,
                xyz.z + 0.12,
            )
            trail.header.stamp = pose.header.stamp
            trail.poses.append(pose)
            driven.publish(trail)

        node.create_timer(0.15, trace)

        def visuals(msg):
            counts = mission["diagnostics"]
            for marker in msg.markers:
                if marker.ns:
                    counts[marker.ns] = counts.get(marker.ns, 0) + 1

        node.create_subscription(MarkerArray, "/sentry/convoy/plan", visuals, 1)
    failed_states = {"failed", "rejected", "canceled", "error", "unavailable"}
    with open(out / "events.log", "w") as events, open(
        out / "paths.jsonl", "w"
    ) as paths, open(out / "console.log", "w") as log:
        deadline = time.monotonic() + 0.8
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
        if node.count_publishers("/clock") or goal_pub.get_subscription_count():
            sys.exit("ROS domain in use. Select an unused ROS_DOMAIN_ID.")
        save()
        proc = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT)
        goal = start
        ready_at = 11.0
        finish = None
        try:
            while proc.poll() is None:
                rclpy.spin_once(node, timeout_sec=0.1)
                if finish is not None:
                    if now >= finish:
                        stop_pub.publish(Empty())
                        finish = now + 0.5
                    continue
                x, y, yaw = GOALS[goal]
                if goal not in mission["sent"]:
                    if now < ready_at or not (
                        state.get("executor") == "active"
                        and state.get("connected")
                        and goal_pub.get_subscription_count()
                        and stage_pub.get_subscription_count()
                    ):
                        continue
                    pose = PoseStamped()
                    pose.header.frame_id = "map"
                    pose.pose.position.x, pose.pose.position.y = x, y
                    pose.pose.orientation.w = math.cos(math.radians(yaw) / 2)
                    pose.pose.orientation.z = math.sin(math.radians(yaw) / 2)
                    goal_pub.publish(pose)
                    stage_pub.publish(UInt32(data=goal))
                    mission["sent"][goal] = now
                    print(f"{now:.2f}s → {goal} {x}, {y}", flush=True)
                    save()
                    continue
                target = state.get("goal") or {}
                result = (
                    state.get("state")
                    if (target.get("x"), target.get("y")) == (x, y)
                    else None
                )
                if result == "succeeded":
                    print(f"{now:.2f}s ✓ {goal}", flush=True)
                    mission["reached"][goal] = now
                    if goal == end:
                        mission["reason"] = "complete"
                        finish = now + 1.0
                    else:
                        goal += 1
                        ready_at = now + 0.3
                    save()
                elif result in failed_states or now - mission["sent"][goal] > (
                    80 if goal in (4, 7) else 38
                ):
                    reason = result if result in failed_states else "timeout"
                    mission["reason"] = f"goal {goal} {reason}: {state.get('message')}"
                    print(mission["reason"], flush=True)
                    finish = now + 1.0
        finally:
            if proc.poll() is None and finish is None:
                proc.send_signal(signal.SIGINT)
            mission["returncode"] = proc.wait()
            mission["end"] = now
            if args.gui:
                mission["trail_samples"] = len(trail.poses)
            save()
            node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scenario", choices=RUNS)
    parser.add_argument("--gui", action="store_true")
    parser.add_argument("--rate", type=float, default=0.75)
    parser.add_argument("--output", type=Path, default=ROOT / "output" / "convoy")
    args = parser.parse_args()
    if not math.isfinite(args.rate) or args.rate <= 0:
        parser.error("--rate must be positive")
    args.output.mkdir(parents=True, exist_ok=True)
    out = Path(tempfile.mkdtemp(prefix=args.scenario + "-", dir=args.output.resolve()))
    print(out, flush=True)
    execute(args, out)
    from score import score

    sys.exit(0 if score(out)["passed"] else 1)

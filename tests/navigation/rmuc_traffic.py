"""Issue one RMUC goal from the simulation clock. Observe navigation outputs only."""

import json, sys, subprocess, time
from pathlib import Path
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.qos import DurabilityPolicy, QoSProfile
from nav_msgs.msg import Odometry, Path as NavPath
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String

out = Path(sys.argv[1])
rclpy.init(args=[])
node = rclpy.create_node("one_rmuc_goal")
pub = node.create_publisher(PoseStamped, "/sentry/rviz/goal_pose", 10)
clock = 0.0
status = {}


def tick(msg):
    global clock
    clock = msg.clock.sec + msg.clock.nanosec * 1e-9


def log_status(msg):
    status.update(json.loads(msg.data))
    print(round(clock, 3), msg.data, file=events, flush=True)


odom = open(out / "odom.csv", "w", buffering=1)
print("clock,stamp,x,y,vx,vy,wz", file=odom)


def observe(msg):
    p, t, s = msg.pose.pose.position, msg.twist.twist, msg.header.stamp
    print(
        clock,
        s.sec + s.nanosec * 1e-9,
        p.x,
        p.y,
        t.linear.x,
        t.linear.y,
        t.angular.z,
        sep=",",
        file=odom,
    )


node.create_subscription(Odometry, "/chassis/odom", observe, rclpy.qos.qos_profile_sensor_data)
node.create_subscription(Clock, "/clock", tick, 5)
paths = open(out / "paths.jsonl", "w", buffering=1)


def observe_path(topic, msg):
    print(
        json.dumps(
            {
                "clock": clock,
                "topic": topic,
                "frame": msg.header.frame_id,
                "points": [[p.pose.position.x, p.pose.position.y] for p in msg.poses],
            }
        ),
        file=paths,
    )


for topic in ("/opt_path_vis", "/astar_path_vis", "/minco_candidate_path_vis"):
    node.create_subscription(NavPath, topic, lambda msg, topic=topic: observe_path(topic, msg), 5)
node.create_subscription(
    String,
    "/sentry/navigation/status",
    log_status,
    QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
)
with open(out / "events.log", "w") as events, open(out / "console.log", "w") as log:
    deadline = time.monotonic() + 0.6
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
    if node.count_publishers("/clock") or pub.get_subscription_count():
        sys.exit("ROS domain in use")
    proc = subprocess.Popen(sys.argv[2:], stdout=log, stderr=subprocess.STDOUT)
    sent = False
    try:
        while proc.poll() is None:
            rclpy.spin_once(node, timeout_sec=0.1)
            if (
                not sent
                and clock >= 11
                and status.get("executor") == "active"
                and status.get("connected")
                and pub.get_subscription_count()
            ):
                goal = PoseStamped()
                goal.header.frame_id = "map"
                goal.pose.position.x, goal.pose.position.y = 9.55, 5.45
                goal.pose.orientation.w = 1.0
                pub.publish(goal)
                sent = True
                print(clock, "SEND goal 9.55 5.45", file=events, flush=True)
                print(clock, "Goal sent", flush=True)
    finally:
        if proc.poll() is None:
            proc.terminate()
            proc.wait()
        node.destroy_node()
        rclpy.shutdown()
    print(status, flush=True)
    if proc.returncode:
        sys.exit(proc.returncode)
    if not sent or status.get("state") != "succeeded":
        sys.exit("RMUC navigation did not reach the goal")

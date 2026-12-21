"""Collect a single bounded run using the installed simulator and public ROS topics."""
import hashlib
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import time

import yaml

from isolation import require_local_domain


def save(path, data):
    with path.open("x") as stream:
        json.dump(data, stream, allow_nan=False)


def digest(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def record(args, root, world_path, *, baseline_launch=False):
    require_local_domain()
    import rclpy
    from action_msgs.msg import GoalStatusArray
    from sensor_msgs.msg import JointState
    from geometry_msgs.msg import PoseStamped, Twist
    from nav_msgs.msg import Odometry
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from std_msgs.msg import String
    from tunnel_localization_collect import collect

    prefix = Path(os.getenv("NAVIGATION_PREFIX") or Path.home() / "Sentry/navi_minco_bit_jazzy/install").resolve()
    install = root / "dist/sentry"
    controller = install / "share/sentry/ros/navigation_control.py"
    if not controller.is_file():
        raise RuntimeError(f"{controller} missing. The full simulation must provide "
                           "/sentry/rviz/goal_pose and /sentry/navigation/status.")
    world = install / "share/sentry" / world_path
    # A campaign allocates an exclusive path before launching each child.
    destination = os.getenv("SENTRY_TUNNEL_RECORDING")
    out = Path(destination).resolve() if destination else root / "output" / f"tunnel-{args.tunnel}-{time.time_ns()}"
    out.mkdir(parents=True)
    print(out, flush=True)
    command = [str(root / "run.bash"), "--headless", "--scene", "rmuc-2026", "--phase", "full",
               "--no-gamepad", "--duration", str(args.limit), "--output", str(out),
               "--navigation-prefix", str(prefix), "--rotor-seed", str(args.seed)]
    for key, value in zip(("x", "y", "z", "yaw"), args.spawn):
        command.extend(["--spawn-" + key, str(value)])
    shutil.copyfile(world / "world.yaml", out / "world.yaml")
    config = root / "config"
    launch = yaml.safe_load((config / "launch.yaml").read_text())
    if baseline_launch:
        # A study already provides its own prefix and optional passage implementation.
        launch["experiment"] = {"enabled": False}
        baseline = out / "baseline-launch.yaml"
        baseline.write_text(yaml.safe_dump(launch))
        command.extend(["--launch-config", str(baseline)])
    overrides = (yaml.safe_load((config / "experiment.yaml").read_text())
                 if launch["experiment"]["enabled"] else {})
    versions = [controller, install / "libexec/sentry-ros", install / "bin/sentry-sim",
                *sorted(p for p in world.iterdir() if p.is_file())]
    save(out / "case.json", dict(run_id=out.name, epoch=1, scene="rmuc-2026",
         command=command, navigation_prefix=str(prefix), launch=launch, overrides=overrides,
         simulation=yaml.safe_load((config / "simulation.yaml").read_text()),
         sha256={str(p.relative_to(install)): digest(p) for p in versions}, **vars(args)))

    rclpy.init(args=[])
    node = rclpy.create_node("tunnel_record")
    publish = node.create_publisher(PoseStamped, "/sentry/rviz/goal_pose", 10)
    status, states, posture, pos, start = {}, [], [], [], []
    finish = collect(node, out)
    joints, velocities, actions, feedback_log = [], [], [], []

    def joint(msg):
        stamp = msg.header.stamp
        joints.append([stamp.sec + stamp.nanosec * 1e-9, list(msg.name), list(msg.position)])

    def velocity(source, msg):
        if pos:
            velocities.append([pos[-1][0], source, msg.linear.x, msg.linear.y, msg.angular.z])

    def action(msg):
        if pos:
            actions.append([pos[-1][0], [[bytes(s.goal_info.goal_id.uuid).hex(), s.status]
                                         for s in msg.status_list]])

    for topic in ("/cmd_vel_mpc", "/sentry/gimbal/passage_cmd_vel", "/sim/cmd_vel"):
        node.create_subscription(Twist, topic, lambda msg, src=topic: velocity(src, msg), 100)
    node.create_subscription(JointState, "/sim/gimbal/joint_states", joint, qos_profile_sensor_data)
    node.create_subscription(GoalStatusArray,
                             "/sentry/simulation/executor_navigate_to_pose/_action/status", action,
                             QoSProfile(depth=20, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def navigation(msg):
        status.update(json.loads(msg.data))
        if not states or states[-1][1] != status["state"]:
            states.append([pos[-1][0] if pos else None, status["state"]])

    def truth(msg):
        stamp = msg.header.stamp
        t = stamp.sec + stamp.nanosec * 1e-9
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        if not pos or t - pos[-1][0] >= .0045:
            pos.append([t, p.x, p.y, p.z, q.w, q.x, q.y, q.z])

    def feedback(msg):
        data = json.loads(msg.data)
        feedback_log.append(data)
        posture.append([data["sim_time_s"], data["target"], data["ready"]])

    node.create_subscription(String, "/sentry/navigation/status", navigation,
                             QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    node.create_subscription(String, "/sentry/gimbal/status", feedback, 10)
    node.create_subscription(Odometry, "/sim/ground_truth/odom", truth, qos_profile_sensor_data)
    env = os.environ.copy()
    if args.contacts:
        env["SENTRY_CONTACT_DIR"] = str(out)
    child = None
    try:
        for _ in range(10):
            rclpy.spin_once(node, timeout_sec=.05)
        if pos or status or publish.get_subscription_count():
            raise RuntimeError("ROS domain already in use")
        with (out / "console.log").open("x") as log:
            child = subprocess.Popen(command, cwd=root, env=env, stdout=log, stderr=subprocess.STDOUT,
                                     start_new_session=True)
            deadline = time.monotonic() + 60 + args.limit * 3
            while child.poll() is None and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=.02)
                if (not start and pos and pos[-1][0] >= getattr(args, "start_after_s", 0.0)
                        and status.get("executor") == "active"
                        and status.get("connected") and publish.get_subscription_count() == 1):
                    msg = PoseStamped()
                    msg.header.frame_id = "map"
                    msg.pose.position.x, msg.pose.position.y = args.goal
                    msg.pose.orientation.w = 1.
                    publish.publish(msg)
                    start.append(pos[-1][0])
    finally:
        if child and child.poll() is None:
            os.killpg(child.pid, signal.SIGINT)
            child.wait(timeout=30)
        save(out / "handoff.json", dict(velocities=velocities, actions=actions, feedback=feedback_log))
        save(out / "obs.json", dict(pos=pos, joints=joints, states=states, posture=posture, start=start,
                                    status=status, returncode=child.returncode if child else None))
        finish()
        node.destroy_node()
        rclpy.shutdown()
    return out

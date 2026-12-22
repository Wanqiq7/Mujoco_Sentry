"""Exercise real simulation handover against a scripted executor and virtual SDL."""
import argparse
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time

import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist, TwistStamped
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import Odometry
from rclpy.action import ActionServer, CancelResponse
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.task import Future
from ros_interfaces.action import NavigateToPose
from std_msgs.msg import Bool, Empty, String
from tf2_ros import TransformBroadcaster
import yaml

from isolation import require_local_domain
from operator_build import ROOT, build
from operator_report import report

ROS = ROOT / "dist/sentry/share/sentry/ros"
EXECUTOR = "/sentry/simulation/executor_navigate_to_pose"
GATED = "/sim/gamepad/navigation_backend"
GOAL = 17.1
PHASES = ["direct", "managed", "approach", "inside", "exit", "cancel", "replace", "reset", "fresh"]


class Trial:
    def __init__(self, binary, phase, out, preselect):
        self.preselect = preselect
        self.phase, self.out, self.binary = phase, out, binary
        self.managed = phase != "direct"
        self.started = time.monotonic()
        self.t, self.x, self.speed = 0., 0., 0.
        self.pose, self.state, self.gate, self.ready = None, {}, None, {}
        self.allowed = None
        self.children, self.actions, self.events = [], [], []
        self.read, self.write = os.pipe()
        self.out.mkdir()
        self.log = (out / "console.log").open("x")
        self.node = node = rclpy.create_node(
            "operator_probe", parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.tf = TransformBroadcaster(node)
        self.odom = node.create_publisher(Odometry, "/aft_mapped_to_init", 1)
        self.chassis_odom = node.create_publisher(Odometry, "/chassis/odom", qos_profile_sensor_data)
        self.goal = node.create_publisher(PoseStamped, "/sentry/rviz/goal_pose", 10)
        self.cancel = node.create_publisher(Empty, "/sentry/rviz/cancel", 10)
        self.pause = node.create_publisher(Bool, "/sim/pause", 10)
        self.reset = node.create_publisher(Empty, "/sim/reset", 10)
        self.stale = node.create_publisher(TwistStamped, "/sim/gamepad/navigation_velocity", 1)
        self.mpc = node.create_publisher(Twist, "/cmd_vel_mpc", 1)
        node.create_subscription(Odometry, "/sim/ground_truth/odom", self.position, qos_profile_sensor_data)
        node.create_subscription(String, "/sentry/navigation/status", self.status,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        node.create_subscription(String, "/sentry/gimbal/status", self.posture, 10)
        node.create_subscription(String, "/sentry/gimbal/posture", self.posture_request, 10)
        node.create_subscription(Bool, "/sim/gamepad/autonomy", self.authority, 1)
        node.create_subscription(String, "/sim/gamepad/navigation_status", self.gate_status, 1)
        if self.managed:
            node.create_subscription(TwistStamped, "/sim/gamepad/navigation_velocity",
                                     lambda msg: self.velocity(msg.twist), 10)
        else:
            node.create_subscription(Twist, "/sim/cmd_vel", self.velocity, 10)

    def mark(self, event, **fields):
        self.events.append(dict(event=event, t=self.t, wall_s=time.monotonic() - self.started,
                                x=self.x, speed=self.speed, **fields))

    def position(self, msg):
        self.pose = msg
        self.t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.x = msg.pose.pose.position.x
        self.speed = math.hypot(msg.twist.twist.linear.x, msg.twist.twist.linear.y)

    def velocity(self, msg):
        self.mark("velocity", v=[msg.linear.x, msg.linear.y, msg.angular.z])

    def status(self, msg):
        state = json.loads(msg.data)
        if (self.state.get("state"), self.state.get("goal")) != (state["state"], state["goal"]):
            self.mark("status", state=state["state"], goal=state["goal"])
        self.state = state

    def gate_status(self, msg):
        if self.gate != msg.data:
            self.gate = msg.data
            self.mark("gate", state=msg.data)

    def posture(self, msg):
        data = json.loads(msg.data)
        self.mark("posture", target=data["target"], ready=data["ready"],
                  fault=data.get("fault"), stamp=data["sim_time_s"])
        self.ready = data

    def posture_request(self, msg):
        self.mark("fold" if msg.data == "folded" else "unfold")

    def authority(self, msg):
        if self.allowed != msg.data:
            self.mark("authority", value=msg.data)
        self.allowed = msg.data

    def start(self, *command, pad=False):
        env = dict(os.environ, PYTHONPATH=f"{ROS}:{os.getenv('PYTHONPATH', '')}",
                   ROS_LOG_DIR=str(self.out / "logs"), VIRTUAL_PAD_FD=str(self.read),
                   SDL_VIDEODRIVER="dummy", SDL_JOYSTICK_ALLOW_BACKGROUND_EVENTS="1",
                   SDL_GAMECONTROLLER_IGNORE_DEVICES_EXCEPT="0xf055/0xf001")
        self.children.append(subprocess.Popen(command, cwd=self.out, env=env,
                              pass_fds=(self.read,) if pad else (), stdout=self.log,
                              stderr=subprocess.STDOUT))

    def until(self, ready, timeout=6):
        deadline = time.monotonic() + timeout
        while not ready():
            if (time.monotonic() > deadline or self.state.get("state") == "failed"
                    or any(p.poll() is not None for p in self.children)):
                raise RuntimeError(f"wait failed at {self.t:.3f}, x={self.x:.3f}, "
                                   f"{self.gate}, {self.state}, {self.ready.get('fault')}")
            rclpy.spin_once(self.node, timeout_sec=.02)

    def wait(self, delay):
        end = time.monotonic() + delay
        self.until(lambda: time.monotonic() >= end, timeout=delay+1)

    def pad(self, key, event):
        self.mark(event)
        os.write(self.write, key.encode())
        self.wait(.065)

    def dispatch(self, handle):
        self.mark("child", target=handle.request.pose.pose.position.x)
        handle.waiting = Future()
        handle.cancel_time = None
        if self.actions:
            self.mark("overlap")
        self.actions.append(handle)
        handle.execute()

    async def execute(self, handle):
        return await handle.waiting

    def update(self):
        if not self.pose:
            return
        # A fixed mock estimate only exercises the gate freshness checks.
        # The executor fixture sends a scripted body-frame command.
        odometry = Odometry()
        odometry.header.stamp = self.pose.header.stamp
        odometry.child_frame_id = "base_link"
        odometry.pose.pose.orientation.w = 1.
        self.odom.publish(odometry)
        self.chassis_odom.publish(odometry)
        tf = TransformStamped()
        tf.header.frame_id = "map"
        tf.child_frame_id = "base_link"
        tf.header.stamp = self.pose.header.stamp
        tf.transform.rotation.w = 1.
        self.tf.sendTransform(tf)
        for handle in list(self.actions):
            if handle.is_cancel_requested:
                if handle.cancel_time is None:
                    self.mark("cancel_request")
                    handle.cancel_time = self.t
                if self.t - handle.cancel_time >= .12:
                    handle.canceled()
                    handle.waiting.set_result(NavigateToPose.Result())
                    self.actions.remove(handle)
                    self.mark("cancel_result")
                continue
            handle.publish_feedback(NavigateToPose.Feedback(distance_remaining=.8))
            msg = Twist()
            msg.linear.y = -.55
            self.mpc.publish(msg)

    def launch(self):
        self.wait(.55)
        if (self.pose or self.state or self.goal.get_subscription_count()
                or self.node.count_services(EXECUTOR + "/_action/send_goal")):
            raise RuntimeError("ROS domain already in use")
        self.server = ActionServer(self.node, NavigateToPose, EXECUTOR, self.execute,
                                   handle_accepted_callback=self.dispatch,
                                   cancel_callback=lambda _: CancelResponse.ACCEPT)
        def active(request, response):
            response.current_state.label = "active"
            response.current_state.id = 3
            return response
        self.node.create_service(GetState, "/nav_executor/get_state", active)
        self.node.create_timer(.025, self.update)
        self.start(self.binary, "--scene", "rmuc-2026", "--assets", ROOT / "assets",
                   "--config", ROOT / "config/simulation.yaml", "--duration", "32",
                   "--spawn-x", "11.25", "--spawn-y", "13.41", "--spawn-z", ".08",
                   "--spawn-yaw", str(math.pi / 2), "--no-lidar", "--csv", "simulation.csv",
                   "--gamepad" if self.managed else "--headless", pad=True)
        self.until(lambda: self.pose is not None, 18)
        self.start(sys.executable, ROS / "sentry_integration/gimbal.py", "sensor-contract.yaml")
        world = yaml.safe_load((ROOT / "assets/worlds/rmuc-2026/world.yaml").read_text())
        home = world["autonomous_tunnel"]["home_left"]
        geometry = [home[k] for k in ("west_entry", "east_entry", "west_clear", "east_clear",
                                     "roof_west", "roof_east", "south", "north")]
        common = ["--ros-args", "-p", "use_sim_time:=true"]
        self.start(sys.executable, ROS / "navigation_control.py", *common,
                   "-p", "executor_action:=" + EXECUTOR)
        self.start(ROOT / "dist/sentry/libexec/sentry-tunnel-navigation", *common,
                   "-p", "tunnel_names:=[home_left]", "-p", "tunnels.home_left.geometry:=" + str(geometry),
                   "-p", f"tunnel_passage_speed:={world['tunnel_passage_speed']}",
                   "-p", f"tunnel_recovery_max_speed:={world['tunnel_recovery_max_speed']}",
                   *(["-r", "/navigate_to_pose:=" + GATED] if self.managed else []))
        self.start(sys.executable, ROS / "mujoco_cmd_adapter.py", *common, "-p", "tunnel_passage:=true",
                   *(["-p", "output_topic:=/sim/gamepad/backend_velocity"] if self.managed else []))
        if self.managed:
            self.start(sys.executable, ROS / "gamepad_navigation.py", *common)
        self.until(lambda: self.state.get("connected") and self.state.get("executor") == "active"
                   and self.ready and self.goal.get_subscription_count() == 1, 10)

    def send(self, x):
        msg = PoseStamped()
        msg.header.frame_id = "map"
        msg.pose.position.x, msg.pose.position.y = x, 13.41
        msg.pose.orientation.w = 1.
        self.mark("goal", target=x)
        self.goal.publish(msg)

    def exercise(self):
        self.launch()
        if self.managed:
            self.pad("h", "follow")
            if self.phase == "fresh":
                self.wait(.25)
                self.mark("new_epoch", state=self.state["state"], target=self.ready.get("target"),
                          authorized=self.allowed)
                old = TwistStamped()
                old.header.frame_id = "base_link"
                old.header.stamp.sec = 5
                old.twist.linear.x = .99
                self.stale.publish(old)
                self.wait(.25)
            if self.preselect:
                self.pad("b", "select_folded")
            self.pad("a", "authorize")
            self.until(lambda: self.allowed)
        if self.phase == "fresh":
            self.send(11.7)
            self.until(lambda: bool(self.actions))
            self.wait(.22)
            self.stop_task()
            return
        self.until(lambda: self.t > 3.9, 12)
        self.send(GOAL)
        self.until(lambda: self.ready.get("target") == "folded", 5)
        self.until(lambda: self.speed > .12 and (not self.managed or self.gate == "NAVIGATING"))
        if self.phase == "reset":
            self.mark("reset")
            self.reset.publish(Empty())
            if self.children[0].wait(timeout=6) != 75:
                raise RuntimeError("native reset failed")
            self.mark("reset_complete")
            return
        if self.phase == "replace":
            self.send(11.7)
            self.until(lambda: self.actions and self.actions[0].request.pose.pose.position.x == 11.7)
            self.wait(.2)
            self.stop_task()
            return
        if self.phase == "cancel":
            self.pad("m", "manual")
            self.until(lambda: self.allowed is False)
            self.stop_task()
            self.pad("a", "auto")
            self.until(lambda: self.allowed)
            self.wait(.4)
            self.mark("after_cancel", state=self.state["state"], pending=len(self.actions))
            self.pad("l", "blur")
            self.wait(.15)
            self.mark("unfocused", authorized=self.allowed)
            self.pad("f", "focus")
            self.pad("d", "disconnect")
            self.until(lambda: self.allowed is False)
            self.pad("r", "reconnect")
            self.pad("h", "follow")
            self.pad("a", "reauthorize")
            self.until(lambda: self.allowed)
            self.pause.publish(Bool(data=True))
            self.wait(.15)
            self.mark("paused")
            self.wait(.3)
            self.mark("still_paused")
            self.pause.publish(Bool(data=False))
            self.wait(.3)
            self.mark("resume", authorized=self.allowed, state=self.state["state"])
            return
        if self.phase == "approach":
            self.take_over()
        if self.phase == "inside":
            self.until(lambda: self.x > 14., 16)
            self.take_over()
        self.until(lambda: self.x > 16.4 and self.ready.get("target") == "normal", 26)
        if self.phase == "exit":
            self.take_over()
        self.until(lambda: self.actions and self.actions[-1].request.pose.pose.position.x == GOAL)
        self.wait(.35)
        self.stop_task()

    def stop_task(self):
        self.cancel.publish(Empty())
        self.mark("cancel")
        self.until(lambda: self.state.get("state") == "canceled")
        self.until(lambda: not self.actions)
        self.wait(.25)
        self.mark("finished")

    def take_over(self):
        self.pad("m", "manual")
        self.until(lambda: self.allowed is False)
        self.pad("v", "stick")
        self.wait(.08)
        self.pad("0", "center")
        self.pad("a", "auto")
        self.until(lambda: self.allowed and self.gate == "NAVIGATING")

    def finish(self):
        if self.children and self.managed and self.children[0].poll() is None:
            os.write(self.write, b"q")
            try:
                self.children[0].wait(timeout=2)
            except subprocess.TimeoutExpired:
                pass
        for child in self.children:
            if child.poll() is None:
                child.terminate()
        for child in self.children:
            try:
                child.wait(timeout=3)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait()
        if hasattr(self, "server"):
            self.server.destroy()
        self.node.destroy_node()
        self.log.close()
        os.close(self.read)
        os.close(self.write)
        (self.out / "events.json").write_text(json.dumps(self.events, indent=2))
        return report(self.out)


def main():
    require_local_domain()
    parser = argparse.ArgumentParser()
    parser.add_argument("phases", nargs="*", metavar="PHASE", help=", ".join(PHASES))
    parser.add_argument("--preselect-folded", action="store_true",
                        help="separate SDL fixture with folded selector before authorization")
    args = parser.parse_args()
    if set(args.phases) - set(PHASES) or len(args.phases) != len(set(args.phases)):
        parser.error("unknown or duplicate phase")
    results = []
    out = ROOT / "output" / f"operator-{time.time_ns()}"
    out.mkdir()
    print(out, flush=True)
    rclpy.init(args=[])
    with tempfile.TemporaryDirectory() as tmp:
        binary = build(Path(tmp))
        for phase in args.phases or PHASES:
            trial = Trial(binary, phase, out / phase, args.preselect_folded)
            try:
                trial.exercise()
            except RuntimeError as exc:
                trial.mark("failure", reason=str(exc))
                print(str(exc), flush=True)
            finally:
                result = trial.finish()
                results.append(result)
                (out / "report.json").write_text(json.dumps(results, indent=2, allow_nan=False))
                print(phase, result["checks"], flush=True)
    rclpy.shutdown()
    return int(not all(r["passed"] for r in results))


if __name__ == "__main__":
    raise SystemExit(main())

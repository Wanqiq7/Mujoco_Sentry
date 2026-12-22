"""Transport adapter for the installed CAD posture sequencer and shared control."""

import json
import math
import os
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String
from geometry_msgs.msg import TransformStamped
from ros_interfaces.msg import Behavior
from tf2_ros import TransformBroadcaster
import yaml
from sentry_sim_runtime.folding import (
    ACTIVE,
    BIG_YAW,
    DEFAULT_GIMBAL_SPEED,
    FoldSequence,
    SmoothTargets,
    posture_steps,
)


class DirectFoldSequence(FoldSequence):
    """Fold/unfold with physical linkage tolerances matching MuJoCo parallel-linkage compliance."""

    def update(self, stamp, positions):
        if self.target == "normal":
            if self.started_at is None:
                self.started_at = stamp
            if stamp - self.started_at < self.startup_settle:
                return super().update(stamp, positions)
            if self.stages is None:
                self.stages = posture_steps(
                    self.target, positions, self.reference, self.normal_yaw, self.folded_yaw
                )
                self.index, self.stable_since = 0, None
            # Once the linkage has lifted clear, yaw can return during the rise.
            if (self.stages[self.index][0] == "raise_for_normal"
                    and positions["yaw_joint2"] < -.6):
                self.index += 1
                self.stable_since = None
            label, main, small, yaw = self.stages[self.index]
            desired = dict(zip((*ACTIVE, BIG_YAW), (main, main, main, small, yaw)))
            errors = {name: abs(positions[name] - target) for name, target in desired.items()}
            # Gravity on the parallel linkage produces ~0.0103 rad steady-state sag at full raise;
            # keep active pitch/yaw tight while accepting physical raised-linkage compliance.
            linkage_error = max(errors[name] for name in ACTIVE[:3])
            readiness_error = max(errors["yaw_joint5"], errors[BIG_YAW])
            measured = tuple(positions[name] for name in ("yaw_joint2", "yaw_joint5", BIG_YAW))
            if not self.ready:
                if linkage_error >= 0.04 or readiness_error >= 0.025:
                    self.stable_since = None
                elif self.stable_since is None:
                    self.stable_since = stamp
                    self.low = self.high = measured
                else:
                    self.low = tuple(min(a, b) for a, b in zip(self.low, measured))
                    self.high = tuple(max(a, b) for a, b in zip(self.high, measured))
                    if max(b - a for a, b in zip(self.low, self.high)) >= 0.002:
                        self.stable_since = stamp
                        self.low = self.high = measured
            settled = self.ready or (
                self.stable_since is not None and stamp - self.stable_since >= 0.25
            )
            self.ready = settled and self.index == len(self.stages) - 1
            state = dict(
                target=self.target,
                stage=label,
                ready=self.ready,
                sim_time_s=stamp,
                measured_rad=positions,
                max_error_rad=max(errors.values()),
                readiness_error_rad=readiness_error,
                fold_error_rad=linkage_error,
            )
            if settled and not self.ready:
                self.index += 1
                self.stable_since = None
            return desired, state
        if self.target != "folded":
            return super().update(stamp, positions)
        if self.stages is None:
            self.stages = [("folded", -0.05, 0.05, self.folded_yaw)]
            self.index, self.stable_since = 0, None
        _, main_target, pitch_target, yaw_target = self.stages[0]
        desired = dict(zip((*ACTIVE, BIG_YAW), (main_target, main_target, main_target,
                                               pitch_target, yaw_target)))
        errors = {name: abs(positions[name] - target) for name, target in desired.items()}
        errors[BIG_YAW] = abs(math.remainder(positions[BIG_YAW] - yaw_target, math.tau))
        main = errors["yaw_joint4"]
        pitch = abs(positions["yaw_joint4"] + positions["yaw_joint5"])
        yaw = max(errors[BIG_YAW], abs(positions["yaw_joint1"]))
        readiness_error = max(main, pitch, yaw)
        if self.ready:
            if main > .06 or pitch > .21 or yaw > .10:
                self.ready = False
                self.stable_since = None
        elif readiness_error > .04:
            self.stable_since = None
        elif self.stable_since is None or stamp - self.last_sample > .05:
            self.stable_since = stamp
        elif stamp - self.stable_since >= .08:
            self.ready = True
        self.last_sample = stamp
        return desired, dict(
            target=self.target,
            stage="folded",
            ready=self.ready,
            sim_time_s=stamp,
            measured_rad=positions,
            max_error_rad=max(errors.values()),
            readiness_error_rad=readiness_error,
            fold_error_rad=max(errors[name] for name in ACTIVE[:3]),
        )


class Gimbal(Node):
    def __init__(self, contract):
        super().__init__(
            "sentry_mujoco_gimbal",
            parameter_overrides=[rclpy.parameter.Parameter("use_sim_time", value=True)],
        )
        self.reference = ET.parse(contract["reference_urdf"]).getroot()
        self.sequence = DirectFoldSequence(
            self.reference, contract["normal_yaw"], contract["folded_yaw"]
        )
        self.trajectory = None
        self.previous = None
        self.remote_control = False
        self.status = self.create_publisher(String, "/sentry/gimbal/status", 10)
        self.ready = self.create_publisher(Bool, "/sentry/gimbal/ready", 10)
        self.targets = self.create_publisher(
            JointState, "/sim/gimbal/joint_targets", 10
        )
        self.tf = TransformBroadcaster(self)
        self.create_subscription(
            JointState, "/sim/gimbal/joint_states", self.feedback, 100
        )
        self.create_subscription(
            String,
            "/sentry/gimbal/posture",
            lambda m: self.sequence.request(m.data),
            10,
        )
        self.create_subscription(
            Bool, "/sim/gamepad/connected",
            lambda m: setattr(self, "remote_control", m.data),
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.create_subscription(Behavior, "/sentry/behaivor_send", self.behavior, 10)

    def behavior(self, message):
        self.sequence.request(
            "folded"
            if message.tunnel_prepare_active
            or message.desire_lifter_pos == Behavior.LIFTER_BOTTOM
            else "normal"
        )

    def feedback(self, message):
        values = dict(zip(message.name, message.position))
        stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        if not all(name in values and math.isfinite(values[name])
                   for name in (*ACTIVE, BIG_YAW, "yaw_joint1")):
            return
        if self.previous is not None and stamp < self.previous:
            # A full simulator reset recreates this node. Ignore an older
            # delivery within the running session without latching a fault.
            return
        desired, state = self.sequence.update(stamp, values)
        state["sim_epoch"] = os.environ.get("SENTRY_SIM_EPOCH")
        state["front_yaw_in_chassis"] = values[BIG_YAW] - self.sequence.normal_yaw
        state["folded_front_yaw_in_chassis"] = self.sequence.folded_yaw - self.sequence.normal_yaw
        state["front_frame"] = "gimbal_front"
        if self.trajectory is None:
            self.trajectory = SmoothTargets(
                {n: values[n] for n in (BIG_YAW, "yaw_joint2", "yaw_joint5")},
                speed=DEFAULT_GIMBAL_SPEED,
            )
        command = self.trajectory.update(
            desired, 0 if self.previous is None else stamp - self.previous
        )
        # Normal travel leaves yaw and pitch to the independent firmware gimbal
        # selector. Readiness depends on the linkage being raised, not on aim.
        if self.remote_control and self.sequence.target == "normal":
            raised = float(self.reference.find("joint[@name='yaw_joint2']/limit").get("lower"))
            state["ready"] = all(abs(values[n] - raised) < .05 for n in ACTIVE[:3])
            if state["ready"]:
                state["stage"] = "normal"
                command = {**command, "yaw_joint2": raised, "yaw_joint5": -raised}
        self.previous = stamp
        targets = JointState()
        targets.header = message.header
        targets.name = [BIG_YAW, "yaw_joint1", "yaw_joint2", "yaw_joint5"]
        targets.position = [
            float(command[BIG_YAW]),
            0.0,
            # The full session forwards the endpoint request immediately.
            # The firmware coordinates alignment and ramps the fold motor.
            float(desired["yaw_joint2"]),
            float(command["yaw_joint5"]),
        ]
        self.targets.publish(targets)
        self.status.publish(String(data=json.dumps(state)))
        self.ready.publish(Bool(data=bool(state["ready"])))
        front = TransformStamped()
        front.header = message.header
        front.child_frame_id = "gimbal_front"
        front.transform.rotation.z = math.sin(state["front_yaw_in_chassis"] / 2)
        front.transform.rotation.w = math.cos(state["front_yaw_in_chassis"] / 2)
        self.tf.sendTransform(front)


def main():
    rclpy.init()
    node = Gimbal(yaml.safe_load(Path(sys.argv[1]).read_text()))
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

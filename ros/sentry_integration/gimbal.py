"""Transport adapter for the installed CAD posture sequencer and shared control."""

import json
import math
from pathlib import Path
import sys
import time
import xml.etree.ElementTree as ET

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String
from geometry_msgs.msg import TransformStamped
from ros_interfaces.msg import Behavior
from tf2_ros import TransformBroadcaster
import yaml
from sentry_simulation.folding import (
    ACTIVE,
    BIG_YAW,
    DEFAULT_GIMBAL_SPEED,
    FoldSequence,
    SmoothTargets,
    SustainedJointOverspeed,
    joint_feedback_fault,
    posture_sequence_fault,
)


class Gimbal(Node):
    def __init__(self, contract):
        super().__init__(
            "sentry_mujoco_gimbal",
            parameter_overrides=[rclpy.parameter.Parameter("use_sim_time", value=True)],
        )
        self.reference = ET.parse(contract["reference_urdf"]).getroot()
        self.sequence = FoldSequence(
            self.reference, contract["normal_yaw"], contract["folded_yaw"]
        )
        self.trajectory = None
        self.previous = None
        self.received = None
        self.fault = None
        self.overspeed = SustainedJointOverspeed(
            {
                name: float(
                    self.reference.find(f"joint[@name='{name}']/limit").get("velocity")
                )
                for name in ("yaw_joint2", "yaw_joint5")
            }
        )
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
        self.create_subscription(Behavior, "/sentry/behaivor_send", self.behavior, 10)
        self.create_timer(0.1, self.check_stale)

    def behavior(self, message):
        self.sequence.request(
            "folded"
            if message.tunnel_prepare_active
            or message.desire_lifter_pos == Behavior.LIFTER_BOTTOM
            else "normal"
        )

    def check_stale(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.received is None or now - self.received > 1:
            self.ready.publish(Bool(data=False))

    def feedback(self, message):
        values = dict(zip(message.name, message.position))
        velocities = dict(zip(message.name, message.velocity))
        stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        for name in (*ACTIVE, BIG_YAW):
            if name not in values or name not in velocities:
                self.fault = f"missing joint feedback: {name}"
                break
            limit = self.reference.find(f"joint[@name='{name}']/limit")
            if limit is None:
                limit = self.reference.find("joint[@name='yaw_joint2']/limit")
            self.fault = self.fault or joint_feedback_fault(
                name, values[name], velocities[name], limit
            )
        if self.previous is not None and stamp < self.previous:
            self.fault = "simulation clock reset; restart the posture process"
        if not self.fault:
            self.fault = self.overspeed.update(
                stamp, {n: (values[n], velocities[n]) for n in values}
            )
        self.received = self.get_clock().now().nanoseconds * 1e-9
        if self.fault:
            self.ready.publish(Bool(data=False))
            self.status.publish(
                String(
                    data=json.dumps(
                        dict(
                            ready=False,
                            fault=self.fault,
                            target=self.sequence.target,
                            sim_time_s=stamp,
                            measured_rad=values,
                        )
                    )
                )
            )
            return
        desired, state = self.sequence.update(stamp, values)
        self.fault = posture_sequence_fault(
            state,
            {n: (values[n], velocities[n]) for n in values},
            self.sequence.folded_yaw,
        )
        state["front_yaw_in_chassis"] = values[BIG_YAW] - self.sequence.normal_yaw
        state["front_frame"] = "gimbal_front"
        if self.fault:
            state.update(ready=False, fault=self.fault)
        if self.trajectory is None:
            self.trajectory = SmoothTargets(
                {n: values[n] for n in (BIG_YAW, "yaw_joint2", "yaw_joint5")},
                speed=DEFAULT_GIMBAL_SPEED,
            )
        command = self.trajectory.update(
            desired, 0 if self.previous is None else stamp - self.previous
        )
        self.previous = stamp
        targets = JointState()
        targets.header = message.header
        targets.name = [BIG_YAW, "yaw_joint1", "yaw_joint2", "yaw_joint5"]
        targets.position = [
            float(command[BIG_YAW]),
            0.0,
            float(command["yaw_joint2"]),
            float(command["yaw_joint5"]),
        ]
        if not self.fault:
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

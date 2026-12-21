#!/usr/bin/env python3
"""Check ROS posture feedback using a sensor contract from the current bridge."""

import json
from pathlib import Path
import sys

import rclpy
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
import yaml

from mujoco_cmd_adapter import MujocoCmdAdapter
from sentry_integration.gimbal import Gimbal
from sentry_sim_runtime.folding import ACTIVE, BIG_YAW


class Capture:
    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(message)


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


def feedback(stamp, pitch=1.9, pitch_speed=8.0, fold=-1.6, fold_speed=0.0, yaw=7.0):
    message = JointState()
    message.header.stamp.sec = int(stamp)
    message.header.stamp.nanosec = round((stamp - int(stamp)) * 1e9)
    message.name = [*ACTIVE, BIG_YAW]
    message.position = [fold, fold, fold, pitch, yaw]
    message.velocity = [fold_speed, fold_speed, fold_speed, pitch_speed, 2.0]
    return message


def check(contract):
    def node():
        result = Gimbal(contract)
        result.remote_control = True
        result.ready, result.status, result.targets = Capture(), Capture(), Capture()
        return result

    aiming = node()
    try:
        for i in range(30):
            aiming.feedback(feedback(1.0 + .005 * i))
        require(len(aiming.targets.messages) == 30, "Valid firmware aim inhibited command output")
        require(aiming.ready.messages[-1].data, "Raised linkage lost readiness while aiming")
        command = aiming.targets.messages[-1]
        require(abs(command.position[2] + 1.6) < 1e-9 and
                abs(command.position[3] - 1.6) < 1e-9,
                "Normal posture did not release firmware aiming")
        require(json.loads(aiming.status.messages[-1].data)['stage'] == 'normal',
                "Normal manual gimbal stuck in transition")
        aiming.feedback(feedback(1.2, pitch=2.4))
        require(len(aiming.targets.messages) == 31, "Simulation range monitor stopped targets")
        aiming.feedback(feedback(.02))
        require(len(aiming.targets.messages) == 31, "Out-of-order feedback changed targets")
        aiming.feedback(feedback(1.3))
        require(len(aiming.targets.messages) == 32, "Out-of-order feedback latched the posture publisher")
    finally:
        aiming.destroy_node()

    for target, kwargs, joint in (
        ('normal', dict(fold_speed=4.0), 'yaw_joint2'),
        ('folded', dict(fold=0.0, pitch=.3, pitch_speed=4.0, yaw=0.0), 'yaw_joint5'),
    ):
        motion = node()
        try:
            motion.sequence.request(target)
            for i in range(30):
                motion.feedback(feedback(2.0 + .005 * i, **kwargs))
            require(len(motion.targets.messages) == 30,
                    f'{target}: sustained {joint} speed inhibited posture output')
            require('fault' not in json.loads(motion.status.messages[-1].data),
                    f'{target}: sustained {joint} speed produced a simulation fault')
        finally:
            motion.destroy_node()
    print('ROS gimbal: independent manual aiming and uninterrupted posture targets passed')


def check_direct_fold(contract):
    node = Gimbal(contract)
    node.ready, node.status, node.targets = Capture(), Capture(), Capture()
    try:
        node.sequence.request('folded')
        for i in range(20):
            message = feedback(1.0 + .005 * i, fold=-1.58964, pitch=1.59966,
                               pitch_speed=0.0, yaw=.94453)
            message.velocity = [0.0] * len(message.name)
            node.feedback(message)
        state = json.loads(node.status.messages[-1].data)
        require(state['stage'] == 'folded', 'Fold still waits for raise/yaw stages')
        command = node.targets.messages[-1]
        require(command.position[2] > -1.58 and command.position[0] < .93,
                'Direct fold did not lower and yaw together from recorded stalled pose')
        require(not state['ready'], 'Fold completed before measured joints reached target')
        moving = feedback(1.1, fold=-.6, fold_speed=.3, pitch=.6,
                          pitch_speed=-.3, yaw=.7)
        moving.velocity[-1] = -.3
        node.feedback(moving)
        require(len(node.targets.messages) == 21, 'Concurrent lowering/yaw stopped')
        for i in range(20):
            arrived = feedback(1.2 + .005 * i, fold=0., pitch=0.,
                               pitch_speed=0., yaw=0.)
            arrived.velocity = [0.] * len(arrived.name)
            arrived.position[1] = .006 * (-1)**i
            node.feedback(arrived)
            if i < 16:
                require(not node.ready.messages[-1].data, 'Settling interval bypassed')
        require(node.ready.messages[-1].data, 'Mimic vibration blocked measured fold')
        arrived.header.stamp.nanosec = 510000000
        arrived.position[0] = -.12
        node.feedback(arrived)
        require(not node.ready.messages[-1].data, 'Posture telemetry did not reflect the linkage movement')
        node.sequence.request("normal")
        positions = dict(zip(arrived.name, arrived.position))
        desired, state = node.sequence.update(1.52, positions)
        require(state['stage'] == 'raise_for_normal', 'Yaw returned before linkage lift')
        positions["yaw_joint2"] = -.61
        desired, state = node.sequence.update(1.53, positions)
        require(state['stage'] == 'normal' and desired[BIG_YAW] == contract["normal_yaw"],
                'Yaw return did not overlap lift')
    finally:
        node.destroy_node()
    print('Direct fold: recorded stalled pose, concurrent motion, measured completion passed')


def check_motion_forwarding():
    adapter = MujocoCmdAdapter()
    try:
        adapter._publisher = Capture()
        adapter._body_yaw = lambda: 0.0
        command = Twist()
        command.linear.x, command.linear.y, command.angular.z = .03, .04, .67
        adapter._command_callback(command)
        out = adapter._publisher.messages[-1]
        require((out.linear.x, out.linear.y, out.angular.z) == (.03, .04, .67),
                'MPC depends on posture feedback')
        adapter._passage_owner(Bool(data=True))
        passage = Twist()
        passage.linear.x = 1.5
        adapter._passage_callback(passage)
        adapter._command_callback(command)
        require(adapter._publisher.messages[-1].linear.x == 1.5,
                'Passage velocity was inhibited or overwritten by the MPC source')
        adapter._passage_owner(Bool(data=False))
        require(adapter._publisher.messages[-1].linear.x == 0., 'Passage did not stop on release')
        adapter._passage_callback(passage)
        adapter._command_callback(command)
        require(adapter._publisher.messages[-1].linear.x == .03, 'MPC did not resume on release')
    finally:
        adapter.destroy_node()
    print('ROS cmd adapter: unmodified velocity routing and explicit passage release passed')


if __name__ == '__main__':
    rclpy.init()
    try:
        check(yaml.safe_load(Path(sys.argv[1]).read_text()))
        check_direct_fold(yaml.safe_load(Path(sys.argv[1]).read_text()))
        check_motion_forwarding()
    finally:
        rclpy.shutdown()

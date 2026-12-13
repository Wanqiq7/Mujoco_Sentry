#!/usr/bin/env python3
"""Check ROS posture feedback using a sensor contract from the current bridge."""

import json
from pathlib import Path
import sys

import rclpy
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState
from std_msgs.msg import String
import yaml

from mujoco_readiness import MujocoReadiness
from mujoco_cmd_adapter import MujocoCmdAdapter
from gamepad_navigation import GamepadNavigation
from sentry_integration.gimbal import Gimbal
from sentry_simulation.folding import ACTIVE, BIG_YAW
from sentry_simulation.readiness_gate import SimulationReadiness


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
        require(aiming.fault is None, f"Valid firmware aim rejected: {aiming.fault}")
        require(aiming.ready.messages[-1].data, "Raised linkage lost readiness while aiming")
        command = aiming.targets.messages[-1]
        require(abs(command.position[2] + 1.6) < 1e-9 and
                abs(command.position[3] - 1.6) < 1e-9,
                "Normal posture did not release firmware aiming")
        require(json.loads(aiming.status.messages[-1].data)['stage'] == 'normal',
                "Normal manual gimbal stuck in transition")
        aiming.feedback(feedback(1.2, pitch=2.4))
        require(aiming.fault and 'outside CAD limits' in aiming.fault,
                "Actual mechanical range violation accepted")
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
            require(motion.fault and f'joint velocity exceeded: {joint}' in motion.fault,
                    f'{target}: fold transition overspeed was not enforced: {motion.fault}')
        finally:
            motion.destroy_node()
    print('ROS gimbal: continuous yaw, actual pitch range, manual aiming readiness, '
          'posture release and fold overspeed checks passed')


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
        require(node.fault is None, f'Concurrent lowering/yaw rejected: {node.fault}')
        for i in range(61):
            arrived = feedback(1.2 + .005 * i, fold=0., pitch=0.,
                               pitch_speed=0., yaw=0.)
            arrived.velocity = [0.] * len(arrived.name)
            node.feedback(arrived)
            if i < 50:
                require(not node.ready.messages[-1].data, 'Settling interval bypassed')
        require(node.ready.messages[-1].data, 'Measured settled fold did not become ready')
    finally:
        node.destroy_node()
    print('Direct fold: recorded stalled pose, concurrent motion, measured completion passed')


def check_navigation_startup():
    gate = MujocoReadiness()
    try:
        now = gate.get_clock().now().nanoseconds * 1e-9
        gate._joint_cb(feedback(now, fold=-1.58962170482, pitch=1.59987063399,
                                pitch_speed=0.0, yaw=.853052244652))
        gate._gimbal_cb(String(data=json.dumps(dict(
            target='normal', stage='raise_for_normal', ready=False,
            max_error_rad=.067143094083,
        ))))
        gate._ground_truth_cb(Odometry())
        gate._localization_cb(Odometry())
        # TF transport is independent of the recorded gimbal startup failure.
        gate._tf_ready = lambda: True
        require(not SimulationReadiness._gimbal_ready(gate, now),
                'Fixture no longer reproduces the old startup blocker')
        require(gate._conditions(now)[0],
                'Fixed gimbal pose still blocks navigation startup')
        gate._gimbal['fault'] = 'joint outside CAD limits'
        require(not gate._conditions(now)[0], 'Gimbal fault ignored')
        gate._gimbal.pop('fault')
        gate._gimbal_received_at = now - 2.0
        require(not gate._conditions(now)[0], 'Stale gimbal feedback ignored')
        gate._gimbal_received_at = now
        gate._ground_truth.twist.twist.linear.x = .1
        require(not gate._conditions(now)[0], 'Moving chassis released startup')
        gate._ground_truth.twist.twist.linear.x = 0.0
        gate._localization_received_at = now - 3.0
        require(not gate._conditions(now)[0], 'Stale localization ignored')
        gate._localization_received_at = now
        gate._tf_ready = lambda: False
        require(not gate._conditions(now)[0], 'Missing map TF ignored')
        gate._tf_ready = lambda: True
        gate._joints = None
        require(not gate._conditions(now)[0], 'Missing joint feedback ignored')
    finally:
        gate.destroy_node()
    print('Navigation startup: fixed gimbal pose gate removed; feedback, faults, '
          'chassis stability, localization and TF checks passed')


def check_motion_forwarding():
    adapter = MujocoCmdAdapter()
    gate = GamepadNavigation()
    try:
        adapter._gimbal_topic = '/sentry/gimbal/status'
        adapter._publisher = Capture()
        adapter._body_yaw = lambda: 0.0
        adapter._now_seconds = lambda: 10.0
        status = String(data=json.dumps(dict(
            target='normal', stage='raise_for_normal', ready=False,
            max_error_rad=.01041209552124478,
        )))
        adapter._gimbal_callback(status)
        command = Twist()
        command.linear.x = .03
        command.linear.y = .04
        command.angular.z = .67
        adapter._command_callback(command)
        out = adapter._publisher.messages[-1]
        require((out.linear.x, out.linear.y, out.angular.z) == (.03, .04, .67),
                'Healthy normal gimbal still clears MPC velocity')
        gate.gimbal(status)
        gate.require_posture = True
        gate.inside_clearance = lambda: False
        require(gate.posture_ready(), 'Gamepad gate still requires fixed normal pose')
        adapter._gimbal_state['fault'] = 'joint fault'
        adapter._command_callback(command)
        require(adapter._publisher.messages[-1].linear.x == 0., 'Fault did not stop motion')
        adapter._gimbal_state.pop('fault')
        adapter._gimbal_time = 9.0
        adapter._command_callback(command)
        require(adapter._publisher.messages[-1].linear.x == 0., 'Stale feedback did not stop motion')
        folded = String(data=json.dumps(dict(target='folded',stage='folded',ready=False)))
        adapter._gimbal_callback(folded)
        gate.gimbal(folded)
        gate.inside_clearance = lambda: True
        require(not gate.posture_ready(), 'Unfinished fold released tunnel motion')
        require(not adapter._gimbal_ready(), 'Unfinished fold released passage velocity')
        before = len(adapter._publisher.messages)
        adapter._passage_callback(command)
        require(len(adapter._publisher.messages) == before,
                'Unfinished fold forwarded passage velocity')
    finally:
        gate.destroy_node()
        adapter.destroy_node()
    print('Motion forwarding: nonzero MPC passes normal pose error; fault/stale '
          'stops and folded passage readiness checks passed')


if __name__ == '__main__':
    rclpy.init()
    try:
        check(yaml.safe_load(Path(sys.argv[1]).read_text()))
        check_direct_fold(yaml.safe_load(Path(sys.argv[1]).read_text()))
        check_navigation_startup()
        check_motion_forwarding()
    finally:
        rclpy.shutdown()

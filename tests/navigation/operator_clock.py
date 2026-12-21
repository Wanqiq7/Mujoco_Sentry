"""Check ROS handover without simulator posture, TF or heartbeat gates."""
from pathlib import Path
import sys
import unittest
from unittest.mock import Mock

import rclpy
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "ros"))
from gamepad_navigation import GamepadNavigation, Task


class OperatorClock(unittest.TestCase):
    def setUp(self):
        rclpy.init(args=[])
        self.addCleanup(rclpy.shutdown)
        self.node = node = GamepadNavigation()
        self.addCleanup(node.destroy_node)
        self.time = 1_000_000_000
        node.now = lambda: self.time
        node.authority(Bool(data=True))
        node.task = node.owner = Task(Mock(is_cancel_requested=False), Mock())
        node.status = Mock()
        self.child = Mock(accepted=True)
        node.accepted(Mock(**{"result.return_value": self.child}))

    def test_acceptance_and_authority_revocation(self):
        node = self.node
        self.assertEqual(node.status.publish.call_args.args[0].data,
                         "WAITING FOR NAVIGATION FEEDBACK")
        self.assertFalse(node.confirmed)
        node.authority(Bool(data=False))
        self.assertTrue(node.interrupted)
        self.child.cancel_goal_async.assert_called_once()

    def test_commands_survive_long_gaps_and_old_action_commands_are_ignored(self):
        node = self.node
        node.feedback(Mock(goal_id=self.child.goal_id))
        node.publish = Mock()
        msg = Twist()
        msg.linear.x = .3
        info = {"source_timestamp": node.motion_cutoff + 1}
        self.time += 40_000_000_000
        node.tick()
        node.command(msg, info)
        node.publish.assert_called_once_with(msg)
        node.command(msg, {"source_timestamp": node.motion_cutoff})
        node.publish.assert_called_once()
        self.child.cancel_goal_async.assert_not_called()

    def test_posture_routes_by_authority_independently_of_child_lifetime(self):
        node = self.node
        node.targets = Mock()
        node.child = None
        msg = JointState()
        node.joints(msg)
        node.targets.publish.assert_called_once_with(msg)
        node.authority(Bool(data=False))
        node.joints(msg)
        node.targets.publish.assert_called_once()


if __name__ == "__main__":
    unittest.main(verbosity=2)

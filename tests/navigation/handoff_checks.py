"""Deterministic ROS action-response and command timing checks without DDS."""
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from tunnel_faults import adapter, nav


class HandoffCheck(unittest.TestCase):
    def setUp(self):
        self.t = 1.
        self.node = object.__new__(nav.TunnelNavigation)
        self.node._now = lambda: self.t
        self.node._global_path = ()
        self.goal = Mock(is_cancel_requested=False, request=nav.NavigateToPose.Goal())
        self.goal.request.pose.header.frame_id = "map"
        self.commands = []
        self.bridge = adapter(self.node._now, self.commands)
        self.enterContext(patch.object(nav.rclpy, "ok", return_value=True))
        self.sleep = self.enterContext(patch.object(nav.time, "sleep"))

    @staticmethod
    def motion(speed):
        msg = nav.Twist()
        msg.linear.x = speed
        return msg

    def test_passage_priority_until_cancel_acknowledged(self):
        for wait in (.02, .16, .40):
            with self.subTest(wait=wait):
                self.commands.clear()
                request = self.t
                child = Mock()
                result = Mock()
                result.done.side_effect = lambda: self.t - request >= wait
                result.result.return_value.status = nav.GoalStatus.STATUS_CANCELED

                def tick(delay):
                    self.t += delay
                    self.bridge._command_callback(self.motion(-.3))  # late executor

                def advance():
                    self.bridge._passage_callback(self.motion(.25))
                    return False

                self.sleep.side_effect = tick
                self.bridge._passage_owner(SimpleNamespace(data=True))
                advance()
                self.node._stop_navigation(self.goal, child, result, "capture", advance=advance)
                child.cancel_goal_async.assert_called_once()
                self.assertTrue(all(msg.linear.x == .25 for msg in self.commands))
                self.assertGreaterEqual(len(self.commands), int(wait/.02))

    def test_ownership_stays_until_release_and_rejects_late_passage_commands(self):
        self.bridge._passage_owner(SimpleNamespace(data=True))
        self.bridge._passage_callback(self.motion(.25))
        self.t += 10.
        self.bridge._command_callback(self.motion(.4))
        self.assertEqual(self.commands[-1].linear.x, .25)
        self.bridge._passage_owner(SimpleNamespace(data=False))
        self.bridge._passage_callback(self.motion(.25))
        self.assertEqual(self.commands[-1].linear.x, 0.)
        self.bridge._command_callback(self.motion(.4))
        self.assertEqual(self.commands[-1].linear.x, .4)

    def test_rejected_entry_does_not_produce_passage_velocity(self):
        self.node._nav = Mock()
        pending = self.node._nav.send_goal_async.return_value
        pending.result.return_value.accepted = False
        advance = Mock()
        with self.assertRaises(nav.EntryUnavailable):
            self.node._navigate(self.goal, self.goal.request, approach=advance)
        advance.assert_not_called()

    def test_canceled_child_and_ordinary_goal(self):
        self.node._nav = Mock()
        child = self.node._nav.send_goal_async.return_value.result.return_value
        result = child.get_result_async.return_value.result.return_value
        result.status = nav.GoalStatus.STATUS_CANCELED
        self.node.tunnels = {}
        self.node._truth = nav.Odometry().pose.pose
        self.node._set_passage_owner = Mock()
        self.node._goal_lock = Mock()
        self.node._passage_pub = Mock()
        self.node._execute(self.goal)
        self.goal.abort.assert_called_once()
        self.node._nav.send_goal_async.assert_called_once()
        self.node._passage_pub.publish.assert_not_called()


if __name__ == "__main__":
    unittest.main(verbosity=2)

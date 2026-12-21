"""Check stationary navigation handoff with a deterministic simulation clock."""

from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "ros"))
from sentry_sim_runtime import tunnel_navigation as nav


class NavigationWaitTest(unittest.TestCase):
    def setUp(self):
        self.goal = SimpleNamespace(is_cancel_requested=False)
        self.node = object.__new__(nav.TunnelNavigation)
        self.now = 1.0
        self.node._now = lambda: self.now
        self.enterContext(patch.object(nav.rclpy, "ok", return_value=True))
        self.sleep = self.enterContext(patch.object(nav.time, "sleep"))

    def map_goal(self):
        node = self.node
        node.tunnels = {}
        node._goal_lock = Mock()
        node._set_passage_owner = Mock()
        node.get_logger = Mock()
        goal = Mock(is_cancel_requested=False, request=nav.NavigateToPose.Goal())
        goal.request.pose.header.frame_id = "map"
        pose = goal.request.pose.pose
        pose.orientation.w = 1.0
        node._estimated_pose = Mock(return_value=None)
        node._passage_active = False
        self.enterContext(patch.object(nav.time, "monotonic", side_effect=node._now))
        node._navigate = Mock(return_value=SimpleNamespace(
            status=nav.GoalStatus.STATUS_SUCCEEDED, result=nav.NavigateToPose.Result()
        ))
        return goal

    def test_missing_pose_aborts_before_starting_navigation(self):
        goal = self.map_goal()
        self.sleep.side_effect = lambda _: setattr(self, "now", self.now + 1)
        result = self.node._execute(goal)
        self.assertEqual(self.now, 6)
        self.assertIn("pose unavailable", result.error_msg)
        self.node._navigate.assert_not_called()
        goal.abort.assert_called_once()
        self.node._goal_lock.release.assert_called_once()

    def test_map_goal_uses_latest_delivered_pose(self):
        goal = self.map_goal()
        self.node._estimated_pose.return_value = goal.request.pose.pose
        self.now += 30.
        self.node._execute(goal)
        self.sleep.assert_not_called()
        self.node._navigate.assert_called_once()
        goal.succeed.assert_called_once()

    def test_cancel_confirmation_keeps_passage_live(self):
        child, result, step = Mock(), Mock(), Mock(return_value=False)
        result.done.side_effect = [False, False, True]
        result.result.return_value.status = nav.GoalStatus.STATUS_CANCELED
        self.node._stop_navigation(self.goal, child, result, "entry", advance=step)
        self.assertEqual(step.call_count, 2)
        child.cancel_goal_async.assert_called_once()

    def test_close_start_skips_entry_goal_and_unfolds_without_waiting(self):
        goal = self.map_goal()
        node = self.node
        goal.request.pose.pose.position.x = 5.
        pose = nav.Odometry().pose.pose
        pose.position.x = 1.42
        node._estimated_pose.return_value = pose
        node._speed = 0.
        node._passage_speed = 1.5
        node.tunnels = {"test": nav.Tunnel(1., 4., 1.5, 3.5, 2., 3., -.5, .5)}
        node._request_posture = Mock()
        node._passage_pub = Mock()
        node._passage_step = Mock(return_value=Mock(side_effect=[False, True]))
        node._execute(goal)
        node._navigate.assert_called_once_with(goal, goal.request, monitor=True)
        node._passage_pub.publish.assert_not_called()
        node._request_posture.assert_any_call(True)
        node._request_posture.assert_called_with(False)
        goal.succeed.assert_called_once()

    def test_cancellation_interrupts_wait(self):
        self.goal.is_cancel_requested = True
        with self.assertRaisesRegex(nav.PassageFailed, "canceled"):
            self.node._wait(self.goal, lambda: False, 20., "unused")
        self.sleep.assert_not_called()


if __name__ == "__main__":
    unittest.main()

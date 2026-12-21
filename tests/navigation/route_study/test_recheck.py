"""Exercise the opt-in passage reassessment without starting a ROS graph."""

import importlib.util
from pathlib import Path
import shutil
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from run import ROOT, patch_runtime

sys.path.insert(0, str(ROOT / "ros"))


def patched_navigation(entry=False):
    with tempfile.TemporaryDirectory() as directory:
        ros = Path(directory)
        src = Path("sentry_sim_runtime/tunnel_navigation.py")
        (ros / src).parent.mkdir()
        shutil.copyfile(ROOT / "ros" / src, ros / src)
        patch_runtime(ros, entry)
        spec = importlib.util.spec_from_file_location("experiment", ros / src)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        return module


nav = patched_navigation()
entry = patched_navigation(entry=True)


class EntryTest(unittest.TestCase):
    def test_brake_before_crossing_centre(self):
        forward, lateral = entry.entry_velocity(1.5, 0.09, 0.5, 0.02, 0.6)
        self.assertLess(lateral, 0)
        self.assertEqual(forward, 0.75)
        self.assertGreater(entry.entry_velocity(1.5, -0.09, 0.5, -0.02, -0.6)[1], 0)

    def test_no_acceleration_or_change_inside_or_in_reverse(self):
        for speed, remaining in ((-0.45, 0.5), (1.5, 0.0), (1.5, -0.2)):
            self.assertEqual(entry.entry_velocity(speed, 0.2, remaining, 0.0, 0.0), (speed, 0.2))
        self.assertEqual(entry.entry_velocity(0.35, 0.0, 0.4, 0.0, 0.0)[0], 0.35)

    def test_map_y_rate_and_clock_reset(self):
        node = object.__new__(entry.TunnelNavigation)
        node._sample_y = None
        msg = entry.Odometry()
        for stamp, y in ((0, 1.0), (40_000_000, 1.02)):
            msg.header.stamp.nanosec = stamp
            msg.pose.pose.position.y = y
            node._truth_cb(msg)
        self.assertAlmostEqual(node._rate_y, 0.5)
        msg.header.stamp.nanosec = 0
        node._truth_cb(msg)
        self.assertEqual(node._rate_y, 0.0)


class RecheckTest(unittest.TestCase):
    def setUp(self):
        self.enterContext(patch.object(nav.rclpy, "ok", return_value=True))
        self.clock = 10.0
        self.sleep = self.enterContext(patch.object(nav.time, "sleep", side_effect=self.tick))
        node = self.node = object.__new__(nav.TunnelNavigation)
        node._now = lambda: self.clock
        node.get_clock = Mock()
        node.get_clock.return_value.now.return_value.nanoseconds = 10_000_000_000
        node._truth = nav.Odometry().pose.pose
        node._passage_active = False
        node.get_logger = Mock()
        node.tunnels = {"first": nav.Tunnel(1.0, 4.0, 1.5, 3.5, 2.0, 3.0, -0.5, 0.5)}
        self.goal = Mock(is_cancel_requested=False, request=nav.NavigateToPose.Goal())
        self.goal.request.pose.header.frame_id = "map"
        self.goal.request.pose.pose.position.x = 5.0
        self.detour = nav.TunnelCrossing("other", Mock(), 1, detour=(28.0, 5.0))

    def tick(self, seconds):
        self.clock += seconds

    def test_no_pause_before_exit_after_window_or_inside(self):
        check = self.node._recheck_detour
        self.assertFalse(check(self.goal, self.detour, 0, None))
        self.assertFalse(check(self.goal, self.detour, 0, self.clock + 0.1))
        self.node._truth.position.x = 2.0
        self.assertFalse(check(self.goal, self.detour, 0, self.clock + 5.0))
        self.sleep.assert_not_called()

    def test_cancellation_stops_recheck(self):
        self.sleep.side_effect = lambda _: setattr(self.goal, "is_cancel_requested", True)
        with self.assertRaisesRegex(nav.PassageFailed, "canceled"):
            self.node._recheck_detour(self.goal, self.detour, 0, self.clock + 5.0)

    def prepare_crossing(self):
        node = self.node
        node._goal_lock = Mock()
        node._request_posture = Mock()
        node._passage_step = Mock(return_value=lambda: True)
        node._approach = Mock()
        node._passage_speed = 1.5
        node._home_crossing = Mock(return_value=None)
        node._crossing = Mock(return_value=("first", node.tunnels["first"], 1))
        return SimpleNamespace(status=nav.GoalStatus.STATUS_SUCCEEDED, result=object())

    def test_initial_clock_jump_does_not_expire_the_first_pose_wait(self):
        node = self.node
        node._navigate = Mock(return_value=self.prepare_crossing())
        node._crossing.return_value = None
        node._truth = None
        self.clock = 0.

        def receive_messages(_):
            if self.clock == 0.:
                self.clock = 6.25  # The first /clock message precedes odometry.
            else:
                node._truth = nav.Odometry().pose.pose

        self.sleep.side_effect = receive_messages
        node._execute(self.goal)
        self.goal.succeed.assert_called_once()
        node._navigate.assert_called_once_with(self.goal, self.goal.request, monitor=True)

    def test_missing_first_pose_expires_even_if_sim_time_stalls(self):
        node = self.node
        self.prepare_crossing()
        node._truth = None
        node._navigate = Mock()
        with patch.object(nav, "time") as transport:
            transport.monotonic.side_effect = [12., 12., 17.]
            transport.sleep.side_effect = [None, AssertionError("unbounded first pose wait")]
            result = node._execute(self.goal)
        self.assertEqual(result.error_msg, "simulator pose unavailable before navigation")
        self.goal.abort.assert_called_once()
        node._navigate.assert_not_called()

    def test_detour_approaching_entry_resubmits_original_goal(self):
        success = self.prepare_crossing()
        node = self.node
        entry = nav.TunnelCrossing("second", Mock(inside=Mock(return_value=False)), 1)
        node._approach.side_effect = [None, self.detour, None]
        node._navigate = Mock(side_effect=[entry, entry, success])
        node._fallback_crossing = Mock()
        node._execute(self.goal)
        self.goal.succeed.assert_called_once()
        node._fallback_crossing.assert_not_called()
        self.assertEqual(node._navigate.call_count, 3)
        for call in node._navigate.call_args_list:
            self.assertIs(call.args[1], self.goal.request)

    def test_persistent_detour_follows_planner_after_budget(self):
        success = self.prepare_crossing()
        node = self.node
        node._navigate = Mock(side_effect=[self.detour] * 5 + [success])
        node._execute(self.goal)
        self.goal.succeed.assert_called_once()
        self.assertEqual(node._navigate.call_count, 6)
        self.assertEqual(node._passage_step.call_count, 2)
        self.assertIs(node._passage_step.call_args.args[1], self.detour.tunnel)
        self.assertLessEqual(self.clock, 15.0)

    def retry_scenario(self, *, canceled=True, blocked=False, cycle=False):
        node = self.node
        node._navigate = Mock(return_value=self.prepare_crossing())
        first = node.tunnels["first"]
        other = nav.Tunnel(6., 9., 6.5, 8.5, 7., 8., -.5, .5)
        node.tunnels["other"] = other
        handoff = nav.TunnelCrossing("first", first, 1, canceled=canceled)
        failure = nav.EntryUnavailable("entry blocked")
        unavailable = nav.PassageFailed("no reachable tunnel entry")
        third = nav.Tunnel(11., 14., 11.5, 13.5, 12., 13., -.5, .5)
        node.tunnels["third"] = third
        node._fallback_crossing = Mock(side_effect=[
            ("other", other, 1), ("third", third, 1), unavailable
        ])
        # A failed entry, a fallback route requiring that same entry, then
        # either a successful second approach or a persistent obstruction.
        if cycle:
            failure = nav.TunnelCrossing("other", other, 1, canceled=True)
            node._fallback_crossing.side_effect = [unavailable]
        node._approach.side_effect = [failure, handoff, failure if blocked else None, handoff]
        node._execute(self.goal)
        return [call.args[1] for call in node._approach.call_args_list]

    def test_new_route_can_reopen_an_entry_after_an_approach_failure(self):
        attempted = self.retry_scenario()
        self.assertEqual(attempted, [self.node.tunnels[k] for k in ("first", "other", "first")])
        self.goal.succeed.assert_called_once()
        self.node._navigate.assert_called_once_with(self.goal, self.goal.request, monitor=True)

    def test_persistent_obstruction_exhausts_one_retry_per_public_goal(self):
        attempted = self.retry_scenario(blocked=True)
        self.assertEqual(attempted.count(self.node.tunnels["first"]), 2)
        self.goal.abort.assert_called_once()
        self.node._navigate.assert_not_called()

    def test_aborted_handoff_cannot_reopen_an_entry(self):
        attempted = self.retry_scenario(canceled=False)
        self.assertEqual(attempted.count(self.node.tunnels["first"]), 1)

    def test_passage_control_cannot_be_interrupted_for_a_retry(self):
        self.node._passage_active = True
        self.node._passage_owner = Mock()
        attempted = self.retry_scenario()
        self.assertEqual(attempted.count(self.node.tunnels["first"]), 1)

    def test_cyclic_dependencies_do_not_reopen_entries(self):
        attempted = self.retry_scenario(cycle=True)
        self.assertEqual(attempted, [self.node.tunnels[k] for k in ("first", "other")])
        self.goal.abort.assert_called_once()

    def test_timer_replay_and_out_of_order_results_are_ignored(self):
        node = self.node
        node._global_path = (-1, ())
        message = nav.Path()
        message.header.frame_id = "map"
        message.header.stamp.sec = 10
        node._global_path_cb(message)
        original = node._global_path
        for stamp in (10, 9):
            message.header.stamp.sec = stamp
            node._global_path_cb(message)
            self.assertIs(node._global_path, original)
        message.header.stamp.sec = 11
        node._global_path_cb(message)
        self.assertEqual(node._global_path[0], 11_000_000_000)

    def test_only_new_long_path_with_acknowledged_cancel_qualifies(self):
        node = self.node
        for status, offset, eligible in [
            (nav.GoalStatus.STATUS_CANCELED, 12.0, True),
            (nav.GoalStatus.STATUS_ABORTED, 12.0, False),
            (nav.GoalStatus.STATUS_CANCELED, 1.0, False),
        ]:
            with self.subTest(status=status, offset=offset):
                path = ((0.0, 0.0), (0.0, offset), (5.0, 0.0))
                node._global_path = (8_000_000_000, path)
                node._crossing = Mock(return_value=("first", node.tunnels["first"], 1))
                child = Mock(accepted=True)
                future = child.get_result_async.return_value
                future.done.side_effect = [False, False, True, True]
                future.result.return_value.status = status

                def send(*args, **kwargs):
                    node._global_path = (9_000_000_000, path)
                    pending = Mock()
                    pending.result.return_value = child
                    return pending

                self.sleep.reset_mock()
                self.sleep.side_effect = lambda _: setattr(
                    node, "_global_path", (11_000_000_000, path)
                )
                node._nav = Mock()
                node._nav.send_goal_async.side_effect = send
                with self.assertRaises(nav.TunnelCrossing) as caught:
                    node._navigate(self.goal, self.goal.request, monitor=True)
                self.assertEqual(caught.exception.detour is not None, eligible)
                self.assertEqual(caught.exception.canceled, status == nav.GoalStatus.STATUS_CANCELED)
                child.cancel_goal_async.assert_called_once()
                self.sleep.assert_called_once()


if __name__ == "__main__":
    unittest.main()

#!/usr/bin/env python3
"""Own RViz navigation commands and report the custom executor's public state."""

from dataclasses import dataclass
import json
import math
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from lifecycle_msgs.srv import GetState
from ros_interfaces.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.clock import Clock, ClockType
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Empty, String
from sentry_sim_runtime.interfaces import PUBLIC_NAVIGATION_ACTION


@dataclass
class Request:
    pose: PoseStamped
    handle: object = None
    cancel_requested: bool = False
    cancel_sent: bool = False


class NavigationControl(Node):
    def __init__(self):
        super().__init__("sentry_navigation_control")
        action = self.declare_parameter("action_name", PUBLIC_NAVIGATION_ACTION).value
        backend = self.declare_parameter("executor_action", PUBLIC_NAVIGATION_ACTION).value
        executor = self.declare_parameter("executor_node", "/nav_executor").value
        self._client = ActionClient(self, NavigateToPose, action)
        self._lifecycle = self.create_client(GetState, executor + "/get_state")
        self._lifecycle_pending = None
        self._last_poll = 0.0
        self._executor = "unavailable"
        self._active = self._desired = None
        self._state = "idle"
        self._message = "Choose a goal on the map or enter coordinates."
        self._goal = None
        self._result = None
        self._gate = (0.0, "")
        self._progress = (0.0, None)
        self._executor_task = (0.0, "idle")
        self._executor_goal_ids = set()
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         lifespan=Duration(seconds=2))
        self._status = self.create_publisher(String, "/sentry/navigation/status", qos)
        self.create_subscription(PoseStamped, "/sentry/rviz/goal_pose", self._on_goal, 10)
        self.create_subscription(Empty, "/sentry/rviz/cancel", self._on_cancel, 10)
        self.create_subscription(String, "/sim/gamepad/navigation_status",
                                 lambda msg: setattr(self, "_gate", (time.monotonic(), msg.data)), 10)
        # This is the actual executor's feedback, including when handover/tunnel
        # adapters own the public action. Its progress is labelled separately.
        self.create_subscription(NavigateToPose.Impl.FeedbackMessage,
                                 backend + "/_action/feedback", self._on_executor_feedback, 10)
        from action_msgs.msg import GoalStatusArray
        self.create_subscription(GoalStatusArray, backend + "/_action/status",
                                 self._on_executor_status, qos)
        self.create_timer(0.2, self._tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def _on_goal(self, msg):
        p, q = msg.pose.position, msg.pose.orientation
        values = (p.x, p.y, p.z, q.x, q.y, q.z, q.w)
        if (msg.header.frame_id != "map" or not all(map(math.isfinite, values))
                or abs(sum(v * v for v in (q.x, q.y, q.z, q.w)) - 1.0) > 0.01):
            self._message = "Goal rejected: use the map frame and a finite unit orientation."
            return
        if not self._client.server_is_ready():
            self._message = "Navigation server unavailable; goal was not queued."
            return
        self._desired = Request(msg)
        self._goal = {"x": p.x, "y": p.y,
                      "yaw": math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))}
        self._result = None
        if self._active is not None:
            self._state = "replacing"
            self._message = "Stopping the previous goal before sending its replacement."
            self._cancel_active()
        else:
            self._send_next()

    def _send_next(self):
        request, self._desired = self._desired, None
        if request is None:
            return
        if not self._client.server_is_ready():
            self._state, self._message = "unavailable", "Navigation server disconnected; send the goal again."
            return
        self._active = request
        self._state, self._message = "sending", "Sending navigation goal."
        goal = NavigateToPose.Goal(pose=request.pose)
        try:
            future = self._client.send_goal_async(goal)
            future.add_done_callback(lambda f: self._accepted(request, f))
        except Exception as error:
            self._active = None
            self._state, self._message = "error", str(error)

    def _accepted(self, request, future):
        try:
            handle = future.result()
        except Exception as error:
            self._finish(request, "error", str(error))
            return
        if not handle.accepted:
            state = "canceled" if request.cancel_requested else "rejected"
            self._finish(request, state, "Goal was not accepted by navigation.")
            return
        request.handle = handle
        handle.get_result_async().add_done_callback(lambda f: self._completed(request, f))
        if request.cancel_requested:
            self._cancel_active()
        else:
            self._state, self._message = "executing", "Navigation accepted the goal."

    def _on_cancel(self, _msg):
        self._desired = None
        if self._active is not None:
            self._state, self._message = "canceling", "Waiting for navigation to confirm cancellation."
            self._cancel_active()

    def _cancel_active(self):
        request = self._active
        if request is None:
            return
        request.cancel_requested = True
        if request.handle is not None and not request.cancel_sent:
            request.cancel_sent = True
            try:
                request.handle.cancel_goal_async().add_done_callback(lambda f: self._cancel_response(request, f))
            except Exception as error:
                request.cancel_sent = False
                self._message = f"Cancellation transport error: {error}"

    def _cancel_response(self, request, future):
        if request is not self._active:
            return
        try:
            response = future.result()
            if not response.goals_canceling:
                # The goal may already be terminal. Its result remains authoritative.
                self._message = "Cancellation not accepted; waiting for the goal result."
        except Exception as error:
            self._message = f"Cancellation transport error: {error}"

    def _completed(self, request, future):
        try:
            wrapped = future.result()
            result = wrapped.result
            state = {GoalStatus.STATUS_SUCCEEDED: "succeeded", GoalStatus.STATUS_CANCELED: "canceled",
                     GoalStatus.STATUS_ABORTED: "failed"}.get(wrapped.status, "error")
            if request is self._active:
                self._result = {"status": wrapped.status, "error_code": result.error_code,
                                "message": result.error_msg}
            self._finish(request, state, result.error_msg or f"Goal {state}.")
        except Exception as error:
            self._finish(request, "error", str(error))

    def _finish(self, request, state, message):
        if request is not self._active:
            return
        self._active = None
        self._state, self._message = state, message
        if self._desired is not None:
            self._result = None
            self._send_next()

    def _on_executor_feedback(self, msg):
        feedback = msg.feedback
        distance = float(feedback.distance_remaining)
        if bytes(msg.goal_id.uuid) in self._executor_goal_ids and math.isfinite(distance):
            now = time.monotonic()
            self._progress = (now, distance)
            self._executor_task = (now, "executing")

    def _on_executor_status(self, msg):
        self._executor_goal_ids = {bytes(s.goal_info.goal_id.uuid) for s in msg.status_list
                                  if s.status in (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING,
                                                  GoalStatus.STATUS_CANCELING)}
        self._executor_task = (time.monotonic(), "executing" if self._executor_goal_ids else "idle")
        if not self._executor_goal_ids:
            self._progress = (0.0, None)

    def _tick(self):
        now = time.monotonic()
        if not self._lifecycle.service_is_ready():
            self._executor = "unavailable"
        if self._lifecycle_pending is not None:
            future, started = self._lifecycle_pending
            if future.done():
                try:
                    self._executor = future.result().current_state.label
                except Exception:
                    self._executor = "unavailable"
                self._lifecycle_pending = None
            elif now - started > 2.0:
                self._lifecycle.remove_pending_request(future)
                self._lifecycle_pending = None
                self._executor = "unavailable"
        if self._lifecycle_pending is None and now - self._last_poll > 1.0:
            self._last_poll = now
            if self._lifecycle.service_is_ready():
                self._lifecycle_pending = (self._lifecycle.call_async(GetState.Request()), now)
        connected = self._client.server_is_ready()
        gate = self._gate[1] if now - self._gate[0] < 1.0 else ""
        executor_task = self._executor_task[1]
        if not connected or self._executor != "active" or (
                executor_task == "executing" and now - self._executor_task[0] > 2.0):
            executor_task = "unknown"
        distance = (self._progress[1] if connected and self._executor == "active"
                    and executor_task == "executing" and now - self._progress[0] < 1.0 else None)
        status = {"version": 1, "connected": connected, "executor": self._executor,
                  "executor_task": executor_task, "state": self._state, "message": self._message,
                  "goal": self._goal, "result": self._result, "gate": gate,
                  "distance_remaining": distance, "can_cancel": self._active is not None}
        self._status.publish(String(data=json.dumps(status, allow_nan=False)))


def main():
    rclpy.init()
    node = NavigationControl()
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

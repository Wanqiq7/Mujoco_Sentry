"""Retain the public navigation goal while replacing its execution on handover."""

import math
import time
from dataclasses import dataclass

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Twist, TwistStamped
from ros_interfaces.action import NavigateToPose
from sentry_sim_runtime.interfaces import PUBLIC_NAVIGATION_ACTION, HANDOVER_NAVIGATION_ACTION
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.task import Future
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String


@dataclass
class Task:
    goal: object
    result: Future


class GamepadNavigation(Node):
    def __init__(self):
        super().__init__("sentry_gamepad_navigation")
        self.task = self.owner = None
        self.child = None
        self.interrupted = False
        self.permission = False
        self.retry_after = 0
        self.motion_cutoff = 0
        self.confirmed = False
        self.state = "IDLE"
        self.client = ActionClient(self, NavigateToPose, HANDOVER_NAVIGATION_ACTION)
        self.server = ActionServer(
            self, NavigateToPose, PUBLIC_NAVIGATION_ACTION, self.execute,
            goal_callback=self.accept, handle_accepted_callback=self.queued,
            cancel_callback=lambda _: CancelResponse.ACCEPT,
        )
        self.velocity = self.create_publisher(TwistStamped, "/sim/gamepad/navigation_velocity", 1)
        self.status = self.create_publisher(String, "/sim/gamepad/navigation_status", 1)
        self.targets = self.create_publisher(JointState, "/sim/gamepad/joint_targets", 1)
        self.create_subscription(Bool, "/sim/gamepad/autonomy", self.authority, 1)
        self.create_subscription(Twist, "/sim/gamepad/backend_velocity", self.command, 1)
        self.create_subscription(JointState, "/sim/gimbal/joint_targets", self.joints, 1)
        self.create_timer(.05, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def now(self):
        return self.get_clock().now().nanoseconds

    @staticmethod
    def accept(request):
        position = request.pose.pose.position
        orientation = request.pose.pose.orientation
        values = (position.x, position.y, position.z, orientation.x,
                  orientation.y, orientation.z, orientation.w)
        return (GoalResponse.ACCEPT if request.pose.header.frame_id == "map"
                and all(map(math.isfinite, values))
                else GoalResponse.REJECT)

    def queued(self, goal):
        if self.task:
            self.finish(self.task, "abort", NavigateToPose.Result(error_code=1, error_msg="replaced"))
            self.interrupt()
        self.task = Task(goal, Future(executor=self.executor))
        goal.execute()

    async def execute(self, goal):
        task = self.task
        if task is None or task.goal is not goal:
            return NavigateToPose.Result(error_code=1, error_msg="replaced")
        return await task.result

    def finish(self, task, outcome, result):
        if task is self.task:
            self.task = None
        if task.goal.is_cancel_requested:
            task.goal.canceled()
        else:
            getattr(task.goal, outcome)()
        task.result.set_result(result)

    def authority(self, message):
        self.permission = message.data
        if not message.data:
            self.interrupt()

    def blocked(self):
        return None if self.permission else "WAITING FOR AUTONAV"

    def stop(self):
        self.publish(Twist())

    def joints(self, message):
        if self.permission:
            self.targets.publish(message)

    def publish(self, twist):
        message = TwistStamped()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = "base_link"
        message.twist = twist
        self.velocity.publish(message)

    def interrupt(self):
        if self.owner is None or self.interrupted:
            return
        self.interrupted = True
        self.stop()
        if self.child is not None:
            self.child.cancel_goal_async()

    def tick(self):
        if self.task and self.task.goal.is_cancel_requested:
            self.finish(self.task, "abort", NavigateToPose.Result())
        reason = self.blocked()
        if self.owner and (reason or self.owner is not self.task):
            self.interrupt()
        if self.task is None:
            state = "IDLE"
        elif self.interrupted:
            state = reason or "WAITING FOR PREVIOUS EXECUTION TO STOP"
        elif reason:
            state = reason
        elif self.owner is None:
            state = "WAITING FOR NAVIGATION SERVER"
            if self.client.server_is_ready() and self.now() >= self.retry_after:
                self.dispatch()
        else:
            state = ("NAVIGATING" if self.confirmed
                     else "WAITING FOR NAVIGATION FEEDBACK" if self.child
                     else "STARTING NAVIGATION")
        if state != self.state:
            self.get_logger().info(state)
            self.state = state
        self.status.publish(String(data=state))

    def dispatch(self):
        self.owner = self.task
        request = NavigateToPose.Goal()
        request.pose = self.owner.goal.request.pose
        request.pose.header.stamp = self.get_clock().now().to_msg()
        self.client.send_goal_async(request, feedback_callback=self.feedback).add_done_callback(self.accepted)

    def accepted(self, future):
        child = future.result()
        if not child.accepted:
            self.clear_execution()
            self.retry_after = self.now() + 500_000_000
            return
        self.child = child
        self.motion_cutoff = time.time_ns()
        child.get_result_async().add_done_callback(self.completed)
        if self.interrupted:
            child.cancel_goal_async()
        else:
            # Publish the accepted owner before forwarding its first sample.
            self.tick()

    def completed(self, future):
        result = future.result()
        owner, interrupted = self.owner, self.interrupted
        self.stop()
        self.clear_execution()
        if not interrupted and owner is self.task:
            outcome = "succeed" if result.status == GoalStatus.STATUS_SUCCEEDED else "abort"
            self.finish(owner, outcome, result.result)

    def clear_execution(self):
        self.owner = self.child = None
        self.interrupted = False
        self.confirmed = False

    def feedback(self, message):
        if (self.owner is self.task and self.child and not self.interrupted
                and message.goal_id == self.child.goal_id):
            if not self.confirmed:
                self.motion_cutoff = time.time_ns()
                self.confirmed = True
            self.owner.goal.publish_feedback(message.feedback)

    def command(self, message, info):
        if (self.child is None or not self.confirmed or self.interrupted or self.owner is not self.task
                or info["source_timestamp"] <= self.motion_cutoff or self.blocked()):
            return
        values = (message.linear.x, message.linear.y, message.angular.z)
        if not all(map(math.isfinite, values)):
            return
        self.publish(message)


def main():
    rclpy.init()
    node = GamepadNavigation()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()

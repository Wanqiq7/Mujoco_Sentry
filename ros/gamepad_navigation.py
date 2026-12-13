"""Retain the public navigation goal while replacing its execution on handover."""

import json
import math
import time
from dataclasses import dataclass

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Twist, TwistStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.task import Future
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformException, TransformListener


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
        self.permission = self.localization = None
        self.last_motion = None
        self.retry_after = 0
        self.motion_cutoff = 0
        self.confirmed = False
        self.posture = None
        self.truth = None
        self.execution_start = None
        self.state = "IDLE"
        self.require_posture = self.declare_parameter("require_posture", False).value
        parameter = self.declare_parameter("clearance_rectangles", Parameter.Type.DOUBLE_ARRAY)
        bounds = parameter.value if parameter.type_ != Parameter.Type.NOT_SET else ()
        if len(bounds) % 4:
            raise ValueError("clearance_rectangles must contain west, east, south, north groups")
        self.clearances = tuple(tuple(bounds[index:index + 4]) for index in range(0, len(bounds), 4))
        if not all(math.isfinite(edge) for edge in bounds) or any(
                west >= east or south >= north for west, east, south, north in self.clearances):
            raise ValueError("invalid tunnel clearance rectangle")
        self.transforms = Buffer(node=self)
        self.listener = TransformListener(self.transforms, self)
        self.client = ActionClient(self, NavigateToPose, "/sim/gamepad/navigation_backend")
        self.server = ActionServer(
            self, NavigateToPose, "/navigate_to_pose", self.execute,
            goal_callback=self.accept, handle_accepted_callback=self.queued,
            cancel_callback=lambda _: CancelResponse.ACCEPT,
        )
        self.velocity = self.create_publisher(TwistStamped, "/sim/gamepad/navigation_velocity", 1)
        self.status = self.create_publisher(String, "/sim/gamepad/navigation_status", 1)
        self.targets = self.create_publisher(JointState, "/sim/gamepad/joint_targets", 1)
        self.create_subscription(Bool, "/sim/gamepad/autonomy", self.authority, 1)
        self.create_subscription(Twist, "/sim/gamepad/backend_velocity", self.command, 1)
        self.create_subscription(Odometry, "/aft_mapped_to_init", self.located, qos_profile_sensor_data)
        self.create_subscription(String, "/sentry/gimbal/status", self.gimbal, 1)
        self.create_subscription(Odometry, "/sim/ground_truth/odom", self.position, qos_profile_sensor_data)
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
                and not request.behavior_tree and all(map(math.isfinite, values))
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
        self.permission = self.now() if message.data else None
        if not message.data:
            self.interrupt()

    def located(self, message):
        stamp = message.header.stamp
        pose = message.pose.pose
        position, orientation = pose.position, pose.orientation
        fields = (position.x, position.y, position.z, orientation.x, orientation.y,
                  orientation.z, orientation.w)
        self.localization = stamp.sec * 10**9 + stamp.nanosec if all(map(math.isfinite, fields)) else None

    def gimbal(self, message):
        try:
            data = json.loads(message.data)
            ready = (not data.get("fault") and
                     (data.get("target") == "normal" or data.get("ready") is True))
            self.posture = (self.now(), ready, data.get("target"))
        except (AttributeError, ValueError):
            self.posture = None

    def fresh(self, stamp, seconds):
        return stamp is not None and 0 <= self.now() - stamp <= seconds * 10**9

    def position(self, message):
        position = message.pose.pose.position
        stamp = message.header.stamp
        self.truth = (stamp.sec * 10**9 + stamp.nanosec, position.x, position.y)

    def inside_clearance(self):
        if not self.clearances:
            return False
        if not self.truth or not self.fresh(self.truth[0], .25):
            return None
        _, x, y = self.truth
        if not math.isfinite(x) or not math.isfinite(y):
            return None
        return any(west <= x <= east and south <= y <= north
                   for west, east, south, north in self.clearances)

    def blocked(self):
        if not self.fresh(self.permission, .25):
            return "WAITING FOR AUTONAV"
        if not self.fresh(self.localization, .5):
            return "WAITING FOR LOCALIZATION"
        if self.inside_clearance() is None:
            return "WAITING FOR MAP POSITION"
        try:
            transform = self.transforms.lookup_transform("map", "base_link", rclpy.time.Time())
            stamp = transform.header.stamp
            if self.fresh(stamp.sec * 10**9 + stamp.nanosec, .5):
                return None
        except TransformException:
            pass
        return "WAITING FOR MAP TF"

    def stop(self):
        self.publish(Twist())

    def posture_ready(self):
        return (not self.require_posture or self.posture is not None
                and self.fresh(self.posture[0], .5) and self.posture[1]
                and (self.inside_clearance() is False or self.posture[2] == "folded"))

    def joints(self, message):
        if (not self.require_posture or not self.child or self.interrupted
                or self.owner is not self.task or self.blocked() or not self.posture
                or not self.fresh(self.posture[0], .5)):
            return
        if self.inside_clearance() and self.posture[2] != "folded":
            return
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
        if self.child and not self.interrupted and not self.posture_ready():
            self.last_motion = None
            self.execution_start = self.now()
            self.stop()
        if (self.child and not self.interrupted and
                (not self.fresh(self.last_motion, .75) if self.last_motion is not None
                 else not self.fresh(self.execution_start, 5.))):
            self.interrupt()
            self.retry_after = self.now() + 500_000_000
            reason = "NAVIGATION COMMAND TIMEOUT"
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
            state = ("WAITING FOR POSTURE" if self.child and not self.posture_ready()
                     else "NAVIGATING" if self.confirmed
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
        self.execution_start = self.now()
        self.motion_cutoff = time.time_ns()
        child.get_result_async().add_done_callback(self.completed)
        if self.interrupted:
            child.cancel_goal_async()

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
        self.last_motion = None
        self.execution_start = None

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
        if not self.posture_ready():
            self.last_motion = None
            return
        self.last_motion = self.now()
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

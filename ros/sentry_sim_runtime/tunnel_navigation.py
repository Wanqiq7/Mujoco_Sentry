#!/usr/bin/env python3
"""Coordinate single-goal navigation through measured low passages."""

import math
import threading
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Pose, Twist
from ros_interfaces.action import NavigateToPose
from sentry_integration.posture_feedback import posture_sample
from sentry_sim_runtime.tunnel_geometry import (
    HOME_GOAL_RADIUS, PassageFailed, Tunnel, next_planned_crossing, select_crossing, wrap,
)
from sentry_sim_runtime.passage_control import PassageControl, approach_distances, should_fold
from sentry_sim_runtime.interfaces import PUBLIC_NAVIGATION_ACTION, EXECUTOR_NAVIGATION_ACTION
from nav_msgs.msg import Odometry, Path
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformException, TransformListener


ENTRY_TIMEOUT = 65.0
PLAN_START_TOLERANCE = 0.75


class EntryUnavailable(RuntimeError):
    pass


class TunnelCrossing(Exception):
    def __init__(self, name, tunnel, direction, *, path=()):
        self.path = path
        self.name = name
        self.tunnel = tunnel
        self.direction = direction


def yaw_of(pose):
    orientation = pose.orientation
    return math.atan2(
        2.0 * (orientation.w * orientation.z + orientation.x * orientation.y),
        1.0 - 2.0 * (orientation.y ** 2 + orientation.z ** 2),
    )


class TunnelNavigation(Node):
    def __init__(self):
        super().__init__("sentry_sim_tunnel_navigation")
        names = self.declare_parameter("tunnel_names", ["red"]).value
        self.tunnels = {}
        for name in names:
            geometry = self.declare_parameter(f"tunnels.{name}.geometry", [0.0] * 8).value
            along_y = self.declare_parameter(f"tunnels.{name}.along_y", False).value
            home = self.declare_parameter(
                f"tunnels.{name}.home", None, ParameterDescriptor(dynamic_typing=True)
            ).value
            self.tunnels[name] = Tunnel(
                *geometry, home=tuple(home) if home is not None else None, axis="y" if along_y else "x"
            )
        self._passage_speed = self.declare_parameter(
            "tunnel_passage_speed", 0.35, ParameterDescriptor(read_only=True)
        ).value
        if not math.isfinite(self._passage_speed) or self._passage_speed <= 0.0:
            raise ValueError("tunnel_passage_speed must be positive and finite")
        self._recovery_max_speed = self._passage_speed
        self._tf = Buffer()
        self._listener = TransformListener(self._tf, self)
        self._odom_stamp = None
        self._speed = 0.
        self._gimbal = None
        self._global_path = ()
        self._goal_lock = threading.Lock()
        self._nav = ActionClient(
            self, NavigateToPose, EXECUTOR_NAVIGATION_ACTION
        )
        self._goals = ActionServer(
            self, NavigateToPose, PUBLIC_NAVIGATION_ACTION, self._execute,
            callback_group=ReentrantCallbackGroup(),
            goal_callback=self._accept_goal,
            cancel_callback=lambda _: CancelResponse.ACCEPT,
        )
        self._posture_pub = self.create_publisher(String, "/sentry/gimbal/posture", 10)
        self._passage_active = False
        self._passage_owner = self.create_publisher(
            Bool, "/sentry/gimbal/passage_active",
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self._passage_pub = self.create_publisher(Twist, "/sentry/gimbal/passage_cmd_vel", 10)
        self.create_subscription(Odometry, "/chassis/odom", self._odom_cb, qos_profile_sensor_data)
        self.create_subscription(String, "/sentry/gimbal/status", self._gimbal_cb, 10)
        self.create_subscription(Path, "/astar_path_vis", self._global_path_cb, 1)
        self.get_logger().info("Autonomous tunnel navigation is enabled")

    def _accept_goal(self, _request):
        if not self._nav.server_is_ready() or not self._goal_lock.acquire(blocking=False):
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _odom_cb(self, message):
        if message.child_frame_id != "base_link":
            return
        velocity = message.twist.twist.linear
        self._speed = math.hypot(velocity.x, velocity.y)
        self._odom_stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9

    def _global_path_cb(self, message):
        if message.header.frame_id == "map":
            self._global_path = tuple(
                (pose.pose.position.x, pose.pose.position.y) for pose in message.poses
            )

    def _gimbal_cb(self, message):
        sample = posture_sample(self, message)
        if sample is not None:
            self._gimbal = sample[0]

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _estimated_pose(self):
        # Point-LIO supplies camera_init -> base_link, GICP supplies its map alignment.
        try:
            tf = self._tf.lookup_transform("map", "base_link", rclpy.time.Time())
        except TransformException:
            return None
        stamp = tf.header.stamp.sec + tf.header.stamp.nanosec * 1e-9
        if self._odom_stamp is None or self._now() - min(stamp, self._odom_stamp) > .3:
            return None
        xyz = tf.transform.translation
        pose = Pose(orientation=tf.transform.rotation)
        pose.position.x, pose.position.y, pose.position.z = xyz.x, xyz.y, xyz.z
        if not all(math.isfinite(v) for v in (xyz.x, xyz.y, yaw_of(pose), self._speed)):
            return None
        return pose

    def _pose(self):
        pose = self._estimated_pose()
        if pose is None:
            raise PassageFailed("localized chassis pose unavailable during tunnel navigation")
        return pose

    def _set_passage_owner(self, active):
        if active != self._passage_active:
            self._passage_active = active
            self._passage_owner.publish(Bool(data=active))

    def _request_posture(self, folded):
        self._posture_pub.publish(String(data="folded" if folded else "normal"))

    @staticmethod
    def _check_goal(goal):
        if goal.is_cancel_requested or not rclpy.ok():
            raise PassageFailed("navigation canceled")

    def _wait(self, goal, condition, timeout, message, *, transport=False, interval=.05):
        now = time.monotonic if transport else self._now
        deadline = now() + timeout
        while True:
            self._check_goal(goal)
            if condition():
                return
            if now() >= deadline:
                raise PassageFailed(message)
            time.sleep(interval)

    def _stop_navigation(self, goal, child, result, reason, *, advance=None):
        child.cancel_goal_async()

        def stopped():
            if result.done():
                return True
            # Continue passage control while the executor acknowledges cancellation.
            if advance:
                advance()
            return False

        self._wait(goal, stopped, 3.0, f"Navigation executor did not stop for {reason}",
                   transport=True, interval=.02)
        status = result.result().status
        if status not in (GoalStatus.STATUS_CANCELED, GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_ABORTED):
            raise PassageFailed(f"Navigation executor did not stop for {reason}")
        return status

    def _navigate(self, goal, request, *, monitor=False, approach=None):
        def feedback(message):
            if goal.is_active:
                goal.publish_feedback(message.feedback)

        previous_path = self._global_path
        target = request.pose.pose.position
        target_xy = target.x, target.y
        deadline = self._now() + ENTRY_TIMEOUT if approach else None
        pending = self._nav.send_goal_async(request, feedback_callback=feedback)
        child = None
        result = None
        try:
            self._wait(goal, pending.done, 5.0, "Navigation executor goal did not respond", transport=True)
            child = pending.result()
            if not child.accepted:
                if approach:
                    raise EntryUnavailable("Navigation executor rejected the entry goal")
                raise PassageFailed("Navigation executor rejected the goal")
            result = child.get_result_async()
            while not result.done():
                self._check_goal(goal)
                if monitor:
                    path = self._global_path
                    if path != previous_path:
                        pose = self._estimated_pose()
                        if pose is not None:
                            previous_path = path
                        if pose is not None and path and math.dist(path[-1], target_xy) <= 0.3:
                            position = pose.position.x, pose.position.y
                            if math.dist(path[0], position) <= PLAN_START_TOLERANCE:
                                crossing = self._crossing(position, target_xy, path)
                                if crossing:
                                    status = self._stop_navigation(goal, child, result, "tunnel handoff")
                                    if status == GoalStatus.STATUS_SUCCEEDED:
                                        return result.result()
                                    raise TunnelCrossing(*crossing, path=path)
                if approach:
                    advance = approach()
                    if advance:
                        self._stop_navigation(goal, child, result, "entry capture", advance=advance)
                        return None
                if deadline is not None and self._now() >= deadline:
                    status = self._stop_navigation(goal, child, result, "entry timeout")
                    if status == GoalStatus.STATUS_SUCCEEDED:
                        return result.result()
                    raise EntryUnavailable("timed out approaching the entry")
                time.sleep(.02 if approach else .05)
            self._check_goal(goal)
            return result.result()
        finally:
            if child is not None and child.accepted and (result is None or not result.done()):
                child.cancel_goal_async()
                deadline = time.monotonic() + 3.0
                while result is not None and not result.done() and rclpy.ok() and time.monotonic() < deadline:
                    time.sleep(0.05)
            elif child is None:
                pending.add_done_callback(self._cancel_late_goal)

    @staticmethod
    def _cancel_late_goal(pending):
        if not pending.cancelled() and pending.exception() is None and pending.result().accepted:
            pending.result().cancel_goal_async()

    def _crossing(self, start, target, path=()):
        return select_crossing(self.tunnels, start, target, path)

    def _entry(self, tunnel, direction):
        request = NavigateToPose.Goal()
        request.pose.header.frame_id = "map"
        entry = tunnel.west_entry if direction > 0 else tunnel.east_entry
        request.pose.pose.position.x, request.pose.pose.position.y = tunnel.map_coordinates(
            entry, tunnel.cross_track_center
        )
        yaw = tunnel.heading(direction) + math.pi / 4.0
        request.pose.pose.orientation.z = math.sin(yaw / 2.0)
        request.pose.pose.orientation.w = math.cos(yaw / 2.0)
        return request

    def _fallback_crossing(self, position, target, unavailable_entries):
        options = []
        for name, tunnel in self.tunnels.items():
            along, _ = tunnel.local_coordinates(*position)
            alongside = tunnel.west_clear < along < tunnel.east_clear and not tunnel.inside(*position)
            for direction in (1, -1):
                if (name, direction) in unavailable_entries:
                    continue
                if not alongside and not tunnel.beyond_exit(along, -direction):
                    continue
                entry = tunnel.west_entry if direction > 0 else tunnel.east_entry
                exit_line = tunnel.east_clear if direction > 0 else tunnel.west_clear
                entry_xy = tunnel.map_coordinates(entry, tunnel.cross_track_center)
                exit_xy = tunnel.map_coordinates(exit_line, tunnel.cross_track_center)
                distance = math.dist(position, entry_xy) + abs(exit_line - entry) + math.dist(exit_xy, target)
                options.append((distance, name, direction, tunnel))
        selected = min(options, default=None)
        if selected is None:
            raise PassageFailed("no reachable tunnel entry for the navigation goal")
        _, name, direction, tunnel = selected
        return name, tunnel, direction

    def _home_crossing(self, position, target, completed_crossings):
        for name, tunnel in self.tunnels.items():
            if tunnel.home is not None and math.dist(target, tunnel.home) <= HOME_GOAL_RADIUS:
                direction = tunnel.direction(position, target)
                if direction and (name, direction) not in completed_crossings:
                    return name, tunnel, direction
        return None

    def _front_offset(self, field):
        offset = (self._gimbal or {}).get(field, 0.)
        return offset if isinstance(offset, (float, int)) and math.isfinite(offset) else 0.

    def _passage_step(self, goal, tunnel, direction, inside):
        heading = tunnel.heading(direction)
        control = PassageControl(self._recovery_max_speed)
        if inside:
            offset = self._front_offset("front_yaw_in_chassis")
            if abs(wrap(heading - yaw_of(self._pose()) - offset)) > math.pi / 2:
                heading = wrap(heading + math.pi)

        def advance():
            pose = self._pose()
            x, y = pose.position.x, pose.position.y
            along, across = tunnel.local_coordinates(x, y)
            if tunnel.beyond_exit(along, direction):
                if self._passage_active:
                    self._passage_pub.publish(Twist())
                return True
            _, _, roof = approach_distances(tunnel, direction, along)
            body_yaw = yaw_of(pose)
            error = wrap(heading - body_yaw - self._front_offset("folded_front_yaw_in_chassis"))
            previous_recoveries = control.recoveries
            speed, lateral, yaw_rate = control.command(
                error, tunnel.cross_track_center - across, self._passage_speed * direction,
                along=along, now=self._now(), roof=roof,
            )
            if control.recoveries != previous_recoveries:
                self.get_logger().info(
                    f"Passage progress stopped; retreating for traction recovery {control.recoveries}/5"
                )
            world_x, world_y = tunnel.map_coordinates(speed, lateral)
            command = Twist()
            command.linear.x = math.cos(body_yaw) * world_x + math.sin(body_yaw) * world_y
            command.linear.y = -math.sin(body_yaw) * world_x + math.cos(body_yaw) * world_y
            command.angular.z = yaw_rate
            if not self._passage_active:
                self._request_posture(True)
            self._set_passage_owner(True)
            self._passage_pub.publish(command)
            feedback = NavigateToPose.Feedback()
            feedback.current_pose.header.frame_id = "map"
            feedback.current_pose.header.stamp = self.get_clock().now().to_msg()
            feedback.current_pose.pose = pose
            target = goal.request.pose.pose.position
            feedback.distance_remaining = math.hypot(target.x - x, target.y - y)
            goal.publish_feedback(feedback)
            return False

        return advance

    def _approach(self, goal, tunnel, direction, advance, *, already_folded=False):
        requested = already_folded

        def capture():
            nonlocal requested
            pose = self._pose()
            along, across = tunnel.local_coordinates(pose.position.x, pose.position.y)
            entry, clear, roof = approach_distances(tunnel, direction, along)
            lateral = across - tunnel.cross_track_center
            captured = (entry <= .4 and clear >= 0 and abs(lateral) <= .22
                        and tunnel.south + .06 < across < tunnel.north - .06)
            if not requested and (captured or should_fold(roof, clear, lateral, self._speed)):
                self._request_posture(True)
                requested = True
            if captured:
                # Claim passage priority before the executor sends its cancel stop.
                advance()
            return advance if captured else None

        try:
            if not capture():
                result = self._navigate(goal, self._entry(tunnel, direction),
                                        monitor=True, approach=capture)
                if result is not None and result.status != GoalStatus.STATUS_SUCCEEDED:
                    raise EntryUnavailable(result.result.error_msg or f"Navigation executor status {result.status}")
        except (EntryUnavailable, TunnelCrossing):
            if requested:
                self._request_posture(False)
            raise

    def _execute(self, goal):
        posture_requested = False
        try:
            request = goal.request
            target = request.pose.pose.position
            target_xy = target.x, target.y
            if request.pose.header.frame_id != "map":
                result = self._navigate(goal, request)
            else:
                # The first /clock stamp can jump from zero past the pose timeout.
                self._wait(goal, lambda: self._estimated_pose() is not None, 5.0,
                           "localized chassis pose unavailable before navigation", transport=True)
                pose = self._pose()
                crossing = self._crossing((pose.position.x, pose.position.y), target_xy)
                planned_path = ()
                unavailable_entries = set()
                completed_crossings = set()
                while True:
                    self._check_goal(goal)
                    if crossing is None:
                        try:
                            result = self._navigate(goal, request, monitor=True)
                            break
                        except TunnelCrossing as handoff:
                            crossing = handoff.name, handoff.tunnel, handoff.direction
                            planned_path = handoff.path
                            self.get_logger().info(f"Planned route uses {handoff.name}; switching to folded passage")
                    pose = self._pose()
                    position = pose.position.x, pose.position.y
                    name, tunnel, direction = crossing
                    if (name, direction) in unavailable_entries or (name, direction) in completed_crossings:
                        name, tunnel, direction = self._fallback_crossing(
                            position, target_xy, unavailable_entries | completed_crossings
                        )
                    inside = tunnel.inside(*position)
                    already_folded = posture_requested
                    posture_requested = True
                    advance = self._passage_step(goal, tunnel, direction, inside)
                    if not inside:
                        self.get_logger().info(f"Navigating to {name} tunnel entry (direction {direction:+d})")
                        try:
                            self._approach(goal, tunnel, direction, advance, already_folded=already_folded)
                        except TunnelCrossing as error:
                            posture_requested = False
                            unavailable_entries.add((name, direction))
                            if error.name != name:
                                self.get_logger().info(f"Route to {name} entry requires {error.name} first")
                                crossing = error.name, error.tunnel, error.direction
                            else:
                                self.get_logger().info(f"Route to {name} entry doubles back through the same tunnel")
                                crossing = name, tunnel, direction
                            continue
                        except EntryUnavailable as error:
                            posture_requested = False
                            unavailable_entries.add((name, direction))
                            self.get_logger().warning(f"Cannot approach {name} entry ({direction:+d}): {error}")
                            crossing = name, tunnel, direction
                            continue
                    self.get_logger().info(f"Crossing tunnel at {self._passage_speed:g} m/s: {name} ({direction:+d})")
                    self._wait(goal, advance, 90., "tunnel crossing timed out", interval=.02)
                    self._set_passage_owner(False)
                    completed_crossings.add((name, direction))
                    unavailable_entries.clear()
                    pose = self._pose().position
                    position = pose.x, pose.y
                    crossing = self._home_crossing(position, target_xy, completed_crossings)
                    if crossing is None:
                        crossing = next_planned_crossing(self.tunnels, position, planned_path, completed_crossings)
                    if crossing is not None:
                        next_name, _, next_direction = crossing
                        self.get_logger().info(
                            f"Cleared tunnel {name}; keeping folded posture for {next_name} ({next_direction:+d})"
                        )
                    else:
                        self.get_logger().info(f"Cleared tunnel {name}; restoring normal posture")
                        self._request_posture(False)
                        posture_requested = False
            if result.status == GoalStatus.STATUS_SUCCEEDED:
                goal.succeed()
            else:
                goal.abort()
            return result.result
        except PassageFailed as error:
            if self._passage_active and rclpy.ok():
                self._passage_pub.publish(Twist())
            if posture_requested and rclpy.ok():
                self._request_posture(False)
            if not rclpy.ok():
                return NavigateToPose.Result(error_code=1, error_msg=str(error))
            if goal.is_cancel_requested:
                goal.canceled()
            else:
                self.get_logger().warning(str(error))
                goal.abort()
            return NavigateToPose.Result(error_code=1, error_msg=str(error))
        finally:
            if rclpy.ok():
                self._set_passage_owner(False)
            self._goal_lock.release()


def main():
    rclpy.init()
    node = TunnelNavigation()
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""MuJoCo passage attitudes on top of the installed navigation sequencer."""

from dataclasses import asdict, dataclass
import math

import rclpy
from geometry_msgs.msg import Twist
from nav2_msgs.action import NavigateToPose
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from sentry_simulation.tunnel_navigation import PassageFailed, Tunnel, TunnelNavigation, wrap, yaw_of


@dataclass(frozen=True)
class PassageTunnel(Tunnel):
    # Front-heading offsets from the travel axis, ordered positive / negative.
    # Geometry and world velocity still use Tunnel's unmodified coordinates.
    heading_offsets: tuple[float, float] = (0.0, 0.0)

    def __post_init__(self):
        super().__post_init__()
        if len(self.heading_offsets) != 2 or any(
            not math.isfinite(angle) or abs(angle) > math.pi / 2
            for angle in self.heading_offsets
        ):
            raise ValueError("Passage heading offsets require two finite angles within pi/2")

    def heading(self, direction):
        return wrap(super().heading(direction) + self.heading_offsets[direction < 0])


class PassageControl:
    """Center and align before the ramp, then preserve lateral control authority."""

    def __init__(self, inside=False, maximum_speed=2.0):
        self.entered = inside
        self.maximum_speed = maximum_speed
        self.progress = None
        self.progress_time = None
        self.retreat_target = None
        self.recoveries = 0

    def command(self, heading_error, center_error, speed, *, along=None, now=None):
        was_entered = self.entered
        if abs(heading_error) <= .015 and abs(center_error) <= .01:
            self.entered = True
        direction = 1 if speed > 0 else -1
        if along is not None:
            if (self.progress is None or (self.entered and not was_entered)
                    or direction * (along - self.progress) > .04):
                self.progress, self.progress_time = along, now
            if self.retreat_target is not None and direction * (along - self.retreat_target) <= 0:
                self.retreat_target = None
                self.entered = False
                self.progress, self.progress_time = along, now
            if self.entered and self.retreat_target is None and now - self.progress_time > 2.0:
                self.recoveries += 1
                if self.recoveries > 5:
                    raise PassageFailed("tunnel traction recovery limit reached")
                self.retreat_target = along - direction * .3
        yaw_rate = max(-.4, min(.4, 20.0 * heading_error))
        lateral = max(-.2, min(.2, 2.0 * center_error))
        factors = (1.0, 2/3, 4/3, 13/15, 17/15, 1.0)
        velocity = direction * min(self.maximum_speed, abs(speed) * factors[self.recoveries])
        if self.retreat_target is not None:
            velocity = -direction * .4
        elif not self.entered or abs(heading_error) >= .12:
            velocity = 0.0
        return velocity, lateral, yaw_rate


class MujocoTunnelNavigation(TunnelNavigation):
    def __init__(self):
        super().__init__()
        self._recovery_max_speed = self.declare_parameter(
            "tunnel_recovery_max_speed", self._passage_speed
        ).value
        if not math.isfinite(self._recovery_max_speed) or self._recovery_max_speed < self._passage_speed:
            raise ValueError("tunnel_recovery_max_speed must be finite and at least the passage speed")
        for name, tunnel in self.tunnels.items():
            offsets = self.declare_parameter(
                f"tunnels.{name}.heading_offsets", [0.0, 0.0]
            ).value
            self.tunnels[name] = PassageTunnel(**asdict(tunnel), heading_offsets=tuple(offsets))

    def _passage(self, goal, tunnel, direction, inside):
        heading = tunnel.heading(direction)
        if inside:
            front = yaw_of(self._pose()) + self._state()["front_yaw_in_chassis"]
            if abs(wrap(heading - front)) > math.pi / 2:
                heading = wrap(heading + math.pi)
        control = PassageControl(inside, self._recovery_max_speed)

        def advance():
            pose, state = self._pose(), self._state()
            if state.get("target") != "folded" or state.get("ready") is not True:
                raise PassageFailed("folded posture unavailable in passage")
            x, y = pose.position.x, pose.position.y
            along, across = tunnel.local_coordinates(x, y)
            if not tunnel.south + .06 < across < tunnel.north - .06:
                raise PassageFailed(f"outside tunnel centerline corridor at ({x:.2f}, {y:.2f})")
            if tunnel.beyond_exit(along, direction):
                return True
            front_yaw = yaw_of(pose) + state["front_yaw_in_chassis"]
            error = wrap(heading - front_yaw)
            previous_recoveries = control.recoveries
            speed, lateral, yaw_rate = control.command(
                error, tunnel.cross_track_center - across, self._passage_speed * direction,
                along=along, now=self._now(),
            )
            if control.recoveries != previous_recoveries:
                self.get_logger().info(
                    f"Passage progress stopped; retreating for traction recovery {control.recoveries}/5"
                )
            world_x, world_y = tunnel.map_coordinates(speed, lateral)
            command = Twist()
            command.linear.x = math.cos(front_yaw) * world_x + math.sin(front_yaw) * world_y
            command.linear.y = -math.sin(front_yaw) * world_x + math.cos(front_yaw) * world_y
            command.angular.z = yaw_rate
            self._publish_behavior(True, abs(error) < .12)
            self._passage_pub.publish(command)
            feedback = NavigateToPose.Feedback()
            feedback.current_pose.header.frame_id = "map"
            feedback.current_pose.header.stamp = self.get_clock().now().to_msg()
            feedback.current_pose.pose = pose
            target = goal.request.pose.pose.position
            feedback.distance_remaining = math.hypot(target.x - x, target.y - y)
            goal.publish_feedback(feedback)
            return False

        try:
            self._wait(goal, advance, 90.0, "tunnel crossing timed out")
        finally:
            if rclpy.ok():
                self._passage_pub.publish(Twist())


def main():
    rclpy.init()
    node = MujocoTunnelNavigation()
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

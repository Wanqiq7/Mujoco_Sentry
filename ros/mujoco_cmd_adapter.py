"""Forward normal chassis commands independently of a fixed gimbal pose."""

import rclpy
from rclpy.executors import ExternalShutdownException
from sentry_simulation.cmd_vel_adapter import SentrySimCmdAdapter
from sentry_simulation.kinematics import command_timed_out


class MujocoCmdAdapter(SentrySimCmdAdapter):
    def _gimbal_command_allowed(self):
        state = self._gimbal_state
        if (self._gimbal_topic and state is not None
                and state.get("target") == "normal"):
            return (not state.get("fault") and not command_timed_out(
                self._gimbal_time, self._now_seconds(), .5))
        return super()._gimbal_command_allowed()


def main():
    rclpy.init()
    node = MujocoCmdAdapter()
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

"""Start MuJoCo navigation without requiring a fixed gimbal aiming pose."""

import rclpy
from rclpy.executors import ExternalShutdownException
from sentry_simulation.readiness_gate import SimulationReadiness


class MujocoReadiness(SimulationReadiness):
    def _gimbal_ready(self, now):
        # Navigation startup needs healthy feedback; yaw/pitch and posture
        # completion belong to the firmware and the tunnel action respectively.
        return (
            self._fresh(self._gimbal_received_at, self._feedback_timeout_s, now)
            and self._gimbal is not None
            and not self._gimbal.get("fault")
        )

    def _conditions(self, now):
        ready, reason = super()._conditions(now)
        if reason == "waiting for normal gimbal readiness":
            reason = "waiting for healthy gimbal feedback"
        return ready, reason


def main():
    rclpy.init()
    node = MujocoReadiness()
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

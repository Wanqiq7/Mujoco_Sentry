#!/usr/bin/env python3
"""MuJoCo passage attitudes on top of the installed navigation sequencer."""

from dataclasses import asdict
import math
import sys

import rclpy
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from sentry_sim_runtime.tunnel_geometry import PassageTunnel
if __name__ == "__main__" and sys.argv[1:2] == ["--tunnel-time"]:
    sys.argv.pop(1)
    from sentry_sim_runtime.tunnel_navigation_time import TunnelNavigation
else:
    from sentry_sim_runtime.tunnel_navigation import TunnelNavigation


# Physical pillar-opening calibration for RMUC-2026 tunnels (world.yaml is pinned
# byte-for-byte to the upstream bundle). Using +-pi/4 heading offsets engages all
# four omni wheels on tunnel ramps and centers the folded gimbal gun-barrel envelope
# symmetrically between the actual mesh pillars.
_QUARTER_TURN = math.pi / 4.0
RMUC_PASSAGE_CALIBRATION = {
    "home_left": dict(center_override=13.41, heading_offsets=(_QUARTER_TURN, _QUARTER_TURN)),
    "lower_right": dict(center_override=1.48, heading_offsets=(_QUARTER_TURN, _QUARTER_TURN)),
    "lower_left": dict(center_override=9.90, heading_offsets=(-_QUARTER_TURN, _QUARTER_TURN)),
    "upper_right": dict(center_override=19.25, heading_offsets=(-_QUARTER_TURN, _QUARTER_TURN)),
}


class MujocoTunnelNavigation(TunnelNavigation):
    def __init__(self):
        super().__init__()
        self._recovery_max_speed = self.declare_parameter(
            "tunnel_recovery_max_speed", self._passage_speed
        ).value
        if not math.isfinite(self._recovery_max_speed) or self._recovery_max_speed < self._passage_speed:
            raise ValueError("tunnel_recovery_max_speed must be finite and at least the passage speed")
        for name, tunnel in self.tunnels.items():
            offsets = tuple(self.declare_parameter(
                f"tunnels.{name}.heading_offsets", [0.0, 0.0]
            ).value)
            center_override = None
            cal = RMUC_PASSAGE_CALIBRATION.get(name)
            if cal is not None and tunnel.south < cal["center_override"] < tunnel.north:
                center_override = cal["center_override"]
                offsets = cal["heading_offsets"]
            self.tunnels[name] = PassageTunnel(
                **asdict(tunnel), heading_offsets=offsets, center_override=center_override
            )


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

"""Longitudinal speeds and map-axis corrections for a simulated passage."""

import math

from .tunnel_geometry import PassageFailed


def approach_distances(tunnel, direction, along):
    entry, clear, roof = (
        (tunnel.west_entry, tunnel.west_clear, tunnel.roof_west) if direction > 0
        else (tunnel.east_entry, tunnel.east_clear, tunnel.roof_east)
    )
    return tuple(direction * (point - along) for point in (entry, clear, roof))


def should_fold(roof, clear, lateral, speed):
    # Some RMUC clearance lines are over 2 m upstream of the roof.
    lead = speed * 1.25 + .65
    return (math.hypot(roof, lateral) <= max(2.5, lead)
            or math.hypot(clear, lateral) <= max(1.8, lead))


class PassageControl:
    """Center on the approach, then reduce steering authority under the roof."""

    def __init__(self, maximum_speed):
        self.maximum_speed = maximum_speed
        self.progress = None
        self.progress_time = None
        self.retreat_target = None
        self.recoveries = 0

    def command(self, heading_error, center_error, speed, *, along, now, roof):
        direction = 1 if speed > 0 else -1
        approach = roof > .35
        yaw_limit, lateral_limit = (1.3, .7) if approach else (.4, .35)
        yaw_rate = max(-yaw_limit, min(yaw_limit, (5. if approach else 20.) * heading_error))
        lateral = max(-lateral_limit, min(lateral_limit, (4.5 if approach else 3.5) * center_error))
        factors = (1., 2/3, 4/3, 13/15, 17/15, 1.)
        velocity = min(self.maximum_speed, abs(speed) * factors[self.recoveries])
        if self.progress is None or direction * (along - self.progress) > .04:
            self.progress, self.progress_time = along, now
        if self.retreat_target is not None:
            if direction * (along - self.retreat_target) > 0:
                return -direction * .45, lateral, yaw_rate
            self.retreat_target = None
            self.progress, self.progress_time = along, now
        if now - self.progress_time > 2.:
            self.recoveries += 1
            if self.recoveries > 5:
                raise PassageFailed("tunnel traction recovery limit reached")
            self.retreat_target = along - direction * .55
            velocity = -.45
        return direction * velocity, lateral, yaw_rate

"""Measured CAD posture sequencing for the MuJoCo control adapter."""

import math

ACTIVE = ("yaw_joint2", "yaw_joint3", "yaw_joint4", "yaw_joint5")
BIG_YAW = "360_ref_ref1_frame"
DEFAULT_GIMBAL_SPEED = 2.4


def posture_targets(reference):
    """User-selected normal and folded poses; keep the small gimbal level."""
    main = reference.find("joint[@name='yaw_joint2']/limit")
    small = reference.find("joint[@name='yaw_joint5']/limit")
    raised, compensated = float(main.get("lower")), float(small.get("upper"))
    if not math.isclose(raised + compensated, 0.0, abs_tol=1e-9):
        raise ValueError("review the normal pose: main/small pitch no longer cancel")
    if float(main.get("upper")) != 0.0 or float(small.get("lower")) != 0.0:
        raise ValueError("review the folded pose: zero is no longer a CAD endpoint")
    return [
        ("normal", raised, compensated),
        ("folded", 0.0, 0.0),
        ("normal", raised, compensated),
    ]


def posture_steps(posture, current, reference, normal_yaw, folded_yaw):
    """Raise before yawing; finish fold-yaw settling before lowering the linkage."""
    _, main, small = posture_targets(reference)[0]
    current_main = min(0.0, max(main, current["yaw_joint2"]))
    current_yaw = current[BIG_YAW]
    if posture == "normal":
        return [
            ("raise_for_normal", main, small, current_yaw),
            ("normal", main, small, normal_yaw),
        ]
    if posture != "folded":
        raise ValueError(f"unknown posture: {posture}")
    steps = []
    if abs(current_yaw - folded_yaw) >= 0.01 and abs(current_main - main) >= 0.01:
        steps.append(("raise_before_yaw", main, small, current_yaw))
        current_main = main
    steps.extend(
        [
            ("align_for_fold", current_main, -current_main, folded_yaw),
            ("folded", 0.0, 0.0, folded_yaw),
        ]
    )
    return steps


class FoldSequence:
    """Advance CAD posture stages only after measured position has settled."""

    def __init__(self, reference, normal_yaw, folded_yaw, startup_settle=0.0):
        self.reference = reference
        self.normal_yaw, self.folded_yaw = normal_yaw, folded_yaw
        self.target = "normal"
        self.stages = None
        self.index = 0
        self.stable_since = None
        self.ready = False
        self.startup_settle = startup_settle
        self.started_at = None

    def request(self, target):
        if target not in ("normal", "folded") or target == self.target:
            return
        self.target, self.stages, self.ready = target, None, False

    def update(self, stamp, positions):
        if self.started_at is None:
            self.started_at = stamp
        if stamp - self.started_at < self.startup_settle:
            # Free chassis lands at the CAD zero pose before lifting the linkage.
            desired = {n: 0.0 for n in (*ACTIVE, BIG_YAW)}
            return desired, dict(
                target=self.target,
                stage="settle_chassis",
                ready=False,
                sim_time_s=stamp,
                measured_rad=positions,
                max_error_rad=max(abs(positions[n]) for n in desired),
            )
        if self.stages is None:
            self.stages = posture_steps(
                self.target, positions, self.reference, self.normal_yaw, self.folded_yaw
            )
            self.index, self.stable_since = 0, None
        label, main, small, yaw = self.stages[self.index]
        desired = dict(zip((*ACTIVE, BIG_YAW), (main, main, main, small, yaw)))
        observed = (*ACTIVE, BIG_YAW)
        error = max(abs(positions[n] - desired[n]) for n in observed)
        if not self.ready:
            joint_positions = tuple(positions[name] for name in observed)
            if error >= 0.01:
                self.stable_since = None
            elif self.stable_since is None:
                self.stable_since, self.low, self.high = stamp, joint_positions, joint_positions
            else:
                self.low = tuple(min(a, b) for a, b in zip(self.low, joint_positions))
                self.high = tuple(max(a, b) for a, b in zip(self.high, joint_positions))
                if max(b - a for a, b in zip(self.low, self.high)) >= 0.001:
                    self.stable_since, self.low, self.high = stamp, joint_positions, joint_positions
        settled = self.ready or (
            self.stable_since is not None and stamp - self.stable_since >= 0.25
        )
        self.ready = settled and self.index == len(self.stages) - 1
        state = dict(
            target=self.target,
            stage=label,
            ready=self.ready,
            sim_time_s=stamp,
            measured_rad=positions,
            max_error_rad=error,
        )
        if settled and not self.ready:
            self.index += 1
            self.stable_since = None
        return desired, state


class SmoothTargets:
    """Acceleration-limited setpoints avoid an impulsive free-chassis reaction."""

    def __init__(self, positions, speed=None, acceleration=12.0):
        self.position = dict(positions)
        self.velocity = {n: 0.0 for n in positions}
        self.speed, self.acceleration = speed, acceleration

    def update(self, desired, dt):
        dt = min(0.03, max(0.0, dt))
        for name, current in self.position.items():
            difference = desired[name] - current
            stopping_speed = math.sqrt(2 * self.acceleration * abs(difference))
            if self.speed is not None:
                stopping_speed = min(self.speed, stopping_speed)
            target = math.copysign(stopping_speed, difference)
            velocity = self.velocity[name]
            velocity += max(
                -self.acceleration * dt, min(self.acceleration * dt, target - velocity)
            )
            next_position = current + velocity * dt
            if difference * (desired[name] - next_position) <= 0:
                next_position, velocity = desired[name], 0.0
            self.position[name], self.velocity[name] = next_position, velocity
        return self.position

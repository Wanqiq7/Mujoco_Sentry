import math

import torch


def angle(env):
    return torch.exp(-(((env.reference[:, 0] - env.truth[:, 0]) / math.radians(5)) ** 2))


def velocity(env):
    return torch.exp(-(((env.reference[:, 1] - env.truth[:, 2]) / 0.5) ** 2))


def torque(env):
    return (env.command / 2) ** 2


def slew(env):
    return (((env.command - env.previous_command) / env.step_dt / 100) ** 2).clamp_max(100)


def failure(env):
    # RewardManager supplies dt exactly once, including this discrete event.
    return env.failed.float() / env.step_dt
